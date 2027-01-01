// Encoder.
//
// 1. Parse: for each enabled context, a greedy parse with a short lazy
//    lookahead turns the input into literals, matches and runs, using that
//    context's offset and length limits. The parses are independent and run in
//    parallel.
// 2. Choose: the parses are walked in step and the input is cut into segments,
//    each coded with the context that spent the fewest bits on it.
// 3. Literals: literals are replaced by their rank in a frequency-sorted
//    alphabet, then grouped into ranges of similar ranks so each range is
//    coded with only as many bits as it needs.
// 4. Emit: the chosen symbols are written as a bit stream.
//
// With the context model (CompressOptions::context_model) steps 2 and 3 are
// skipped: a single parse with the fields kModelledFields is coded symbol by
// symbol through the adaptive models of model.hpp into one range-coded
// stream. Literals then cost far less than a match of a few bytes, so the
// parse prices each literal from the input's order 1 statistics and drops
// matches and runs that cost more than the literals they replace. It also
// looks for matches at the distance of the most recent match, which the
// stream codes in about a bit (kRepeat).
//
// Before the real pass of the classic coding, levels above 0 compress a small
// window three times to pick the context 1 length width and the context 2
// offset width.
#include <algorithm>
#include <array>
#include <atomic>
#include <span>
#include <thread>
#include <mutex>
#include <deque>
#include <condition_variable>
#include <bit>
#include <cassert>
#include <chrono>
#include <climits>
#include <cstring>
#include <functional>
#include <future>
#include <limits>
#include <memory>
#include <numeric>
#include <optional>
#include <string_view>

#include "code_filter.hpp"
#include "jpeg_coding.hpp"
#include "pdf_coding.hpp"
#include "pdf_text_coding.hpp"
#include "database_coding.hpp"
#include "generated_coding.hpp"
#include "tar_coding.hpp"
#include "gif_coding.hpp"
#include "number_coding.hpp"
#include "number_table_coding.hpp"
#include "stretch_choice.hpp"
#include "table_finder.hpp"
#include "object_coding.hpp"
#include "program_coding.hpp"
#include "record_coding.hpp"
#include "bitmap_coding.hpp"
#include "sample_coding.hpp"
#include "video_coding.hpp"
#include "word_coding.hpp"
#include "zip_coding.hpp"
#include "png_coding.hpp"
#include "raw_filter.hpp"
#include "source_filter.hpp"
#include "molecule_coding.hpp"
#include "rule_coding.hpp"
#include "text_split.hpp"
#include "xml_filter.hpp"
#include "flz/flz.hpp"
#include "format.hpp"
#include "model.hpp"
#include "table_coding.hpp"
#include "token_coding.hpp"
#include "unpack_memory.hpp"
#include "match_finder.hpp"
#include "progress.hpp"
#include "tree_search.hpp"

namespace flz {
namespace {

using namespace detail;

constexpr std::int64_t kTreeResetInterval = std::int64_t{8} << 20;  // the match finder restarts every 8 MiB
constexpr std::int64_t kInsertAhead = 48;     // positions indexed ahead of the parse point, for the lookahead
constexpr int kMaxEntriesPerKey = 16 * 1024;  // positions kept per three-byte key
constexpr int kPruneInterval = 1024;          // insertions between removals of out-of-reach positions
constexpr std::int64_t kPrefetchDistance = 4; // insertions between the steps of the finder's prefetch
constexpr int kMaxLengthBits = 15;            // widest length field of any context
// One step of the parse moves at most 2^kMaxLengthBits + a few bytes, so between two restarts the finder indexes
// at most this many positions, which its entry numbers must hold.
static_assert(kTreeResetInterval + (std::int64_t{1} << kMaxLengthBits) + 2 * kInsertAhead <=
              static_cast<std::int64_t>(MatchFinder::kMaxPositions));
static_assert(kMaxEntriesPerKey <= MatchFinder::kMaxListLength);
constexpr std::size_t kRecentLiterals = 48;   // literals used to estimate the cost of one literal
constexpr std::size_t kRecentLengths = 256;   // match lengths averaged into the lookahead distance
constexpr int kInitialLookahead = 256;
constexpr int kGainShift = 13;                // gains are bytes per bit, fixed point
constexpr int kEstimatedLiteralCost = 9;      // flag bit + 8 bits, used when choosing contexts
constexpr int kLiteralRangeCost = 19;         // estimated cost of switching literal ranges
constexpr std::size_t kMaxRangedLiterals = std::size_t{32} << 20;
constexpr int kTrialWindow = 8 * 1024;
// Context model: estimated literal costs are in sixteenths of a bit, and a
// literal's coded flag is priced at half a bit. A match or run this long
// always beats literals, so shorter ones only are compared with the literals
// they replace. A repeated distance is priced at two bits plus its length.
constexpr int kCostScale = 16;

// Segments of 2^kLongOnlyBits bytes in which matches save less than
// 1/kShortMatchShare of what their bytes cost as literals look for long
// repeats only (long_only_segments); a match there is estimated at the bit
// count of its distance plus kProbeMatchBits, and found by a hash of
// kProbeBytes bytes, extended to at most kProbeLength. Inputs under
// kLongOnlyMinSize bytes, quick to compress anyway, are searched everywhere.
constexpr int kLongOnlyBits = 16;
constexpr std::int64_t kLongOnlyMinSize = std::int64_t{1} << 20;
constexpr std::int64_t kShortMatchShare = 128;
constexpr std::int64_t kProbeMatchBits = 12;
constexpr std::int64_t kProbeBytes = 4;
constexpr std::int64_t kProbeLength = 64;

static_assert(kCostScale == 16, "to_price shifts by 4 for sixteenths of a bit");

// Frees the storage of `v` (clear() keeps it).
template <class T>
void release(std::vector<T>& v)
{
    std::vector<T>().swap(v);
}

// log2(x) in units of 2^-kCostBits bits for x >= 1, from a table below 2^16.
std::int64_t log2_cost(std::uint64_t x)
{
    static const std::vector<std::int32_t> table = [] {
        std::vector<std::int32_t> t(std::size_t{1} << 16, 0);
        for (std::size_t i = 1; i < t.size(); ++i)
            t[i] = static_cast<std::int32_t>(compute_log2(i));
        return t;
    }();
    return x < table.size() ? table[x] : compute_log2(x);
}

// n log2 n in units of 2^-kCostBits bits: the building block of the coded
// size of a group of counts; 0 for n = 0.
std::int64_t n_log2_n(std::uint64_t n)
{
    return n ? static_cast<std::int64_t>(n) * log2_cost(n) : 0;
}

// A cost in units of 2^-kCostBits bits as a price in units of 1 / kCostScale
// bit, rounded to nearest (halves up).
constexpr std::int64_t to_price(std::int64_t cost)
{
    return (cost + kBit / kCostScale / 2) >> (kCostBits - 4);
}
constexpr int kLiteralFlagCost = kCostScale / 2;
constexpr std::int64_t kAlwaysCheaperLength = 96;
constexpr int kRepeatCodeCost = 2;

struct Settings {
    int level = kDefaultLevel;
    std::array<ContextFields, kNumContexts> fields{{{15, 3}, {24, 7}, {24, 15}}};
    std::array<bool, kNumContexts> enabled{true, true, true};
    bool literal_ranges = true;
    // Context model: the estimated cost of coding each input byte as a
    // literal, flag bit excluded, in sixteenths of a bit; null for the classic coding.
    const std::uint8_t* literal_cost = nullptr;
    // With literal_cost: code through Huffman tables (byte codes) instead of the context model.
    bool byte_codes = false;
    // With literal_cost, or null: per segment of 2^kLongOnlyBits bytes, 1
    // where the parse looks for no match of its own (long_only_segments).
    const std::uint8_t* long_only = nullptr;

    bool context_model() const { return literal_cost != nullptr; }

    std::uint8_t header_flags(bool alphabet) const
    {
        return static_cast<std::uint8_t>((fields[0].length_bits > 3 ? kLongLengths1 : 0) |
                                         (fields[1].offset_bits > 15 ? kWideOffsets2 : 0) |
                                         (alphabet ? kHasAlphabet : 0));
    }
};

// Estimated cost of a byte as a literal of the context model, for each byte
// before it (times 256) and byte, from its information under the input's
// static order 1 statistics: 0.7 times that, less one bit,
// clamped to 0.25..15.9 bits (the factor in tenths, the offset in half bits). The adaptive model of orders up to 4 codes most
// literals far below their order 1 information; the factor and offset are the
// ones that gave the smallest output on text, source code and executables.
// (Pricing each byte by the adaptive model itself, run over the whole input,
// did worse: trained on every byte, it finds the bytes of repeats nearly free.)
std::vector<std::uint8_t> literal_pair_costs(std::span<const std::uint8_t> input, int factor_tenths, int offset_halves)
{
    std::vector<std::uint32_t> count(std::size_t{1} << 16, 0);
    std::array<std::uint64_t, 256> total{};
    for (std::size_t i = 0; i < input.size(); ++i) {
        const std::size_t previous = i ? input[i - 1] : 0;
        ++count[previous << 8 | input[i]];
        ++total[previous];
    }
    std::vector<std::uint8_t> pair_cost(count.size());
    for (std::size_t i = 0; i < count.size(); ++i) {
        if (!count[i]) {
            pair_cost[i] = 254;  // 15.9 bits
            continue;
        }
        const std::int64_t information = log2_cost(total[i >> 8]) - log2_cost(count[i]);
        const std::int64_t cost = information * factor_tenths / 10 + offset_halves * kBit / 2;
        pair_cost[i] = static_cast<std::uint8_t>(std::clamp<std::int64_t>(to_price(cost), kCostScale / 4, 255));
    }
    return pair_cost;
}

// The estimate of literal_pair_costs for each byte of `input`, keyed by the
// byte and the one before it (0 at the start).
std::vector<std::uint8_t> estimate_literal_costs(std::span<const std::uint8_t> input, int factor_tenths = 7,
                                                 int offset_halves = -2)
{
    const std::vector<std::uint8_t> pair_cost = literal_pair_costs(input, factor_tenths, offset_halves);
    std::vector<std::uint8_t> cost(input.size());
    for (std::size_t i = 0; i < input.size(); ++i)
        cost[i] = pair_cost[std::size_t{i ? input[i - 1] : std::uint8_t{0}} << 8 | input[i]];
    return cost;
}

// Output of one context's parse.
struct Parse {
    std::vector<std::uint8_t> flags;        // kFlagLiteral or kFlagMatch per symbol
    std::vector<std::uint32_t> distances;   // per match-class symbol; 0 marks a run
    std::vector<std::uint32_t> lengths;     // per match-class symbol, in bytes
};

// Symbols in their coded form.
struct Symbols {
    std::vector<std::uint8_t> flags;
    std::vector<std::uint32_t> codes;    // offset code, or kRun
    std::vector<std::uint32_t> lengths;  // length field (bytes minus the minimum)
    std::vector<std::uint8_t> literals;

    void append(const Symbols& o)
    {
        flags.insert(flags.end(), o.flags.begin(), o.flags.end());
        codes.insert(codes.end(), o.codes.begin(), o.codes.end());
        lengths.insert(lengths.end(), o.lengths.begin(), o.lengths.end());
        literals.insert(literals.end(), o.literals.begin(), o.literals.end());
    }
    void clear()
    {
        flags.clear();
        codes.clear();
        lengths.clear();
        literals.clear();
    }
};

struct Segment {
    std::int64_t length;
    std::size_t context;  // 1..3
};

// Number of candidate positions examined per search before older ones are dropped.
int max_candidates(int level, int context, int length_bits, std::int64_t input_length)
{
    if (level <= 1)
        return 4;
    const std::int64_t budget = std::int64_t{1} << 31;
    std::int64_t n = (level == 4 ? budget * 16 : budget) / (input_length + 1) / context;
    if (level == 2)
        n /= 4;
    n = (n * length_bits) >> 4;
    return static_cast<int>(std::clamp<std::int64_t>(n, 4, INT_MAX));
}

class BitWriter {
public:
    void bit(std::uint32_t b) { bits(b, 1); }

    void bits(std::uint32_t value, int n)
    {
        assert(n <= 32 && (n == 32 || value >> n == 0));
        buffer_ = (buffer_ << n) | value;
        count_ += n;
        while (count_ >= 8) {
            count_ -= 8;
            bytes_.push_back(static_cast<std::uint8_t>(buffer_ >> count_));
        }
    }

    void value(std::uint32_t v, int max_value_bits)
    {
        assert(bit_width(v) <= max_value_bits);
        const int width = bit_width(v);
        bits(static_cast<std::uint32_t>(width), exponent_width(max_value_bits));
        if (width > 1)
            bits(v & ((std::uint32_t{1} << (width - 1)) - 1), width - 1);
    }

    std::vector<std::uint8_t> finish()
    {
        if (count_ > 0)
            bits(0, 8 - count_);
        return std::move(bytes_);
    }

private:
    std::vector<std::uint8_t> bytes_;
    std::uint64_t buffer_ = 0;
    int count_ = 0;
};

class Parser {
public:
    Parser(const std::uint8_t* data, std::int64_t end, int context, ContextFields fields, int level,
           const std::uint8_t* literal_cost, const std::uint8_t* long_only)
        : in_(data), literal_cost_(literal_cost), long_only_(long_only), end_(end), fields_(fields),
          max_distance_((std::int64_t{1} << fields.offset_bits) - 1 + kMinMatchLength - kFirstOffset),
          max_length_((std::int64_t{1} << fields.length_bits) - 1 + kMinMatchLength),
          max_run_((std::int64_t{1} << fields.length_bits) - 1 + kMinRunLength),
          max_candidates_(max_candidates(level, context, fields.length_bits, end)),
          retry_lookahead_(level != 0)
    {
        assert(fields.length_bits <= kMaxLengthBits);
    }

    Parse run(std::int64_t start, std::atomic<std::int64_t>& done)
    {
        Parse out;
        std::array<int, kRecentLiterals> recent_literals{};
        std::size_t recent_literal_at = 0;
        std::array<int, kRecentLengths> recent_lengths{};
        std::size_t recent_length_at = 0;
        int recent_length_count = 0;
        std::int64_t recent_length_sum = 0;

        const auto literal = [&](std::uint8_t c) {
            out.flags.push_back(kFlagLiteral);
            recent_literal_at %= kRecentLiterals;
            recent_literals[recent_literal_at++] = c;
        };

        // The finder restarts every kTreeResetInterval bytes and indexes a little ahead.
        finder_.reserve(static_cast<std::size_t>(std::min(end_ - start, kTreeResetInterval) + kInsertAhead));
        std::int64_t last_reset = 0;
        cur_ = start;
        while (cur_ < end_) {
            if (cur_ - last_reset >= kTreeResetInterval) {
                finder_.clear();
                last_reset = cur_;
            }
            index_pending();

            const auto [lo, hi] = std::minmax_element(recent_literals.begin(), recent_literals.end());
            const int literal_bits = bit_width(static_cast<std::uint32_t>(*hi - *lo));

            int best_match_gain = 0, best_run_gain = 0, best_repeat_gain = 0;
            std::int64_t best_match_pos = 0, best_match_len = 0, best_match_delay = 0;
            std::int64_t best_repeat_len = 0, best_repeat_delay = 0;
            std::int64_t best_run_len = 0, best_run_delay = 0;
            std::int64_t lookahead = kInitialLookahead;
            bool retry = retry_lookahead_;
            std::int64_t delay_cost = 0;  // context model: cost of the literals before `at`, scaled
            std::int64_t scanned = 0;     // positions the lookahead examined
            for (std::int64_t i = 0; cur_ + i < end_ - kMinMatchLength && i < lookahead; ++i) {
                // Context model: when nothing worth coding turned up in a
                // stretch, the stretch becomes literals (below) and the search
                // goes on from its end.
                if (literal_cost_ && i == kInsertAhead && best_match_len == 0 && best_run_gain == 0 && best_repeat_len == 0)
                    break;
                const std::int64_t at = cur_ + i;
                scanned = i + 1;
                // Gains count the `i` literals coded before the candidate. A
                // literal costs at least its flag bit, even when recent literals
                // were all equal.
                const int delay_bits = literal_cost_ ? static_cast<int>((delay_cost + kCostScale / 2) / kCostScale)
                                                     : static_cast<int>(i) * std::max(literal_bits, 1);
                if (literal_cost_)
                    delay_cost += kLiteralFlagCost + literal_cost_[at];
                if (at > 0) {
                    const std::uint8_t previous = in_[at - 1];
                    std::int64_t run = 0;
                    while (run < max_run_ && at + run < end_ && in_[at + run] == previous)
                        ++run;
                    if (run >= kMinRunLength) {
                        const int bits = 1 + value_cost(kRun, fields_.offset_bits) +
                                         value_cost(static_cast<std::uint32_t>(run - kMinRunLength), fields_.length_bits);
                        const int gain = static_cast<int>(((run + i) << kGainShift) / (bits + delay_bits));
                        if (gain > best_run_gain && worth_it(at, run, bits)) {
                            best_run_gain = gain;
                            best_run_len = run;
                            best_run_delay = i;
                        }
                    }
                }

                // Context model: a match at the distance of the most recent match.
                if (literal_cost_ && repeat_ > 0 && at >= repeat_) {
                    std::int64_t len = 0;
                    while (len < max_length_ && len < repeat_ && at + len < end_ && in_[at + len] == in_[at - repeat_ + len])
                        ++len;
                    if (len >= kMinMatchLength) {
                        const int bits = repeat_bits(len);
                        const int gain = static_cast<int>(((len + i) << kGainShift) / (bits + delay_bits));
                        if (gain > best_repeat_gain && worth_it(at, len, bits)) {
                            best_repeat_gain = gain;
                            best_repeat_len = len;
                            best_repeat_delay = i;
                        }
                    }
                }

                const int bits = find_match(at);
                const int gain = match_len_ ? static_cast<int>(((match_len_ + i) << kGainShift) / (bits + delay_bits)) : 0;
                if (gain >= best_match_gain) {
                    best_match_gain = gain;
                    best_match_pos = match_pos_;
                    best_match_len = match_len_;
                    best_match_delay = i;
                } else {
                    // One worse position is tolerated before the lookahead stops.
                    if (!retry)
                        break;
                    retry = false;
                }
                if (recent_length_count)
                    lookahead = recent_length_sum / recent_length_count;
            }

            if (best_repeat_gain > best_match_gain && best_repeat_gain >= best_run_gain) {
                for (std::int64_t i = 0; i < best_repeat_delay; ++i)
                    literal(in_[cur_++]);
                out.flags.push_back(kFlagMatch);
                out.distances.push_back(static_cast<std::uint32_t>(repeat_));
                out.lengths.push_back(static_cast<std::uint32_t>(best_repeat_len));
                base_band_ = offset_code(static_cast<std::uint32_t>(repeat_),
                                         static_cast<std::uint32_t>(best_repeat_len)) >> kBaseIndexBits;
                cur_ += best_repeat_len;
            } else if (best_run_gain > best_match_gain) {
                for (std::int64_t i = 0; i < best_run_delay; ++i)
                    literal(in_[cur_++]);
                out.flags.push_back(kFlagMatch);
                out.distances.push_back(0);
                out.lengths.push_back(static_cast<std::uint32_t>(best_run_len));
                cur_ += best_run_len;
            } else if (best_match_len) {
                for (std::int64_t i = 0; i < best_match_delay; ++i)
                    literal(in_[cur_++]);
                const std::int64_t distance = cur_ - best_match_pos;
                assert(distance >= best_match_len);
                out.flags.push_back(kFlagMatch);
                out.distances.push_back(static_cast<std::uint32_t>(distance));
                out.lengths.push_back(static_cast<std::uint32_t>(best_match_len));
                recent_length_at %= kRecentLengths;
                recent_length_sum += best_match_len - recent_lengths[recent_length_at];
                recent_lengths[recent_length_at++] = static_cast<int>(best_match_len);
                recent_length_count = std::min(recent_length_count + 1, static_cast<int>(kRecentLengths));
                base_band_ = offset_code(static_cast<std::uint32_t>(distance),
                                         static_cast<std::uint32_t>(best_match_len)) >> kBaseIndexBits;
                repeat_ = distance;
                cur_ += best_match_len;
            } else if (literal_cost_ && best_run_gain == 0) {
                // Nothing worth coding at any examined position: they become
                // literals at once instead of each repeating the lookahead. Only
                // positions whose earlier bytes were all indexed are skipped.
                const std::int64_t n = std::clamp<std::int64_t>(scanned, 1, kInsertAhead);
                for (std::int64_t i = 0; i < n; ++i)
                    literal(in_[cur_++]);
            } else {
                literal(in_[cur_++]);
            }
            done.store(cur_ - start, std::memory_order_relaxed);
        }
        return out;
    }

private:
    // With the context model, a match or run of `length` bytes at `pos` costing
    // `bits` is used only if it is cheaper than coding its bytes as literals.
    // The costs of the literals from `pos` on are summed once per position.
    bool worth_it(std::int64_t pos, std::int64_t length, int bits)
    {
        if (!literal_cost_ || length >= kAlwaysCheaperLength)
            return true;
        if (prefix_pos_ != pos) {
            prefix_pos_ = pos;
            const std::int64_t n = std::min(kAlwaysCheaperLength - 1, end_ - pos);
            for (std::int64_t k = 0; k < n; ++k)
                prefix_[static_cast<std::size_t>(k + 1)] = prefix_[static_cast<std::size_t>(k)] + kLiteralFlagCost + literal_cost_[pos + k];
        }
        assert(pos + length <= end_);
        return bits < static_cast<int>((prefix_[static_cast<std::size_t>(length)] + kCostScale / 2) / kCostScale);
    }

    // Whether `pos` lies in a segment where the parse looks for no matches
    // (and indexes no positions); runs and repeated distances still count.
    bool long_only(std::int64_t pos) const { return long_only_ && long_only_[pos >> kLongOnlyBits]; }

    // Estimated bits of a match of `length` bytes at the most recent match distance (context model).
    int repeat_bits(std::int64_t length) const
    {
        return 1 + kRepeatCodeCost + value_cost(static_cast<std::uint32_t>(length - kMinMatchLength), fields_.length_bits);
    }

    // Indexes every position up to three bytes before the parse point, plus a
    // stretch ahead of it for the lookahead.
    void index_pending()
    {
        std::int64_t count = cur_ - indexed_ - kMinMatchLength;
        if (cur_ + kInsertAhead < end_ - kMinMatchLength)
            count += kInsertAhead;
        for (std::int64_t i = 0; i < count; ++i) {
            const std::int64_t position = indexed_ + i;
            if (long_only(position))
                continue;
            // The memory each insertion touches is fetched a few insertions ahead.
            for (int step = 0; step < MatchFinder::kPrefetchSteps; ++step) {
                const std::int64_t ahead = position + kPrefetchDistance * (MatchFinder::kPrefetchSteps - step);
                if (ahead <= end_ - kMinMatchLength)
                    finder_.prefetch(in_ + ahead, step);
            }
            finder_.insert(in_ + position, static_cast<std::uint32_t>(position), kMaxEntriesPerKey);
            // Now and then drop positions that fell out of reach.
            if (position - max_distance_ >= 0 && prune_counter_++ >= kPruneInterval) {
                if (const std::size_t slot = finder_.find(in_ + position - max_distance_); slot != MatchFinder::kNoSlot)
                    finder_.prune(slot, cur_ - max_distance_);
                prune_counter_ = 0;
            }
        }
        if (count > 0)
            indexed_ += count;
    }

    // Best match for position `pos`: sets match_len_ (0 when none) and
    // match_pos_, returns its cost in bits.
    int find_match(std::int64_t pos)
    {
        match_len_ = 0;
        match_pos_ = 0;
        if (long_only(pos))
            return 0;
        const std::size_t slot = finder_.find(in_ + pos);
        if (slot == MatchFinder::kNoSlot)
            return 0;

        int best_bits = 0, best_gain = 0;
        finder_.scan(slot, [&](std::int64_t position, int visited) {
            const std::int64_t distance = pos - position;
            if (distance >= kMinMatchLength && distance < max_distance_) {
                // A candidate only matters if it is at least as long as the best so
                // far, so the known prefix is compared first.
                const std::int64_t known = match_len_ & ~std::int64_t{3};
                assert(position + known <= pos);
                if (match_len_ == 0 || std::memcmp(in_ + position, in_ + pos, static_cast<std::size_t>(known)) == 0) {
                    std::int64_t len = known;
                    for (std::int64_t a = position + known, b = pos + known;
                         a < pos && b < end_ && len < max_length_ && in_[a] == in_[b]; ++a, ++b)
                        ++len;
                    if (len >= kMinMatchLength && len >= match_len_) {
                        const auto code = offset_code(static_cast<std::uint32_t>(distance), static_cast<std::uint32_t>(len));
                        const int bits = literal_cost_ && distance == repeat_
                                             ? repeat_bits(len)
                                             : 1 + value_cost(code, fields_.offset_bits) +
                                                   value_cost(static_cast<std::uint32_t>(len - kMinMatchLength), fields_.length_bits);
                        int gain = static_cast<int>((len << kGainShift) / bits);
                        if (base_band_ == (code >> kBaseIndexBits))
                            gain += gain >> 4;  // the offset can likely be coded relative to the previous one
                        if (gain >= best_gain && worth_it(pos, len, bits)) {
                            best_gain = gain;
                            best_bits = bits;
                            match_len_ = len;
                            match_pos_ = position;
                        }
                    }
                }
            }
            return !(visited > max_candidates_ || position < pos - max_distance_);
        });
        return best_bits;
    }

    const std::uint8_t* in_;
    const std::uint8_t* literal_cost_;  // null for the classic literal coding
    const std::uint8_t* long_only_;     // Settings::long_only
    std::int64_t end_;
    ContextFields fields_;
    std::int64_t max_distance_;  // exclusive
    std::int64_t max_length_;
    std::int64_t max_run_;
    int max_candidates_;
    bool retry_lookahead_;

    MatchFinder finder_;
    std::int64_t cur_ = 0;
    std::int64_t indexed_ = 0;   // positions below this are in the finder
    int prune_counter_ = 0;
    std::uint32_t base_band_ = 0;
    std::int64_t repeat_ = 0;  // distance of the most recent match
    std::int64_t match_len_ = 0;
    std::int64_t match_pos_ = 0;
    // Context model: prefix_[k] is the scaled cost of the k literals from prefix_pos_.
    std::int64_t prefix_pos_ = -1;
    std::array<std::int64_t, kAlwaysCheaperLength> prefix_{};
};

// Runs the enabled contexts' parses in parallel, reporting progress from this thread.
std::array<Parse, kNumContexts> parse_all(std::span<const std::uint8_t> input, const Settings& s,
                                          std::int64_t start, std::int64_t end,
                                          const Progress& progress)
{
    std::array<Parse, kNumContexts> parses;
    std::array<std::atomic<std::int64_t>, kNumContexts> done{};
    std::array<std::future<Parse>, kNumContexts> jobs;
    int enabled = 0;
    for (std::size_t c = 0; c < kNumContexts; ++c) {
        if (!s.enabled[c])
            continue;
        ++enabled;
        jobs[c] = std::async(std::launch::async, [&, c] {
            Parser parser(input.data(), end, static_cast<int>(c + 1), s.fields[c], s.level, s.literal_cost, s.long_only);
            return parser.run(start, done[c]);
        });
    }
    for (std::size_t c = 0; c < kNumContexts; ++c) {
        if (!jobs[c].valid())
            continue;
        while (progress && jobs[c].wait_for(std::chrono::milliseconds(100)) != std::future_status::ready) {
            std::int64_t sum = 0;
            for (auto& d : done)
                sum += d.load(std::memory_order_relaxed);
            progress(sum, enabled * (end - start));
        }
        parses[c] = jobs[c].get();
    }
    return parses;
}

// Walks the parses in step and assigns each stretch of input to one context.
void choose_contexts(std::span<const std::uint8_t> input, const Settings& s,
                     const std::array<Parse, kNumContexts>& parses, std::int64_t start, std::int64_t end,
                     Symbols& chosen, std::vector<Segment>& segments)
{
    struct Cursor {
        std::size_t flag = 0, match = 0;
        std::int64_t pos = 0;
    };
    std::array<Cursor, kNumContexts> cursor;
    for (auto& c : cursor)
        c.pos = start;

    std::array<Symbols, kNumContexts> pending, step;
    std::array<std::int64_t, kNumContexts> pending_bits{}, pending_length{};
    std::array<std::int64_t, kNumContexts> step_bits{}, step_length{};

    // Moves context `c` (0-based) forward by one symbol.
    const auto advance = [&](std::size_t c) {
        const Parse& p = parses[c];
        Cursor& at = cursor[c];
        Symbols& out = step[c];
        const std::uint8_t flag = p.flags[at.flag++];
        out.flags.push_back(flag);
        if (flag == kFlagMatch) {
            const std::uint32_t distance = p.distances[at.match];
            const std::uint32_t length = p.lengths[at.match++];
            const std::uint32_t code = distance ? offset_code(distance, length) : std::uint32_t{kRun};
            const std::uint32_t field = length - (distance ? kMinMatchLength : kMinRunLength);
            out.codes.push_back(code);
            out.lengths.push_back(field);
            step_bits[c] += 1 + value_cost(code, s.fields[c].offset_bits) + value_cost(field, s.fields[c].length_bits);
            step_length[c] += length;
            at.pos += length;
        } else {
            out.literals.push_back(input[static_cast<std::size_t>(at.pos)]);
            step_bits[c] += kEstimatedLiteralCost;
            step_length[c] += 1;
            at.pos += 1;
        }
    };
    const auto behind = [&](std::size_t c) {
        return s.enabled[c] && std::any_of(cursor.begin(), cursor.end(), [&](const Cursor& o) { return cursor[c].pos < o.pos; });
    };
    // Context `c` beats every other enabled context strictly.
    const auto cheapest = [&](std::size_t c) {
        if (!s.enabled[c])
            return false;
        for (std::size_t o = 0; o < kNumContexts; ++o)
            if (o != c && s.enabled[o] && step_bits[c] >= step_bits[o])
                return false;
        return true;
    };

    std::size_t best_last_step = 1;
    std::size_t context = 1;

    // Ends the pending segment, moving it to another context only if that
    // saves more than the switch costs.
    const auto close_pending = [&] {
        const auto& b = pending_bits;
        if (context == 1) {
            if (s.enabled[1] && b[1] + 14 <= b[0])
                context = 2;
            else if (s.enabled[2] && b[2] + 14 <= b[0])
                context = 3;
        } else if (context == 2) {
            if (s.enabled[0] && b[0] + 14 <= b[1])
                context = 1;
            else if (s.enabled[2] && b[2] + 15 <= b[1])
                context = 3;
        } else {
            if (s.enabled[0] && b[0] + 14 <= b[2])
                context = 1;
            else if (s.enabled[1] && b[1] + 16 <= b[2])
                context = 2;
        }
        chosen.append(pending[context - 1]);
        segments.push_back({pending_length[0], context});
        for (std::size_t c = 0; c < kNumContexts; ++c) {
            pending[c].clear();
            pending_bits[c] = 0;
            pending_length[c] = 0;
        }
    };
    const auto all_before_end = [&] {
        return std::all_of(cursor.begin(), cursor.end(), [&](const Cursor& c) { return c.pos < end; });
    };
    while (all_before_end()) {
        for (std::size_t c = 0; c < kNumContexts; ++c) {
            step[c].clear();
            step_bits[c] = 0;
            step_length[c] = 0;
        }
        for (std::size_t c = 0; c < kNumContexts; ++c)
            if (s.enabled[c])
                advance(c);
        // Bring every context to the same input position.
        for (;;) {
            std::size_t c = 0;
            while (c < kNumContexts && !behind(c))
                ++c;
            if (c == kNumContexts)
                break;
            advance(c);
        }

        std::size_t best = best_last_step;
        for (std::size_t c = 0; c < kNumContexts; ++c)
            if (cheapest(c))
                best = c + 1;

        if (best != best_last_step) {
            close_pending();
            best_last_step = best;
        }
        for (std::size_t c = 0; c < kNumContexts; ++c) {
            pending[c].append(step[c]);
            pending_bits[c] += step_bits[c];
            pending_length[c] += step_length[c];
        }
    }
    if (std::any_of(pending_length.begin(), pending_length.end(), [](std::int64_t n) { return n != 0; }))
        close_pending();
}

// Bytes sorted by falling frequency (ties by byte value); absent bytes are left out.
std::vector<std::uint8_t> make_alphabet(std::span<const std::uint8_t> data)
{
    std::array<std::size_t, 256> count{};
    for (std::uint8_t b : data)
        ++count[b];
    std::vector<std::uint8_t> alphabet;
    for (std::size_t b = 0; b < count.size(); ++b)
        if (count[b])
            alphabet.push_back(static_cast<std::uint8_t>(b));
    std::stable_sort(alphabet.begin(), alphabet.end(), [&](std::uint8_t a, std::uint8_t b) { return count[a] > count[b]; });
    return alphabet;
}

// A run of consecutive literals coded with `bit_width(max - min)` bits each.
struct LiteralRange {
    std::uint32_t start;  // index of the first literal
    std::uint32_t next;   // index of the next range in `ranges`, or kNoRange
    std::uint8_t min, max;
};
constexpr std::uint32_t kNoRange = 0xFFFFFFFFu;

// Greedily merges neighbouring literals into ranges while that lowers the
// estimated cost. Pass t merges neighbours whose minimum or maximum differ by
// less than t. Returns the ranges as a list starting at index 0.
std::vector<LiteralRange> make_literal_ranges(std::span<const std::uint8_t> literals)
{
    const auto n = static_cast<std::uint32_t>(literals.size());
    std::vector<LiteralRange> r(n);
    for (std::uint32_t i = 0; i < n; ++i)
        r[i] = {i, i + 1 < n ? i + 1 : kNoRange, literals[i], literals[i]};
    if (n == 0)
        return r;

    const auto chars = [&](std::uint32_t i) -> std::int64_t {
        return (r[i].next != kNoRange ? r[r[i].next].start : n) - r[i].start;
    };
    const auto price = [&](std::int64_t count, int lo, int hi) {
        return kLiteralRangeCost + count * bit_width(static_cast<std::uint32_t>(hi - lo));
    };

    for (int t = 0; t <= 256; ++t) {
        std::uint32_t i = 0;
        while (r[i].next != kNoRange) {
            LiteralRange& a = r[i];
            const LiteralRange& b = r[a.next];
            const int dmax = a.max - b.max, dmin = a.min - b.min;
            if (dmax * dmax < t * t || dmin * dmin < t * t) {
                const std::int64_t ca = chars(i), cb = chars(a.next);
                const int lo = std::min(a.min, b.min), hi = std::max(a.max, b.max);
                if (price(ca + cb, lo, hi) < price(ca, a.min, a.max) + price(cb, b.min, b.max)) {
                    a.min = static_cast<std::uint8_t>(lo);
                    a.max = static_cast<std::uint8_t>(hi);
                    a.next = b.next;
                    continue;
                }
            }
            i = a.next;
        }
    }
    return r;
}

std::int64_t literal_ranges_cost(const std::vector<LiteralRange>& r, std::size_t literal_count)
{
    std::int64_t total = 0;
    for (std::uint32_t i = 0; i != kNoRange; i = r[i].next) {
        const auto count = static_cast<std::int64_t>((r[i].next != kNoRange ? r[r[i].next].start : literal_count) - r[i].start);
        total += kLiteralRangeCost + count * bit_width(static_cast<std::uint32_t>(r[i].max - r[i].min));
    }
    return total;
}

std::vector<std::uint8_t> emit(const Settings& s, Symbols& chosen, const std::vector<Segment>& segments)
{
    // Literals become alphabet ranks.
    const std::vector<std::uint8_t> alphabet = make_alphabet(chosen.literals);
    bool use_alphabet = s.level != 0 && !alphabet.empty();
    std::vector<LiteralRange> ranges;
    if (use_alphabet) {
        std::array<std::uint8_t, 256> rank{};
        for (std::size_t i = 0; i < alphabet.size(); ++i)
            rank[alphabet[i]] = static_cast<std::uint8_t>(i);
        std::vector<std::uint8_t> ranked(chosen.literals.size());
        std::transform(chosen.literals.begin(), chosen.literals.end(), ranked.begin(), [&](std::uint8_t b) { return rank[b]; });

        if (s.literal_ranges && ranked.size() < kMaxRangedLiterals) {
            ranges = make_literal_ranges(ranked);
            const auto plain_bits = static_cast<std::int64_t>(ranked.size()) * 8;
            if (literal_ranges_cost(ranges, ranked.size()) + 8 + static_cast<std::int64_t>(alphabet.size()) * 8 >= plain_bits) {
                ranges.clear();
                use_alphabet = false;  // ranking alone does not pay for the alphabet
            }
        }
        if (use_alphabet)
            chosen.literals = std::move(ranked);
    }

    BitWriter w;
    std::size_t context = 1;
    std::uint32_t base_band = 0;
    std::uint32_t flagless_left = 0;
    int literal_bits = 8;
    int literal_base = 0;
    std::uint32_t range = ranges.empty() ? kNoRange : 0;
    std::size_t fi = 0, mi = 0, li = 0;

    // Inside a block, match-class symbols carry no flag bit.
    const auto match_flag = [&] {
        if (flagless_left == 0)
            w.bit(kFlagMatch);
        else
            --flagless_left;
    };

    for (const Segment& seg : segments) {
        if (seg.context != context) {
            match_flag();
            w.value(static_cast<std::uint32_t>(kContext1 + seg.context - 1), s.fields[context - 1].offset_bits);
            context = seg.context;
        }
        const ContextFields f = s.fields[context - 1];
        for (std::int64_t done = 0; done < seg.length;) {
            if (flagless_left == 0) {
                // Start a block when enough match-class symbols follow in a row.
                std::size_t run = 0;
                const auto max_run = static_cast<std::size_t>((std::int64_t{1} << f.length_bits) - 1 + kMinBlockLength);
                while (fi + run < chosen.flags.size() && run < max_run && chosen.flags[fi + run] == kFlagMatch)
                    ++run;
                const auto price = static_cast<std::size_t>(value_cost(kBlock, f.offset_bits) +
                                                            value_cost(static_cast<std::uint32_t>(run), f.length_bits));
                if (run >= price && run >= kMinBlockLength) {
                    w.bit(kFlagMatch);
                    w.value(kBlock, f.offset_bits);
                    w.value(static_cast<std::uint32_t>(run - kMinBlockLength), f.length_bits);
                    flagless_left = static_cast<std::uint32_t>(run);
                }
            }

            if (chosen.flags[fi++] == kFlagMatch) {
                const std::uint32_t code = chosen.codes[mi];
                const std::uint32_t length = chosen.lengths[mi++];
                match_flag();
                if (code >= kFirstOffset) {
                    const std::uint32_t band = code >> kBaseIndexBits;
                    const std::uint32_t index = code & ((1u << kBaseIndexBits) - 1);
                    const int relative_cost = std::max(bit_width(index) - 1, 0) + exponent_width(kBaseIndexBits) +
                                              exponent_width(f.offset_bits);
                    if (band == base_band && relative_cost < value_cost(code, f.offset_bits)) {
                        w.value(kBaseOffset, f.offset_bits);
                        w.value(length, f.length_bits);
                        w.value(index, kBaseIndexBits);
                    } else {
                        w.value(code, f.offset_bits);
                        w.value(length, f.length_bits);
                    }
                    base_band = band;
                    done += length + kMinMatchLength;
                } else {
                    w.value(code, f.offset_bits);
                    w.value(length, f.length_bits);
                    done += length + kMinRunLength;
                }
            } else {
                if (range != kNoRange && ranges[range].start == li) {
                    literal_bits = bit_width(static_cast<std::uint32_t>(ranges[range].max - ranges[range].min));
                    literal_base = literal_bits == 8 ? 0 : ranges[range].min;
                    match_flag();
                    w.value(kLiteralSwitch, f.offset_bits);
                    w.value(static_cast<std::uint32_t>(literal_base * 9 + literal_bits), kLiteralSwitchBits);
                    range = ranges[range].next;
                }
                w.bit(kFlagLiteral);
                const int v = chosen.literals[li++] - literal_base;
                assert(v >= 0 && bit_width(static_cast<std::uint32_t>(v)) <= literal_bits);
                w.bits(static_cast<std::uint32_t>(v), literal_bits);
                done += 1;
            }
        }
    }

    const std::vector<std::uint8_t> bits = w.finish();
    std::vector<std::uint8_t> out;
    out.reserve(1 + 4 + bits.size() + 1 + alphabet.size());
    out.push_back(s.header_flags(use_alphabet));
    if (use_alphabet) {
        out.resize(5);
        // Offset relative to byte 1 of the alphabet that follows the bit stream.
        store_le32(out.data() + 1, static_cast<std::uint32_t>(4 + bits.size()));
    }
    out.insert(out.end(), bits.begin(), bits.end());
    if (use_alphabet) {
        out.push_back(static_cast<std::uint8_t>(alphabet.size() - 1));
        out.insert(out.end(), alphabet.begin(), alphabet.end());
    }
    return out;
}

// A match that names a new source takes its head (kHeadMatch) when the head
// costs less than its offset plus this much: every head taken makes the
// next one cheaper, as the models of its code and its rank learn.
constexpr std::int64_t kHeadPreference = 2 * kBit;
// Heads are kept in a stream only if, at every kHeadTrial bytes and at its
// end, they have saved at least 1 / kHeadMinShare of the bits written so far:
// where they do not pay, as in network weights, the stream is coded again
// without them, and the decoder is spared the lists of places and the
// learning of heads.
constexpr std::int64_t kHeadTrial = std::int64_t{1} << 20;
constexpr std::int64_t kHeadMinShare = 1024;

// Context model: codes the symbols of one parse through the models of
// model.hpp into one range-coded stream, without the header byte; with
// `head_sources`, as for kHeadSources, or nothing as soon as heads do not
// pay (kHeadTrial).
template <LiteralContexts kContexts>
std::optional<std::vector<std::uint8_t>> emit_modelled_stream(std::span<const std::uint8_t> input, std::int64_t start,
                                                              std::int64_t end, const Parse& parse, const ContextFields f,
                                                              bool head_sources, const Progress& progress)
{
    StreamModels m(static_cast<std::size_t>(end - start));
    LiteralModel<kContexts> literals(static_cast<std::size_t>(end - start));
    RangeEncoder coder;
    std::uint32_t base_band = 0;
    std::int64_t pos = start;
    std::int64_t recent_distance = 0;  // distance of the most recent match, 1 after a run
    std::array<std::uint32_t, kRecentDistances> recent{};
    SymbolKind previous = kKindLiteral;
    std::size_t mi = 0;

    // The context of the literal model for byte `at` of the input.
    const auto literal_context = [&](std::int64_t at, bool after_match) {
        LiteralContext c;
        c.history = byte_history(input.data(), static_cast<std::size_t>(at));
        c.expected = recent_distance ? input[static_cast<std::size_t>(at - recent_distance)] : -1;
        c.after_match = after_match;
        c.word_position = static_cast<std::uint32_t>((at - start) & 3);
        literals.prepare(input.data(), static_cast<std::size_t>(at), c);
        return c;
    };
    // Head-named sources: for each place of the last kHeadWindow bytes, how
    // many earlier places start with the same two bytes (the decoder's lists
    // of places), filled up to `head_indexed` as the coding goes.
    const auto n = static_cast<std::size_t>(end - start);
    std::vector<std::uint32_t> places_before, pair_count;
    std::size_t head_mask = 0, head_indexed = 0;
    if (head_sources) {
        places_before.resize(std::min<std::size_t>(std::bit_ceil(std::max<std::size_t>(n, 1)), kHeadWindow));
        head_mask = places_before.size() - 1;
        pair_count.assign(std::size_t{1} << 16, 0);
    }
    const auto pair_at = [&](std::size_t j) {
        return std::size_t{input[static_cast<std::size_t>(start) + j]} << 8 | input[static_cast<std::size_t>(start) + j + 1];
    };
    RecordingCoder head;
    std::int64_t head_saving = 0;  // what the heads taken saved against their offsets, in units of 2^-kCostBits bits
    std::int64_t next_head_trial = start + kHeadTrial;
    // Whether the heads paid so far (the decision of kHeadTrial).
    const auto heads_pay = [&] { return head_saving >= static_cast<std::int64_t>(coder.size()) * (8 * kBit / kHeadMinShare); };

    std::size_t coded = 0;  // flags
    for (const std::uint8_t flag : parse.flags) {
        progress.at(coded++, parse.flags.size());
        const auto position = static_cast<std::size_t>(pos - start);
        m.flags.set_context(pos > start ? input[static_cast<std::size_t>(pos - 1)] : 0);
        coder.flag(m.flags, flag);
        if (flag == kFlagLiteral) {
            literals.code(coder, literal_context(pos, previous != kKindLiteral), input[static_cast<std::size_t>(pos)]);
            pos += 1;
            previous = kKindLiteral;
            continue;
        }

        const std::uint32_t distance = parse.distances[mi];
        const std::uint32_t length = parse.lengths[mi++];
        const std::size_t code_selector = StreamModels::code_selector(previous);
        if (distance == 0) {
            const std::uint32_t field = length - kMinRunLength;
            m.codes.code(coder, code_selector, f.offset_bits, kRun);
            m.lengths.code(coder, StreamModels::length_selector(kRun, position), f.length_bits, field);
            recent_distance = 1;
            previous = kKindRun;
        } else {
            const std::uint32_t field = length - kMinMatchLength;
            const std::uint32_t code = offset_code(distance, length);
            const std::uint32_t band = code >> kBaseIndexBits;
            const std::uint32_t index = code & ((1u << kBaseIndexBits) - 1);
            const int relative_cost = std::max(bit_width(index) - 1, 0) + exponent_width(kBaseIndexBits) +
                                      exponent_width(f.offset_bits);
            const auto k = static_cast<std::size_t>(std::find(recent.begin(), recent.end(), distance) - recent.begin());
            const bool use_band = band == base_band && relative_cost < value_cost(code, f.offset_bits);
            bool named = false;
            std::uint32_t rank = 0;
            if (k >= kRecentDistances && head_sources) {
                // The literal model learns the head whichever way the match
                // is coded (the decoder learns it after the copy); its bits
                // are kept in case the head names the source.
                head.clear();
                for (std::size_t b = 0; b < kHeadBytes; ++b) {
                    const std::int64_t at = pos + static_cast<std::int64_t>(b);
                    literals.code(head, literal_context(at, b == 0 && previous != kKindLiteral), input[static_cast<std::size_t>(at)]);
                }
                if (distance <= kHeadWindow) {
                    for (; head_indexed < position; ++head_indexed)
                        places_before[head_indexed & head_mask] = pair_count[pair_at(head_indexed)]++;
                    rank = pair_count[pair_at(position)] - places_before[(position - distance) & head_mask] - 1;
                    const std::int64_t by_head = m.codes.cost(code_selector, f.offset_bits, kHeadMatch) +
                                          m.lengths.cost(StreamModels::length_selector(kHeadMatch, position), f.length_bits, field) +
                                          head.cost() + m.ranks.cost(StreamModels::rank_selector(length), f.offset_bits, rank);
                    std::int64_t by_offset;
                    if (use_band) {
                        by_offset = m.codes.cost(code_selector, f.offset_bits, kBaseOffset) +
                                    m.lengths.cost(StreamModels::length_selector(kBaseOffset, position), f.length_bits, field) +
                                    m.indexes.cost(0, kBaseIndexBits, index);
                    } else {
                        const bool split = bit_width(code) >= ValueModel::kSplitExponent;
                        by_offset = m.codes.cost(code_selector, f.offset_bits, code, true) +
                                    m.lengths.cost(StreamModels::length_selector(code, position), f.length_bits, field) +
                                    (split ? m.distance_low.cost(recent[0], distance & 3) : 0);
                    }
                    named = by_head < by_offset + kHeadPreference;
                    if (named)
                        head_saving += by_offset - by_head;
                }
            }
            if (k < kRecentDistances) {
                m.codes.code(coder, code_selector, f.offset_bits, repeat_code(k));
                m.lengths.code(coder, StreamModels::length_selector(repeat_code(k), position), f.length_bits, field);
                use_recent(recent, k);
            } else if (named) {
                m.codes.code(coder, code_selector, f.offset_bits, kHeadMatch);
                m.lengths.code(coder, StreamModels::length_selector(kHeadMatch, position), f.length_bits, field);
                head.replay(coder);
                m.ranks.code(coder, StreamModels::rank_selector(length), f.offset_bits, rank);
                push_recent(recent, distance);
            } else if (use_band) {
                m.codes.code(coder, code_selector, f.offset_bits, kBaseOffset);
                m.lengths.code(coder, StreamModels::length_selector(kBaseOffset, position), f.length_bits, field);
                m.indexes.code(coder, 0, kBaseIndexBits, index);
                push_recent(recent, distance);
            } else {
                bool split = false;
                m.codes.code(coder, code_selector, f.offset_bits, code, &split);
                m.lengths.code(coder, StreamModels::length_selector(code, position), f.length_bits, field);
                if (split)
                    m.distance_low.code(coder, recent[0], distance & 3);
                push_recent(recent, distance);
            }
            base_band = band;
            recent_distance = distance;
            previous = kKindMatch;
        }
        pos += length;
        if (head_sources && pos >= next_head_trial) {
            if (!heads_pay())
                return std::nullopt;
            next_head_trial = pos + kHeadTrial;
        }
    }
    assert(pos == end);
    if (head_sources && !heads_pay())
        return std::nullopt;
    return coder.finish();
}

// The modelled stream of one parse behind its header byte. `literal_flags`
// is 0, kWordContexts, kTextContexts or kRichTextContexts. The wide offset
// fields (kWideDistances) are used only when an offset code needs them.
// Matches name their sources by their heads (kHeadSources) where that pays.
std::vector<std::uint8_t> emit_modelled(std::span<const std::uint8_t> input, std::int64_t start, std::int64_t end,
                                        const Parse& parse, std::uint8_t literal_flags, const Progress& progress = {})
{
    bool wide = false;
    for (std::size_t k = 0; k < parse.distances.size() && !wide; ++k)
        wide = parse.distances[k] != 0 &&
               offset_code(parse.distances[k], parse.lengths[k]) >> kModelledFields.offset_bits != 0;
    const ContextFields f = wide ? kWideModelledFields : kModelledFields;
    const auto emit = [&](bool heads) {
        return literal_flags == kWordContexts   ? emit_modelled_stream<LiteralContexts::kWords>(input, start, end, parse, f, heads, progress)
               : literal_flags == kTextContexts ? emit_modelled_stream<LiteralContexts::kText>(input, start, end, parse, f, heads, progress)
               : literal_flags == kRichTextContexts
                   ? emit_modelled_stream<LiteralContexts::kRichText>(input, start, end, parse, f, heads, progress)
                   : emit_modelled_stream<LiteralContexts::kPlain>(input, start, end, parse, f, heads, progress);
    };
    std::optional<std::vector<std::uint8_t>> stream = emit(true);
    const bool heads = stream.has_value();
    if (!heads)
        stream = emit(false);
    std::vector<std::uint8_t> out{
        static_cast<std::uint8_t>(kModelled | literal_flags | (wide ? kWideDistances : 0) | (heads ? kHeadSources : 0))};
    out.insert(out.end(), stream->begin(), stream->end());
    return out;
}

// Byte codes (CompressOptions::byte_codes): the symbols of one parse as
// sequences (literal count, distance, length) in blocks of about
// kByteCodeBlock input bytes; every block carries its own Huffman tables
// (table_coding.hpp).
constexpr std::int64_t kByteCodeBlock = std::int64_t{1} << 20;
constexpr std::size_t kModelledSideStream = std::size_t{1} << 16;

// x86 code of at least this many bytes is coded as field streams;
// below it the tables of the streams outweigh what they save.
constexpr std::uint64_t kMinFieldSplit = 2048;
// With byte codes, field streams and XML containers of up to this many bytes
// also try context models (as branch streams do up to kModelledSideStream):
// there are many of them, and context models decode them several times as
// slowly.
constexpr std::size_t kModelledFieldStream = 4096;

// XML containers of fewer bytes share one stream; documents of fewer bytes,
// and every document at kMaxLevel, are also coded as they are, the smaller
// kept (rich text contexts may predict long text in elements better with the
// markup around it).
constexpr std::size_t kXmlOwnStream = 4096;
constexpr std::size_t kXmlTryPlain = std::size_t{1} << 18;

// Source text is coded with its indents transformed (source_filter.hpp) when
// the transform takes away at least 1 / kSourceShare of its bytes; below that
// it is prose, a log or a list, which the transform does not help. Texts of
// fewer than kSourceTryPlain bytes, and every text at kMaxLevel, are also
// coded as they are, the smaller kept.
constexpr std::size_t kSourceShare = 32;
constexpr std::size_t kSourceTryPlain = std::size_t{1} << 18;

// Inputs of kQuickSeedSize bytes or more get the quick search of level
// kSeedLevel for the greedy parse that prices the first optimal pass, and
// only their last optimal pass is coded (the earlier parses never code
// smaller there).
constexpr std::int64_t kQuickSeedSize = std::int64_t{1} << 20;
constexpr int kSeedLevel = 1;
constexpr std::int64_t kSplitSpan = std::int64_t{1} << 21;
constexpr std::int64_t kSplitPieces = 8;
constexpr std::int64_t kMinSplitPiece = std::int64_t{1} << 15;
constexpr int kOptimalPasses = 2;

struct Sequence {
    std::uint32_t literals;  // literals before the match
    std::uint32_t kind;      // a recent distance (0..2), kDistanceRun or kDistanceExplicit
    std::uint32_t distance;  // explicit distance
    std::uint32_t length;    // bytes copied

    std::uint32_t command() const { return command_symbol(literals, kind, length); }
};

// The sequences of a parse, with the recent distances tracked as the decoder does.
std::vector<Sequence> make_sequences(const Parse& parse, std::int64_t start)
{
    std::vector<Sequence> sequences;
    std::array<std::uint32_t, kRecentDistances> recent{};
    std::int64_t pos = start, literal_start = start;
    std::size_t mi = 0;
    for (const std::uint8_t flag : parse.flags) {
        if (flag == kFlagLiteral) {
            ++pos;
            continue;
        }
        const std::uint32_t distance = parse.distances[mi];
        const std::uint32_t length = parse.lengths[mi++];
        Sequence q{static_cast<std::uint32_t>(pos - literal_start), kDistanceExplicit, distance, length};
        if (distance == 0) {
            q.kind = kDistanceRun;
        } else {
            const auto k = static_cast<std::size_t>(std::find(recent.begin(), recent.end(), distance) - recent.begin());
            if (k < kRecentDistances) {
                q.kind = static_cast<std::uint32_t>(k);
                use_recent(recent, k);
            } else {
                push_recent(recent, distance);
            }
        }
        sequences.push_back(q);
        pos += length;
        literal_start = pos;
    }
    return sequences;
}


struct LiteralGrouping {
    std::array<std::uint8_t, kLiteralContexts> group{};  // literal table of each context
    std::size_t tables = 1;
    std::int64_t bits = 0;  // about what the literals and their tables take
};

// Groups the contexts of a block's literals into at most kMaxLiteralTables
// tables, in the manner of Brotli's histogram clustering:
//   1. within chunks of kGroupingChunk contexts, the pair whose merge adds the
//      fewest bits is merged while that costs less than a table description,
//      or while more than kChunkKeep groups are left;
//   2. the survivors are merged the same way down to one group, and the
//      number of groups kept is the one whose Huffman codes, table
//      descriptions and context map take the fewest bits;
//   3. every context moves to the table that codes it in the fewest bits.
LiteralGrouping group_literal_contexts(const std::vector<std::array<std::uint32_t, 256>>& counts,
                                       std::size_t map_entries)
{
    constexpr std::size_t kGroupingChunk = 64;
    constexpr std::size_t kChunkKeep = 16;
    struct Group {
        std::array<std::uint32_t, 256> count{};
        std::uint64_t total = 0;
        std::int64_t bits = 0;  // coded size under its own statistics
        mutable std::int64_t coded = -1;  // coded_bits, once known; -1 until then
        std::vector<std::uint16_t> members;
    };
    const auto size_of = [](const std::array<std::uint32_t, 256>& c, std::uint64_t total) {
        std::int64_t sum = 0;
        for (std::uint32_t x : c)
            if (x)
                sum += n_log2_n(x);
        return n_log2_n(total) - sum;
    };
    const auto description_bits = [](const Group& g) {
        return (16 + 4 * std::count_if(g.count.begin(), g.count.end(), [](std::uint32_t x) { return x != 0; })) * kBit;
    };
    // Literal bits under the group's own Huffman code, plus its description
    // (about 3.5 bits per length token and the tokens' extra bits); kept in
    // the group until it changes.
    std::vector<LengthToken> tokens;
    const auto coded_bits = [&](const Group& g) {
        if (g.coded >= 0)
            return g.coded;
        const std::vector<std::uint8_t> lengths = huffman_lengths(g.count, kMaxCodeLength);
        std::int64_t bits = 0;
        const bool lone = std::count_if(lengths.begin(), lengths.end(), [](std::uint8_t l) { return l != 0; }) == 1;
        if (!lone)
            for (std::size_t k = 0; k < 256; ++k)
                bits += std::int64_t{g.count[k]} * lengths[k] * kBit;
        tokens.clear();
        append_length_tokens(lengths, tokens);
        for (const LengthToken& t : tokens)
            bits += 7 * kBit / 2 + kLengthTokenExtraBits[t.symbol] * kBit;
        g.coded = bits;
        return bits;
    };
    // Merges the cheapest pair while `go_on(groups left, its cost, the pair)`
    // holds; `visit(groups, alive, left)` sees every state. Returns the survivors.
    const auto merge = [&](std::vector<Group> g, auto&& go_on, auto&& visit) {
        const std::size_t n = g.size();
        std::vector<bool> alive(n, true);
        std::vector<std::int64_t> cost(n * n, 0);
        // n_log2_n of each count of a group, and which counts are not zero. A
        // merge changes the sum of the n_log2_n only where both have a count.
        struct Terms {
            std::array<std::int64_t, 256> each;
            std::array<std::uint64_t, 4> present;
        };
        std::vector<Terms> terms(n);
        const auto find_terms = [&](std::size_t i) {
            terms[i].present = {};
            for (std::size_t k = 0; k < 256; ++k) {
                terms[i].each[k] = n_log2_n(g[i].count[k]);
                terms[i].present[k >> 6] |= std::uint64_t{g[i].count[k] != 0} << (k & 63);
            }
        };
        for (std::size_t i = 0; i < n; ++i)
            find_terms(i);
        const auto pair_cost = [&](std::size_t i, std::size_t j) {
            const Terms &a = terms[i], &b = terms[j];
            std::int64_t change = 0;
            for (std::size_t w = 0; w < 4; ++w)
                for (std::uint64_t both = a.present[w] & b.present[w]; both != 0; both &= both - 1) {
                    const std::size_t k = w << 6 | static_cast<std::size_t>(std::countr_zero(both));
                    change += n_log2_n(std::uint64_t{g[i].count[k]} + g[j].count[k]) - a.each[k] - b.each[k];
                }
            // A group's bits are n_log2_n(total) less the sum of its terms.
            return n_log2_n(g[i].total + g[j].total) - n_log2_n(g[i].total) - n_log2_n(g[j].total) - change;
        };
        for (std::size_t i = 0; i < n; ++i)
            for (std::size_t j = i + 1; j < n; ++j)
                cost[i * n + j] = pair_cost(i, j);
        for (std::size_t left = n;; --left) {
            visit(g, alive, left);
            if (left == 1)
                break;
            std::size_t bi = 0, bj = 0;
            std::int64_t low = 0;
            bool found = false;
            for (std::size_t i = 0; i < n; ++i) {
                if (!alive[i])
                    continue;
                for (std::size_t j = i + 1; j < n; ++j)
                    if (alive[j] && (!found || cost[i * n + j] < low)) {
                        low = cost[i * n + j];
                        bi = i;
                        bj = j;
                        found = true;
                    }
            }
            if (!go_on(left, low, g[bi], g[bj]))
                break;
            Group& x = g[bi];
            Group& y = g[bj];
            for (std::size_t k = 0; k < 256; ++k)
                x.count[k] += y.count[k];
            x.total += y.total;
            x.bits = size_of(x.count, x.total);
            x.coded = -1;
            x.members.insert(x.members.end(), y.members.begin(), y.members.end());
            find_terms(bi);
            alive[bj] = false;
            for (std::size_t k = 0; k < n; ++k)
                if (alive[k] && k != bi)
                    cost[std::min(bi, k) * n + std::max(bi, k)] = pair_cost(std::min(bi, k), std::max(bi, k));
        }
        std::vector<Group> out;
        for (std::size_t i = 0; i < n; ++i)
            if (alive[i])
                out.push_back(std::move(g[i]));
        return out;
    };

    std::vector<Group> groups;
    for (std::size_t c = 0; c < counts.size(); ++c) {
        Group g;
        g.count = counts[c];
        for (std::uint32_t x : g.count)
            g.total += x;
        if (!g.total)
            continue;
        g.bits = size_of(g.count, g.total);
        g.members.push_back(static_cast<std::uint16_t>(c));
        groups.push_back(std::move(g));
    }
    LiteralGrouping best;
    if (groups.size() <= 1) {
        for (const Group& g : groups)
            best.bits = coded_bits(g);
        return best;
    }

    // 1. Within chunks.
    if (groups.size() > kGroupingChunk) {
        std::vector<Group> survivors;
        for (std::size_t first = 0; first < groups.size(); first += kGroupingChunk) {
            std::vector<Group> chunk(std::make_move_iterator(groups.begin() + static_cast<std::ptrdiff_t>(first)),
                                     std::make_move_iterator(groups.begin() + static_cast<std::ptrdiff_t>(std::min(groups.size(), first + kGroupingChunk))));
            auto kept = merge(
                std::move(chunk),
                [&](std::size_t left, std::int64_t cost, const Group& x, const Group& y) {
                    return left > kChunkKeep || cost < std::min(description_bits(x), description_bits(y));
                },
                [](const std::vector<Group>&, const std::vector<bool>&, std::size_t) {});
            for (Group& g : kept)
                survivors.push_back(std::move(g));
        }
        groups = std::move(survivors);
    }

    // 2. Down to one group, keeping the cheapest count on the way.
    constexpr std::array<std::size_t, 30> kCandidates{1,  2,  3,  4,  5,  6,  7,  8,   10,  12,  14,  16,  20,  24,  28,
                                                       32, 40, 48, 56, 64, 80, 96, 112, 128, 160, 192, 224, 256, 320, 384};
    std::int64_t best_bits = -1;
    std::vector<std::vector<std::uint16_t>> chosen;
    merge(
        std::move(groups), [](std::size_t, std::int64_t, const Group&, const Group&) { return true; },
        [&](const std::vector<Group>& g, const std::vector<bool>& alive, std::size_t left) {
            if (left > kMaxLiteralTables || std::find(kCandidates.begin(), kCandidates.end(), left) == kCandidates.end())
                return;
            std::int64_t bits = left > 1 ? static_cast<std::int64_t>(map_entries) * std::bit_width(left - 1) * kBit : 0;
            for (std::size_t i = 0; i < g.size(); ++i)
                if (alive[i])
                    bits += coded_bits(g[i]);
            if (best_bits < 0 || bits < best_bits) {
                best_bits = bits;
                chosen.clear();
                for (std::size_t i = 0; i < g.size(); ++i)
                    if (alive[i])
                        chosen.push_back(g[i].members);
            }
        });

    best.bits = best_bits;

    // 3. Every context to its cheapest table.
    std::vector<std::array<std::int64_t, 256>> cost_of(chosen.size());
    for (std::size_t t = 0; t < chosen.size(); ++t) {
        std::array<std::uint64_t, 256> sum{};
        std::uint64_t total = 0;
        for (std::uint16_t c : chosen[t])
            for (std::size_t k = 0; k < 256; ++k) {
                sum[k] += counts[c][k];
                total += counts[c][k];
            }
        for (std::size_t k = 0; k < 256; ++k)
            cost_of[t][k] = log2_cost(2 * (total + 128)) - log2_cost(2 * sum[k] + 1);  // -log2((sum + 0.5) / (total + 128))
    }
    std::vector<std::size_t> table_of(counts.size(), 0);
    std::vector<bool> used(chosen.size(), false);
    std::vector<std::size_t> present;  // the bytes that the context holds
    for (std::size_t c = 0; c < counts.size(); ++c) {
        present.clear();
        for (std::size_t k = 0; k < 256; ++k)
            if (counts[c][k])
                present.push_back(k);
        if (present.empty())
            continue;  // no literals: table 0 is as good as any
        std::int64_t low = -1;
        for (std::size_t t = 0; t < chosen.size(); ++t) {
            std::int64_t bits = 0;
            for (const std::size_t k : present)
                bits += counts[c][k] * cost_of[t][k];
            if (low < 0 || bits < low) {
                low = bits;
                table_of[c] = t;
            }
        }
        used[table_of[c]] = true;
    }
    std::vector<std::size_t> id(chosen.size(), 0);
    best.tables = 0;
    for (std::size_t t = 0; t < chosen.size(); ++t)
        if (used[t])
            id[t] = best.tables++;
    best.tables = std::max<std::size_t>(best.tables, 1);
    for (std::size_t c = 0; c < counts.size(); ++c)
        best.group[c] = static_cast<std::uint8_t>(used[table_of[c]] ? id[table_of[c]] : 0);
    return best;
}

// How a block codes its literals: the context mode, the table of each context
// and the symbol counts of each table.
// What the context of the literal at `p` looks at.
LiteralPlace literal_place(std::span<const std::uint8_t> input, std::int64_t p, std::uint8_t above, std::uint64_t run)
{
    const auto back = [&](std::int64_t n) { return p >= n ? input[static_cast<std::size_t>(p - n)] : std::uint8_t{0}; };
    return {static_cast<std::uint64_t>(p), back(1), back(2), back(4), above, run};
}

struct LiteralPlan {
    bool differences = false;  // literals coded as differences
    std::uint32_t mode = kContextPrevious;
    Record record;
    LiteralGrouping grouping;
    std::vector<std::array<std::uint32_t, 256>> frequency;

    std::size_t table(const LiteralPlace& at) const { return grouping.group[literal_context(at, mode, record)]; }
};

// Estimated literal bits of a block under a context mode: every byte context
// either keeps one table (its own or the block's) or, unless the mode is
// kContextPrevious, splits into its four sub-contexts, each with its own table
// or the byte context's.
std::int64_t context_mode_bits(const std::vector<std::array<std::uint32_t, 256>>& counts, std::uint32_t mode)
{
    // log2(q + 0.5) of a count q, in units of 2^-kCostBits bits.
    const auto log_half = [](std::uint64_t q) { return log2_cost(2 * q + 1) - kBit; };
    // Size of counts `c` under their own statistics, plus a description.
    const auto own = [](const auto& c) {
        std::uint64_t total = 0;
        std::int64_t sum = 0, used = 0;
        for (const auto x : c)
            if (x) {
                total += x;
                sum += n_log2_n(x);
                ++used;
            }
        return total ? n_log2_n(total) - sum + (16 + 4 * used) * kBit : 0;
    };
    // Size of counts `c` under the statistics whose log2(q + 0.5) are `log_q`
    // and whose total is q_total: -log2((q + 0.5) / (q_total + 128)) each.
    const auto cross = [](const auto& c, const std::array<std::int64_t, 256>& log_q, std::uint64_t q_total) {
        const std::int64_t log_total = log2_cost(q_total + 128);
        std::int64_t bits = 0;
        for (std::size_t k = 0; k < 256; ++k)
            bits += static_cast<std::int64_t>(c[k]) * (log_total - log_q[k]);
        return bits;
    };
    std::array<std::uint64_t, 256> block{};
    std::vector<std::array<std::uint64_t, 256>> byte_context(256, std::array<std::uint64_t, 256>{});
    for (std::size_t c = 0; c < kLiteralContexts; ++c)
        for (std::size_t k = 0; k < 256; ++k) {
            byte_context[c >> 2][k] += counts[c][k];
            block[k] += counts[c][k];
        }
    std::uint64_t block_total = 0;
    std::array<std::int64_t, 256> block_log{};
    for (std::size_t k = 0; k < 256; ++k) {
        block_total += block[k];
        block_log[k] = log_half(block[k]);
    }
    std::int64_t bits = mode == kContextPrevious ? 0 : static_cast<std::int64_t>(kLiteralContexts - 256) * 6 * kBit;
    std::array<std::int64_t, 256> parent_log{};
    for (std::size_t b = 0; b < 256; ++b) {
        const auto& parent = byte_context[b];
        std::uint64_t parent_total = 0;
        for (const auto x : parent)
            parent_total += x;
        if (!parent_total)
            continue;
        const std::int64_t whole = std::min(own(parent), cross(parent, block_log, block_total));
        if (mode == kContextPrevious) {
            bits += whole;
            continue;
        }
        for (std::size_t k = 0; k < 256; ++k)
            parent_log[k] = log_half(parent[k]);
        std::int64_t split = 0;
        bool shares = false;
        for (std::size_t sub = 0; sub < 4; ++sub) {
            const auto& child = counts[b << 2 | sub];
            const std::int64_t o = own(child), x = cross(child, parent_log, parent_total);
            split += std::min(o, x);
            shares = shares || x <= o;
        }
        if (shares)
            split += (16 + 4 * std::count_if(parent.begin(), parent.end(), [](std::uint64_t x) { return x != 0; })) * kBit;
        bits += std::min(whole, split);
    }
    return bits;
}

// The length of the records that bytes [from, to) of the input are made of, or
// 0: the distance, of kMinRecord to kMaxRecord bytes, at which equal bytes are
// the most common, if they are clearly more common there than elsewhere.
std::uint32_t record_length(std::span<const std::uint8_t> input, std::int64_t from, std::int64_t to)
{
    constexpr std::int64_t kPlaces = 4096;
    const std::int64_t first = std::max<std::int64_t>(from, kMaxRecord);
    if (to - first < kPlaces)
        return 0;
    std::array<std::uint32_t, kMaxRecord + 1> equal{};
    for (std::int64_t k = 0; k < kPlaces; ++k) {
        const std::uint8_t* here = input.data() + first + (to - first) * k / kPlaces;
        const std::uint8_t byte = *here;
        for (std::uint32_t r = 1; r <= kMaxRecord; ++r)
            equal[r] += here[-static_cast<std::ptrdiff_t>(r)] == byte;
    }
    std::uint64_t sum = 0;
    for (std::uint32_t r = 1; r <= kMaxRecord; ++r)
        sum += equal[r];
    std::uint32_t best = kMinRecord;
    for (std::uint32_t r = kMinRecord; r <= kMaxRecord; ++r)
        if (equal[r] > equal[best])
            best = r;
    // The same records make every multiple of their length as common.
    for (std::uint32_t r = kMinRecord; r < best; ++r)
        if (best % r == 0 && equal[r] * 20 >= equal[best] * 19) {
            best = r;
            break;
        }
    return best != 4 && equal[best] * std::uint64_t{kMaxRecord} * 4 > sum * 5 ? best : 0;
}

// Chooses how a block codes its literals, which sit at `positions`: as
// `bytes` or as `differences` from the bytes at the most recent distance,
// with the context mode the estimate of context_mode_bits favours; then
// groups the contexts into tables. Blocks with fewer than kModeChoiceLiterals
// literals keep kContextPrevious: a context map four times as long cannot pay there.
LiteralPlan plan_literals(std::span<const std::uint8_t> input, const std::vector<std::int64_t>& positions,
                          const std::vector<std::uint8_t>& bytes, const std::vector<std::uint8_t>& differences)
{
    constexpr std::size_t kModeChoiceLiterals = 4096;
    LiteralPlan plan;
    std::vector<std::uint32_t> modes{kContextPrevious};
    if (positions.size() >= kModeChoiceLiterals) {
        modes = {kContextPrevious, kContextPosition, kContextTextClass, kContextHighBits, kContextWord, kContextAbove, kContextClasses};
        if (const std::uint32_t length = record_length(input, positions.front(), positions.back())) {
            plan.record = Record(length);
            modes.push_back(kContextRecord);
        }
    }
    using Counts = std::vector<std::array<std::uint32_t, 256>>;
    std::vector<std::array<Counts, 2>> counts(modes.size());
    for (auto& mode : counts)
        for (Counts& c : mode)
            c.assign(kLiteralContexts, std::array<std::uint32_t, 256>{});
    std::uint64_t run = 0;
    for (std::size_t i = 0; i < positions.size(); ++i) {
        const std::int64_t p = positions[i];
        run = i > 0 && positions[i - 1] + 1 == p ? run + 1 : 0;
        const LiteralPlace at = literal_place(input, p, static_cast<std::uint8_t>(bytes[i] - differences[i]), run);
        for (std::size_t m = 0; m < modes.size(); ++m) {
            const std::size_t c = literal_context(at, modes[m], plan.record);
            ++counts[m][0][c][bytes[i]];
            ++counts[m][1][c][differences[i]];
        }
    }
    struct Choice {
        std::size_t mode = 0;  // of `modes`
        bool differences = false;
        std::int64_t bits = -1;  // as estimated; -1: none yet
    };
    Choice best, other;  // other: the best without contexts by record
    for (std::size_t stream = 0; stream < 2; ++stream)
        for (std::size_t m = 0; m < modes.size(); ++m) {
            const Choice c{m, stream == 1, context_mode_bits(counts[m][stream], modes[m])};
            if (best.bits < 0 || c.bits < best.bits)
                best = c;
            if (modes[m] != kContextRecord && (other.bits < 0 || c.bits < other.bits))
                other = c;
        }
    const auto group = [&](const Choice& c) {
        return group_literal_contexts(counts[c.mode][c.differences ? 1 : 0],
                                      context_map_end(modes[c.mode], plan.record) / context_map_step(modes[c.mode]));
    };
    plan.grouping = group(best);
    // Contexts by record are many and hold few literals each, for which the
    // estimate is too low at times: there the tables of both decide.
    if (modes[best.mode] == kContextRecord) {
        LiteralGrouping without = group(other);
        if (without.bits < plan.grouping.bits) {
            plan.grouping = std::move(without);
            best = other;
        }
    }
    plan.mode = modes[best.mode];
    plan.differences = best.differences;
    const Counts& chosen = counts[best.mode][best.differences ? 1 : 0];
    plan.frequency.assign(plan.grouping.tables, std::array<std::uint32_t, 256>{});
    for (std::size_t c = 0; c < kLiteralContexts; ++c)
        for (std::size_t k = 0; k < 256; ++k)
            plan.frequency[plan.grouping.group[c]][k] += chosen[c][k];
    return plan;
}

// Writes the code lengths of `tables` through one length code.
void write_tables(LsbWriter& w, const std::vector<std::vector<std::uint8_t>>& tables)
{
    std::vector<LengthToken> tokens;
    for (const auto& t : tables)
        append_length_tokens(t, tokens);
    std::array<std::uint32_t, kLengthCodeSymbols> frequency{};
    for (const LengthToken& t : tokens)
        ++frequency[t.symbol];
    const std::vector<std::uint8_t> lengths = huffman_lengths(frequency, kMaxLengthCodeLength);
    for (std::uint8_t l : lengths)
        w.put(l, 3);
    const EncodeTable code(lengths);
    for (const LengthToken& t : tokens) {
        code.put(w, t.symbol);
        w.put(t.extra, kLengthTokenExtraBits[t.symbol]);
    }
}

// Bits of a Huffman table for `frequency`: the coded symbols and an estimate
// of the table's description (about 3.5 bits per length token, plus the
// tokens' extra bits).
template <std::size_t N>
std::int64_t table_bits(const std::array<std::uint32_t, N>& frequency)
{
    const std::vector<std::uint8_t> lengths = huffman_lengths(frequency, kMaxCodeLength);
    std::int64_t bits = 0;
    if (std::count_if(lengths.begin(), lengths.end(), [](std::uint8_t l) { return l != 0; }) > 1)
        for (std::size_t k = 0; k < N; ++k)
            bits += std::int64_t{frequency[k]} * lengths[k] * kBit;
    std::vector<LengthToken> tokens;
    append_length_tokens(lengths, tokens);
    for (const LengthToken& t : tokens)
        bits += 7 * kBit / 2 + kLengthTokenExtraBits[t.symbol] * kBit;
    return bits;
}


void put_value(LsbWriter& w, const EncodeTable& table, std::uint32_t value)
{
    const Bucket b = bucket(value);
    table.put(w, b.symbol);
    w.put(b.extra, b.extra_bits);
}

// Runs fn(i) for every i below n, on up to kMaxWorkers threads (this one
// included), each i once. An exception in fn reaches the caller.
constexpr std::size_t kMaxWorkers = 4;
template <class F>
void parallel_for(std::size_t n, F&& fn)
{
    const std::size_t workers = std::min({n, kMaxWorkers, std::max<std::size_t>(std::thread::hardware_concurrency(), 1)});
    std::atomic<std::size_t> next{0};
    const auto work = [&] {
        for (std::size_t i; (i = next.fetch_add(1)) < n;)
            fn(i);
    };
    std::vector<std::future<void>> others;
    for (std::size_t k = 1; k < workers; ++k)
        others.push_back(std::async(std::launch::async, work));
    work();
    for (auto& o : others)
        o.get();
}

// The recent distances as the decoder holds them, after sequence `q`.
void follow_recent(std::array<std::uint32_t, kRecentDistances>& r, const Sequence& q)
{
    if (q.kind < kRecentDistances)
        use_recent(r, q.kind);
    else if (q.kind == kDistanceExplicit)
        push_recent(r, q.distance);
}

// Writes one block of byte codes: the sequences [first, last) of
// `sequences`, which start at `pos`, and then the literals up to `block_bytes`
// bytes in all. `recent` holds the decoder's recent distances at the start of
// the block and is left as they stand after it.
void emit_block(LsbWriter& w, std::span<const std::uint8_t> input, const std::vector<Sequence>& sequences, std::size_t first,
                std::size_t last, std::int64_t pos, std::int64_t block_bytes, std::array<std::uint32_t, kRecentDistances>& recent)
{
    // A literal coded as a difference is taken from the byte at the most recent distance.
    const auto base = [&](const std::array<std::uint32_t, kRecentDistances>& r, std::int64_t p) {
        return r[0] && r[0] <= p ? input[static_cast<std::size_t>(p - r[0])] : std::uint8_t{0};
    };
    const auto follow = follow_recent;
    // Statistics.
    std::vector<std::int64_t> literal_positions;
    std::vector<std::uint8_t> literal_bytes, literal_differences;
    std::vector<std::array<std::uint32_t, kCommandSymbols>> command_frequency(kCommandContexts);
    std::array<std::uint32_t, kValueSymbols> count_frequency{}, length_frequency{};
    std::vector<std::array<std::uint32_t, kDistanceSymbols>> distance_frequency(kDistanceClasses);
    {
        std::int64_t p = pos;
        std::array<std::uint32_t, kRecentDistances> r = recent;
        const auto literals = [&](std::int64_t n) {
            for (std::int64_t k = 0; k < n; ++k, ++p) {
                const std::uint8_t byte = input[static_cast<std::size_t>(p)];
                literal_positions.push_back(p);
                literal_bytes.push_back(byte);
                literal_differences.push_back(static_cast<std::uint8_t>(byte - base(r, p)));
            }
        };
        for (std::size_t i = first; i < last; ++i) {
            const Sequence& q = sequences[i];
            ++command_frequency[static_cast<std::size_t>(p) & (kCommandContexts - 1)][q.command()];
            if (q.literals >= kMinEscapedCount)
                ++count_frequency[bucket(q.literals - kMinEscapedCount).symbol];
            if (q.length >= kMinEscapedLength)
                ++length_frequency[bucket(q.length - kMinEscapedLength).symbol];
            if (q.kind == kDistanceExplicit)
                ++distance_frequency[distance_class(q.length)][explicit_distance_code(q.distance, r).symbol];
            literals(q.literals);
            p += q.length;
            follow(r, q);
        }
        literals(pos + block_bytes - p);
    }
    // Literals as bytes, or as differences from the byte at the most
    // recent distance (records and tables), whichever codes smaller.
    const LiteralPlan plan = plan_literals(input, literal_positions, literal_bytes, literal_differences);
    const bool differences = plan.differences;
    const LiteralGrouping& grouping = plan.grouping;

    // One command table, or one per position modulo 4, whichever codes smaller.
    std::array<std::uint32_t, kCommandSymbols> all_commands{};
    for (const auto& f : command_frequency)
        for (std::size_t k = 0; k < kCommandSymbols; ++k)
            all_commands[k] += f[k];
    std::int64_t split_bits = 0;
    for (const auto& f : command_frequency)
        split_bits += table_bits(f);
    const bool by_position = split_bits < table_bits(all_commands);
    // Likewise one distance table, or one per class of match length.
    std::array<std::uint32_t, kDistanceSymbols> all_distances{};
    std::int64_t class_bits = 0;
    for (const auto& f : distance_frequency) {
        for (std::size_t k = 0; k < kDistanceSymbols; ++k)
            all_distances[k] += f[k];
        class_bits += table_bits(f);
    }
    const bool by_length = class_bits < table_bits(all_distances);

    std::vector<std::vector<std::uint8_t>> lengths;
    for (const auto& f : plan.frequency)
        lengths.push_back(huffman_lengths(f, kMaxCodeLength));
    if (by_position)
        for (const auto& f : command_frequency)
            lengths.push_back(huffman_lengths(f, kMaxCodeLength));
    else
        lengths.push_back(huffman_lengths(all_commands, kMaxCodeLength));
    lengths.push_back(huffman_lengths(count_frequency, kMaxCodeLength));
    lengths.push_back(huffman_lengths(length_frequency, kMaxCodeLength));
    if (by_length)
        for (const auto& f : distance_frequency)
            lengths.push_back(huffman_lengths(f, kMaxCodeLength));
    else
        lengths.push_back(huffman_lengths(all_distances, kMaxCodeLength));

    // Header and tables.
    w.put(static_cast<std::uint32_t>(block_bytes), 32);
    w.put(static_cast<std::uint32_t>(last - first), 32);
    w.put(plan.mode, 3);
    if (plan.mode == kContextRecord)
        w.put(plan.record.length - 1, 8);
    w.put(grouping.tables - 1, 8);
    if (grouping.tables > 1) {
        const int width = static_cast<int>(std::bit_width(grouping.tables - 1));
        for (std::size_t c = 0; c < context_map_end(plan.mode, plan.record); c += context_map_step(plan.mode))
            w.put(grouping.group[c], width);
    }
    w.put(by_position ? 1 : 0, 1);
    w.put(by_length ? 1 : 0, 1);
    w.put(differences ? 1 : 0, 1);
    write_tables(w, lengths);

    std::size_t t = 0;
    std::vector<EncodeTable> literal_tables;
    for (; t < grouping.tables; ++t)
        literal_tables.emplace_back(lengths[t]);
    std::vector<EncodeTable> command_tables;
    for (std::size_t k = 0; k < (by_position ? kCommandContexts : 1); ++k)
        command_tables.emplace_back(lengths[t++]);
    const EncodeTable count_table(lengths[t++]);
    const EncodeTable length_table(lengths[t++]);
    std::vector<EncodeTable> distance_tables;
    for (std::size_t k = 0; k < (by_length ? kDistanceClasses : 1); ++k)
        distance_tables.emplace_back(lengths[t++]);
    const std::size_t command_mask = by_position ? kCommandContexts - 1 : 0;

    // Sequences.
    const auto literals = [&](std::int64_t n) {
        for (std::int64_t k = 0; k < n; ++k, ++pos) {
            const std::uint8_t byte = input[static_cast<std::size_t>(pos)];
            const std::uint8_t above = base(recent, pos);
            const LiteralPlace at = literal_place(input, pos, above, static_cast<std::uint64_t>(k));
            literal_tables[plan.table(at)].put(w, differences ? static_cast<std::uint8_t>(byte - above) : byte);
        }
    };
    const std::int64_t block_end = pos + block_bytes;
    for (std::size_t i = first; i < last; ++i) {
        const Sequence& q = sequences[i];
        command_tables[static_cast<std::size_t>(pos) & command_mask].put(w, q.command());
        if (q.literals >= kMinEscapedCount)
            put_value(w, count_table, q.literals - kMinEscapedCount);
        literals(q.literals);
        if (q.length >= kMinEscapedLength)
            put_value(w, length_table, q.length - kMinEscapedLength);
        if (q.kind == kDistanceExplicit) {
            const DistanceCode d = explicit_distance_code(q.distance, recent);
            distance_tables[by_length ? distance_class(q.length) : 0].put(w, d.symbol);
            w.put(d.extra, d.extra_bits);
        }
        pos += q.length;
        follow(recent, q);
    }
    literals(block_end - pos);
}

// Symbol counts of a stretch of sequences, for estimating how well it codes
// as one block: literals by the byte before them, as bytes and as differences,
// and the commands, escapes and distances by their table.
struct Counts {
    std::vector<std::array<std::uint32_t, 256>> bytes = std::vector<std::array<std::uint32_t, 256>>(256);
    std::vector<std::array<std::uint32_t, 256>> differences = std::vector<std::array<std::uint32_t, 256>>(256);
    std::vector<std::array<std::uint32_t, kCommandSymbols>> commands = std::vector<std::array<std::uint32_t, kCommandSymbols>>(kCommandContexts);
    std::array<std::uint32_t, kValueSymbols> count_escapes{}, length_escapes{};
    std::vector<std::array<std::uint32_t, kDistanceSymbols>> distances = std::vector<std::array<std::uint32_t, kDistanceSymbols>>(kDistanceClasses);

    void add(const Counts& o)
    {
        for (std::size_t c = 0; c < 256; ++c)
            for (std::size_t k = 0; k < 256; ++k) {
                bytes[c][k] += o.bytes[c][k];
                differences[c][k] += o.differences[c][k];
            }
        for (std::size_t c = 0; c < kCommandContexts; ++c)
            for (std::size_t k = 0; k < kCommandSymbols; ++k)
                commands[c][k] += o.commands[c][k];
        for (std::size_t k = 0; k < kValueSymbols; ++k) {
            count_escapes[k] += o.count_escapes[k];
            length_escapes[k] += o.length_escapes[k];
        }
        for (std::size_t c = 0; c < kDistanceClasses; ++c)
            for (std::size_t k = 0; k < kDistanceSymbols; ++k)
                distances[c][k] += o.distances[c][k];
    }
};

// Adds the symbols of the sequences [first, last) from `pos`, `bytes` bytes
// in all, to `counts`; `recent` as in emit_block.
void count_block(Counts& counts, std::span<const std::uint8_t> input, const std::vector<Sequence>& sequences, std::size_t first,
                 std::size_t last, std::int64_t pos, std::int64_t bytes, std::array<std::uint32_t, kRecentDistances>& recent)
{
    const std::int64_t block_end = pos + bytes;
    const auto literals = [&](std::int64_t n) {
        for (std::int64_t k = 0; k < n; ++k, ++pos) {
            const std::uint8_t byte = input[static_cast<std::size_t>(pos)];
            const std::uint8_t previous = pos >= 1 ? input[static_cast<std::size_t>(pos - 1)] : 0;
            const std::uint8_t base = recent[0] && recent[0] <= pos ? input[static_cast<std::size_t>(pos - recent[0])] : std::uint8_t{0};
            ++counts.bytes[previous][byte];
            ++counts.differences[previous][static_cast<std::uint8_t>(byte - base)];
        }
    };
    for (std::size_t i = first; i < last; ++i) {
        const Sequence& q = sequences[i];
        ++counts.commands[static_cast<std::size_t>(pos) & (kCommandContexts - 1)][q.command()];
        if (q.literals >= kMinEscapedCount)
            ++counts.count_escapes[bucket(q.literals - kMinEscapedCount).symbol];
        if (q.length >= kMinEscapedLength)
            ++counts.length_escapes[bucket(q.length - kMinEscapedLength).symbol];
        if (q.kind == kDistanceExplicit)
            ++counts.distances[distance_class(q.length)][explicit_distance_code(q.distance, recent).symbol];
        literals(q.literals);
        pos += q.length;
        follow_recent(recent, q);
    }
    literals(block_end - pos);
}

// Estimated bits of a block with `counts`: its literals as with context mode 0
// (bytes or differences, the smaller), its commands, escapes and distances
// with the table choices emit_block makes, and a fixed header.
std::int64_t estimate_block(const Counts& counts)
{
    // As context_mode_bits for kContextPrevious: each previous byte's counts
    // under their own table or under the block's.
    const auto literal_bits = [](const std::vector<std::array<std::uint32_t, 256>>& by_previous) {
        std::array<std::uint64_t, 256> block{};
        std::uint64_t block_total = 0;
        for (const auto& c : by_previous)
            for (std::size_t k = 0; k < 256; ++k)
                block[k] += c[k];
        std::array<std::int64_t, 256> log_q{};  // log2(q + 0.5)
        for (std::size_t k = 0; k < 256; ++k) {
            block_total += block[k];
            log_q[k] = log2_cost(2 * block[k] + 1) - kBit;
        }
        const std::int64_t log_total = log2_cost(block_total + 128);
        std::int64_t bits = 0;
        for (const auto& c : by_previous) {
            std::uint64_t total = 0;
            std::int64_t sum = 0, used = 0, cross = 0;
            for (std::size_t k = 0; k < 256; ++k)
                if (c[k]) {
                    total += c[k];
                    sum += n_log2_n(c[k]);
                    ++used;
                    cross += static_cast<std::int64_t>(c[k]) * (log_total - log_q[k]);
                }
            if (total)
                bits += std::min(n_log2_n(total) - sum + (16 + 4 * used) * kBit, cross);
        }
        return bits;
    };
    std::int64_t bits = 200 * kBit + std::min(literal_bits(counts.bytes), literal_bits(counts.differences));
    std::array<std::uint32_t, kCommandSymbols> all_commands{};
    std::int64_t split = 0;
    for (const auto& f : counts.commands) {
        for (std::size_t k = 0; k < kCommandSymbols; ++k)
            all_commands[k] += f[k];
        split += table_bits(f);
    }
    bits += std::min(split, table_bits(all_commands));
    std::array<std::uint32_t, kDistanceSymbols> all_distances{};
    split = 0;
    for (const auto& f : counts.distances) {
        for (std::size_t k = 0; k < kDistanceSymbols; ++k)
            all_distances[k] += f[k];
        split += table_bits(f);
    }
    bits += std::min(split, table_bits(all_distances));
    return bits + table_bits(counts.count_escapes) + table_bits(counts.length_escapes);
}

// The byte-coded stream of `parse`. With `choose_blocks`, block lengths are
// chosen per span from estimates (finer where the data changes); otherwise
// blocks are about kByteCodeBlock bytes.
std::vector<std::uint8_t> emit_byte_coded(std::span<const std::uint8_t> input, std::int64_t start, std::int64_t end,
                                          const Parse& parse, bool choose_blocks)
{
    const std::vector<Sequence> sequences = make_sequences(parse, start);

    // Blocks are chosen per span of up to kSplitSpan bytes: the span is cut
    // into about kSplitPieces pieces, each with its symbol counts; a
    // run of pieces is estimated from the sums of their counts, and the span is
    // halved, recursively, while the halves are estimated smaller than the whole.
    // A split is kept only if it really codes smaller than the whole span.
    // The blocks are first all decided, then coded in parallel, then joined.
    struct Piece {
        std::size_t first = 0, last = 0;  // sequences
        std::int64_t pos = 0, bytes = 0;
        Counts counts;
    };
    struct Block {
        std::size_t first, last;  // sequences
        std::int64_t pos, bytes;
        std::array<std::uint32_t, kRecentDistances> recent;  // at its start
        LsbWriter coded;
    };
    struct Unit {
        std::size_t whole;              // the block of the whole span
        std::size_t split_first = 0;    // and, for a split, its blocks
        std::size_t split_count = 0;
    };
    std::vector<Block> blocks;
    std::vector<Unit> units;
    const auto add_block = [&](std::size_t first, std::size_t last, std::int64_t pos, std::int64_t bytes,
                               std::array<std::uint32_t, kRecentDistances>& recent) {
        blocks.push_back({first, last, pos, bytes, recent, {}});
        for (std::size_t i = first; i < last; ++i)
            follow_recent(recent, sequences[i]);
        return blocks.size() - 1;
    };
    std::array<std::uint32_t, kRecentDistances> recent{};
    std::int64_t pos = start;
    std::size_t first = 0;
    while (pos < end) {
        // The span's length, then pieces of an eighth of it (at least kMinSplitPiece bytes).
        std::int64_t span_length = 0;
        for (std::size_t i = first; i < sequences.size() && span_length < kSplitSpan; ++i)
            span_length += sequences[i].literals + sequences[i].length;
        if (span_length < kSplitSpan)
            span_length = end - pos;
        if (!choose_blocks) {
            // Fixed blocks.
            std::size_t last = first;
            std::int64_t block_bytes = 0;
            while (last < sequences.size() && block_bytes < kByteCodeBlock) {
                block_bytes += sequences[last].literals + sequences[last].length;
                ++last;
            }
            if (last == sequences.size())
                block_bytes = end - pos;
            units.push_back({add_block(first, last, pos, block_bytes, recent)});
            pos += block_bytes;
            first = last;
            continue;
        }
        const std::int64_t piece_bytes = std::max(span_length / kSplitPieces, kMinSplitPiece);
        std::vector<Piece> pieces;
        std::array<std::uint32_t, kRecentDistances> r = recent;
        std::int64_t span_bytes = 0;
        while (pos + span_bytes < end && span_bytes < kSplitSpan) {
            Piece piece;
            piece.first = first;
            piece.pos = pos + span_bytes;
            std::size_t last = first;
            while (last < sequences.size() && piece.bytes < piece_bytes) {
                piece.bytes += sequences[last].literals + sequences[last].length;
                ++last;
            }
            if (last == sequences.size())
                piece.bytes = end - piece.pos;
            piece.last = last;
            count_block(piece.counts, input, sequences, piece.first, piece.last, piece.pos, piece.bytes, r);
            span_bytes += piece.bytes;
            first = last;
            pieces.push_back(std::move(piece));
        }
        // The blocks: runs [i, j) of pieces.
        std::vector<std::pair<std::size_t, std::size_t>> runs;
        const std::function<std::int64_t(std::size_t, std::size_t)> choose = [&](std::size_t i, std::size_t j) {
            Counts sum;
            for (std::size_t k = i; k < j; ++k)
                sum.add(pieces[k].counts);
            const std::int64_t whole = estimate_block(sum);
            if (j - i == 1) {
                runs.emplace_back(i, j);
                return whole;
            }
            const std::size_t mark = runs.size();
            const std::size_t m = (i + j) / 2;
            const std::int64_t halves = choose(i, m) + choose(m, j);
            if (halves < whole)
                return halves;
            runs.resize(mark);
            runs.emplace_back(i, j);
            return whole;
        };
        choose(0, pieces.size());
        std::array<std::uint32_t, kRecentDistances> r_split = recent;
        Unit unit{add_block(pieces.front().first, pieces.back().last, pos, span_bytes, recent)};
        if (runs.size() > 1) {
            unit.split_first = blocks.size();
            unit.split_count = runs.size();
            for (const auto& [i, j] : runs) {
                std::int64_t bytes = 0;
                for (std::size_t k = i; k < j; ++k)
                    bytes += pieces[k].bytes;
                add_block(pieces[i].first, pieces[j - 1].last, pieces[i].pos, bytes, r_split);
            }
        }
        units.push_back(unit);
        pos += span_bytes;
    }
    parallel_for(blocks.size(), [&](std::size_t k) {
        Block& b = blocks[k];
        std::array<std::uint32_t, kRecentDistances> r = b.recent;
        emit_block(b.coded, input, sequences, b.first, b.last, b.pos, b.bytes, r);
    });
    LsbWriter w;
    for (const Unit& u : units) {
        std::size_t split_bits = 0;
        for (std::size_t k = 0; k < u.split_count; ++k)
            split_bits += blocks[u.split_first + k].coded.bits();
        if (u.split_count > 0 && split_bits < blocks[u.whole].coded.bits())
            for (std::size_t k = 0; k < u.split_count; ++k)
                w.append(blocks[u.split_first + k].coded);
        else
            w.append(blocks[u.whole].coded);
    }

    std::vector<std::uint8_t> out{kByteCodes};
    const std::vector<std::uint8_t> stream = w.finish();
    out.insert(out.end(), stream.begin(), stream.end());
    return out;
}

// Prices of the byte-code symbols, in sixteenths of a bit, taken from the
// statistics of an earlier parse.
struct Prices {
    // Literals, per block of kByteCodeBlock bytes from `origin`: the tables
    // the emitter would form and the price of each symbol in them. The table
    // of a literal follows from the bytes before it; in blocks whose literals
    // are differences, its symbol also depends on the most recent distance of
    // the parse that reaches it.
    struct LiteralBlock {
        bool differences = false;
        std::uint32_t mode = kContextPrevious;
        Record record;
        std::array<std::uint8_t, kLiteralContexts> group{};  // table of each context
        std::vector<std::array<std::uint16_t, 256>> price;   // per table
    };
    std::int64_t origin = 0;  // input position of the first block
    std::vector<LiteralBlock> literal_blocks;

    // Of the literal at `p` after `literals` others, with `recent` the most recent distance.
    std::int64_t literal_price(std::span<const std::uint8_t> input, std::int64_t p, std::uint32_t literals, std::uint32_t recent) const
    {
        const LiteralBlock& b = literal_blocks[static_cast<std::size_t>((p - origin) / kByteCodeBlock)];
        const std::uint8_t above = recent && recent <= p ? input[static_cast<std::size_t>(p - recent)] : std::uint8_t{0};
        const std::size_t table = b.group[literal_context(literal_place(input, p, above, literals), b.mode, b.record)];
        return b.price[table][static_cast<std::uint8_t>(input[static_cast<std::size_t>(p)] - (b.differences ? above : 0))];
    }
    std::array<int, kValueSymbols> count_escape{}, length_escape{};
    std::vector<std::array<int, kDistanceSymbols>> distance = std::vector<std::array<int, kDistanceSymbols>>(kDistanceClasses);

    // The command's price splits into the price of its literal count alone
    // (count[context][count code]), which literals pay one by one as their
    // sequence grows, and the rest (rest[context][command]), which the match
    // pays together with the count of the sequence after it, still empty.
    std::vector<std::array<int, kCommandCounts>> count = std::vector<std::array<int, kCommandCounts>>(kCommandContexts);
    std::vector<std::array<int, kCommandSymbols>> rest = std::vector<std::array<int, kCommandSymbols>>(kCommandContexts);

    static int value_price(const std::array<int, kValueSymbols>& table, std::uint32_t v)
    {
        const Bucket b = bucket(v);
        return table[b.symbol] + kCostScale * b.extra_bits;
    }
    // The count part of a sequence of `literals` literals from `start`.
    int count_price(std::int64_t start, std::uint32_t literals) const
    {
        int price = count[static_cast<std::size_t>(start) & (kCommandContexts - 1)][std::min(literals, kCountEscape)];
        if (literals >= kMinEscapedCount)
            price += value_price(count_escape, literals - kMinEscapedCount);
        return price;
    }
    // The rest of the command of such a sequence that ends in a copy of
    // `length` bytes with a distance of `kind`; an explicit distance is priced apart.
    int match_price(std::int64_t start, std::uint32_t literals, std::uint32_t kind, std::int64_t length) const
    {
        int price = rest[static_cast<std::size_t>(start) & (kCommandContexts - 1)][command_symbol(literals, kind, static_cast<std::uint64_t>(length))];
        if (length >= kMinEscapedLength)
            price += value_price(length_escape, static_cast<std::uint32_t>(length - kMinEscapedLength));
        return price;
    }
    int explicit_price(std::uint32_t d, std::int64_t length, const std::array<std::uint32_t, kRecentDistances>& recent) const
    {
        const DistanceCode c = explicit_distance_code(d, recent);
        return distance[distance_class(static_cast<std::uint64_t>(length))][c.symbol] + kCostScale * c.extra_bits;
    }
};

constexpr std::uint64_t kPriorWeight = 16;  // weight of the block's byte frequencies in literal prices

// -log2 of the smoothed frequency (count + 0.5) / (total + symbols / 2), at
// most 24 bits, in sixteenths of a bit.
int symbol_price(std::uint64_t count, std::uint64_t total, std::size_t symbols)
{
    const std::int64_t cost = log2_cost(2 * total + symbols) - log2_cost(2 * count + 1);
    return static_cast<int>(to_price(std::min(cost, 24 * kBit)));
}

Prices prices_from(std::span<const std::uint8_t> input, std::int64_t start, std::int64_t end,
                   const std::vector<Sequence>& sequences)
{
    Prices prices;
    std::vector<std::array<std::uint64_t, kCommandSymbols>> command_frequency(kCommandContexts);
    std::array<std::uint64_t, kValueSymbols> count_frequency{}, length_frequency{};
    std::vector<std::array<std::uint64_t, kDistanceSymbols>> distance_frequency(kDistanceClasses);
    std::vector<bool> is_literal(static_cast<std::size_t>(end - start), true);
    // Each byte's difference from the byte at the most recent distance where
    // it stands: before its sequence's copy for a literal, after it within the copy.
    std::vector<std::uint8_t> difference(static_cast<std::size_t>(end - start));
    std::array<std::uint32_t, kRecentDistances> recent{};
    const auto set_differences = [&](std::int64_t from, std::int64_t to) {
        for (std::int64_t p = from; p < to; ++p) {
            const std::uint8_t base = recent[0] && recent[0] <= p ? input[static_cast<std::size_t>(p - recent[0])] : std::uint8_t{0};
            difference[static_cast<std::size_t>(p - start)] = static_cast<std::uint8_t>(input[static_cast<std::size_t>(p)] - base);
        }
    };
    std::int64_t pos = start;
    for (const Sequence& q : sequences) {
        set_differences(pos, pos + q.literals);
        if (q.kind == kDistanceExplicit)
            ++distance_frequency[distance_class(q.length)][explicit_distance_code(q.distance, recent).symbol];
        if (q.kind < kRecentDistances)
            use_recent(recent, q.kind);
        else if (q.kind == kDistanceExplicit)
            push_recent(recent, q.distance);
        set_differences(pos + q.literals, pos + q.literals + q.length);
        ++command_frequency[static_cast<std::size_t>(pos) & (kCommandContexts - 1)][q.command()];
        if (q.literals >= kMinEscapedCount)
            ++count_frequency[bucket(q.literals - kMinEscapedCount).symbol];
        if (q.length >= kMinEscapedLength)
            ++length_frequency[bucket(q.length - kMinEscapedLength).symbol];
        pos += q.literals;
        for (std::uint32_t k = 0; k < q.length; ++k)
            is_literal[static_cast<std::size_t>(pos - start + k)] = false;
        pos += q.length;
    }
    set_differences(pos, end);
    const auto fill = [](auto& price, const auto& frequency) {
        std::uint64_t total = 0;
        for (auto f : frequency)
            total += f;
        for (std::size_t i = 0; i < price.size(); ++i)
            price[i] = symbol_price(frequency[i], total, price.size());
    };
    for (std::size_t c = 0; c < kCommandContexts; ++c) {
        std::array<int, kCommandSymbols> whole;
        fill(whole, command_frequency[c]);
        std::array<std::uint64_t, kCommandCounts> counts{};
        for (std::size_t k = 0; k < kCommandSymbols; ++k)
            counts[split_command(static_cast<std::uint32_t>(k)).count] += command_frequency[c][k];
        fill(prices.count[c], counts);
        for (std::size_t k = 0; k < kCommandSymbols; ++k)
            prices.rest[c][k] = std::max(whole[k] - prices.count[c][split_command(static_cast<std::uint32_t>(k)).count], 0);
    }
    fill(prices.count_escape, count_frequency);
    fill(prices.length_escape, length_frequency);
    for (std::size_t c = 0; c < kDistanceClasses; ++c)
        fill(prices.distance[c], distance_frequency[c]);

    // Literals: per block, the tables the emitter would form, for bytes or
    // for differences, whichever codes smaller.
    prices.origin = start;
    const auto blocks = static_cast<std::size_t>((end - start + kByteCodeBlock - 1) / kByteCodeBlock);
    prices.literal_blocks.resize(blocks);
    parallel_for(blocks, [&](std::size_t index) {
        const std::int64_t block = start + static_cast<std::int64_t>(index) * kByteCodeBlock;
        const std::int64_t block_end = std::min(end, block + kByteCodeBlock);
        std::vector<std::int64_t> positions;
        std::vector<std::uint8_t> bytes, differences;
        for (std::int64_t p = block; p < block_end; ++p)
            if (is_literal[static_cast<std::size_t>(p - start)]) {
                positions.push_back(p);
                bytes.push_back(input[static_cast<std::size_t>(p)]);
                differences.push_back(difference[static_cast<std::size_t>(p - start)]);
            }
        const LiteralPlan plan = plan_literals(input, positions, bytes, differences);
        const bool use_differences = plan.differences;
        const auto symbol = [&](std::int64_t p) {
            return use_differences ? difference[static_cast<std::size_t>(p - start)] : input[static_cast<std::size_t>(p)];
        };
        const std::size_t tables = plan.grouping.tables;
        std::vector<std::uint64_t> total(tables, 0);
        for (std::size_t g = 0; g < tables; ++g)
            for (std::uint32_t x : plan.frequency[g])
                total[g] += x;
        // Counts are blended with the byte's frequency in the whole block, so a
        // byte the earlier parse never left as a literal is not priced out.
        std::array<std::uint64_t, 256> overall{};
        for (std::int64_t p = block; p < block_end; ++p)
            ++overall[symbol(p)];
        // q = (frequency + kPriorWeight * prior) / (total + kPriorWeight) with
        // prior = (overall + 0.5) / (block bytes + 128), as one fraction of integers.
        const auto room = static_cast<std::uint64_t>(block_end - block) + 128;
        std::vector<std::array<std::uint16_t, 256>> price(tables);
        for (std::size_t g = 0; g < tables; ++g)
            for (std::size_t k = 0; k < 256; ++k) {
                const std::uint64_t numerator = 2 * plan.frequency[g][k] * room + kPriorWeight * (2 * overall[k] + 1);
                const std::uint64_t denominator = 2 * (total[g] + kPriorWeight) * room;
                const std::int64_t cost = log2_cost(denominator) - log2_cost(numerator);
                price[g][k] = static_cast<std::uint16_t>(to_price(std::clamp<std::int64_t>(cost, 0, 24 * kBit)));
            }
        Prices::LiteralBlock& out = prices.literal_blocks[index];
        out.differences = use_differences;
        out.mode = plan.mode;
        out.record = plan.record;
        out.group = plan.grouping.group;
        out.price = std::move(price);
    });
    return prices;
}

// A stretch of the input that also stood `distance` bytes earlier.
struct FarMatch {
    std::int64_t start;
    std::int64_t length;
    std::uint32_t distance;
};

constexpr std::int64_t kFarHashBytes = 32;    // bytes a far match is found by
constexpr std::int64_t kFarMinLength = 273;   // shortest far match kept: kNiceLength, so the parse takes it at once
constexpr int kFarAnchorBits = 5;             // about one position in 2^kFarAnchorBits is looked up and remembered

// Repeats in `data` from `start` to `end` of at least kFarMinLength bytes
// whose earlier copy stands at least `near` (any distance when either copy
// is found in a segment `long_only` marks, when not null) and at most `far`
// bytes back: sorted, not overlapping. A rolling hash of the kFarHashBytes bytes at each
// position picks anchors by the hash alone, so the two copies of a repeat
// pick the same places; each anchor is looked up in a table of the latest
// anchor with that hash and then takes its place. A hit is checked byte by
// byte and extended both ways. Positions inside a repeat found are skipped:
// a later repeat of them finds the earlier copy.
std::vector<FarMatch> find_far_matches(const std::uint8_t* data, std::int64_t start, std::int64_t end, std::int64_t near,
                                       std::int64_t far, const std::uint8_t* long_only)
{
    std::vector<FarMatch> out;
    if ((!long_only && end - near < kFarMinLength) || end < kFarHashBytes)
        return out;
    constexpr std::uint64_t kMultiplier = 0x9E3779B97F4A7C15ull;
    std::uint64_t outgoing = 1;  // kMultiplier^kFarHashBytes: the weight of the byte that leaves the window
    for (std::int64_t k = 0; k < kFarHashBytes; ++k)
        outgoing *= kMultiplier;
    const int table_bits = std::clamp(static_cast<int>(std::bit_width(static_cast<std::uint64_t>(end) >> kFarAnchorBits)), 10, 24);
    constexpr std::uint32_t kEmpty = 0xFFFFFFFFu;
    std::vector<std::uint32_t> table(std::size_t{1} << table_bits, kEmpty);
    const auto hash_at = [&](std::int64_t p) {
        std::uint64_t h = 0;
        for (std::int64_t k = 0; k < kFarHashBytes; ++k)
            h = h * kMultiplier + data[p + k];
        return h;
    };

    std::int64_t taken = start;  // no repeat starts before this
    std::int64_t p = 0;
    std::uint64_t h = hash_at(0);
    while (true) {
        if ((h >> (64 - kFarAnchorBits)) == 0) {
            const std::size_t slot = static_cast<std::size_t>(((h ^ (h >> 29)) * kMultiplier) >> (64 - table_bits));
            const std::uint32_t q = table[slot];
            table[slot] = static_cast<std::uint32_t>(p);
            const std::int64_t d = p - static_cast<std::int64_t>(q);
            const bool unsearched = long_only && (long_only[p >> kLongOnlyBits] || (q != kEmpty && long_only[q >> kLongOnlyBits]));
            const std::int64_t nearest = unsearched ? 1 : near;
            if (q != kEmpty && p >= taken && d >= nearest && d <= far &&
                extend_match(data + q, data + p, 0, kFarHashBytes) == kFarHashBytes) {
                std::int64_t first = p;
                while (first > taken && first - d > 0 && data[first - 1] == data[first - 1 - d])
                    --first;
                const std::int64_t last = p + extend_match(data + q, data + p, kFarHashBytes, end - p);
                if (last - first >= kFarMinLength) {
                    out.push_back({first, last - first, static_cast<std::uint32_t>(d)});
                    taken = last;
                    if (last + kFarHashBytes > end)
                        break;
                    p = last;
                    h = hash_at(p);
                    continue;
                }
            }
        }
        if (p + kFarHashBytes >= end)
            break;
        h = h * kMultiplier + data[p + kFarHashBytes] - outgoing * data[p];
        ++p;
    }
    return out;
}

// Which segments of `input`, of 2^kLongOnlyBits bytes each, look for long
// repeats only (1) rather than for every match (0): those in which matches
// save less than 1/kShortMatchShare of what the segment's bytes cost as
// literals, priced as byte codes price them before their first parse (1.2
// times their order 1 information, less half a bit), whatever the coding.
// The lower prices of the context model would find the matches in tables of
// short words worth nothing, which they are not. A quick greedy pass looks up the four
// bytes at each position it visits in a table of the latest position with
// the same hash, at most `window` bytes back, and counts what a match there
// would save over its bytes as literals; it moves past the matches that save.
// Model weights and compressed data look for long repeats only; text,
// machine code and tables of records do not. Empty when no segment does,
// and for inputs under kLongOnlyMinSize bytes.
std::vector<std::uint8_t> long_only_segments(std::span<const std::uint8_t> input, std::int64_t window)
{
    const auto size = static_cast<std::int64_t>(input.size());
    if (size < kLongOnlyMinSize)
        return {};
    const auto segments = static_cast<std::size_t>((size + (std::int64_t{1} << kLongOnlyBits) - 1) >> kLongOnlyBits);
    const std::vector<std::uint8_t> pair_cost = literal_pair_costs(input, 12, -1);
    const std::uint8_t* in = input.data();
    const auto literal_cost = [&](std::int64_t p) -> std::int64_t {
        return pair_cost[std::size_t{p ? in[p - 1] : std::uint8_t{0}} << 8 | in[p]];
    };
    std::vector<std::int64_t> saved(segments, 0), cost(segments, 0);
    for (std::int64_t p = 0; p < size; ++p)
        cost[static_cast<std::size_t>(p >> kLongOnlyBits)] += literal_cost(p);
    const int table_bits = std::clamp(static_cast<int>(std::bit_width(static_cast<std::uint64_t>(size))) - 2, 12, 20);
    constexpr std::uint32_t kEmpty = 0xFFFFFFFFu;
    std::vector<std::uint32_t> latest(std::size_t{1} << table_bits, kEmpty);
    for (std::int64_t p = 0; p + kProbeBytes <= size;) {
        const std::size_t h = (load_le32(in + p) * 0x9E3779B1u) >> (32 - table_bits);
        const std::uint32_t q = latest[h];
        latest[h] = static_cast<std::uint32_t>(p);
        const std::int64_t d = p - static_cast<std::int64_t>(q);
        if (q != kEmpty && d <= window) {
            const std::int64_t length = extend_match(in + q, in + p, 0, std::min(size - p, kProbeLength));
            if (length >= kProbeBytes) {
                std::int64_t literals = 0;
                for (std::int64_t k = 0; k < length; ++k)
                    literals += literal_cost(p + k);
                const std::int64_t match = (static_cast<std::int64_t>(std::bit_width(static_cast<std::uint64_t>(d))) + kProbeMatchBits) * kCostScale;
                if (literals > match) {
                    saved[static_cast<std::size_t>(p >> kLongOnlyBits)] += literals - match;
                    p += length;
                    continue;
                }
            }
        }
        ++p;
    }
    std::vector<std::uint8_t> long_only(segments);
    bool any = false;
    for (std::size_t k = 0; k < segments; ++k) {
        long_only[k] = saved[k] * kShortMatchShare < cost[k];
        any = any || long_only[k];
    }
    return any ? long_only : std::vector<std::uint8_t>{};
}

// Price-based parse. The input is parsed in windows of kOptimalWindow
// positions: for every position, in order, the cheapest known way to reach it
// is extended by a literal, by matches at the recent distances, by a run, and
// by every length of the matches the finder offers, each priced by `Pricing`.
// At the end of a window the cheapest way to its last position is kept. A match
// of kNiceLength bytes or more is taken at once.
//
// `Pricing` gives prices in sixteenths of a bit and the coding's limits:
//   literal(position, literals since the last match, most recent distance),
//   recent(k, length, position, literals), run(length, position, literals),
//   explicit_match(distance, length, position, literals, recent distances);
//   kOverlap (whether copies may overlap the bytes they produce), kMinRecent
//   (shortest match at a recent distance), max_length(), max_run(), max_distance()
//   (of the finder's matches) and max_far_distance() (of far matches).
constexpr std::int64_t kOptimalWindow = 4096;
constexpr std::int64_t kNiceLength = 273;
constexpr std::int64_t kMaxMatchLength = std::int64_t{1} << 24;

// Tree nodes a search may visit, by compression level.
// The matches of every position from `start` on, listed by a TreeSearch on
// threads of its own for `readers` readers (optimal parses with different
// prices) while they work on earlier positions: blocks of TreeSearch::kBlock
// positions, at most kStreamAhead of them ahead of the slowest reader. Every
// position is listed with the limit an optimal parse gives it (kNiceLength,
// or the bytes left), so the tree grows exactly as it would in a single
// parser's own hands.
//
// With `far` above the window, the repeats of find_far_matches that lie
// beyond the window and at most `far` bytes back are listed too: at every
// position of such a repeat with kFarMinLength bytes of it left, as its
// longest match. The tree skips the positions inside them. In the segments
// `long_only` marks (when not null), those repeats are the only matches, and
// the tree skips every position; repeats of those segments are listed at
// any distance up to `far`.
class MatchStream {
public:
    MatchStream(const std::uint8_t* data, std::int64_t start, std::int64_t end, int depth, std::int64_t window, std::int64_t far,
                const std::uint8_t* long_only, std::size_t readers)
        : end_(end), readers_(readers),
          worker_([this, data, start, depth, window, far, long_only] { produce(data, start, depth, window, far, long_only); })
    {
    }

    ~MatchStream()
    {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            stop_ = true;
        }
        changed_.notify_all();
        worker_.join();
    }

    MatchStream(const MatchStream&) = delete;
    MatchStream& operator=(const MatchStream&) = delete;

    // The matches of position `p` for reader `r`, shortest first; for each
    // reader `p` never decreases from one call to the next, and
    // p + kMinMatchLength <= end. Readers may call from different threads.
    std::span<const TreeSearch::Match> at(std::size_t r, std::int64_t p)
    {
        Reader& reader = readers_[r];
        while (reader.current == nullptr || p >= reader.current->stop) {
            std::unique_lock<std::mutex> lock(mutex_);
            if (reader.current != nullptr) {
                reader.current = nullptr;
                ++reader.done;
                changed_.notify_all();
            }
            changed_.wait(lock, [&] { return reader.done < produced_; });
            reader.current = &blocks_[reader.done % blocks_.size()];
        }
        return reader.current->at(p);
    }

private:
    static constexpr std::size_t kStreamAhead = 2;

    struct Reader {
        const TreeSearch::Block* current = nullptr;
        std::size_t done = 0;  // blocks read to their end
    };

    void produce(const std::uint8_t* data, std::int64_t start, int depth, std::int64_t window, std::int64_t far,
                 const std::uint8_t* long_only)
    {
        // A window as long as the input finds every repeat, and far matches
        // reach beyond the window only, except in long-only segments.
        const std::vector<FarMatch> far_matches = (far > window && end_ > window) || long_only
                                                      ? find_far_matches(data, start, end_, window, far, long_only)
                                                      : std::vector<FarMatch>{};
        std::size_t next_far = 0;
        TreeSearch search(data, end_, depth, window, kNiceLength);
        std::vector<std::uint32_t> searched;
        const std::int64_t last = end_ - kMinMatchLength;  // the last position with matches
        for (std::int64_t first = start; first <= last; first += TreeSearch::kBlock) {
            {
                // The block's place is free once every reader is done with what it held.
                std::unique_lock<std::mutex> lock(mutex_);
                changed_.wait(lock, [this] {
                    return stop_ || std::all_of(readers_.begin(), readers_.end(), [this](const Reader& r) { return produced_ - r.done < blocks_.size(); });
                });
                if (stop_)
                    return;
            }
            TreeSearch::Block& block = blocks_[produced_ % blocks_.size()];
            const std::int64_t stop = std::min(first + TreeSearch::kBlock, last + 1);
            block.reset(first, stop);
            searched.clear();
            for (std::int64_t p = first; p < stop; ++p) {
                while (next_far < far_matches.size() && far_matches[next_far].start + far_matches[next_far].length - kFarMinLength < p)
                    ++next_far;
                const FarMatch* repeat = next_far < far_matches.size() && far_matches[next_far].start <= p ? &far_matches[next_far] : nullptr;
                if (repeat != nullptr)
                    block.put(p, {repeat->start + repeat->length - p, repeat->distance, true});
                else if (!long_only || !long_only[p >> kLongOnlyBits])
                    searched.push_back(static_cast<std::uint32_t>(p));
            }
            search.search(block, searched);
            {
                std::lock_guard<std::mutex> lock(mutex_);
                ++produced_;
            }
            changed_.notify_all();
        }
    }

    std::int64_t end_;
    std::vector<Reader> readers_;
    std::mutex mutex_;
    std::condition_variable changed_;
    std::array<TreeSearch::Block, kStreamAhead + 1> blocks_;  // block number n in place n modulo their number
    std::size_t produced_ = 0;
    bool stop_ = false;
    std::thread worker_;  // last: started once the members above exist
};

// Positions back that the tree finder searches, each costing 8 bytes of
// memory while compressing an input longer than that: 16 MiB from level 3 on,
// 8 MiB below, which keeps peak memory about 64 MB lower for an output up to
// 2% larger on such inputs.
std::int64_t tree_window(int level)
{
    return std::int64_t{1} << (level >= 3 ? 24 : 23);
}

int tree_depth(int level)
{
    constexpr std::array<int, kMaxLevel + 1> kDepth{8, 8, 32, 64, 256};
    return kDepth[static_cast<std::size_t>(level)];
}

template <class Pricing>
class OptimalParser {
public:
    OptimalParser(const std::uint8_t* data, std::int64_t end) : in_(data), end_(end) {}

    // The parse of the input from `start`, with the matches that reader
    // `reader` of `stream` lists.
    Parse run(MatchStream& stream, std::size_t reader, std::int64_t start, const Pricing& prices, std::atomic<std::int64_t>& done)
    {
        Parse out;
        std::vector<Node> node(static_cast<std::size_t>(kOptimalWindow + kNiceLength + 1));
        std::vector<Node> path;
        Node state;  // where the next window starts

        std::int64_t pos = start;
        while (pos < end_) {
            const std::int64_t window = std::min(kOptimalWindow, end_ - pos);
            for (std::size_t j = 1; j < node.size(); ++j)
                node[j].price = kUnreached;
            node[0] = state;
            node[0].price = 0;

            std::int64_t stop = window;
            Node forced;  // a long match taken at once from `stop`
            forced.length = 0;
            for (std::int64_t j = 0; j < window; ++j) {
                const Node cur = node[static_cast<std::size_t>(j)];
                const std::int64_t p = pos + j;
                const std::int64_t limit = std::min(end_ - p, prices.max_length());
                const auto reach = [&](std::int64_t length, std::int64_t price, std::uint32_t distance,
                                       const std::array<std::uint32_t, kRecentDistances>& recent) {
                    Node& n = node[static_cast<std::size_t>(j + length)];
                    if (price < n.price) {
                        n.price = price;
                        n.length = static_cast<std::uint32_t>(length);
                        n.distance = distance;
                        n.literals = 0;
                        n.recent = recent;
                    }
                };

                // Literal.
                {
                    Node& n = node[static_cast<std::size_t>(j + 1)];
                    const std::int64_t price = cur.price + prices.literal(p, cur.literals, cur.recent[0]);
                    if (price < n.price) {
                        n.price = price;
                        n.length = 0;
                        n.literals = cur.literals + 1;
                        n.recent = cur.recent;
                    }
                }

                std::int64_t longest = 0;
                Node best_long;
                // Recent distances.
                for (std::size_t k = 0; k < kRecentDistances; ++k) {
                    const std::uint32_t d = cur.recent[k];
                    if (d == 0 || d > p)
                        continue;
                    const std::int64_t len = common_length(p, d, Pricing::kOverlap ? limit : std::min<std::int64_t>(limit, d));
                    std::array<std::uint32_t, kRecentDistances> recent = cur.recent;
                    use_recent(recent, k);
                    if (len >= kNiceLength) {
                        if (len > longest) {
                            longest = len;
                            best_long.length = static_cast<std::uint32_t>(len);
                            best_long.distance = d;
                            best_long.recent = recent;
                        }
                        continue;
                    }
                    for (std::int64_t m = Pricing::kMinRecent; m <= len; ++m)
                        reach(m, cur.price + prices.recent(k, m, p, cur.literals), d, recent);
                }
                // Near repeats: distances within kNearOffsets / 2 of a recent
                // distance, which the coding prices below other explicit ones
                // (level 4: the probes make the parse 30-50% slower).
                if (prices.near_repeats()) {
                    for (std::size_t k = 0; k < kRecentDistances; ++k) {
                        const std::uint32_t base = cur.recent[k];
                        if (base == 0)
                            continue;
                        for (std::uint32_t offset = 1; offset <= kNearOffsets / 2; ++offset)
                            for (const std::int64_t sign : {-1, 1}) {
                                const std::int64_t d = static_cast<std::int64_t>(base) + sign * static_cast<std::int64_t>(offset);
                                if (d <= 16 || d > p || d > prices.max_distance() ||
                                    std::find(cur.recent.begin(), cur.recent.end(), static_cast<std::uint32_t>(d)) != cur.recent.end())
                                    continue;
                                const std::int64_t len = std::min<std::int64_t>(common_length(p, d, limit), kNiceLength - 1);
                                if (len < kMinMatchLength)
                                    continue;
                                std::array<std::uint32_t, kRecentDistances> near_recent = cur.recent;
                                push_recent(near_recent, static_cast<std::uint32_t>(d));
                                for (std::int64_t m = kMinMatchLength; m <= len; ++m)
                                    reach(m, cur.price + prices.explicit_match(static_cast<std::uint32_t>(d), m, p, cur.literals, cur.recent),
                                          static_cast<std::uint32_t>(d), near_recent);
                            }
                    }
                }
                // Run of the previous byte.
                if (p >= 1) {
                    const std::int64_t len = common_length(p, 1, std::min(limit, prices.max_run()));
                    if (len >= kNiceLength) {
                        if (len > longest) {
                            longest = len;
                            best_long.length = static_cast<std::uint32_t>(len);
                            best_long.distance = 0;
                            best_long.recent = cur.recent;
                        }
                    } else {
                        for (std::int64_t m = 1; m <= len; ++m)
                            reach(m, cur.price + prices.run(m, p, cur.literals), 0, cur.recent);
                    }
                }
                // Matches from the finder.
                if (p + kMinMatchLength <= end_) {
                    const std::span<const TreeSearch::Match> matches = stream.at(reader, p);
                    std::int64_t shorter = kMinMatchLength - 1;
                    for (TreeSearch::Match c : matches) {
                        if (c.distance > (c.far ? prices.max_far_distance() : prices.max_distance()))
                            continue;
                        if (c.length >= kNiceLength)
                            c.length = common_length(p, c.distance, limit);
                        if (!Pricing::kOverlap)
                            c.length = std::min<std::int64_t>(c.length, c.distance);
                        if (c.length <= shorter)
                            continue;
                        if (std::find(cur.recent.begin(), cur.recent.end(), c.distance) != cur.recent.end()) {
                            shorter = c.length;
                            continue;  // covered by the recent distances
                        }
                        std::array<std::uint32_t, kRecentDistances> recent = cur.recent;
                        push_recent(recent, c.distance);
                        if (c.length >= kNiceLength) {
                            if (c.length > longest) {
                                longest = c.length;
                                best_long.length = static_cast<std::uint32_t>(c.length);
                                best_long.distance = c.distance;
                                best_long.recent = recent;
                            }
                            break;
                        }
                        for (std::int64_t m = shorter + 1; m <= c.length; ++m)
                            reach(m, cur.price + prices.explicit_match(c.distance, m, p, cur.literals, cur.recent), c.distance, recent);
                        shorter = c.length;
                    }
                }
                if (longest > 0) {
                    stop = j;
                    forced = best_long;
                    break;
                }
            }

            // Keep the cheapest way to `stop`.
            path.clear();
            for (std::int64_t j = stop; j > 0;) {
                const Node& n = node[static_cast<std::size_t>(j)];
                path.push_back(n);
                j -= n.length ? n.length : 1;
            }
            for (auto it = path.rbegin(); it != path.rend(); ++it)
                append(out, *it);
            state = node[static_cast<std::size_t>(stop)];
            pos += stop;
            if (forced.length) {
                append(out, forced);
                state.literals = 0;
                state.recent = forced.recent;
                pos += forced.length;
            }
            done.store(pos - start, std::memory_order_relaxed);
        }
        return out;
    }

private:
    static constexpr std::int64_t kUnreached = std::numeric_limits<std::int64_t>::max();

    struct Node {
        std::int64_t price = 0;
        std::uint32_t length = 0;    // of the step that reached this position: 0 for a literal
        std::uint32_t distance = 0;  // of that match: 0 for a run
        std::uint32_t literals = 0;  // literals since the last match on the way here
        std::array<std::uint32_t, kRecentDistances> recent{};
    };
    static void append(Parse& out, const Node& n)
    {
        if (n.length == 0) {
            out.flags.push_back(kFlagLiteral);
            return;
        }
        out.flags.push_back(kFlagMatch);
        out.distances.push_back(n.distance);
        out.lengths.push_back(n.length);
    }

    // Bytes at `p` equal to those `distance` before them, at most `limit` (copies may overlap).
    std::int64_t common_length(std::int64_t p, std::int64_t distance, std::int64_t limit) const
    {
        return extend_match(in_ + p - distance, in_ + p, 0, limit);
    }

    const std::uint8_t* in_;
    std::int64_t end_;
};

// Byte-code prices for OptimalParser. A literal pays for the growth of its
// sequence's literal count; a match pays for the rest of its command and for
// the count of the next sequence, which starts empty.
struct BytePricing {
    static constexpr bool kOverlap = true;
    static constexpr std::int64_t kMinRecent = 2;

    BytePricing(std::span<const std::uint8_t> in, const Prices& p, bool probe_near) : input(in), prices(p), probe_near_(probe_near) {}

    // Whether the parser tries the distances near the recent ones.
    bool near_repeats() const { return probe_near_; }

    std::int64_t literal(std::int64_t p, std::uint32_t literals, std::uint32_t recent) const
    {
        const std::int64_t start = p - literals;
        return prices.literal_price(input, p, literals, recent) + prices.count_price(start, literals + 1) - prices.count_price(start, literals);
    }
    std::int64_t recent(std::size_t k, std::int64_t length, std::int64_t p, std::uint32_t literals) const
    {
        return prices.match_price(p - literals, literals, static_cast<std::uint32_t>(k), length) + prices.count_price(p + length, 0);
    }
    std::int64_t run(std::int64_t length, std::int64_t p, std::uint32_t literals) const
    {
        return prices.match_price(p - literals, literals, kDistanceRun, length) + prices.count_price(p + length, 0);
    }
    std::int64_t explicit_match(std::uint32_t distance, std::int64_t length, std::int64_t p, std::uint32_t literals,
                                const std::array<std::uint32_t, kRecentDistances>& recent) const
    {
        return prices.match_price(p - literals, literals, kDistanceExplicit, length) + prices.explicit_price(distance, length, recent) +
               prices.count_price(p + length, 0);
    }
    std::int64_t max_length() const { return kMaxMatchLength; }
    std::int64_t max_run() const { return kMaxMatchLength; }
    std::int64_t max_distance() const { return (std::int64_t{1} << 24) - 1; }
    // Explicit distances are coded as 32-bit values.
    std::int64_t max_far_distance() const { return 0xFFFFFFFF; }

    std::span<const std::uint8_t> input;
    const Prices& prices;
    bool probe_near_;
};

// Context-model prices for OptimalParser: literals at the fixed estimate of
// estimate_literal_costs; flags, codes and lengths from the symbol counts of
// an earlier parse, each bit below a value's leading one counted as one bit.
// Copies never overlap the bytes they produce.
struct ModelPricing {
    static constexpr bool kOverlap = false;
    static constexpr std::int64_t kMinRecent = kMinMatchLength;
    enum LengthClass : std::size_t { kRunLengths, kRecentLengths, kMatchLengths, kLengthClasses };

    std::int64_t literal(std::int64_t p, std::uint32_t, std::uint32_t) const
    {
        return literal_cost[static_cast<std::size_t>(p)] + literal_flag;
    }
    std::int64_t recent(std::size_t k, std::int64_t length, std::int64_t, std::uint32_t) const
    {
        return match_flag + recent_code[k] + field_price(kRecentLengths, length - kMinMatchLength);
    }
    std::int64_t run(std::int64_t length, std::int64_t, std::uint32_t) const
    {
        return match_flag + run_code + field_price(kRunLengths, length - kMinRunLength);
    }
    std::int64_t explicit_match(std::uint32_t distance, std::int64_t length, std::int64_t, std::uint32_t,
                                const std::array<std::uint32_t, kRecentDistances>&) const
    {
        const int e = bit_width(offset_code(distance, static_cast<std::uint32_t>(length)));
        const int mantissa = e >= ValueModel::kSplitExponent
                                 ? kCostScale * (e - 1 - ValueModel::kSplitBits) + distance_low[distance & 3]
                                 : kCostScale * (e - 1);
        return match_flag + explicit_code[static_cast<std::size_t>(e)] + mantissa +
               field_price(kMatchLengths, length - kMinMatchLength);
    }
    std::int64_t max_length() const { return (std::int64_t{1} << kModelledFields.length_bits) - 1 + kMinMatchLength; }
    std::int64_t max_run() const { return (std::int64_t{1} << kModelledFields.length_bits) - 1 + kMinRunLength; }
    // Every match length keeps the offset code within its field: the narrow
    // one for the finder's matches, the wide one (kWideDistances) for far ones.
    std::int64_t max_distance() const { return (std::int64_t{1} << kModelledFields.offset_bits) - 1 - kFirstOffset + kMinMatchLength; }
    std::int64_t max_far_distance() const { return (std::int64_t{1} << kWideModelledFields.offset_bits) - 1 - kFirstOffset + kMinMatchLength; }
    bool near_repeats() const { return false; }

    std::int64_t field_price(std::size_t cls, std::int64_t field) const
    {
        const int e = bit_width(static_cast<std::uint32_t>(field));
        return length_price[cls][static_cast<std::size_t>(e)] + kCostScale * std::max(e - 1, 0);
    }

    const std::uint8_t* literal_cost = nullptr;  // per input position, flag excluded
    int literal_flag = 0, match_flag = 0;
    std::array<int, kRecentDistances> recent_code{};
    int run_code = 0;
    std::array<int, 33> explicit_code{};  // by the bit width of the offset code
    std::array<int, 4> distance_low{};    // the two low bits of a distance split off its offset code
    // Whether the parse's distances lean towards multiples of 4, as those of
    // machine code do: word contexts are worth a try.
    bool word_aligned = false;
    std::array<std::array<int, 17>, kLengthClasses> length_price{};  // by class and the bit width of the field
};

// Whether at least three quarters of the input are printable ASCII, tabs,
// line ends or whole UTF-8 characters of more than one byte.
std::size_t text_bytes(std::span<const std::uint8_t> input)
{
    std::size_t text = 0;
    for (std::size_t i = 0; i < input.size();) {
        const std::uint8_t b = input[i];
        if ((b >= 0x20 && b < 0x7F) || b == '\t' || b == '\n' || b == '\r') {
            ++text;
            ++i;
            continue;
        }
        const std::size_t continuation = b >= 0xC2 && b <= 0xDF ? 1 : b >= 0xE0 && b <= 0xEF ? 2 : b >= 0xF0 && b <= 0xF4 ? 3 : 0;
        std::size_t k = 1;
        while (k <= continuation && i + k < input.size() && (input[i + k] & 0xC0) == 0x80)
            ++k;
        if (continuation > 0 && k == continuation + 1)
            text += k;
        i += k;
    }
    return text;
}
bool looks_like_text(std::span<const std::uint8_t> input) { return text_bytes(input) * 4 >= input.size() * 3; }

// A coder that codes nothing and only adds up the information of the bits
// it is given: what they would cost in a range-coded stream.
class CostMeter {
public:
    static constexpr bool kEncodes = true;

    int bit(int bit, int p)
    {
        bits_ += bit_cost(bit, p);
        return bit;
    }

    // The bits spent so far, in units of 2^-kCostBits bits.
    std::int64_t bits() const { return bits_; }

private:
    std::int64_t bits_ = 0;
};

// Literal prices for the optimal parse from what the literal model with the
// contexts kModel spends on each byte of `input` when every byte is a
// literal: for each factor, factor / 10 times that, in units of 1 / kCostScale bit. Unlike the estimate of
// estimate_literal_costs, it sees what the model knows: repeated phrases and
// familiar words cost little, other bytes much more.
template <LiteralContexts kModel>
std::vector<std::vector<std::uint8_t>> text_literal_prices(std::span<const std::uint8_t> input, const std::vector<int>& factor_tenths)
{
    LiteralModel<kModel> model(input.size());
    std::vector<std::vector<std::uint8_t>> prices(factor_tenths.size(), std::vector<std::uint8_t>(input.size()));
    for (std::size_t pos = 0; pos < input.size(); ++pos) {
        LiteralContext c;
        c.history = byte_history(input.data(), pos);
        model.prepare(input.data(), pos, c);
        CostMeter meter;
        model.code(meter, c, input[pos]);
        for (std::size_t k = 0; k < factor_tenths.size(); ++k)
            prices[k][pos] = static_cast<std::uint8_t>(
                std::clamp<std::int64_t>(to_price(meter.bits() * factor_tenths[k] / 10), kCostScale / 8, 255));
    }
    return prices;
}

ModelPricing model_pricing(const Parse& parse, const std::uint8_t* literal_cost)
{
    std::uint64_t literals = 0, matches = 0;
    std::array<std::uint64_t, kRecentDistances> recent_count{};
    std::uint64_t run_count = 0;
    std::array<std::uint64_t, 33> explicit_count{};
    std::array<std::uint64_t, 4> distance_low_count{};
    std::array<std::array<std::uint64_t, 17>, ModelPricing::kLengthClasses> length_count{};
    std::array<std::uint32_t, kRecentDistances> recent{};
    std::size_t mi = 0;
    for (const std::uint8_t flag : parse.flags) {
        if (flag == kFlagLiteral) {
            ++literals;
            continue;
        }
        ++matches;
        const std::uint32_t distance = parse.distances[mi];
        const std::uint32_t length = parse.lengths[mi++];
        if (distance == 0) {
            ++run_count;
            ++length_count[ModelPricing::kRunLengths][static_cast<std::size_t>(bit_width(length - kMinRunLength))];
            continue;
        }
        const auto k = static_cast<std::size_t>(std::find(recent.begin(), recent.end(), distance) - recent.begin());
        const auto field = static_cast<std::size_t>(bit_width(length - kMinMatchLength));
        if (k < kRecentDistances) {
            ++recent_count[k];
            ++length_count[ModelPricing::kRecentLengths][field];
            use_recent(recent, k);
        } else {
            const int e = bit_width(offset_code(distance, length));
            ++explicit_count[static_cast<std::size_t>(e)];
            if (e >= ValueModel::kSplitExponent)
                ++distance_low_count[distance & 3];
            ++length_count[ModelPricing::kMatchLengths][field];
            push_recent(recent, distance);
        }
    }
    ModelPricing pricing;
    pricing.literal_cost = literal_cost;
    pricing.literal_flag = symbol_price(literals, literals + matches, 2);
    pricing.match_flag = symbol_price(matches, literals + matches, 2);
    constexpr std::size_t kCodeClasses = kRecentDistances + 1 + 22;  // recent distances, run, offset widths 3..24
    for (std::size_t k = 0; k < kRecentDistances; ++k)
        pricing.recent_code[k] = symbol_price(recent_count[k], matches, kCodeClasses);
    pricing.run_code = symbol_price(run_count, matches, kCodeClasses);
    for (std::size_t e = 0; e < explicit_count.size(); ++e)
        pricing.explicit_code[e] = symbol_price(explicit_count[e], matches, kCodeClasses);
    const std::uint64_t split_total =
        distance_low_count[0] + distance_low_count[1] + distance_low_count[2] + distance_low_count[3];
    for (std::size_t k = 0; k < 4; ++k)
        pricing.distance_low[k] = symbol_price(distance_low_count[k], split_total, 4);
    // Few distances say little: then the trial decides alone. Distances spread
    // evenly give a share of 1/4.
    constexpr std::uint64_t kFewDistances = 256;
    pricing.word_aligned = split_total < kFewDistances || distance_low_count[0] * 10 >= split_total * 3;
    for (std::size_t c = 0; c < ModelPricing::kLengthClasses; ++c) {
        std::uint64_t total = 0;
        for (std::uint64_t x : length_count[c])
            total += x;
        for (std::size_t e = 0; e < length_count[c].size(); ++e)
            pricing.length_price[c][e] = symbol_price(length_count[c][e], total, length_count[c].size());
    }
    return pricing;
}

// Optimal parses of the input with each of `prices`, side by side on threads
// of their own, reporting progress from this one.
template <class Pricing>
std::vector<Parse> optimal_passes(std::span<const std::uint8_t> input, int level, const std::vector<Pricing>& prices,
                                  const std::uint8_t* long_only, const Progress& progress)
{
    // One finder lists the matches for all the parses, which run side by side.
    const auto size = static_cast<std::int64_t>(input.size());
    MatchStream stream(input.data(), 0, size, tree_depth(level), tree_window(level), prices.front().max_far_distance(), long_only,
                       prices.size());
    std::vector<std::atomic<std::int64_t>> done(prices.size());
    std::vector<std::future<Parse>> jobs;
    for (std::size_t k = 0; k < prices.size(); ++k)
        jobs.push_back(std::async(std::launch::async, [&, k] {
            OptimalParser<Pricing> parser(input.data(), size);
            return parser.run(stream, k, 0, prices[k], done[k]);
        }));
    while (progress && jobs.back().wait_for(std::chrono::milliseconds(100)) != std::future_status::ready) {
        std::int64_t sum = 0;
        for (const auto& d : done)
            sum += d.load(std::memory_order_relaxed);
        progress(sum, size * static_cast<std::int64_t>(prices.size()));
    }
    std::vector<Parse> parses;
    for (auto& j : jobs)
        parses.push_back(j.get());
    return parses;
}

template <class Pricing>
Parse optimal_pass(std::span<const std::uint8_t> input, int level, const Pricing& prices, const std::uint8_t* long_only,
                   const Progress& progress)
{
    return std::move(optimal_passes(input, level, std::vector<Pricing>{prices}, long_only, progress).front());
}

std::vector<std::uint8_t> encode_range(std::span<const std::uint8_t> input, const Settings& s, std::int64_t start,
                                       std::int64_t end, const Progress& progress)
{
    const auto parses = parse_all(input, s, start, end, progress);
    if (s.context_model() && s.byte_codes)
        return emit_byte_coded(input, start, end, parses[kNumContexts - 1], false);
    if (s.context_model())
        return emit_modelled(input, start, end, parses[kNumContexts - 1], 0);
    Symbols chosen;
    std::vector<Segment> segments;
    choose_contexts(input, s, parses, start, end, chosen, segments);
    return emit(s, chosen, segments);
}

// Token cells (CompressOptions::token_cells, token_coding.hpp).
//
// The input is cut into tokens and the tokens are numbered; the coding then
// works through them in chunks. Unless the level is 0, a first model prices
// every token of the chunk as coded with no repeats, and the coding pass takes
// a repeat wherever it costs fewer bits than the tokens it replaces. Repeats
// are looked for at the distance of the repeat before and through chains of
// earlier places whose first three tokens hash alike; before one is taken, the
// next token is tried as its start, and the better start wins.

// Records the coding steps of a block, then codes them from the last to the
// first, as the coder state requires.
class TokenRecorder {
public:
    static constexpr bool kEncodes = true;
    using Byte = const std::uint8_t;
    using Parts = std::array<std::uint32_t, kTokenOrders>;

    // The outcome holds the cells [base, base + freq) of 2^bits.
    void range(std::uint32_t base, std::uint32_t freq, int bits)
    {
        steps_.push_back({base, static_cast<std::uint16_t>(freq), static_cast<std::uint8_t>(bits), false});
    }

    // The outcome holds `freq` of the cells dealt to the slots: of the cells of
    // slot p, those of its followers in mask[p].
    void cells(std::uint32_t freq, unsigned parts, const Parts& cells, const Parts& fill, const Parts& mask)
    {
        steps_.push_back({static_cast<std::uint32_t>(deals_.size()), static_cast<std::uint16_t>(freq), kCellBits, true});
        Deal d{};
        d.parts = static_cast<std::uint8_t>(parts);
        for (unsigned p = 0; p < parts; ++p) {
            d.cells[p] = static_cast<std::uint16_t>(cells[p]);
            d.mask[p] = static_cast<std::uint16_t>(mask[p]);
            d.fill[p] = static_cast<std::uint8_t>(fill[p]);
        }
        deals_.push_back(d);
    }

    std::size_t steps() const { return steps_.size(); }

    // Appends the block of the recorded steps to `out` and forgets them.
    void flush(std::vector<std::uint8_t>& out)
    {
        bytes_.clear();
        std::uint32_t x = kStateFloor;
        for (std::size_t k = steps_.size(); k-- > 0;) {
            const Step& s = steps_[k];
            // Above this the state would leave its range.
            const std::uint64_t limit = (std::uint64_t{kStateFloor >> s.bits} << 8) * s.freq;
            while (x >= limit) {
                bytes_.push_back(static_cast<std::uint8_t>(x));
                x >>= 8;
            }
            const std::uint32_t rank = x % s.freq;
            x = (x / s.freq) << s.bits | (s.dealt ? cell_of(deals_[s.base], rank) : s.base + rank);
        }
        for (int i = 0; i < 4; ++i, x >>= 8)
            bytes_.push_back(static_cast<std::uint8_t>(x));
        write_varint(out, bytes_.size());
        out.insert(out.end(), bytes_.rbegin(), bytes_.rend());
        steps_.clear();
        deals_.clear();
    }

private:
    struct Step {
        std::uint32_t base;  // the first cell, or the index of the deal
        std::uint16_t freq;
        std::uint8_t bits;
        bool dealt;
    };
    struct Deal {
        std::array<std::uint16_t, kTokenOrders> cells, mask;
        std::array<std::uint8_t, kTokenOrders> fill;
        std::uint8_t parts;
    };

    // The position of the set bit number n of `mask`.
    static std::uint32_t nth_bit(std::uint32_t mask, std::uint32_t n)
    {
        for (; n; --n)
            mask &= mask - 1;
        return static_cast<std::uint32_t>(std::countr_zero(mask));
    }

    // The cell number `rank` among those of the outcome.
    static std::uint32_t cell_of(const Deal& d, std::uint32_t rank)
    {
        std::uint32_t base = 0;
        for (unsigned p = 0; p < d.parts; ++p) {
            const std::uint32_t fill = d.fill[p], each = d.cells[p] / fill, extra = d.cells[p] % fill, mask = d.mask[p];
            const auto held = static_cast<std::uint32_t>(std::popcount(mask));
            const std::uint32_t last_round = mask & ((1u << extra) - 1);
            const std::uint32_t mine = each * held + static_cast<std::uint32_t>(std::popcount(last_round));
            if (rank < mine) {
                if (rank < each * held)
                    return base + (rank / held) * fill + nth_bit(mask, rank % held);
                return base + each * fill + nth_bit(last_round, rank - each * held);
            }
            rank -= mine;
            base += d.cells[p];
        }
        assert(false);
        return 0;
    }

    std::vector<Step> steps_;
    std::vector<Deal> deals_;
    std::vector<std::uint8_t> bytes_;
};

// Stands in for the recorder to add up what the steps cost.
class TokenPricer {
public:
    static constexpr bool kEncodes = true;
    using Byte = const std::uint8_t;
    using Parts = std::array<std::uint32_t, kTokenOrders>;

    void range(std::uint32_t, std::uint32_t freq, int bits) { total_ += bits * kBit - log2_cost(freq); }
    void cells(std::uint32_t freq, unsigned, const Parts&, const Parts&, const Parts&) { total_ += kCellBits * kBit - log2_cost(freq); }
    std::int64_t total() const { return total_; }

private:
    std::int64_t total_ = 0;
};

// The input cut into tokens.
struct Tokens {
    std::vector<std::uint32_t> id;     // per token: its number, 0 for one without
    std::vector<std::uint8_t> length;  // per token
    std::size_t new_bytes = 0;         // bytes of the tokens that have to be spelled
};

// Numbers tokens in order of first appearance, up to `most` of them.
Tokens tokenize(std::span<const std::uint8_t> input, std::uint32_t most)
{
    struct First {
        std::uint32_t pos;
        std::uint8_t length;
    };
    Tokens t;
    std::vector<First> first{{0, 0}};  // per number: where the token first stood
    // Open addressing by the token's bytes: a number, or 0 for a free place.
    int bits = 12;
    std::vector<std::uint32_t> table(std::size_t{1} << bits, 0);
    const auto home = [&](std::size_t pos, std::size_t length) {
        std::uint64_t h = length;
        for (std::size_t k = 0; k < length; ++k)
            h = (h ^ input[pos + k]) * 0x100000001B3ull;
        return static_cast<std::size_t>(h * 0x9E3779B97F4A7C15ull >> (64 - bits));
    };
    for (std::size_t pos = 0; pos < input.size();) {
        const std::size_t length = token_length(input, pos);
        std::size_t at = home(pos, length);
        std::uint32_t id = 0;
        for (;; at = (at + 1) & (table.size() - 1)) {
            id = table[at];
            if (id == 0 || (first[id].length == length && std::memcmp(input.data() + first[id].pos, input.data() + pos, length) == 0))
                break;
        }
        if (id == 0) {
            t.new_bytes += length;
            if (first.size() <= most) {
                id = static_cast<std::uint32_t>(first.size());
                first.push_back({static_cast<std::uint32_t>(pos), static_cast<std::uint8_t>(length)});
                table[at] = id;
                if (first.size() * 2 > table.size()) {
                    ++bits;
                    table.assign(std::size_t{1} << bits, 0);
                    for (std::uint32_t k = 1; k < first.size(); ++k) {
                        std::size_t to = home(first[k].pos, first[k].length);
                        while (table[to])
                            to = (to + 1) & (table.size() - 1);
                        table[to] = k;
                    }
                }
            }
        }
        t.id.push_back(id);
        t.length.push_back(static_cast<std::uint8_t>(length));
        pos += length;
    }
    return t;
}

// The token cell stream of `input`, cut into `tokens`.
std::vector<std::uint8_t> code_tokens(std::span<const std::uint8_t> input, const Tokens& tokens, int level, const TokenLimits& limits,
                                      const Progress& progress)
{
    constexpr std::size_t kChunk = std::size_t{1} << 16;  // tokens priced ahead of the coding
    constexpr std::size_t kHashed = 3;                    // tokens that lead to the earlier places tried
    constexpr std::array<int, kMaxLevel + 1> kDepth{0, 4, 16, 64, 256};  // earlier places tried per repeat
    constexpr std::uint32_t kNoPlace = 0xFFFFFFFF;
    // What a repeat costs besides leaving the cells, about: saying so, its
    // length and its distance.
    constexpr std::int64_t kSaying = 3 * kBit;
    const auto length_price = [](std::uint32_t run) {
        const std::uint32_t more = run - kMinRepeat;
        return more < 8 ? kBit * 7 / 2 : kBit * (3 + static_cast<std::int64_t>(std::bit_width(more)));
    };
    const auto distance_price = [](std::uint32_t far, std::uint32_t last_far) {
        if (far == last_far)
            return kBit * 3 / 2;
        const int w = std::clamp(static_cast<int>(std::bit_width(far)) - 7, 1, 15);
        return kBit * 25 / 8 + kBit * (w == 1 ? 8 : w < 15 ? w + 6 : 28);
    };

    const int depth = kDepth[static_cast<std::size_t>(level)];
    const std::size_t count = tokens.id.size();
    const std::uint32_t* ids = tokens.id.data();
    std::vector<std::uint8_t> out{kTokenCells, kTokenModelVersion, static_cast<std::uint8_t>(limits.contexts),
                                  static_cast<std::uint8_t>(limits.slot_bits), static_cast<std::uint8_t>(limits.vocabulary_bits),
                                  static_cast<std::uint8_t>(limits.window_bits)};
    TokenModel model(limits, input.size());
    TokenRecorder recorder;
    std::optional<TokenModel> pricing_model;
    TokenPricer pricer;
    const int head_bits = std::clamp(static_cast<int>(std::bit_width(count)), 10, 20);
    std::vector<std::uint32_t> head, previous;
    // Of a chunk: the price of the tokens before each token, and of leaving
    // the cells at each. The chunk after the one being coded is priced
    // meanwhile on a thread of its own.
    std::vector<std::int64_t> sum, leave, next_sum, next_leave;
    std::future<void> pricing;
    std::size_t priced_pos = 0;
    std::uint32_t priced_known = 0;  // tokens the pricing model has numbered
    const auto price_chunk = [&](std::size_t begin) {
        const std::size_t end = std::min(count, begin + kChunk);
        next_sum[0] = pricer.total();
        for (std::size_t i = begin; i < end; ++i) {
            const bool is_new = ids[i] == 0 || ids[i] > priced_known;
            priced_known = std::max(priced_known, ids[i]);
            priced_pos += pricing_model->code(pricer, input.data(), priced_pos, is_new ? 0 : ids[i], tokens.length[i], 0, 0);
            next_sum[i - begin + 1] = pricer.total();
            const std::uint32_t escape = pricing_model->escape_cells();
            next_leave[i - begin] = escape ? kCellBits * kBit - log2_cost(escape) : 0;
        }
    };
    if (depth) {
        // The pricing model codes no repeats and so needs no window.
        pricing_model.emplace(TokenLimits{limits.slot_bits, limits.vocabulary_bits, kMinWindowBits, limits.contexts}, input.size());
        head.assign(std::size_t{1} << head_bits, kNoPlace);
        previous.assign(count, kNoPlace);
        for (auto* v : {&sum, &next_sum})
            v->assign(kChunk + 1, 0);
        for (auto* v : {&leave, &next_leave})
            v->assign(kChunk, 0);
        if (count > 0)
            pricing = std::async(std::launch::async, price_chunk, std::size_t{0});
    }
    const auto bucket = [&](std::size_t i) {
        std::uint64_t h = 0;
        for (std::size_t k = 0; k < kHashed; ++k)
            h = (h ^ ids[i + k]) * 0x9E3779B97F4A7C15ull;
        return static_cast<std::size_t>(h >> (64 - head_bits));
    };
    const auto enter = [&](std::size_t i) {
        if (i + kHashed <= count) {
            const std::size_t b = bucket(i);
            previous[i] = head[b];
            head[b] = static_cast<std::uint32_t>(i);
        }
    };

    struct Found {
        std::uint32_t far = 0, run = 0;
        std::int64_t gain = 0;
    };
    std::size_t pos = 0;
    std::uint32_t known = 0;  // tokens the coding model has numbered
    for (std::size_t begin = 0; begin < count; begin += kChunk) {
        const std::size_t end = std::min(count, begin + kChunk);
        if (depth) {
            pricing.get();
            sum.swap(next_sum);
            leave.swap(next_leave);
            if (end < count)
                pricing = std::async(std::launch::async, price_chunk, end);
        }
        // The repeat at token i that saves most.
        const auto search = [&](std::size_t i) {
            Found best;
            const std::size_t reach = std::min(i, model.window() - 1);
            const auto longest = static_cast<std::uint32_t>(std::min<std::size_t>(kMaxRepeat, end - i));
            // The longest run seen, and the most that a run of up to that
            // length can save before its distance is paid.
            std::uint32_t seen = 0;
            std::int64_t most = std::numeric_limits<std::int64_t>::min();
            const auto saved = [&](std::uint32_t run) {
                return sum[i + run - begin] - sum[i - begin] - leave[i - begin] - kSaying - length_price(run);
            };
            const auto offer = [&](std::size_t j) {
                const auto far = static_cast<std::uint32_t>(i - j);
                const std::int64_t distance = distance_price(far, model.last_far());
                // A place whose run is no longer than one seen, and whose
                // distance costs too much for any such run, need not be
                // compared.
                if (seen != 0 && (seen == longest || ids[j + seen] != ids[i + seen]) && most - distance <= best.gain)
                    return;
                std::uint32_t run = 0;
                while (run < longest && ids[i + run] != 0 && ids[j + run] == ids[i + run])
                    ++run;
                if (run < kMinRepeat)
                    return;
                for (std::uint32_t r = std::max(seen + 1, kMinRepeat); r <= run; ++r)
                    most = std::max(most, saved(r));
                seen = std::max(seen, run);
                const std::int64_t gain = saved(run) - distance;
                if (gain > best.gain)
                    best = {far, run, gain};
            };
            if (model.last_far() != 0 && model.last_far() <= reach)
                offer(i - model.last_far());
            if (i + kHashed > count)
                return best;
            int left = depth;
            for (std::uint32_t j = head[bucket(i)]; j != kNoPlace && left-- > 0; j = previous[j]) {
                if (i - j > reach)
                    break;
                offer(j);
            }
            return best;
        };
        Found next;  // what search found at the token after, when the step before looked ahead
        bool have_next = false;
        for (std::size_t i = begin; i < end;) {
            Found found;
            if (depth) {
                found = have_next ? next : search(i);
                have_next = false;
                if (found.far != 0 && i + 1 < end) {
                    // Coding this token by itself and starting a repeat at
                    // the next may save more; the next may repeat from here.
                    const std::uint32_t head_before = i + kHashed <= count ? head[bucket(i)] : kNoPlace;
                    enter(i);
                    next = search(i + 1);
                    if (i + kHashed <= count)
                        head[bucket(i)] = head_before;
                    if (next.gain > found.gain) {
                        found = {};
                        have_next = true;
                    }
                }
            }
            const bool is_new = ids[i] == 0 || ids[i] > known;
            known = std::max(known, ids[i]);
            pos += model.code(recorder, input.data(), pos, is_new ? 0 : ids[i], tokens.length[i], found.far, found.run);
            const std::size_t covered = model.last_run();
            if (depth)
                for (std::size_t k = 0; k < covered; ++k)
                    enter(i + k);
            i += covered;
            if (recorder.steps() >= kBlockSteps)
                recorder.flush(out);
        }
        progress(static_cast<std::int64_t>(end), static_cast<std::int64_t>(count));
    }
    if (recorder.steps() > 0)
        recorder.flush(out);
    assert(pos == input.size());
    return out;
}

}  // namespace

namespace detail {

std::vector<std::uint8_t> encode_token_cells(std::span<const std::uint8_t> input, int level, const TokenLimits& limits)
{
    if (level < kMinLevel || level > kMaxLevel)
        throw Error("compression level must be between 0 and 4");
    if (input.size() > kMaxInputSize)
        throw Error("input is larger than 4 GiB - 1 bytes");
    if (!valid_limits(limits, input.size()))
        throw Error("unusable token cell limits");
    if (input.empty())
        return {};
    return code_tokens(input, tokenize(input, (std::uint32_t{1} << limits.vocabulary_bits) - 1), level, limits, {});
}

}  // namespace detail

namespace {

// About how long packing `bytes` bytes as `options` ask takes, in nanoseconds
// on one machine: how much of the progress that is told (ProgressShares) each of
// several codings gets.
std::int64_t work_of(const CompressOptions& options, std::size_t bytes)
{
    const bool most = options.level == kMaxLevel;
    const int byte = options.context_model && !options.token_cells ? (most ? 1100 : 500) : most ? 600 : 300;
    return static_cast<std::int64_t>(bytes) * byte;
}
// The same of the word code, and of it beside the coder of the tokens' bytes.
constexpr std::int64_t kWordWork = 900, kMixedWordWork = 4500;
// Of the narrow model of machine code and records; the wide one takes twice that.
constexpr std::int64_t kFieldWork = 1500;

// `options` with the progress told as part `k` of `shares`.
CompressOptions telling(CompressOptions options, const ProgressShares& shares, std::size_t k)
{
    options.progress = shares[k];
    return options;
}

// The packed stream of `input`, which encode_stream may have filtered.
std::vector<std::uint8_t> encode_unfiltered(std::span<const std::uint8_t> input, const CompressOptions& options)
{
    if (options.level < kMinLevel || options.level > kMaxLevel)
        throw Error("compression level must be between 0 and 4");
    if (input.size() > kMaxInputSize)
        throw Error("input is larger than 4 GiB - 1 bytes");
    if (input.empty())
        return {};

    const auto size = static_cast<std::int64_t>(input.size());
    Settings s;
    s.level = options.level;
    if (options.context_model) {
        // A greedy parse with the widest fields (the parser that would run for
        // context 3) prices the optimal parse's matches; for large inputs it
        // runs with the quick search of level 1. The best price of a literal
        // depends on the data, so the optimal parse runs once per literal price
        // offset of the level, and the smallest coding is kept; inputs below
        // kGreedyCandidateSize also keep the greedy parse as a candidate. The
        // first candidate is coded with plain literal contexts, with word
        // contexts when the greedy parse's distances lean towards multiples of
        // 4, and with text contexts when the input looks like text, all at
        // once. Word and text contexts cost decoding time, so they are chosen
        // only when they make the coding at least 1/kContextGain smaller; the
        // choice codes the other candidates.
        constexpr std::size_t kContextGain = 100;
        constexpr std::int64_t kGreedyCandidateSize = std::int64_t{1} << 20;
        std::vector<std::uint8_t> literal_cost = estimate_literal_costs(input);
        s.literal_cost = literal_cost.data();
        const std::vector<std::uint8_t> long_only = long_only_segments(input, tree_window(s.level));
        s.long_only = long_only.empty() ? nullptr : long_only.data();
        s.fields[kNumContexts - 1] = kModelledFields;
        s.enabled = {false, false, true};
        // The greedy parse searches at most as deep as level 3: level 4's deeper
        // search moves the output by a few bytes, yet on short inputs whose
        // three-byte keys keep repeating (tables of numbers) it walks lists of
        // thousands of positions at every byte (61 s against 5 s on a 0.9 MB
        // colour lookup table).
        Settings seed = s;
        seed.level = std::min(s.level, size >= kGreedyCandidateSize ? 1 : 3);
        const Progress progress(options.progress);
        const bool text = looks_like_text(input);
        // Literal prices of the candidate parses: the order 1 estimate with
        // several offsets. For text, level 4 prices literals instead by what
        // the rich text model spends on them, at two factors below 1: the
        // parse then turns many short matches into literals, which makes text
        // smaller but much slower to decompress, as literals cost far more to
        // decode than copies (the order 1 estimate at offset 0 stays as a
        // fallback). Level 3 prices text once by what the fast text model
        // spends, at a factor above 1, which keeps the literals few.
        struct PriceSet {
            int factor_tenths;  // 0: the order 1 estimate
            int offset_halves;
        };
        const std::vector<PriceSet> price_sets = s.level >= 4 && text ? std::vector<PriceSet>{{8, 0}, {6, 0}, {0, 0}}
                                                 : s.level >= 4        ? std::vector<PriceSet>{{0, -2}, {0, -1}, {0, 0}}
                                                 : s.level == 3 && text ? std::vector<PriceSet>{{0, -1}, {12, 0}}
                                                 : s.level == 3        ? std::vector<PriceSet>{{0, -1}, {0, 0}}
                                                                       : std::vector<PriceSet>{{0, -1}};
        // The text model's prices are worked out while the greedy parse runs.
        auto model_prices_job = std::async(std::launch::async, [&] {
            std::vector<int> factors;
            for (const PriceSet& set : price_sets)
                if (set.factor_tenths > 0)
                    factors.push_back(set.factor_tenths);
            if (factors.empty())
                return std::vector<std::vector<std::uint8_t>>{};
            return s.level >= 4 ? text_literal_prices<LiteralContexts::kRichText>(input, factors)
                                : text_literal_prices<LiteralContexts::kText>(input, factors);
        });
        Parse greedy = std::move(
            parse_all(input, seed, 0, size, progress.part(0, 5, 20))[kNumContexts - 1]);
        release(literal_cost);
        s.literal_cost = nullptr;
        ModelPricing pricing = model_pricing(greedy, nullptr);
        std::vector<std::uint8_t> out;
        std::vector<std::uint8_t> literal_choices{0};
        if (pricing.word_aligned)
            literal_choices.push_back(kWordContexts);
        // Level 4 takes the rich text contexts, smaller but much slower to
        // decode; lower levels the (fast) text contexts.
        if (text)
            literal_choices.push_back(s.level >= 4 ? kRichTextContexts : kTextContexts);
        const auto candidate = [&](const Parse& parse, const Progress& told) {
            std::vector<std::future<std::vector<std::uint8_t>>> others;
            for (std::size_t k = 1; k < literal_choices.size(); ++k)
                others.push_back(std::async(std::launch::async, [&, k] {
                    return emit_modelled(input, 0, size, parse, literal_choices[k]);
                }));
            std::vector<std::uint8_t> coded = emit_modelled(input, 0, size, parse, literal_choices[0], told);
            std::uint8_t best = literal_choices[0];
            const std::size_t plain_size = coded.size();
            for (std::size_t k = 1; k < literal_choices.size(); ++k) {
                std::vector<std::uint8_t> other = others[k - 1].get();
                if (other.size() < coded.size() && other.size() * kContextGain < plain_size * (kContextGain - 1)) {
                    coded = std::move(other);
                    best = literal_choices[k];
                }
            }
            literal_choices = {best};
            if (out.empty() || coded.size() < out.size())
                out = std::move(coded);
        };
        if (size < kGreedyCandidateSize)
            candidate(greedy, {});
        greedy = Parse{};
        std::vector<std::vector<std::uint8_t>> model_prices = model_prices_job.get();
        // The candidate parses, one per price set, are found side by side
        // (they share their matches), then coded in order; what each needs is
        // freed as soon as it is done with.
        std::vector<std::vector<std::uint8_t>> literal_price_sets;
        std::vector<ModelPricing> pricings;
        std::size_t next_model_prices = 0;
        for (const PriceSet& set : price_sets)
            literal_price_sets.push_back(set.factor_tenths > 0 ? std::move(model_prices[next_model_prices++])
                                                              : estimate_literal_costs(input, 7, set.offset_halves));
        for (const auto& literal_prices_of_set : literal_price_sets) {
            pricings.push_back(pricing);
            pricings.back().literal_cost = literal_prices_of_set.data();
        }
        std::vector<Parse> parses = optimal_passes(input, s.level, pricings, s.long_only, progress.part(5, 10, 20));
        pricings.clear();
        literal_price_sets.clear();
        const auto all = static_cast<int>(parses.size());
        for (int k = 0; k < all; ++k) {
            Parse& parse = parses[static_cast<std::size_t>(k)];
            candidate(parse, progress.part(all + k, all + k + 1, 2 * all));
            parse = Parse{};
        }
        progress(1, 1);
        return out;
    }
    if (options.byte_codes) {
        // One parse with the widest fields: the parser that would run for context 3.
        // Byte codes price a literal near its order 1 information, the size a
        // Huffman table chosen by the previous byte gives it (1.2 times that,
        // less half a bit, gave the smallest output).
        s.byte_codes = options.byte_codes;
        std::vector<std::uint8_t> literal_cost =
            options.byte_codes ? estimate_literal_costs(input, 12, -1) : estimate_literal_costs(input);
        s.literal_cost = literal_cost.data();
        const std::vector<std::uint8_t> long_only = long_only_segments(input, tree_window(s.level));
        s.long_only = long_only.empty() ? nullptr : long_only.data();
        s.fields[kNumContexts - 1] = kModelledFields;
        s.enabled = {false, false, true};
        if (options.byte_codes) {
            // The greedy parse prices the first optimal pass; each pass prices the next.
            const Progress progress(options.progress);
            Settings seed = s;
            if (size >= kQuickSeedSize)
                seed.level = std::min(s.level, kSeedLevel);
            Parse parse = std::move(
                parse_all(input, seed, 0, size, progress.part(0, 1, 3))[kNumContexts - 1]);
            release(literal_cost);
            s.literal_cost = nullptr;
            std::vector<std::uint8_t> out;
            if (size < kQuickSeedSize)
                out = emit_byte_coded(input, 0, size, parse, false);
            // Level 4 takes a third pass and tries the distances near the recent ones.
            const int passes = s.level >= 4 ? kOptimalPasses + 1 : kOptimalPasses;
            for (int pass = 0; pass < passes; ++pass) {
                const Prices prices = prices_from(input, 0, size, make_sequences(parse, 0));
                parse = Parse{};
                parse = optimal_pass(input, s.level, BytePricing(input, prices, s.level >= 4), s.long_only,
                                     progress.part(passes + 2 * pass, passes + 2 * (pass + 1), 3 * passes));
                // Large inputs code the last parse only; block lengths are
                // chosen for the last parse only, which is almost always the
                // smallest: choosing them costs time.
                if (pass + 1 < passes && size >= kQuickSeedSize)
                    continue;
                std::vector<std::uint8_t> coded = emit_byte_coded(input, 0, size, parse, pass + 1 == passes);
                if (out.empty() || coded.size() < out.size())
                    out = std::move(coded);
            }
            progress(1, 1);
            return out;
        }
        auto out = encode_range(input, s, 0, size, options.progress);
        Progress(options.progress)(1, 1);
        return out;
    }

    if (s.level != 0) {
        // Compress a small window with each width combination and keep the smallest.
        Settings trial = s;
        trial.level = 0;
        trial.literal_ranges = false;
        const std::int64_t window = std::min<std::int64_t>(kTrialWindow, size);
        std::int64_t start = (size >> 2) % (1 << 20) - window;
        if (start + window > size)
            start = size - window;
        start = std::max<std::int64_t>(start, 0);

        constexpr std::array<std::array<int, 2>, 3> kTrials{{{24, 3}, {15, 3}, {24, 7}}};  // context 2 offset, context 1 length
        std::array<std::size_t, 3> sizes{};
        for (std::size_t t = 0; t < kTrials.size(); ++t) {
            trial.fields[1].offset_bits = kTrials[t][0];
            trial.fields[0].length_bits = kTrials[t][1];
            sizes[t] = encode_range(input, trial, start, start + window, {}).size();
        }
        std::size_t pick = 2;
        if (sizes[0] && sizes[0] < sizes[1] && sizes[0] < sizes[2])
            pick = 0;
        else if (sizes[1] && sizes[1] < sizes[0] && sizes[1] < sizes[2])
            pick = 1;
        s.fields[1].offset_bits = kTrials[pick][0];
        s.fields[0].length_bits = kTrials[pick][1];
    }

    s.enabled = {true, s.level >= 1, s.level >= 2};
    s.literal_ranges = true;
    auto out = encode_range(input, s, 0, size, options.progress);
    Progress(options.progress)(1, 1);
    return out;
}

// Contexts token cells take below the highest level: each further one makes
// decoding about a tenth slower for less than a percent of output.
constexpr int kFastTokenContexts = 5;

// The limits token cells take for an input of `size` bytes at `level`: slots
// in proportion to the input, up to 2^16 per context; all the contexts at the
// highest level, kFastTokenContexts below it.
TokenLimits token_limits(std::size_t size, int level)
{
    return {std::clamp(static_cast<int>(std::bit_width(size)) - 3, kMinSlotBits, 16), kMaxVocabularyBits, 22,
            level == kMaxLevel ? static_cast<int>(kTokenOrders) : kFastTokenContexts};
}

// A side stream (branch, field or XML container stream): with byte codes, a
// stream of up to `modelled_limit` bytes also tries context models, whose
// decoding costs little there while Huffman tables weigh on so few bytes; the
// smaller wins.
std::vector<std::uint8_t> encode_side(const std::vector<std::uint8_t>& data, const CompressOptions& options, std::size_t modelled_limit)
{
    const bool both = options.byte_codes && data.size() <= modelled_limit;
    CompressOptions modelled = options;
    modelled.byte_codes = false;
    modelled.context_model = true;
    const ProgressShares shares(options.progress, {work_of(options, data.size()), both ? work_of(modelled, data.size()) : 0});
    std::vector<std::uint8_t> packed = encode_unfiltered(data, telling(options, shares, 0));
    if (both) {
        std::vector<std::uint8_t> other = encode_unfiltered(data, telling(modelled, shares, 1));
        if (other.size() < packed.size())
            packed = std::move(other);
    }
    return packed;
}

// An XML document (xml_filter.hpp): the main stream is coded on this thread
// and the attribute containers on one of their own; containers of fewer than
// kXmlOwnStream bytes share a stream, one after the other. The document as it
// is, when it is also coded (kXmlTryPlain), is coded on a third thread.
std::vector<std::uint8_t> encode_xml(std::span<const std::uint8_t> input, const CompressOptions& options)
{
    const bool as_it_is = input.size() < kXmlTryPlain || options.level == kMaxLevel;
    const ProgressShares ways(options.progress, {work_of(options, input.size()), as_it_is ? work_of(options, input.size()) : 0});
    std::future<std::vector<std::uint8_t>> plain;
    if (as_it_is)
        plain = std::async(std::launch::async, [&] { return encode_unfiltered(input, telling(options, ways, 1)); });
    XmlSplit split = split_xml(input);
    std::vector<std::vector<std::uint8_t>> streams;  // the containers with a stream of their own, then the shared one
    std::vector<std::uint8_t> shared;
    for (std::vector<std::uint8_t>& c : split.containers) {
        if (c.size() < kXmlOwnStream)
            shared.insert(shared.end(), c.begin(), c.end());
        else
            streams.push_back(c);
    }
    if (!shared.empty())
        streams.push_back(std::move(shared));
    std::vector<std::int64_t> work{work_of(options, split.structure.size())};
    for (const std::vector<std::uint8_t>& s : streams)
        work.push_back(work_of(options, s.size()));
    const ProgressShares shares(ways[0], std::move(work));
    auto side = std::async(std::launch::async, [&] {
        std::vector<std::vector<std::uint8_t>> packed;
        for (const std::vector<std::uint8_t>& s : streams)
            packed.push_back(encode_side(s, telling(options, shares, 1 + packed.size()), kModelledFieldStream));
        return packed;
    });
    std::vector<std::uint8_t> packed = encode_unfiltered(split.structure, telling(options, shares, 0));
    const std::vector<std::vector<std::uint8_t>> packed_side = side.get();
    std::vector<std::uint8_t> table;
    write_code_regions(table, {CodeRegion{0, input.size(), CodeKind::kXml}});
    write_varint(table, split.structure.size());
    write_varint(table, split.containers.size());
    for (const std::vector<std::uint8_t>& c : split.containers)
        write_varint(table, c.size() << 1 | (c.size() < kXmlOwnStream ? 1u : 0u));
    for (const std::vector<std::uint8_t>& p : packed_side) {
        write_varint(table, p.size());
        table.insert(table.end(), p.begin(), p.end());
    }
    packed[0] |= kCodeRegions;
    packed.insert(packed.begin() + 1, table.begin(), table.end());
    if (plain.valid()) {
        std::vector<std::uint8_t> as_is = plain.get();
        if (as_is.size() <= packed.size())
            return as_is;
    }
    return packed;
}

// The transformed text when `input` is source text the indent transform pays
// for (kSourceShare), and nothing otherwise.
std::vector<std::uint8_t> transform_source_if_paying(std::span<const std::uint8_t> input)
{
    if (input.empty() || !source_transformable(input) || !looks_like_text(input))
        return {};
    std::vector<std::uint8_t> transformed = transform_source(input);
    if ((input.size() - std::min(input.size(), transformed.size())) * kSourceShare < input.size())
        return {};
    return transformed;
}

// Puts the table of a transformed source text after byte 0 of `packed` (a
// stream that unpacks to the transformed text): the one region, of kind
// kSource, then the size of the transformed text.
void add_source_table(std::vector<std::uint8_t>& packed, std::size_t input_size, std::size_t transformed_size)
{
    std::vector<std::uint8_t> table;
    write_code_regions(table, {CodeRegion{0, input_size, CodeKind::kSource}});
    write_varint(table, transformed_size);
    packed[0] |= kCodeRegions;
    packed.insert(packed.begin() + 1, table.begin(), table.end());
}

// Source text coded with its indents transformed; small texts, and every text
// at kMaxLevel, are also coded as they are on a thread of their own, the
// smaller kept.
std::vector<std::uint8_t> encode_source(std::span<const std::uint8_t> input, const std::vector<std::uint8_t>& transformed,
                                        const CompressOptions& options)
{
    const bool as_it_is = input.size() < kSourceTryPlain || options.level == kMaxLevel;
    const ProgressShares shares(options.progress, {work_of(options, transformed.size()), as_it_is ? work_of(options, input.size()) : 0});
    std::future<std::vector<std::uint8_t>> plain;
    if (as_it_is)
        plain = std::async(std::launch::async, [&] { return encode_unfiltered(input, telling(options, shares, 1)); });
    std::vector<std::uint8_t> packed = encode_unfiltered(transformed, telling(options, shares, 0));
    add_source_table(packed, input.size(), transformed.size());
    if (plain.valid()) {
        std::vector<std::uint8_t> as_is = plain.get();
        if (as_is.size() <= packed.size())
            return as_is;
    }
    return packed;
}

// The code regions of `input`, found at its start or, for joined files, at
// the start of each one (CompressOptions::member_starts). A 64-bit Arm
// executable that starts off a multiple of 4 is left as it is: its
// instructions do not sit on the words the transform takes.
std::vector<CodeRegion> regions_of(std::span<const std::uint8_t> input, const std::vector<std::uint64_t>& starts)
{
    if (starts.empty())
        return find_code_regions(input);
    std::vector<CodeRegion> regions;
    for (std::size_t k = 0; k < starts.size(); ++k) {
        const std::uint64_t begin = starts[k], end = k + 1 < starts.size() ? starts[k + 1] : input.size();
        if (begin > end || end > input.size())
            throw Error("member starts must increase and lie inside the input");
        if (begin == end)
            continue;
        for (CodeRegion r : find_code_regions(input.subspan(begin, end - begin))) {
            if (r.kind == CodeKind::kArm64 && begin % 4 != 0)
                continue;
            r.offset += begin;
            regions.push_back(r);
        }
    }
    return regions;
}

// The sensor regions of `input` (raw_filter.hpp), found like regions_of finds
// code: at its start or at the start of each joined file. A raw file cut off
// by the end of the input keeps only the regions that lie whole inside it.
std::vector<SensorRegion> sensor_regions_of(std::span<const std::uint8_t> input, const std::vector<std::uint64_t>& starts)
{
    if (starts.empty())
        return find_sensor_regions(input);
    std::vector<SensorRegion> regions;
    for (std::size_t k = 0; k < starts.size(); ++k) {
        const std::uint64_t begin = starts[k], end = k + 1 < starts.size() ? starts[k + 1] : input.size();
        if (begin > end || end > input.size())
            throw Error("member starts must increase and lie inside the input");
        for (SensorRegion r : find_sensor_regions(input.subspan(begin, end - begin))) {
            r.offset += begin;
            regions.push_back(r);
        }
    }
    return regions;
}

// Whether camera data hardly shrinks: 32 slices of 32 KB spread over its
// inside (the edges of such data, often borders of black, may shrink where
// the rest does not), coded with byte codes at the lowest level, keep 97 of
// every 100 bytes or more.
bool hardly_shrinks(std::span<const std::uint8_t> data)
{
    constexpr std::size_t kSlice = std::size_t{1} << 15, kSlices = 32;
    std::vector<std::uint8_t> sample;
    if (data.size() <= kSlice * kSlices) {
        sample.assign(data.begin(), data.end());
    } else {
        for (std::size_t k = 0; k < kSlices; ++k) {
            const std::size_t at = (data.size() - kSlice) * (2 * k + 1) / (2 * kSlices);
            sample.insert(sample.end(), data.begin() + static_cast<std::ptrdiff_t>(at),
                          data.begin() + static_cast<std::ptrdiff_t>(at + kSlice));
        }
    }
    CompressOptions fast;
    fast.level = kMinLevel;
    fast.byte_codes = true;
    return encode_unfiltered(sample, fast).size() * 100 >= sample.size() * 97;
}

// The time an input still has to unpack in, for the coding that unpacks no
// slower than xz (CompressOptions::xz_speed): nanoseconds as unpack_time.hpp
// estimates them, beyond what byte codes take for all of it. The coders that
// take more are used as far as it reaches and take their time off it.
// How much time there is takes work to estimate, so it is found out when a
// coder first asks. Copies go separate ways from the same start.
std::uint64_t packed_estimate(std::span<const std::uint8_t> input, std::size_t part = std::size_t{1} << 21);

class Pace {
public:
    Pace() = default;  // none: byte codes only
    // For `input`, with `before` left over by inputs unpacked before it.
    Pace(std::span<const std::uint8_t> input, std::int64_t before) : start_(std::make_shared<Start>()), before_(before) { start_->input = input; }

    std::int64_t left() const
    {
        if (!start_)
            return 0;
        known_packed();
        return start_->time + before_ - used_;
    }
    // The same for an input that byte codes are known to pack to `packed` bytes, if nobody asked before.
    std::int64_t left_for(std::uint64_t packed) const
    {
        if (!start_)
            return 0;
        return start_->known ? left() : time_beyond_byte_codes(start_->input, packed, allowed) + before_ - used_;
    }
    // Whether `input` is the input this pace is for, and whether the
    // estimate of what byte codes pack it to is made.
    bool is_for(std::span<const std::uint8_t> input) const
    {
        return start_ && input.data() == start_->input.data() && input.size() == start_->input.size();
    }
    bool estimated() const { return start_ && start_->known; }
    // That estimate, made now if it is not yet.
    std::uint64_t packed() const
    {
        if (!start_)
            return 0;
        known_packed();
        return start_->packed;
    }
    void take(std::int64_t time) { used_ += time; }
    // Whether `time` more fits; notes it when it does not.
    bool fits(std::int64_t time)
    {
        const bool does = time <= left();
        short_ = short_ || !does;
        return does;
    }
    void fell_short() { short_ = true; }
    // Whether a coder was left out because it did not fit.
    bool was_short() const { return short_; }
    // Whether inputs before this one left time over: some coders never fit
    // into the time of their own input.
    bool has_more() const { return before_ > 0; }
    // CompressOptions::raw_speed: sensor data is coded whatever time is left.
    bool raws = false;
    // CompressOptions::time_allowed: above 100, whole streams may be coded
    // by slower coders as far as the time reaches; and when that is the
    // word code, it is tried (`words`), with its recall of the words before
    // or, quicker to unpack, without (`recall`), and on short texts after
    // the primer too (`primer`); `mixed`: beside the coder of its tokens'
    // bytes, and `table`: with the table as a third coder too.
    std::uint32_t allowed = 100;
    bool words = false, recall = true, primer = true, mixed = false, table = false;
    bool slower = true;  // whether slower coders for whole streams may be chosen
    // CompressOptions::memory_allowed (0: no limit), and how much of it the
    // data that the stream being coded lies in takes while it is unpacked.
    std::uint64_t memory = 0, held = 0;
    // Whether the input is coded without a pace too, as encode_stream does where
    // nothing is limited: what takes long to code is then left to that coding.
    bool beside_another = false;
    // Whether the time is not limited, and whether the time this input
    // leaves over goes to nothing after it (CompressOptions::last_input, or
    // no spare_time). The ways with the table take more time than the same
    // ways without it, which other parts and inputs would have used: under a
    // limit on the time they are tried only for an input whose spare time
    // goes unused, coded whole.
    bool no_time_limit = false, spare_unused = false;
    // Set by encode_input where the word code it keeps is one of the table.
    bool table_kept = false;
    bool memory_fits(std::uint64_t bytes) const { return memory == 0 || (held <= memory && bytes <= memory - held); }
    // What is left of it for one coder; 0 when there is no limit, 1 when nothing is left.
    std::uint64_t memory_left() const { return memory == 0 ? 0 : held < memory ? memory - held : 1; }

private:
    struct Start {
        std::span<const std::uint8_t> input;
        std::once_flag once;
        std::int64_t time = 0;
        std::uint64_t packed = 0;
        std::atomic<bool> known{false};
    };
    void known_packed() const
    {
        std::call_once(start_->once, [&] {
            start_->packed = packed_estimate(start_->input);
            start_->time = time_beyond_byte_codes(start_->input, start_->packed, allowed);
            start_->known = true;
        });
    }
    static std::int64_t time_beyond_byte_codes(std::span<const std::uint8_t> input, std::uint64_t packed, std::uint32_t allowed);

    std::shared_ptr<Start> start_;
    std::int64_t before_ = 0, used_ = 0;
    bool short_ = false;
};

// While what lies inside data that unpacking holds whole is coded, the
// pace counts that data as memory taken (Pace::held).
class Holding {
public:
    Holding(Pace* pace, std::uint64_t bytes) : pace_(pace), before_(pace != nullptr ? pace->held : 0)
    {
        if (pace_ != nullptr)
            pace_->held = before_ + bytes;
    }
    ~Holding()
    {
        if (pace_ != nullptr)
            pace_->held = before_;
    }
    Holding(const Holding&) = delete;
    Holding& operator=(const Holding&) = delete;

private:
    Pace* pace_;
    std::uint64_t before_;
};

// Whether the bytes of `what` stand anywhere in `input`.
bool holds(std::span<const std::uint8_t> input, std::string_view what)
{
    return std::string_view(reinterpret_cast<const char*>(input.data()), input.size()).find(what) != std::string_view::npos;
}

// Whether a block of data looks random, as compressed data does: its bytes
// have an entropy of kLooksRandom 64ths of a bit or more, and so have their
// distances from the bytes 1 to 4, 6 and 8 before (a picture or sound may
// take all values alike, but its neighbours lie close), and they hold next
// to no repeats. A general coder hardly shrinks such data, and xz stores it
// as it is, for the most part.
bool looks_random(std::span<const std::uint8_t> block)
{
    constexpr std::uint64_t kLooksRandom = 509;
    if (sample_detail::byte_cost(block.data(), block.size()) < kLooksRandom)
        return false;
    for (const std::size_t back : {1u, 2u, 3u, 4u, 6u, 8u}) {
        std::array<std::uint32_t, 256> count{};
        for (std::size_t i = back; i < block.size(); ++i)
            ++count[static_cast<std::uint8_t>(block[i] - block[i - back])];
        if (sample_detail::entropy_of(count, block.size() - back) < kLooksRandom)
            return false;
    }
    return sample_detail::rough_size(block.data(), block.size()) * 64 >= block.size() * 63;
}

// The blocks of 64 KiB of `input` that look random, as runs of neighbouring
// ones, without those that touch a range of `taken` (in order).
std::vector<SampleRange> random_runs(std::span<const std::uint8_t> input, const std::vector<SampleRange>& taken = {})
{
    constexpr std::size_t kBlock = std::size_t{1} << 16;
    std::vector<SampleRange> runs;
    std::size_t next = 0;
    for (std::size_t at = 0; at + kBlock <= input.size(); at += kBlock) {
        while (next < taken.size() && taken[next].end <= at)
            ++next;
        if ((next < taken.size() && taken[next].begin < at + kBlock) || !looks_random(input.subspan(at, kBlock)))
            continue;
        if (!runs.empty() && runs.back().end == at)
            runs.back().end = at + kBlock;
        else
            runs.push_back({at, at + kBlock});
    }
    return runs;
}

// Work that unpacks on several cores: all of it, and its largest part that
// stays on one.
struct Load {
    std::int64_t all = 0, largest = 0;
    std::int64_t time() const { return unpack_time::spread(all, largest); }
    Load operator+(const Load& other) const { return {all + other.all, std::max(largest, other.largest)}; }
};

// What writing deflate data again takes, for the replay of its code and the
// bytes it decompresses into: the levels that search lazily are coded in
// pieces where there are many bytes.
Load replay_load(const deflate_detail::Replay& replay, std::uint64_t decoded)
{
    const std::int64_t each = unpack_time::kReplayed[std::min<std::size_t>(replay.level, 9)];
    const bool pieces = deflate_detail::ZlibReplay::starts_anywhere(replay) && decoded >= 2 * deflate_detail::kPieceBytes;
    return {static_cast<std::int64_t>(decoded) * each, static_cast<std::int64_t>(pieces ? 2 * deflate_detail::kPieceBytes : decoded) * each};
}

// Leaves the regions only whose coders fit into `pace`, those that are
// expected to save the most for their time first, and takes their time off it.
// Returns the memory that the coders of the regions left take while they
// unpack, side by side; the bytes around the regions unpack into a buffer
// of their own, which the memory that fits counts too.
std::uint64_t keep_in_pace(std::span<const std::uint8_t> input, std::vector<SensorRegion>& sensor, std::vector<JpegRegion>& jpegs, std::vector<PngRegion>& pngs, Pace& pace)
{
    struct Choice {
        int list = 0;
        std::size_t index = 0;
        Load load;
        std::int64_t saves = 0;
        std::int64_t gained = 0;  // the time of byte codes for its bytes
        std::uint64_t memory = 0;
        std::uint64_t bytes = 0;  // the size of the region
        std::int64_t time() const { return std::max<std::int64_t>(load.time() - gained, 0); }
    };
    std::vector<Choice> choices;
    for (std::size_t i = 0; i < sensor.size(); ++i) {
        const SensorRegion& r = sensor[i];
        if (r.stored != 0)
            continue;
        const std::int64_t samples = static_cast<std::int64_t>(std::uint64_t{r.layout.width} * r.layout.height);
        sensor[i].layout.quick = quick_takes(r.layout);
        const std::uint64_t band = sensor[i].layout.quick ? sensor_detail::kQuickBandSamples : sensor_detail::kBandSamples;
        const auto bands = static_cast<std::int64_t>(std::max<std::uint64_t>(static_cast<std::uint64_t>(samples) / band, 1));
        const std::int64_t all = samples * (sensor[i].layout.quick ? unpack_time::kQuickSample + unpack_time::kMosaicExtra : unpack_time::kSensorSample);
        // Data the camera compressed is compressed again on one core.
        const std::int64_t again = r.codec ? samples * unpack_time::kCameraSample[std::min<std::size_t>(static_cast<std::size_t>(r.codec->params.codec), 7)]
                                  : r.fuji ? samples * unpack_time::kCameraSample[0]
                                           : 0;
        // Camera data is written again from its samples, decoded whole.
        std::uint64_t memory = unpack_memory::sensor(r.size);
        if (r.codec) {
            const CodecParams& p = r.codec->params;
            const bool tiles = p.codec == SensorCodec::kLosslessJpeg && p.grid.piece_width * p.grid.piece_height < codec_detail::kBandedFrameSamples;
            memory = unpack_memory::camera_sensor(std::min<std::size_t>(static_cast<std::size_t>(p.codec), 7), tiles, p.grid.width * p.grid.height, r.size);
        } else if (r.fuji) {
            memory = unpack_memory::camera_sensor(0, false, std::uint64_t{r.fuji->header.rounded_width} * r.fuji->header.height, r.size);
        }
        choices.push_back({0, i, {all + again * unpack_time::kCores, all / bands + again}, static_cast<std::int64_t>(r.size / (r.fuji || r.codec ? 8 : 3)),
                           unpack_time::byte_codes(r.size / 4 * 3, r.size), memory, r.size});
    }
    for (std::size_t i = 0; i < jpegs.size(); ++i) {
        const std::int64_t all = static_cast<std::int64_t>(jpegs[i].size) * unpack_time::kJpegByte;
        choices.push_back({1, i, {all, std::min<std::int64_t>(all, unpack_time::kJpegByte << 21)}, static_cast<std::int64_t>(jpegs[i].size / 5),
                           unpack_time::byte_codes(jpegs[i].size, jpegs[i].size),
                           unpack_memory::jpeg(jpeg_blocks(input.subspan(static_cast<std::size_t>(jpegs[i].offset), static_cast<std::size_t>(jpegs[i].size))), jpegs[i].size),
                           jpegs[i].size});
    }
    for (std::size_t i = 0; i < pngs.size(); ++i) {
        const PngRegion& g = pngs[i];
        png_detail::Png png;
        png.width = g.header.width;
        png.height = g.header.height;
        png.depth = g.header.depth;
        png.colour = g.header.colour;
        if (!png_detail::set_layout(png) || g.size < 10)
            continue;
        // The level its zlib header names; the last of each group.
        constexpr std::array<std::uint8_t, 4> kLevel = {1, 5, 6, 9};
        deflate_detail::Replay replay;
        replay.level = kLevel[static_cast<std::size_t>(input[static_cast<std::size_t>(g.offset) + 9] >> 6)];
        const std::uint64_t raw = std::uint64_t{png.height} * (png.row_bytes + 1);
        const auto samples = static_cast<std::int64_t>(std::uint64_t{png.width} * png.height * png.channels);
        const auto bands = static_cast<std::int64_t>(image_detail::band_starts({png.width, png.height, png.channels, png.depth}, true).size());
        const Load pixels{samples * unpack_time::kQuickSample, samples * unpack_time::kQuickSample / bands};
        const std::int64_t time = pixels.time() + replay_load(replay, raw).time() + static_cast<std::int64_t>(raw) * unpack_time::kPngByte;
        choices.push_back({2, i, {time * unpack_time::kCores, time}, static_cast<std::int64_t>(g.size / 3), 0, unpack_memory::png(raw), g.size});
    }
    std::stable_sort(choices.begin(), choices.end(), [](const Choice& a, const Choice& b) { return a.saves / 16 * (b.time() / 1024 + 1) > b.saves / 16 * (a.time() / 1024 + 1); });
    std::array<std::vector<char>, 3> kept{std::vector<char>(sensor.size(), 0), std::vector<char>(jpegs.size(), 0), std::vector<char>(pngs.size(), 0)};
    // The images may unpack side by side: their memory adds up.
    Load load;
    std::int64_t gained = 0;
    std::uint64_t memory = 0, bytes = 0;
    for (const Choice& c : choices)
        if (pace.memory_fits(unpack_memory::byte_codes_with(input.size() - bytes - c.bytes) + memory + c.memory) &&
            ((c.list == 0 && pace.raws) || pace.fits((load + c.load).time() - gained - c.gained))) {
            load = load + c.load;
            gained += c.gained;
            memory += c.memory;
            bytes += c.bytes;
            kept[static_cast<std::size_t>(c.list)][c.index] = 1;
        }
    pace.take(load.time() - gained);
    const auto leave = [](auto& list, const std::vector<char>& keep) {
        std::size_t to = 0;
        for (std::size_t i = 0; i < list.size(); ++i)
            if (keep[i])
                list[to++] = list[i];
        list.resize(to);
    };
    leave(sensor, kept[0]);
    leave(jpegs, kept[1]);
    leave(pngs, kept[2]);
    return memory;
}

// The code of a sensor region's samples, or nothing when its model does not
// take the region or its code does not save enough (see encode_photo); a
// codec's region is cut to where its data ends. The networks code every
// region the quick picture coder does not take, but where the unpacking time
// is held to a limit (`paced`):
// they take several times as long per sample as the unpacking time allows
// for.
std::vector<std::uint8_t> code_sensor(SensorRegion& r, std::span<const std::uint8_t> data, bool paced)
{
    std::vector<std::uint8_t> code;
    r.layout.networks = !r.layout.quick && !paced;
    if (r.codec) {
        std::vector<std::uint16_t> samples;
        if (!codec_samples(data, *r.codec, samples))
            return {};
        // The region ends where its last piece's data does; what follows
        // is coded with the rest of the file.
        std::vector<std::uint8_t>& tail = r.codec->params.tails.back();
        r.size -= tail.size();
        tail.clear();
        align_layout(samples, r.layout);
        code = encode_samples(std::move(samples), r.layout);
        // The parameters (heads, tails, blocks kept) count too.
        std::vector<std::uint8_t> params;
        write_codec_params(params, r.codec->params);
        const std::uint64_t keep = r.codec->params.codec == SensorCodec::kPacked ? r.size / 16 : r.size / 128;
        if (code.size() + params.size() >= r.size - keep)
            return {};
    } else if (r.fuji) {
        std::vector<std::uint16_t> samples;
        if (!fuji_samples(data, *r.fuji, samples, r.layout.width))
            return {};
        align_layout(samples, r.layout);
        code = encode_samples(std::move(samples), r.layout);
        if (code.size() >= r.size - r.size / 128)
            return {};
    } else {
        align_layout(data, r.layout);
        code = encode_sensor(data, r.layout);
        if (code.size() >= r.size - r.size / 16)
            return {};
    }
    return code;
}

// A raw photograph (raw_filter.hpp) or another file with JPEG images in it:
// the sensor data of each sensor region is coded by sensor_coding.hpp, each
// JPEG image by jpeg_coding.hpp, the rest of the file as usual. A region whose
// code would not save a sixteenth of its bytes stays in the rest; for
// Fujifilm's compressed data, which the rest's coding hardly shrinks, a 128th.
// So does compressed data whose samples do not encode back into exactly its
// bytes, and a JPEG image whose coefficients do not. Packed data, like plain
// samples, must save a sixteenth; data a camera compressed otherwise (lossless
// JPEG), like Fujifilm's, a 128th. Camera data no model takes (a region the
// finder marks stored, or one whose model fails) of 1 MB or more that hardly
// shrinks, and Canon's CR3 data, is kept as it is, so that coding the rest
// does not spend time on it.
std::vector<std::uint8_t> encode_photo(std::span<const std::uint8_t> input, const std::vector<SensorRegion>& found,
                                       const std::vector<JpegRegion>& jpegs, const std::vector<PngRegion>& pngs, const CompressOptions& options,
                                       bool quick = false)
{
    struct Coded {
        CodeRegion region;
        std::size_t sensor;  // index in `regions`, for a sensor region
        std::vector<std::uint8_t> code;
    };
    // The regions are coded side by side, the largest first: sensor regions
    // first in `order` (index i), then JPEG regions (index found.size() + j),
    // then PNG files (after those).
    std::vector<SensorRegion> regions(found.begin(), found.end());
    std::vector<std::vector<std::uint8_t>> codes(found.size() + jpegs.size() + pngs.size());
    const std::size_t first_png = found.size() + jpegs.size();
    std::vector<char> stored(found.size(), 0);
    std::vector<std::size_t> order;
    for (std::size_t i = 0; i < codes.size(); ++i)
        order.push_back(i);
    const auto size_of = [&](std::size_t i) {
        return i < found.size() ? found[i].size : i < first_png ? jpegs[i - found.size()].size : pngs[i - first_png].size;
    };
    std::stable_sort(order.begin(), order.end(), [&](std::size_t a, std::size_t b) { return size_of(a) > size_of(b); });
    // Told of each region once it is coded, and of the rest of the input.
    std::vector<std::int64_t> work{static_cast<std::int64_t>(input.size())};
    for (std::size_t i = 0; i < codes.size(); ++i) {
        work.push_back(static_cast<std::int64_t>(size_of(i)));
        work[0] = std::max<std::int64_t>(work[0] - work.back(), 0);
    }
    const ProgressShares shares(options.progress, std::move(work));
    if (!order.empty())
        sensor_detail::for_each_band(order.size(), [&](std::size_t n) {
            const std::size_t i = order[n];
            struct Told {
                const ProgressShares& shares;
                std::size_t part;
                ~Told() { shares.finish(part); }
            };
            const Told told{shares, 1 + i};
            if (i >= first_png) {
                const PngRegion& g = pngs[i - first_png];
                std::vector<std::uint8_t> code;
                try {
                    code = encode_png(input.subspan(static_cast<std::size_t>(g.offset), static_cast<std::size_t>(g.size)), g.header, quick);
                } catch (const std::bad_alloc&) {
                    code.clear();
                }
                if (!code.empty() && code.size() < g.size - g.size / 32)
                    codes[i] = std::move(code);
                return;
            }
            if (i >= found.size()) {
                const JpegRegion& j = jpegs[i - found.size()];
                std::vector<std::uint8_t> code =
                    encode_jpeg(input.subspan(static_cast<std::size_t>(j.offset), static_cast<std::size_t>(j.size)));
                if (!code.empty() && code.size() < j.size - j.size / 16)
                    codes[i] = std::move(code);
                return;
            }
            SensorRegion& r = regions[i];
            const std::uint64_t full = r.size;
            const std::span<const std::uint8_t> data =
                input.subspan(static_cast<std::size_t>(r.offset), static_cast<std::size_t>(r.size));
            std::vector<std::uint8_t> code = r.stored != 0 ? std::vector<std::uint8_t>{} : code_sensor(r, data, quick);
            if (code.empty()) {
                r.size = full;
                if (r.stored == 3 || (full >= raw_detail::kMinStoredBytes && (r.stored == 2 || hardly_shrinks(data)))) {
                    code.assign(data.begin(), data.end());
                    stored[i] = 1;
                }
            }
            codes[i] = std::move(code);
        });
    std::vector<Coded> coded;
    for (std::size_t i = 0; i < codes.size(); ++i) {
        if (codes[i].empty())
            continue;
        if (i < found.size())
            coded.push_back({{regions[i].offset, regions[i].size, stored[i] != 0 ? CodeKind::kStored : CodeKind::kSensor}, i,
                             std::move(codes[i])});
        else if (i < first_png)
            coded.push_back({{jpegs[i - found.size()].offset, jpegs[i - found.size()].size, CodeKind::kJpeg}, 0, std::move(codes[i])});
        else
            coded.push_back({{pngs[i - first_png].offset, pngs[i - first_png].size, CodeKind::kPng}, 0, std::move(codes[i])});
    }
    if (coded.empty())
        return {};
    std::sort(coded.begin(), coded.end(), [](const Coded& a, const Coded& b) { return a.region.offset < b.region.offset; });
    std::vector<CodeRegion> table_regions;
    for (const Coded& c : coded)
        table_regions.push_back(c.region);
    std::vector<std::uint8_t> packed = encode_unfiltered(split_regions(input, table_regions), telling(options, shares, 0));
    if (packed.empty())  // the regions are the whole input
        packed.push_back(options.context_model ? kModelled : kByteCodes);
    std::vector<std::uint8_t> table;
    write_code_regions(table, table_regions);
    for (const Coded& c : coded) {
        if (c.region.kind == CodeKind::kJpeg || c.region.kind == CodeKind::kStored || c.region.kind == CodeKind::kPng) {
            write_varint(table, c.code.size());
            table.insert(table.end(), c.code.begin(), c.code.end());
            continue;
        }
        const SensorLayout& l = regions[c.sensor].layout;
        const std::optional<FujiData>& fuji = regions[c.sensor].fuji;
        const std::optional<CodecSource>& codec = regions[c.sensor].codec;
        write_varint(table, l.width);
        table.push_back(static_cast<std::uint8_t>((l.big_endian ? kSensorBigEndian : 0) |
                                                  (l.pattern ? kSensorPattern : l.green_diagonal ? kSensorGreenDiagonal : 0) |
                                                  (fuji ? kSensorFuji : 0) | (codec ? kSensorCodec : 0) |
                                                  (l.quick ? kSensorQuick : 0) | (l.networks ? kSensorNetworks : 0)));
        if (l.pattern) {
            table.push_back(static_cast<std::uint8_t>(l.period));
            table.insert(table.end(), l.colours.begin(), l.colours.begin() + l.period * l.period);
        }
        if (codec) {
            std::vector<std::uint8_t> params;
            write_codec_params(params, codec->params);
            table.push_back(static_cast<std::uint8_t>(codec->params.codec));
            write_varint(table, params.size());
            table.insert(table.end(), params.begin(), params.end());
        }
        if (fuji) {
            const std::vector<std::uint8_t> header = fuji_header_bytes(fuji->header);
            table.insert(table.end(), header.begin(), header.end());
            table.insert(table.end(), fuji->colours.begin(), fuji->colours.begin() + static_cast<std::ptrdiff_t>(fuji->colour_count()));
        }
        write_varint(table, c.code.size());
        table.insert(table.end(), c.code.begin(), c.code.end());
    }
    packed[0] |= kCodeRegions;
    packed.insert(packed.begin() + 1, table.begin(), table.end());
    return packed;
}

std::vector<std::uint8_t> encode_input(std::span<const std::uint8_t> input, const CompressOptions& options, bool both_ways, Pace* pace,
                                       bool words);

// The sizes of the texts that are coded as words after the primer too
// (word_coding.hpp, kPrimedVersion): shorter ones save too few bytes for the
// time the primer takes, and longer ones learn more from classes of their own.
constexpr std::size_t kMinPrimedText = 512, kMaxPrimedText = std::size_t{8} << 20;
// Up to this size a text is coded with and without the primer at the same
// time where the coder of the tokens' bytes takes part too, which needs the
// most memory; longer ones first the one way, then the other.
constexpr std::size_t kPrimedBeside = std::size_t{2} << 20;
// Under a pace, a text longer than this that is only a part of its input is
// coded after the primer where that takes no more than this share of the time
// left: such a text gains little, and the other parts need the time too.
constexpr std::size_t kMaxPrimedPart = std::size_t{2} << 20;
constexpr std::int64_t kPrimedPartShare = 64;

// With time over in `pace` (CompressOptions::time_allowed), the stream of
// `input` coded by the slowest coder for whole streams whose unpacking fits
// into it: for text, the word code beside the context models at the highest
// level, else the context models, else token cells; for other data the
// context models. Each is far slower to unpack than byte codes and nearly
// always packs smaller, the slower the smaller. Nothing when none fits.
std::optional<std::vector<std::uint8_t>> encode_slower(std::span<const std::uint8_t> input, const CompressOptions& options, bool both_ways,
                                                       Pace& pace)
{
    // Inputs below kMinSlower bytes gain too little from any but the primer.
    constexpr std::uint64_t kMinSlower = 4096;
    const std::uint64_t n = input.size();
    if (n < kMinPrimedText)
        return std::nullopt;
    const bool text = looks_like_text(input);
    if (n < kMinSlower && !text)
        return std::nullopt;
    // Each with the least memory it may take: the word code at its smallest
    // scale, token cells with their smallest tables.
    struct Way {
        std::int64_t time;
        bool models, tokens, words;
        std::uint64_t memory;
        bool recall = false, primer = false, mixed = false, table = false;
    };
    const auto ways_for = [&](std::uint64_t packed) {
        std::vector<Way> ways;
        // The word code after the primer, whose time is the same for a text of
        // any size; where that does not fit, without it; and then without the
        // recall of the words before: unpacked in about three quarters of the time.
        // Before all of them, beside the coder of the tokens' bytes: in four to
        // five times the time of the word code alone; and before each of
        // those two, with the table too, which asks the list of words also
        // without the primer, where the time it adds is time nothing else
        // would use (Pace::spare_unused).
        constexpr std::int64_t primer_time = unpack_time::kPrimer + unpack_time::kWordList;
        const bool time_for_primer = n <= kMaxPrimedPart || pace.is_for(input) || primer_time <= pace.left() / kPrimedPartShare;
        const bool short_text = text && n >= kMinPrimedText && n <= kMaxPrimedText && time_for_primer, mixed = !pace.beside_another;
        const auto mixed_time = static_cast<std::int64_t>(n) * unpack_time::kMixedWordByte;
        const auto table_time = unpack_time::kWordTable + static_cast<std::int64_t>(n) * unpack_time::kTableWordByte;
        const bool table = pace.no_time_limit || (pace.spare_unused && pace.is_for(input));
        const bool numbers = text && mixed && word_detail::has_numbers(input);
        const auto word_memory = [&](std::uint8_t version, bool primed) {
            const bool two_coders = version == word_detail::kMixedVersion || version == word_detail::kTableVersion;
            return word_detail::unpack_memory(n, 2 * n, word_detail::kMinScale, version, primed, true, two_coders && numbers);
        };
        if (short_text && mixed) {
            const std::int64_t primed_time = mixed_time + unpack_time::kPrimer * 7 / 2 + unpack_time::kWordList;
            if (table)
                ways.push_back({primed_time + table_time, true, false, true, word_memory(word_detail::kTableVersion, true), true, true, true, true});
            ways.push_back({primed_time, true, false, true, word_memory(word_detail::kMixedVersion, true), true, true, true});
        }
        if (text && mixed && n >= (std::uint64_t{1} << 14) && n <= kMaxWordInput) {
            if (table)
                ways.push_back({mixed_time + unpack_time::kWordList + table_time, true, false, true, word_memory(word_detail::kTableVersion, false), true, false, true, true});
            ways.push_back({mixed_time, true, false, true, word_memory(word_detail::kMixedVersion, false), true, false, true});
        }
        if (short_text)
            ways.push_back({unpack_time::word_code(n, true) + primer_time, true, false, true, word_memory(word_detail::kPrimedVersion, true), true, true});
        if (n < kMinSlower)
            return ways;
        if (text && n >= (std::uint64_t{1} << 14) && n <= kMaxWordInput)
            for (const bool recall : {true, false})
                ways.push_back({unpack_time::word_code(n, recall), true, false, true, word_memory(word_detail::kWordModelVersion, false), recall});
        ways.push_back({unpack_time::context_models(packed), true, false, false, unpack_memory::context_models(n)});
        if (text && n >= (std::uint64_t{1} << 18))
            ways.push_back({unpack_time::token_cells(packed, n), false, true, false, unpack_memory::token_cells(kFastTokenContexts, kMinSlotBits, kMinWindowBits, n)});
        return ways;
    };
    const auto fits = [&](const Way& w, std::int64_t own) { return w.time - own <= pace.left() && pace.memory_fits(w.memory); };
    // Where the pace has no estimate of its input yet, which takes long to
    // make, one from small parts tells first whether any way may fit, with
    // half as much again of room: most inputs stop here.
    if (pace.is_for(input) && !pace.estimated()) {
        const std::uint64_t quick = packed_estimate(input, std::size_t{1} << 16);
        std::int64_t least = INT64_MAX;
        for (const Way& w : ways_for(quick))
            if (pace.memory_fits(w.memory))
                least = std::min(least, w.time - unpack_time::byte_codes(quick, n));
        if (least == INT64_MAX || least * 2 > pace.left_for(quick) * 3)
            return std::nullopt;
    }
    // The pace's own estimate when this is its whole input; for what is left
    // of it after other coders took their parts, one from parts of a quarter
    // of the usual size.
    const std::uint64_t packed = pace.is_for(input) ? pace.packed() : packed_estimate(input, std::size_t{1} << 19);
    const std::int64_t own = unpack_time::byte_codes(packed, n);
    const std::vector<Way> ways = ways_for(packed);
    // A way that does not fit is no reason to code PDF or ZIP data a second
    // time (Pace::was_short): the coders it would free time from save more.
    std::size_t chosen = 0;
    while (chosen < ways.size() && !fits(ways[chosen], own))
        ++chosen;
    if (chosen == ways.size())
        return std::nullopt;
    // The way beside it is the next one that fits the memory; it is quicker
    // as a rule, and as for its time the smaller output decides.
    std::size_t next = chosen + 1;
    while (next < ways.size() && !pace.memory_fits(ways[next].memory))
        ++next;
    // The slower ways nearly always pack smaller, but not always: byte codes
    // beat the context models on some tables of records, token cells beat
    // them on some text. So the next quicker way that fits, or else byte
    // codes, is coded beside the chosen one, and the smaller kept; the time
    // of the other is given back. The word code is compared with the
    // context models where it is made.
    const auto code = [&](const Way* w, Pace& own_pace, const ProgressShares& shares, std::size_t part) {
        CompressOptions slower = telling(options, shares, part);
        if (w != nullptr) {
            slower.byte_codes = false;
            slower.context_model = w->models;
            slower.token_cells = w->tokens;
            if (w->words)
                slower.level = kMaxLevel;
        }
        own_pace.words = w != nullptr && w->words;
        own_pace.recall = w != nullptr && w->recall;
        own_pace.primer = w != nullptr && w->primer;
        own_pace.mixed = w != nullptr && w->mixed;
        own_pace.table = w != nullptr && w->table;
        own_pace.slower = false;
        std::vector<std::uint8_t> out = encode_input(input, slower, both_ways, &own_pace, true);
        own_pace.words = false;
        own_pace.recall = true;
        own_pace.primer = true;
        own_pace.mixed = false;
        own_pace.table = false;
        own_pace.slower = true;
        return out;
    };
    const Way& way = ways[chosen];
    const Way* other = next < ways.size() && !way.words ? &ways[next] : nullptr;
    // A way with the table stands right before the same way without it, and
    // is charged that way's time; what the table adds, only where its code
    // is kept. So where it is not, the pace goes on as without the table.
    const std::int64_t added = way.table ? way.time - ways[chosen + 1].time : 0;
    Pace main_pace = pace, other_pace = pace;
    main_pace.take(way.time - added - own);
    if (other != nullptr)
        other_pace.take(other->time - own);
    const ProgressShares shares(options.progress, {way.models ? 1100 : 300, way.words ? 0 : other != nullptr && other->models ? 1100 : 300});
    std::future<std::vector<std::uint8_t>> rival;
    if (!way.words)
        rival = std::async(std::launch::async, [&] { return code(other, other_pace, shares, 1); });
    std::vector<std::uint8_t> out = code(&way, main_pace, shares, 0);
    if (main_pace.table_kept) {
        main_pace.take(added);
        main_pace.table_kept = false;
    }
    if (rival.valid()) {
        std::vector<std::uint8_t> smaller = rival.get();
        if (smaller.size() < out.size()) {
            pace = other_pace;
            return smaller;
        }
    }
    pace = main_pace;
    return out;
}

// The packed stream of `input`, as encode_stream makes it once the zlib
// streams of PDF documents are decompressed. With `both_ways`, text is coded
// both ways at every level, as at the highest. With `pace`, here and in the
// functions below, byte codes are asked for, and other coders take part as
// far as it reaches.
//
// At the highest level of the context models, text is also coded as words
// whose classes the encoder chooses (word_coding.hpp), on a thread of its
// own, and the smaller stream is kept; `words` false leaves that out.
std::vector<std::uint8_t> encode_input(std::span<const std::uint8_t> input, const CompressOptions& options, bool both_ways = false, Pace* pace = nullptr,
                                       bool words = true)
{
    // Shorter texts gain little from the word code by itself.
    // Texts larger than kUnscaledInput are coded as words after the context
    // models rather than beside them, so that the two never hold their
    // memory at the same time.
    constexpr std::size_t kMinWords = std::size_t{1} << 14;
    // The word code is made alone for texts of this many bytes or more of
    // which this many thousandths repeat (repeated_quads).
    constexpr std::size_t kWordsAloneInput = std::size_t{1} << 20;
    constexpr std::uint32_t kWordsAloneRepeats = 850;
    if (pace != nullptr && pace->allowed > 100 && pace->slower && options.byte_codes && !options.context_model && !options.token_cells)
        if (std::optional<std::vector<std::uint8_t>> slower = encode_slower(input, options, both_ways, *pace))
            return std::move(*slower);
    // Coded as words by itself, and after the primer.
    const bool alone = input.size() >= kMinWords && input.size() <= kMaxWordInput;
    const bool primed = input.size() >= kMinPrimedText && input.size() <= kMaxPrimedText && (pace == nullptr || pace->primer);
    if (words && (pace == nullptr || pace->words) && options.context_model && !options.token_cells && !options.byte_codes && options.level == kMaxLevel &&
        (alone || primed) && looks_like_text(input)) {
        const bool beside = input.size() <= kUnscaledInput;
        // Without a limit on the time or the memory (no pace), the separators
        // recall theirs too: 0.08% smaller again, in about a third more time.
        const bool slowest = pace == nullptr && options.time_allowed == kNoTimeLimit;
        // There, and under a pace with the time for it, the coder of the
        // tokens' bytes takes part: 2% (novels) to 10% (source text) smaller, in
        // four to six times the time; and the table too, where it makes the
        // code smaller (word_code below).
        const bool mixed = slowest || (pace != nullptr && pace->mixed);
        const bool table = mixed && (slowest || pace->table);
        // Under a pace whose time the recall does not fit: the word code without it.
        const std::uint8_t version = mixed ? word_detail::kMixedVersion : pace != nullptr && !pace->recall ? word_detail::kFifthVersion : std::uint8_t{0};
        // Under a memory limit, the word code takes tables that fit, and the
        // context models are its rival only where they fit too; else byte codes.
        const auto memory = pace != nullptr ? static_cast<std::size_t>(pace->memory_left()) : std::size_t{0};
        CompressOptions rival = options;
        if (pace != nullptr && !pace->memory_fits(unpack_memory::context_models(input.size()))) {
            rival.context_model = false;
            rival.byte_codes = true;
        }
        const auto as_stream = [&](const std::vector<std::uint8_t>& code) {
            std::vector<std::uint8_t> out{static_cast<std::uint8_t>(kByteCodes | kCodeRegions)};
            write_code_regions(out, {CodeRegion{0, input.size(), CodeKind::kWords}});
            out.insert(out.end(), code.begin(), code.end());
            return out;
        };
        // A pace notes whether the word code kept is one of the table, whose
        // time encode_slower charges only then.
        const auto note_kept = [&](const std::vector<std::uint8_t>& code) {
            if (pace != nullptr && code[0] == word_detail::kTableVersion)
                pace->table_kept = true;
        };
        const bool by_itself = input.size() >= kWordsAloneInput && repeated_quads(input) >= kWordsAloneRepeats;
        const auto size = static_cast<std::int64_t>(input.size());
        const std::int64_t word_work = size * (mixed ? kMixedWordWork : kWordWork);
        const ProgressShares told(options.progress, {word_work, by_itself ? 0 : work_of(rival, input.size())});
        const ProgressShares told_words(told[0], {alone ? 1 : 0, primed ? 1 : 0});
        // The word code of a version, after the primer or not.
        const auto words_of = [&](std::uint8_t of, bool after, std::vector<std::uint8_t>* without_table = nullptr) {
            return encode_words(input, kScaleBySize, of, memory, slowest, after, true, true, without_table, told_words[after ? 1 : 0], slowest, slowest && options.text_memory);
        };
        // The word code, the smaller of the two for a text that is coded both
        // ways; empty when no tables are small enough.
        const auto plain_code = [&] {
            std::future<std::vector<std::uint8_t>> after_primer;
            if (primed)
                after_primer = std::async(!mixed || input.size() <= kPrimedBeside ? std::launch::async : std::launch::deferred, [&] {
                    return words_of(mixed ? word_detail::kMixedVersion : word_detail::kPrimedVersion, true);
                });
            std::vector<std::uint8_t> code;
            if (alone)
                code = words_of(version, false);
            if (primed)
                if (std::vector<std::uint8_t> other = after_primer.get(); !other.empty() && (code.empty() || other.size() < code.size()))
                    return other;
            return code;
        };
        // With the table: each way is coded with it, which writes the code
        // without it in the same pass. After the primer that is the code the
        // way has without the table, byte for byte; without the primer the
        // pass asks the list of words, which a code without the table does
        // not, so that code is made apart unless the table's code is clearly
        // the smallest: smaller than the code after the primer without the
        // table, and by 1/256 at least than the pass's own code without the
        // table, which is near the code it stands for (the list of words
        // makes English 1.4% to 4.4% smaller). Under a limit on the memory
        // the pass writes no code without the table where the table's memory
        // lowered its scale (WordOptions::without_table); that code is then
        // made apart too. Where no code of the table is smaller, the code is
        // the one the plain way chooses, byte for byte.
        const auto table_code = [&] {
            using Code = std::vector<std::uint8_t>;
            const auto with_table = [&](bool after, Code& without) {
                Code code = words_of(word_detail::kTableVersion, after, &without);
                if (code.empty() || (code[0] != word_detail::kTableVersion && code[0] != word_detail::kReadTableVersion && code[0] != word_detail::kMemoryTableVersion))
                    code.clear();
                return code;
            };
            Code np_table, np_without, p_table, p_without;
            std::future<void> after_primer;
            if (primed)
                after_primer = std::async(input.size() <= kPrimedBeside ? std::launch::async : std::launch::deferred, [&] {
                    p_table = with_table(true, p_without);
                    if (p_without.empty())
                        p_without = words_of(word_detail::kMixedVersion, true);
                });
            if (alone)
                np_table = with_table(false, np_without);
            if (primed)
                after_primer.get();
            const Code* best = nullptr;  // the smaller code of the table
            for (const Code* c : {&np_table, &p_table})
                if (!c->empty() && (best == nullptr || c->size() < best->size()))
                    best = c;
            const bool clearly = best != nullptr && !np_table.empty() && !np_without.empty() && (p_without.empty() || best->size() < p_without.size()) &&
                                 best->size() * 256 <= np_without.size() * 255;
            if (alone && clearly)
                return *best;
            Code code;
            if (alone)
                code = words_of(version, false);
            if (!p_without.empty() && (code.empty() || p_without.size() < code.size()))
                code = std::move(p_without);
            if (best != nullptr && (code.empty() || best->size() < code.size()))
                return *best;
            return code;
        };
        const auto word_code = [&] {
            std::vector<std::uint8_t> code = table ? table_code() : plain_code();
            told.finish(0);
            return code;
        };
        // Where most of a long text comes again, the word code packs it
        // smaller than the context models by far (5% to 55% on text of every
        // kind measured, where 85% or more of its positions repeat 4 bytes
        // seen before), and the context models, which take longer, are not
        // coded beside it. Below that they are its rival: on numbers that
        // are new each time and on records with binary fields the two come
        // close. They are its rival on short texts too, which take little
        // time either way: copies of a text the context models win repeat
        // most of their positions as well.
        if (by_itself) {
            std::vector<std::uint8_t> code;
            try {
                code = word_code();
            } catch (const std::bad_alloc&) {
                code.clear();
            }
            if (!code.empty()) {
                note_kept(code);
                return as_stream(code);
            }
            return encode_input(input, rival, both_ways, pace, false);  // no tables small enough, or no memory for them
        }
        std::future<std::vector<std::uint8_t>> as_words;
        if (beside)
            as_words = std::async(std::launch::async, word_code);
        std::vector<std::uint8_t> other = encode_input(input, telling(rival, told, 1), both_ways, pace, false);
        std::vector<std::uint8_t> code;
        try {
            code = beside ? as_words.get() : word_code();
        } catch (const std::bad_alloc&) {
            return other;  // no memory for the word code: the stream already made
        }
        if (code.empty())
            return other;  // no tables small enough
        // The word code unpacks about four times as slowly: it is kept only
        // where it is a fiftieth smaller at least, not for a near tie, as on
        // a database whose records hold some text.
        std::vector<std::uint8_t> out = as_stream(code);
        if (out.size() >= other.size() - other.size() / 50)
            return other;
        note_kept(code);
        return out;
    }
    if (options.token_cells) {
        // Token cells are for text that is long enough for its tokens to
        // come again, which the models need before they beat byte codes;
        // anything else is coded with byte codes. The highest level codes
        // text of any length both ways at once and keeps the smaller. Lower
        // levels do the same for XML documents: byte codes take them
        // transformed (xml_filter.hpp), token cells as plain text, and which
        // packs smaller depends on how much of the document is attributes;
        // for PDF documents whose pages are text as they stand, which place
        // words in pieces; for input that is text only in part or whose
        // words seldom come again, like a database of records with text
        // fields; and for the decompressed members of ZIP and gzip files
        // (with `both_ways`), where XML, text and other data mix.
        constexpr std::size_t kMinTokenInput = std::size_t{1} << 18, kMinComparedInput = std::size_t{1} << 12;
        CompressOptions other = options;
        other.token_cells = false;
        other.context_model = false;
        other.byte_codes = true;
        const bool usable = options.level >= kMinLevel && options.level <= kMaxLevel && input.size() <= kMaxInputSize;
        if (usable && input.size() >= (options.level == kMaxLevel ? kMinComparedInput : kMinTokenInput) && looks_like_text(input)) {
            // Source text is tokenized with its indents transformed.
            const std::vector<std::uint8_t> transformed = transform_source_if_paying(input);
            const std::span<const std::uint8_t> text = transformed.empty() ? input : std::span<const std::uint8_t>(transformed);
            TokenLimits limits = token_limits(text.size(), options.level);
            // Under a memory limit, fewer slots and a shorter window, as far as they must.
            if (pace != nullptr && pace->memory != 0) {
                const std::uint64_t source = transformed.empty() ? 0 : text.size();
                const auto memory = [&] { return unpack_memory::token_cells(limits.contexts, limits.slot_bits, limits.window_bits, text.size()) + source; };
                while (!pace->memory_fits(memory()) && limits.slot_bits > kMinSlotBits)
                    --limits.slot_bits;
                while (!pace->memory_fits(memory()) && limits.window_bits > kMinWindowBits)
                    --limits.window_bits;
                if (!pace->memory_fits(memory()))
                    return encode_input(input, other, false, pace);
            }
            const Tokens tokens = tokenize(text, (std::uint32_t{1} << limits.vocabulary_bits) - 1);
            if (tokens.new_bytes * 2 <= text.size()) {
                std::future<std::vector<std::uint8_t>> rival;
                const bool mixed = tokens.new_bytes * 6 > text.size() || text_bytes(input) < input.size() / 20 * 19;
                const bool pdf = input[0] == '%' && input[1] == 'P' && input[2] == 'D' && input[3] == 'F' && input[4] == '-';
                Pace rival_pace = pace != nullptr ? *pace : Pace{};
                const bool beside = options.level == kMaxLevel || both_ways || mixed || pdf || looks_like_xml(input);
                const ProgressShares shares(options.progress, {work_of(options, text.size()), beside ? work_of(other, input.size()) : 0});
                if (beside)
                    rival = std::async(std::launch::async,
                                       [&] { return encode_input(input, telling(other, shares, 1), false, pace != nullptr ? &rival_pace : nullptr); });
                std::vector<std::uint8_t> packed = code_tokens(text, tokens, options.level, limits, shares[0]);
                if (!transformed.empty())
                    add_source_table(packed, input.size(), transformed.size());
                if (rival.valid()) {
                    std::vector<std::uint8_t> coded = rival.get();
                    if (coded.size() < packed.size())
                        return coded;
                }
                return packed;
            }
        }
        return encode_input(input, other, false, pace);
    }
    // Streams with context models or byte codes carry the machine code of an
    // executable transformed (code_filter.hpp); classic streams stay readable
    // by FLZ 1.0.
    if (options.context_model || options.byte_codes) {
        // Raw photographs and other files with JPEG images (their previews,
        // say) in them: the sensor data and the images coded by models of
        // their own. Executables keep their own coding, images or not. In
        // joined files, raw photographs and executables are looked for at the
        // start of each one, JPEG images anywhere.
        std::vector<CodeRegion> regions = regions_of(input, options.member_starts);
        {
            std::vector<SensorRegion> sensor = sensor_regions_of(input, options.member_starts);
            std::vector<PngRegion> png_taken;
            for (const SensorRegion& r : sensor)
                png_taken.push_back({r.offset, r.size});
            std::vector<PngRegion> pngs = find_png_regions(input, png_taken);
            // JPEG images outside the sensor data and the PNG image data, in order.
            std::vector<JpegRegion> taken;
            for (const PngRegion& r : png_taken)
                taken.push_back({r.offset, r.size});
            for (const PngRegion& r : pngs)
                taken.push_back({r.offset, r.size});
            std::sort(taken.begin(), taken.end(), [](const JpegRegion& a, const JpegRegion& b) { return a.offset < b.offset; });
            std::vector<JpegRegion> jpegs = find_jpeg_regions(input, taken);
            CompressOptions around = options;
            if (pace != nullptr) {
                if (!regions.empty() && sensor.empty()) {
                    jpegs.clear();
                    pngs.clear();
                }
                const std::uint64_t pictures = keep_in_pace(input, sensor, jpegs, pngs, *pace);
                // What looks random is kept as it is, which xz does too: byte
                // codes would take time to save next to nothing. Not where it
                // comes again elsewhere in the input.
                if (regions.empty()) {
                    std::vector<SampleRange> places;
                    for (const SensorRegion& r : sensor)
                        places.push_back({r.offset, r.offset + r.size});
                    for (const JpegRegion& r : jpegs)
                        places.push_back({r.offset, r.offset + r.size});
                    for (const PngRegion& r : pngs)
                        places.push_back({r.offset, r.offset + r.size});
                    std::sort(places.begin(), places.end(), [](const SampleRange& a, const SampleRange& b) { return a.begin < b.begin; });
                    const std::vector<SampleRange> runs = random_runs(input, places);
                    std::vector<sample_detail::Stretch> bytes;
                    for (const SampleRange& r : runs) {
                        sample_detail::Stretch b;
                        b.begin = r.begin;
                        b.frames = r.end - r.begin;
                        bytes.push_back(b);
                    }
                    // The bytes around the regions unpack into a buffer of their own.
                    std::uint64_t covered = 0;
                    for (const SampleRange& r : places)
                        covered += r.end - r.begin;
                    for (const SampleRange& r : runs)
                        covered += r.end - r.begin;
                    if (pace->memory_fits(unpack_memory::byte_codes_with(input.size() - covered) + pictures) && !come_again(input, bytes))
                        for (const SampleRange& r : runs) {
                            SensorRegion kept;
                            kept.offset = r.begin;
                            kept.size = r.end - r.begin;
                            kept.stored = 3;
                            sensor.push_back(kept);
                        }
                }
                // The bytes around the regions unpack beside them: by the
                // context models only where there is memory for both.
                std::uint64_t left = input.size();
                for (const SensorRegion& r : sensor)
                    left -= r.size;
                for (const JpegRegion& r : jpegs)
                    left -= r.size;
                for (const PngRegion& r : pngs)
                    left -= r.size;
                if (options.context_model && !pace->memory_fits(unpack_memory::context_models(left) + left + pictures)) {
                    around.context_model = false;
                    around.byte_codes = true;
                }
            }
            if (!sensor.empty() || ((!jpegs.empty() || !pngs.empty()) && regions.empty())) {
                std::vector<std::uint8_t> packed = encode_photo(input, sensor, jpegs, pngs, around, pace != nullptr);
                if (!packed.empty())
                    return packed;
            }
        }
        // x86 code of kMinFieldSplit bytes or more has its displacements and
        // immediates coded as field streams.
        std::uint64_t x86 = 0;
        for (const CodeRegion& r : regions)
            if (r.kind == CodeKind::kX86_64 || r.kind == CodeKind::kX86Split)
                x86 += r.size;
        // Unpacking holds the branch or field streams whole: under a memory
        // limit that they do not fit, 32-bit code is filtered in place and
        // 64-bit code keeps its fields where they are.
        const bool streams_fit = pace == nullptr || pace->memory_fits(unpack_memory::byte_codes_with(x86));
        if (!streams_fit)
            for (CodeRegion& r : regions)
                if (r.kind == CodeKind::kX86Split)
                    r.kind = CodeKind::kX86;
        if (x86 >= kMinFieldSplit && streams_fit)
            for (CodeRegion& r : regions) {
                if (r.kind == CodeKind::kX86_64)
                    r.kind = CodeKind::kX86_64Fields;
                else if (r.kind == CodeKind::kX86Split)
                    r.kind = CodeKind::kX86Fields;
            }
        if (!regions.empty()) {
            std::vector<std::uint8_t> filtered(input.begin(), input.end());
            filter_code(filtered, regions, true);
            std::vector<std::uint8_t> table;
            write_code_regions(table, regions);
            // The streams of fields or branches, coded on one thread of their
            // own while the bytes left are coded on this one.
            const auto shares_of = [&](const auto& streams, std::size_t rest) {
                std::vector<std::int64_t> work;
                for (const std::vector<std::uint8_t>& s : streams)
                    work.push_back(work_of(options, s.size()));
                work.push_back(work_of(options, rest));
                return ProgressShares(options.progress, std::move(work));
            };
            if (has_field_regions(regions)) {
                FieldStreams fields;  // format.hpp
                const std::vector<std::uint8_t> rest = split_fields(filtered, regions, fields);
                filtered = {};
                const ProgressShares shares = shares_of(fields, rest.size());
                auto side = std::async(std::launch::async, [&] {
                    std::array<std::vector<std::uint8_t>, kFieldStreams> packed;
                    for (std::size_t k = 0; k < kFieldStreams; ++k)
                        if (!fields[k].empty())
                            packed[k] = encode_side(fields[k], telling(options, shares, k), kModelledFieldStream);
                    return packed;
                });
                std::vector<std::uint8_t> packed = encode_unfiltered(rest, telling(options, shares, kFieldStreams));
                const auto packed_fields = side.get();
                for (std::size_t k = 0; k < kFieldStreams; ++k) {
                    write_varint(table, fields[k].size());
                    if (fields[k].empty())
                        continue;
                    write_varint(table, packed_fields[k].size());
                    table.insert(table.end(), packed_fields[k].begin(), packed_fields[k].end());
                }
                packed[0] |= kCodeRegions;
                packed.insert(packed.begin() + 1, table.begin(), table.end());
                return packed;
            }
            if (!has_split_regions(regions)) {
                std::vector<std::uint8_t> packed = encode_unfiltered(filtered, options);
                packed[0] |= kCodeRegions;
                packed.insert(packed.begin() + 1, table.begin(), table.end());
                return packed;
            }
            // Branch streams (format.hpp): calls hold target positions and
            // conditional jumps displacements; jumps are coded both ways and
            // the smaller kept.
            BranchStreams streams, relative_jumps;
            streams.relative = {false, false, true};
            relative_jumps.relative = {false, true, true};
            const std::vector<std::uint8_t> rest = split_branches(filtered, regions, streams);
            (void)split_branches(filtered, regions, relative_jumps);
            filtered = {};
            const ProgressShares shares = shares_of(streams.data, rest.size());
            auto side = std::async(std::launch::async, [&] {
                std::array<std::vector<std::uint8_t>, kBranchStreams> packed;
                for (std::size_t k = 0; k < kBranchStreams; ++k)
                    if (!streams.data[k].empty())
                        packed[k] = encode_side(streams.data[k], telling(options, shares, k), kModelledSideStream);
                const std::size_t jumps = branch_stream(Branch::kJump);
                if (!relative_jumps.data[jumps].empty()) {
                    std::vector<std::uint8_t> other = encode_side(relative_jumps.data[jumps], telling(options, shares, jumps), kModelledSideStream);
                    if (other.size() < packed[jumps].size()) {
                        packed[jumps] = std::move(other);
                        streams.relative[jumps] = true;
                    }
                }
                return packed;
            });
            std::vector<std::uint8_t> packed = encode_unfiltered(rest, telling(options, shares, kBranchStreams));
            const auto packed_streams = side.get();
            for (std::size_t k = 0; k < kBranchStreams; ++k) {
                const std::uint64_t count = streams.data[k].size() / 4;
                write_varint(table, count << 1 | (streams.relative[k] ? 1u : 0u));
                if (count == 0)
                    continue;
                write_varint(table, packed_streams[k].size());
                table.insert(table.end(), packed_streams[k].begin(), packed_streams[k].end());
            }
            packed[0] |= kCodeRegions;
            packed.insert(packed.begin() + 1, table.begin(), table.end());
            return packed;
        }
    }
    if ((options.context_model || options.byte_codes) && looks_like_xml(input))
        return encode_xml(input, options);
    if (options.context_model || options.byte_codes) {
        // Unpacking holds the transformed text whole (counted in the memory of context models).
        const std::vector<std::uint8_t> transformed = transform_source_if_paying(input);
        if (!transformed.empty() &&
            (pace == nullptr || options.context_model || pace->memory_fits(unpack_memory::byte_codes_with(transformed.size()))))
            return encode_source(input, transformed, options);
    }
    return encode_unfiltered(input, options);
}

// Whether `options` ask for a coding that may transform an input before
// coding it (decompress its deflate data, take out the slice data of its
// videos): any but the classic coding, which FLZ 1.0 reads.
bool may_transform(std::span<const std::uint8_t> input, const CompressOptions& options)
{
    return (options.token_cells || options.context_model || options.byte_codes) && options.level >= kMinLevel &&
           options.level <= kMaxLevel && input.size() <= kMaxInputSize;
}

// The packed stream of `input`, as encode_stream makes it once its arrays
// of binary samples are taken out; `both_ways` as for encode_input.
// Text that is largely numbers (number_coding.hpp) is packed two ways at
// once: as it is, and as the stream of the input with its numerals taken
// out, after the table that holds their code. The smaller is kept: numerals
// that follow no arithmetic pack better as text.
std::vector<std::uint8_t> encode_numbers(std::span<const std::uint8_t> input, const CompressOptions& options, bool both_ways, Pace* pace = nullptr)
{
    if (may_transform(input, options) && (pace == nullptr || pace->has_more())) {
        NumberTransform numbers = transform_numbers(input, options.member_starts);
        const std::int64_t time = static_cast<std::int64_t>(numbers.numerals) * unpack_time::kNumeral;
        const std::uint64_t memory = unpack_memory::numbers(numbers.numerals) + numbers.skeleton.size();
        if (numbers.numerals != 0 && (pace == nullptr || (pace->memory_fits(memory) && pace->fits(time)))) {
            const ProgressShares shares(options.progress, {work_of(options, numbers.skeleton.size()), work_of(options, input.size())});
            Pace text_pace = pace != nullptr ? *pace : Pace{}, own_pace = text_pace;
            own_pace.take(time);
            auto as_text = std::async(std::launch::async, [&] { return encode_input(input, telling(options, shares, 1), both_ways, pace != nullptr ? &text_pace : nullptr); });
            CompressOptions inner = telling(options, shares, 0);
            inner.member_starts = std::move(numbers.member_starts);
            // What is left of a table of nothing but numbers is the same few
            // bytes over and over, each a token of its own: byte codes pack
            // it as small as token cells do, and unpack it in far less memory.
            if (inner.token_cells && numbers.numerals * 9 >= numbers.skeleton.size() * 4) {
                inner.token_cells = false;
                inner.context_model = false;
                inner.byte_codes = true;
            }
            std::vector<std::uint8_t> packed;
            {
                const Holding holding(pace != nullptr ? &own_pace : nullptr, memory);
                packed = encode_input(numbers.skeleton, inner, both_ways, pace != nullptr ? &own_pace : nullptr);
            }
            std::vector<std::uint8_t> out{static_cast<std::uint8_t>(kByteCodes | kCodeRegions)};
            write_code_regions(out, {CodeRegion{0, input.size(), CodeKind::kNumbers}});
            write_number_table(out, numbers);
            out.insert(out.end(), packed.begin(), packed.end());
            std::vector<std::uint8_t> text = as_text.get();
            if (pace != nullptr)
                *pace = out.size() < text.size() ? own_pace : text_pace;
            return out.size() < text.size() ? out : text;
        }
    }
    return encode_input(input, options, both_ways, pace);
}

// Whether unpacking may take as long as the slowest coders need: with the
// context models at the highest level, or a pace with time over.
bool goes_slowest(const CompressOptions& options, const Pace* pace)
{
    return pace == nullptr ? options.context_model && !options.token_cells && !options.byte_codes && options.level == kMaxLevel
                           : pace->allowed > 100 && pace->slower;
}

// Whether the wide models may be used, which code a few percent smaller in
// twice the time of the narrow ones: where a time was asked for, any or none
// at all, and not at the highest level alone.
bool may_go_wide(const CompressOptions& options, const Pace* pace) { return pace != nullptr || options.time_allowed == kNoTimeLimit; }

// Whether a slow coder that takes `time` for `input` leaves the pace enough
// for the context models of everything else: they save more for their time.
bool leaves_enough(const Pace& pace, std::span<const std::uint8_t> input, std::int64_t time)
{
    return time + (pace.is_for(input) ? 0 : unpack_time::context_models(pace.packed())) <= pace.left();
}

// The size that the context models pack `bytes` to, told as part `part` of `shares`.
std::size_t modelled_size(std::span<const std::uint8_t> bytes, const ProgressShares& shares = {}, std::size_t part = 0)
{
    CompressOptions models = telling({}, shares, part);
    models.context_model = true;
    models.level = kMaxLevel;
    return encode_unfiltered(bytes, models).size();
}

// The parts of `input` that a sample of its bytes outside `zeros`, `live` of
// them, is taken from: `count` parts of `size` bytes, spread evenly.
std::vector<SampleRange> spread_parts(std::span<const std::uint8_t> input, const std::vector<SampleRange>& zeros, std::size_t live, std::size_t count, std::size_t size)
{
    size = std::min(size, live);
    count = std::clamp<std::size_t>(live / std::max<std::size_t>(size, 1), 1, count);
    std::vector<SampleRange> parts;
    std::size_t next = 0, passed = 0;  // the runs of zeros before the part, and their bytes
    for (std::size_t k = 0; k < count; ++k) {
        std::size_t at = (count == 1 ? 0 : (live - size) / (count - 1) * k) + passed;
        for (; next < zeros.size() && zeros[next].begin <= at; ++next) {
            const std::size_t bytes = zeros[next].end - zeros[next].begin;
            passed += bytes;
            at += bytes;
        }
        parts.push_back({at, std::min(at + size, input.size())});
    }
    return parts;
}

// Where PNG and JPEG images lie in `input`, in order.
std::vector<SampleRange> pictures_of(std::span<const std::uint8_t> input)
{
    std::vector<JpegRegion> taken;
    for (const PngRegion& r : find_png_regions(input, {}))
        taken.push_back({r.offset, r.size});
    const std::vector<JpegRegion> jpegs = find_jpeg_regions(input, taken);
    taken.insert(taken.end(), jpegs.begin(), jpegs.end());
    std::sort(taken.begin(), taken.end(), [](const JpegRegion& a, const JpegRegion& b) { return a.offset < b.offset; });
    std::vector<SampleRange> places;
    places.reserve(taken.size());
    for (const JpegRegion& r : taken)
        places.push_back({static_cast<std::size_t>(r.offset), static_cast<std::size_t>(r.offset + r.size)});
    return places;
}

// Whether photographs or images with coders of their own fill much of `input`.
bool holds_pictures(std::span<const std::uint8_t> input, const CompressOptions& options)
{
    if (!sensor_regions_of(input, options.member_starts).empty())
        return true;
    std::uint64_t bytes = 0;
    for (const SampleRange& r : pictures_of(input))
        bytes += r.end - r.begin;
    return bytes * 8 >= input.size();
}

// How `input` is coded as tables of numbers (number_table_coding.hpp) with the
// tables `found` in it, which say how the data they lie in is laid out; the
// layout of the rest is chosen.
TablePlan table_plan(std::span<const std::uint8_t> input, FoundTables found)
{
    constexpr std::size_t kThreads = 4;
    std::vector<FixedStretch> parts, fixed;
    const auto add = [&](std::uint64_t at, std::uint64_t count, std::uint8_t length, NumberKind numbers) {
        parts.push_back({{2 * at, length, numbers}, 2 * (at + count)});
    };
    for (std::size_t k = 0; k < found.ranges.size(); ++k)
        add(found.ranges[k].at, 3 * found.ranges[k].count, 6, found.big_ranges[k] ? NumberKind::kBigRanges : NumberKind::kRanges);
    for (const TableRun& run : found.runs)
        add(run.at, run.count, 2, run.big ? NumberKind::kBigPairs : NumberKind::kPairs);
    for (std::size_t k = 0; k < found.once.size(); ++k)
        add(found.once[k].at, found.once[k].count, 2, found.big_once[k] ? NumberKind::kBigPairs : NumberKind::kPairs);
    std::stable_sort(parts.begin(), parts.end(), [](const FixedStretch& a, const FixedStretch& b) { return a.layout.begin < b.layout.begin; });
    // Where two parts lie over each other, the first one has it.
    std::uint64_t end = 0;
    for (FixedStretch part : parts) {
        part.layout.begin = std::max(part.layout.begin, end);
        if (part.layout.begin >= part.end)
            continue;
        end = part.end;
        if (!fixed.empty() && fixed.back().end == part.layout.begin && in_pairs(part.layout.numbers) && fixed.back().layout.numbers == part.layout.numbers)
            fixed.back().end = end;
        else
            fixed.push_back(part);
    }
    TablePlan plan;
    plan.stretches = choose_stretches(input, fixed, kThreads);
    plan.runs = std::move(found.runs);
    plan.once = std::move(found.once);
    return plan;
}

// A plan for tables of numbers, and what the coder made of it.
struct PlanTrial {
    TablePlan plan;
    TableCosts costs;
    std::vector<std::uint8_t> code;
};

// The stretches of a new plan for `size` bytes with the rules of `kept`: each
// part of the data takes the layout of the trial that made the least of it,
// and a change of layout pays for itself. What a trial says of bytes that it
// had another rule for than `kept` has does not count.
std::vector<TableStretch> cheapest_stretches(const std::vector<const PlanTrial*>& trials, const TablePlan& kept, std::uint64_t size)
{
    constexpr std::int64_t kStretchBytes = 3;                                  // what it takes to state one
    constexpr std::int64_t kNever = std::numeric_limits<std::int64_t>::max() / 4;
    std::vector<std::vector<SampleRange>> other(trials.size());                // the bytes that a trial has another rule for
    std::vector<std::uint64_t> begins;
    for (std::size_t t = 0; t < trials.size(); ++t) {
        const TablePlan& plan = trials[t]->plan;
        const auto compare = [&](const auto& mine, const auto& theirs) {
            const auto add = [&](const auto& from, const auto& in) {
                std::size_t next = 0;
                for (const auto& rule : from) {
                    while (next < in.size() && in[next].at < rule.at)
                        ++next;
                    if (next == in.size() || in[next].at != rule.at || in[next].count != rule.count)
                        other[t].push_back({static_cast<std::size_t>(2 * rule.at), static_cast<std::size_t>(2 * (rule.at + rule.count))});
                }
            };
            add(mine, theirs);
            add(theirs, mine);
        };
        compare(plan.runs, kept.runs);
        compare(plan.once, kept.once);
        std::sort(other[t].begin(), other[t].end(), [](const SampleRange& x, const SampleRange& y) { return x.begin < y.begin; });
        for (const TableStretch& x : plan.stretches)
            begins.push_back(x.begin);
        for (const SampleRange& r : other[t])
            for (const std::uint64_t border : {r.begin, r.end})
                if (border < size)
                    begins.push_back(border);
    }
    std::sort(begins.begin(), begins.end());
    begins.erase(std::unique(begins.begin(), begins.end()), begins.end());
    // The least that the data takes up to a part when that has the layout of
    // each trial, and which trial the part before had then.
    struct Place {
        std::size_t stretch = 0, range = 0;
    };
    std::vector<Place> places(trials.size());
    std::vector<std::int64_t> sums(trials.size(), 0), sums_before;
    std::vector<TableStretch> layouts(trials.size()), layouts_before;
    std::vector<std::vector<std::uint8_t>> from(begins.size(), std::vector<std::uint8_t>(trials.size()));
    std::vector<std::vector<TableStretch>> all_layouts;
    // Layouts are the same only where their numbers begin at the same places.
    const auto width = [](const TableStretch& x) { return std::uint64_t{in_ranges(x.numbers) ? 6u : number_table_detail::width_of(x.numbers)}; };
    const auto same = [&](const TableStretch& x, const TableStretch& y) { return x.length == y.length && x.numbers == y.numbers && x.begin % width(x) == y.begin % width(y); };
    for (std::size_t k = 0; k < begins.size(); ++k) {
        const std::uint64_t begin = begins[k], end = k + 1 < begins.size() ? begins[k + 1] : size;
        sums_before = sums;
        layouts_before = layouts;
        for (std::size_t t = 0; t < trials.size(); ++t) {
            const std::vector<TableStretch>& stretches = trials[t]->plan.stretches;
            Place& at = places[t];
            while (at.stretch + 1 < stretches.size() && stretches[at.stretch + 1].begin <= begin)
                ++at.stretch;
            while (at.range < other[t].size() && other[t][at.range].end <= begin)
                ++at.range;
            // From its first whole number on.
            const TableStretch& whole = stretches[at.stretch];
            layouts[t] = {begin + (width(whole) - (begin - whole.begin) % width(whole)) % width(whole), whole.length, whole.numbers};
            const bool counts = at.range == other[t].size() || other[t][at.range].begin >= end;
            std::size_t best = t;
            std::int64_t least = sums_before[t] + (k != 0 && !same(layouts_before[t], layouts[t]) ? kStretchBytes : 0);
            for (std::size_t o = 0; k != 0 && o < trials.size(); ++o)
                if (const std::int64_t sum = sums_before[o] + (same(layouts_before[o], layouts[t]) ? 0 : kStretchBytes); sum < least) {
                    least = sum;
                    best = o;
                }
            from[k][t] = static_cast<std::uint8_t>(best);
            sums[t] = std::min(kNever, least + (counts ? trials[t]->costs.of(begin, end) : kNever));
        }
        all_layouts.push_back(layouts);
    }
    std::vector<TableStretch> chosen(begins.size());
    std::size_t t = static_cast<std::size_t>(std::min_element(sums.begin(), sums.end()) - sums.begin());
    for (std::size_t k = begins.size(); k-- > 0;) {
        chosen[k] = all_layouts[k][t];
        t = from[k][t];
    }
    std::vector<TableStretch> out;
    for (const TableStretch& x : chosen) {
        if (!out.empty() && same(out.back(), x))
            continue;
        while (!out.empty() && out.back().begin >= x.begin)
            out.pop_back();
        if (x.begin < size && (out.empty() || !same(out.back(), x)))
            out.push_back(x);
    }
    return out;
}

// Packs `input` as tables of numbers, with 2^bits buckets per context at most.
// What a rule or a layout saves shows only in what the coder makes of it. So
// the input is coded with all that was found, with all but the tables that hold
// each number once, with layouts alone and with neither, side by side. A run or
// a table is kept when it takes less than the same bytes took without it, and
// the parts of the input then take the layouts of the trials that made the
// least of them. That plan is tried in turn, and so are up to two more that
// its trial leads to, as long as each saves a thousandth. The plan with the
// smallest code of all is taken. The trials of a large input have smaller tables.
std::vector<std::uint8_t> encode_tables(std::span<const std::uint8_t> input, FoundTables found, int bits, const Progress& progress)
{
    constexpr int kTrialBits = 16;
    constexpr std::size_t kRounds = 3;
    // What it takes to state a run, one that goes on with the same table, and a table that holds each number once.
    constexpr std::int64_t kRunBytes = 14, kGoingOnBytes = 6, kOnceBytes = 6;
    const int trial_bits = std::min(bits, kTrialBits);
    const auto start = [&](PlanTrial& trial, const Progress& how_far) {
        return std::async(std::launch::async, [&input, &trial, trial_bits, how_far] { trial.code = encode_number_tables(input, trial.plan, trial_bits, how_far, &trial.costs); });
    };
    PlanTrial none, free, all, related;  // `related`: all but the tables that hold each number once
    none.plan.stretches.push_back({});
    number_table_detail::keep_to_rules(found.runs, found.once, found.big_once, input.size());
    std::vector<std::future<void>> trials;
    trials.push_back(start(none, progress.part(0, 1, 2)));
    free.plan = table_plan(input, {});
    trials.push_back(start(free, {}));
    if (!found.runs.empty() || !found.once.empty() || !found.ranges.empty()) {
        all.plan = table_plan(input, found);
        trials.push_back(start(all, {}));
        if (!found.once.empty() && (!found.runs.empty() || !found.ranges.empty())) {
            FoundTables most = found;
            most.once.clear();
            most.big_once.clear();
            related.plan = table_plan(input, std::move(most));
            trials.push_back(start(related, {}));
        }
    }
    for (std::future<void>& t : trials)
        t.get();

    // The trials that count: the format has no room for a plan of too many stretches.
    std::vector<const PlanTrial*> done;
    for (const PlanTrial* const trial : {&none, &free, &all, &related})
        if (!trial->code.empty())
            done.push_back(trial);
    if (done.empty())  // too many runs of zeros
        return {};
    TablePlan kept;
    if (!all.code.empty()) {
        const auto pays = [&](std::uint64_t at, std::uint64_t count, std::int64_t stated, bool once) {
            const std::uint64_t begin = 2 * at, end = 2 * (at + count);
            for (const PlanTrial* const trial : done)
                if (trial != &all && (once || trial != &related) && all.costs.of(begin, end) + stated >= trial->costs.of(begin, end))
                    return false;
            return true;
        };
        // A run goes on with what the one before it knows of the same earlier table: where that one is left out, it starts anew.
        bool known = false;
        for (TableRun run : found.runs) {
            known = known && run.goes_on;
            if (!pays(run.at, run.count, run.goes_on ? kGoingOnBytes : kRunBytes, false))
                continue;
            run.goes_on = known;
            known = true;
            kept.runs.push_back(run);
        }
        for (const OnceTable& table : found.once)
            if (pays(table.at, table.count, kOnceBytes, true))
                kept.once.push_back(table);
        std::vector<bool> big_once(kept.once.size());
        number_table_detail::keep_to_rules(kept.runs, kept.once, big_once, input.size());
    }
    const auto by_size = [](const PlanTrial* x, const PlanTrial* y) { return x->code.size() < y->code.size(); };
    const auto least = [&] { return std::uint64_t{(*std::min_element(done.begin(), done.end(), by_size))->code.size()}; };
    std::array<PlanTrial, kRounds> rounds;
    for (PlanTrial& next : rounds) {
        const std::uint64_t before = least();
        next.plan = kept;
        next.plan.stretches = cheapest_stretches(done, kept, input.size());
        if (std::any_of(done.begin(), done.end(), [&](const PlanTrial* trial) {
                return trial->plan.stretches == next.plan.stretches && trial->plan.runs == next.plan.runs && trial->plan.once == next.plan.once;
            }))
            break;
        start(next, {}).get();
        if (next.code.empty())
            break;
        done.push_back(&next);
        if (least() * 1000 > before * 999)
            break;
    }
    const PlanTrial* const best = *std::min_element(done.begin(), done.end(), by_size);
    return trial_bits == bits ? best->code : encode_number_tables(input, best->plan, bits, progress.part(1, 1, 2));
}

// The packed stream of `input`, as encode_stream makes it once its arrays of
// binary samples are taken out; `both_ways` as for encode_input. Where
// unpacking may take long, data that is not all text is coded by the record
// coder too (record_coding.hpp), beside the other coding, and the smaller
// stream is kept. A large input is coded so only when a sample of it says that
// this may be the smaller: the layouts that its bytes suggest (find_layouts)
// are tried on the sample, as are the context models. Beside one layout for
// all of it, the input is coded with one for each of its stretches, and with
// the tables that follow from earlier ones (number_table_coding.hpp).
std::vector<std::uint8_t> encode_binary(std::span<const std::uint8_t> input, const CompressOptions& options, bool both_ways, Pace* pace = nullptr)
{
    constexpr std::size_t kMinRecords = 1024, kMaxRecords = std::size_t{1} << 30;
    // Smaller inputs are coded whole in every layout found.
    constexpr std::size_t kWholeInput = std::size_t{1} << 20;
    constexpr std::size_t kParts = 4, kLayoutPart = std::size_t{1} << 15, kTriedPart = std::size_t{1} << 17;
    const auto otherwise = [&](Pace* p) { return encode_numbers(input, options, both_ways, p); };
    // With no limit at all, the coding beside the paced one tries the records.
    const bool twice = pace != nullptr && pace->beside_another;
    if (!goes_slowest(options, pace) || twice || input.size() < kMinRecords || input.size() > kMaxRecords || !may_transform(input, options))
        return otherwise(pace);
    // In text, few bytes are of other data; the rows of a database hold more, though most of it may be text.
    const std::uint64_t text = text_bytes(input);
    if (text * 100 >= std::uint64_t{input.size()} * 99)
        return otherwise(pace);
    const std::vector<SampleRange> zeros = record_detail::zero_runs(input);
    std::size_t live = input.size();
    for (const SampleRange& r : zeros)
        live -= r.end - r.begin;
    // Both models are tried where the time and the memory allow, or the narrow one alone.
    std::int64_t time = 0;
    int bits = 0;
    bool wide = false;
    const auto fits = [&](bool w) {
        wide = w;
        time = static_cast<std::int64_t>(live) * (w ? unpack_time::kWideRecordByte : unpack_time::kRecordByte);
        bits = record_detail::table_bits(live);
        if (pace == nullptr)
            return true;
        const auto memory_fits = [&] { return pace->memory_fits(record_detail::memory(input.size(), bits, w)); };
        while (bits > record_detail::kMinTableBits && !memory_fits())
            --bits;
        return leaves_enough(*pace, input, time) && memory_fits();
    };
    if (live < kMinRecords || (!(may_go_wide(options, pace) && fits(true)) && !fits(false)) || holds_pictures(input, options))
        return otherwise(pace);
    // A map of the parts of the data doubles the time to pack and saves little on
    // most files: it is looked for where the wide model is used too, which
    // takes a fifth more time with one.
    const std::int64_t map_time = time + time / 5;
    const bool may_map = wide && (pace == nullptr || (leaves_enough(*pace, input, map_time) && pace->memory_fits(record_detail::memory(input.size(), bits, true, true))));

    // As tables of numbers, where the time and the memory allow that.
    const std::int64_t table_time = static_cast<std::int64_t>(live) * unpack_time::kNumberTableByte;
    int table_bits = record_detail::table_bits(live);
    bool as_tables = true;
    if (pace != nullptr) {
        const auto memory_fits = [&] { return pace->memory_fits(number_table_detail::memory(input.size(), table_bits)); };
        while (table_bits > record_detail::kMinTableBits && !memory_fits())
            --table_bits;
        as_tables = leaves_enough(*pace, input, table_time) && memory_fits();
    }

    const ProgressShares shares(options.progress, {work_of(options, input.size()), static_cast<std::int64_t>(live) * (wide ? 3 * kFieldWork : kFieldWork)});
    // Of the records, only the models that take the longest tell how far they are.
    const Progress told = Progress(shares[1]).part(1, 5, 5);
    struct Coded {
        std::vector<std::uint8_t> code;
        bool tables = false, mapped = false;
    };
    const auto records = [&]() -> Coded {
        std::vector<std::span<const std::uint8_t>> parts;
        for (const SampleRange& p : spread_parts(input, zeros, live, kParts, kLayoutPart))
            parts.push_back(input.subspan(p.begin, p.end - p.begin));
        const std::vector<RecordLayout> layouts = record_detail::find_layouts(parts);
        const bool whole = live <= kWholeInput;
        // A sample for each layout: in parts that begin and end with a record.
        const std::vector<SampleRange> tried = whole ? std::vector<SampleRange>{} : spread_parts(input, zeros, live, kParts, kTriedPart);
        const auto sample_for = [&](const RecordLayout& layout) {
            const std::size_t length = layout.kind == LayoutKind::kFixed ? layout.length : 1;
            std::vector<std::uint8_t> sample;
            for (const SampleRange& p : tried) {
                const std::size_t begin = p.begin / length * length, bytes = (p.end - begin) / length * length;
                sample.insert(sample.end(), input.begin() + static_cast<std::ptrdiff_t>(begin), input.begin() + static_cast<std::ptrdiff_t>(begin + bytes));
            }
            return sample;
        };
        struct Trial {
            std::vector<std::uint8_t> code;
            std::size_t bytes = 1;
        };
        // A few at a time: each takes the tables of a model.
        constexpr std::size_t kAtOnce = 4;
        std::vector<Trial> done(layouts.size());
        std::vector<std::future<void>> trials;
        for (std::size_t first = 0; first < kAtOnce; ++first)
            trials.push_back(std::async(std::launch::async, [&, first] {
                for (std::size_t i = first; i < layouts.size(); i += kAtOnce) {
                    if (whole) {
                        done[i] = {encode_records(input, layouts[i], bits, false), 1};
                    } else {
                        const std::vector<std::uint8_t> sample = sample_for(layouts[i]);
                        done[i] = {encode_records(sample, layouts[i], std::min(bits, record_detail::table_bits(sample.size())), false), sample.size()};
                    }
                }
            }));
        const std::size_t models = whole ? 0 : modelled_size(sample_for({}));
        std::size_t best = 0;
        for (std::future<void>& t : trials)
            t.get();
        const auto smaller = [](const Trial& x, const Trial& y) { return std::uint64_t{x.code.size()} * y.bytes < std::uint64_t{y.code.size()} * x.bytes; };
        for (std::size_t i = 1; i < done.size(); ++i)
            if (smaller(done[i], done[best]))
                best = i;
        std::future<std::vector<std::uint8_t>> by_tables;
        // Data that repeats itself may take less as one stretch without a layout
        // than by its plan. `most`: what the tried parts of a large input may
        // take, the size that the best of the other coders makes of them and a
        // hundredth. Tables that follow from each other lie all over the input,
        // so where there are enough of them, no part of it shows what they save.
        const auto start_tables = [&](std::uint64_t most, const Progress& progress) {
            by_tables = std::async(std::launch::async, [&, most, progress]() -> std::vector<std::uint8_t> {
                FoundTables found = find_number_tables(input);
                if (!whole) {
                    std::uint64_t foreseen = 0;
                    for (const TableRun& run : found.runs)
                        foreseen += 2 * run.count;
                    if (foreseen * 32 < live) {
                        const std::vector<std::uint8_t> sample = sample_for({});
                        if (encode_tables(sample, {}, std::min(table_bits, record_detail::table_bits(sample.size())), {}).size() * std::uint64_t{100} >= most * 101)
                            return {};
                    }
                }
                return encode_tables(input, std::move(found), table_bits, progress);
            });
        };
        const auto smallest_of = [&](std::vector<std::uint8_t> code, bool with_map) {
            Coded least{std::move(code), false, with_map};
            if (by_tables.valid())
                if (std::vector<std::uint8_t> tables = by_tables.get(); !tables.empty() && (least.code.empty() || tables.size() < least.code.size()))
                    least = {std::move(tables), true, false};
            return least;
        };
        // The first layout, none, has the context models' sample. Beyond it
        // both coders learn, not always alike: near ties are coded whole. For
        // what is mostly text the other coder is the word code, ahead of the
        // context models.
        if (whole) {
            if (as_tables)
                start_tables(0, {});
        } else {
            const std::uint64_t code = std::uint64_t{done[best].code.size()} * done[0].bytes / done[best].bytes;
            const std::uint64_t most = text * 4 >= std::uint64_t{input.size()} * 3 ? 95 : 103;
            const bool good = code * 100 < std::uint64_t{models} * most && code * 100 < std::uint64_t{done[0].bytes} * 99;
            if (as_tables)
                start_tables(std::min<std::uint64_t>(models, code), good ? Progress() : told);
            if (!good)
                return smallest_of({}, false);
        }
        // Without a map, and with one of the rows that cost the least in every
        // part: beside the layout found, beside that one where it says
        // something, and beside none.
        struct Way {
            RecordLayout layout;
            RecordMap map;
            std::vector<std::uint8_t> code;
        };
        std::vector<Way> ways{{layouts[best], {}, whole ? std::move(done[best].code) : std::vector<std::uint8_t>{}}};
        if (may_map) {
            const RecordLayout base = layouts[best];
            const std::uint32_t length = base.kind == LayoutKind::kFixed ? base.length : 0;
            const record_detail::RowCosts costs = record_detail::row_costs(input, length);
            if (const RecordMap rows = record_detail::cheapest_rows(costs); !rows.empty()) {
                ways.push_back({base, rows, {}});
                if (base.kind != LayoutKind::kNone)
                    ways.push_back({RecordLayout{}, rows, {}});
                if (length != 0)
                    ways.push_back({base, record_detail::with_plain_parts(rows, costs, length), {}});
            }
        }
        // All of them take about as long: the last one tells how far they are.
        std::vector<std::future<void>> running;
        for (std::size_t k = 0; k < ways.size(); ++k)
            if (ways[k].code.empty())
                running.push_back(std::async(std::launch::async, [&, k] {
                    ways[k].code = encode_records(input, ways[k].layout, bits, false, ways[k].map, k + 1 < ways.size() ? Progress() : wide ? told.part(0, 1, 3) : told);
                }));
        for (std::future<void>& r : running)
            r.get();
        Way& chosen = *std::min_element(ways.begin(), ways.end(), [](const Way& x, const Way& y) { return x.code.size() < y.code.size(); });
        if (wide)
            if (std::vector<std::uint8_t> by_wide = encode_records(input, chosen.layout, bits, true, chosen.map, told.part(1, 3, 3)); by_wide.size() < chosen.code.size())
                chosen.code = std::move(by_wide);
        return smallest_of(std::move(chosen.code), !chosen.map.empty());
    };
    Pace other_pace = pace != nullptr ? *pace : Pace{};
    auto beside = std::async(std::launch::async, [&] {
        Coded code = records();
        shares.finish(1);
        return code;
    });
    std::vector<std::uint8_t> other = encode_numbers(input, telling(options, shares, 0), both_ways, pace != nullptr ? &other_pace : nullptr);
    Coded coded;
    try {
        coded = beside.get();
    } catch (const std::bad_alloc&) {
        coded = {};  // no memory for the record coder: the stream already made
    }
    const std::vector<std::uint8_t>& code = coded.code;
    std::vector<std::uint8_t> out{static_cast<std::uint8_t>(kByteCodes | kCodeRegions)};
    write_code_regions(out, {CodeRegion{0, input.size(), coded.tables ? CodeKind::kNumberTables : CodeKind::kRecords}});
    // The context models unpack several times as fast on data that packs well:
    // the records of a large input are kept only where they are a fiftieth
    // smaller at least, unless time is of no concern.
    const std::size_t least = live > kWholeInput && options.time_allowed != kNoTimeLimit ? other.size() / 50 : 0;
    // The rules of tables foresee numbers from what is unpacked before them, and a
    // plan that went by more than that would give other data: so it is unpacked once.
    const auto comes_back = [&] {
        std::vector<std::uint8_t> back(input.size());
        return decode_number_tables(code, back) && std::equal(back.begin(), back.end(), input.begin());
    };
    if (code.empty() || out.size() + code.size() >= other.size() - least || (coded.tables && !comes_back())) {
        if (pace != nullptr)
            *pace = other_pace;
        return other;
    }
    out.insert(out.end(), code.begin(), code.end());
    if (pace != nullptr)
        pace->take(coded.tables ? table_time : coded.mapped ? map_time : time);
    return out;
}

// The packed stream of `input`, as encode_stream makes it once its arrays of
// binary samples are taken out; `both_ways` as for encode_input. Where
// unpacking may take long and the input holds text and other data in
// quantity, the text is packed apart (text_split.hpp); the two streams are
// packed, and unpacked, side by side. Not where the other data repeats much
// of the text, as compiled scripts beside their sources do: of 13 archives of
// programs and libraries, it repeated less than a 31st of its size in six, of
// which five packed up to 1.8% smaller with the text apart and one 0.4%
// larger; the other seven packed 0.4% to 12% larger. But which of the two is
// smaller depends on the file: some pack 10% smaller with the text apart,
// others 9% larger. So an input that is not large is packed both ways, and the
// smaller stream is kept; the text of a large one goes apart where there is
// enough of both.
std::vector<std::uint8_t> encode_mixed(std::span<const std::uint8_t> input, const CompressOptions& options, bool both_ways, Pace* pace = nullptr)
{
    constexpr std::size_t kMinPart = std::size_t{1} << 16, kMostRepeats = 31;
    // The least of either that is taken apart, and the most of both that is packed both ways.
    constexpr std::size_t kMinTried = std::size_t{1} << 13, kMostTried = std::size_t{1} << 22;
    if (!goes_slowest(options, pace) || (pace != nullptr && pace->memory != 0) || input.size() < 2 * kMinTried || !may_transform(input, options))
        return encode_binary(input, options, both_ways, pace);
    std::vector<SampleRange> stretches = find_text_stretches(input, [](std::span<const std::uint8_t> block) { return text_bytes(block); });
    if (!stretches.empty())
        keep_apart(stretches, pictures_of(input));
    const std::vector<std::uint8_t> text = text_of(input, stretches);
    if (text.size() < kMinTried || input.size() - text.size() < kMinTried)
        return encode_binary(input, options, both_ways, pace);
    const std::vector<std::uint8_t> other = without_text(input, stretches);
    std::size_t rest = other.size();
    for (const SampleRange& r : record_detail::zero_runs(other))
        rest -= r.end - r.begin;
    const bool tried = text.size() + rest <= kMostTried;
    if (rest < kMinTried || (!tried && (text.size() < kMinPart || rest < kMinPart)) || repeats_of_text(text, other) * kMostRepeats >= rest)
        return encode_binary(input, options, both_ways, pace);
    const ProgressShares shares(options.progress, {work_of(options, text.size()), work_of(options, other.size()), tried ? work_of(options, input.size()) : 0});
    const CompressOptions rest_options = telling(options, shares, 1);
    Pace as_is_pace = pace != nullptr ? *pace : Pace{};
    std::future<std::vector<std::uint8_t>> whole;
    if (tried)
        whole = std::async(std::launch::async, [&] { return encode_binary(input, telling(options, shares, 2), both_ways, pace != nullptr ? &as_is_pace : nullptr); });
    CompressOptions text_options = telling(options, shares, 0);
    text_options.member_starts.clear();
    std::vector<std::uint8_t> packed_text, packed;
    if (pace != nullptr) {
        packed_text = encode_numbers(text, text_options, true, pace);
        packed = encode_binary(other, rest_options, both_ways, pace);
    } else {
        auto beside = std::async(std::launch::async, [&] { return encode_numbers(text, text_options, true); });
        packed = encode_binary(other, rest_options, both_ways);
        packed_text = beside.get();
    }
    std::vector<std::uint8_t> out{static_cast<std::uint8_t>(kByteCodes | kCodeRegions)};
    write_code_regions(out, {CodeRegion{0, input.size(), CodeKind::kTextApart}});
    write_text_table(out, stretches, packed_text.size());
    out.insert(out.end(), packed_text.begin(), packed_text.end());
    out.insert(out.end(), packed.begin(), packed.end());
    if (whole.valid()) {
        std::vector<std::uint8_t> other_way = whole.get();
        if (other_way.size() <= out.size()) {
            if (pace != nullptr)
                *pace = as_is_pace;
            return other_way;
        }
    }
    return out;
}

// The joined files of `input` (which start at `starts`), or all of it, that
// hold machine code or the sensor data of a photograph.
std::vector<SampleRange> files_kept_whole(std::span<const std::uint8_t> input, const std::vector<std::uint64_t>& starts)
{
    std::vector<SampleRange> skip;
    std::vector<std::uint64_t> places;
    for (const CodeRegion& r : regions_of(input, starts))
        places.push_back(r.offset);
    for (const SensorRegion& r : sensor_regions_of(input, starts))
        places.push_back(r.offset);
    std::sort(places.begin(), places.end());
    for (const std::uint64_t place : places) {
        const auto after = std::upper_bound(starts.begin(), starts.end(), place);
        const SampleRange file{after == starts.begin() ? 0 : *(after - 1), after == starts.end() ? input.size() : *after};
        if (skip.empty() || skip.back().end <= file.begin)
            skip.push_back(file);
        else
            skip.back().end = std::max(skip.back().end, file.end);
    }
    return skip;
}

// The packed stream of `input`, as encode_stream makes it once the zlib
// streams of PDF documents are decompressed; `both_ways` as for encode_input.
// Arrays of binary samples (sample_coding.hpp: uncompressed sound and
// pictures, tables of numbers of a fixed width) are taken out and coded as
// samples: the stream is that of the input without them, after the table
// that holds their code. Nothing is taken from an executable or a raw
// photograph, which have codings of their own that need the file whole, nor
// from an input in which no array is found whose code, tried on a part of
// it, is clearly smaller than what the coding asked for makes of that part.
// Nothing is taken either where the arrays are expected to save very
// little; where they are expected to save little, or what they hold comes
// again far away in the input, the input is packed as it is too and the
// smaller stream is kept.
std::vector<std::uint8_t> encode_samples(std::span<const std::uint8_t> input, const CompressOptions& options, bool both_ways, Pace* pace = nullptr)
{
    if (may_transform(input, options) && input.size() >= sample_detail::kMinBlocks * sample_detail::kSampleBlock) {
        const std::vector<SampleRange> skip = files_kept_whole(input, options.member_starts);
        CompressOptions quiet = options;
        quiet.progress = {};
        quiet.member_starts.clear();
        const GeneralSize general = [&](std::span<const std::uint8_t> part) {
            Pace none;
            return encode_input(part, quiet, both_ways, pace != nullptr ? &none : nullptr, false).size();
        };
        Pace as_is_pace = pace != nullptr ? *pace : Pace{};
        const TimeLeft time_left = [&] { return pace->left(); };
        // Pictures are coded with trained filters too where unpacking may
        // take long; not twice where the input is also coded without a pace.
        TrainedPictures trained;
        trained.tried = goes_slowest(options, pace) && !(pace != nullptr && pace->beside_another);
        trained.widest = options.time_allowed == kNoTimeLimit;
        trained.memory = pace != nullptr && pace->memory != 0 ? pace->memory_left() : 0;
        SampleTransform samples = transform_samples(input, options.member_starts, skip, general, pace != nullptr ? &time_left : nullptr, trained);
        if (pace != nullptr && !samples.stretches.empty()) {
            std::uint64_t bytes = 0;
            for (const auto& stretch : samples.stretches)
                bytes += stretch.bytes();
            if (!pace->memory_fits(unpack_memory::samples(bytes))) {
                samples.stretches.clear();
                samples.time = 0;
                pace->fell_short();
            }
        }
        if (pace != nullptr) {
            pace->take(samples.time);
            if (samples.left_out)
                pace->fell_short();
        }
        if (!samples.stretches.empty()) {
            // Where taking the arrays out may not pay, the input is packed
            // as it is too, on a thread of its own, and the smaller is kept.
            const ProgressShares shares(options.progress, {work_of(options, samples.rest.size()), samples.doubtful ? work_of(options, input.size()) : 0});
            std::future<std::vector<std::uint8_t>> whole;
            if (samples.doubtful)
                whole = std::async(std::launch::async,
                                   [&] { return encode_mixed(input, telling(options, shares, 1), both_ways, pace != nullptr ? &as_is_pace : nullptr); });
            std::vector<std::uint8_t> out{static_cast<std::uint8_t>(kByteCodes | kCodeRegions)};
            write_code_regions(out, {CodeRegion{0, input.size(), CodeKind::kSamples}});
            write_sample_table(out, samples);
            if (!samples.rest.empty()) {
                CompressOptions inner = telling(options, shares, 0);
                inner.member_starts = std::move(samples.member_starts);
                const std::vector<std::uint8_t> packed = encode_mixed(samples.rest, inner, both_ways, pace);
                out.insert(out.end(), packed.begin(), packed.end());
            }
            if (whole.valid()) {
                std::vector<std::uint8_t> other = whole.get();
                if (other.size() <= out.size())
                    return other;
            }
            return out;
        }
    }
    return encode_mixed(input, options, both_ways, pace);
}

// The packed stream of `input`, as encode_stream makes it once its tables of
// molecules are dealt with; `both_ways` as for encode_input. Where unpacking
// may take long, the numbers of tables that a rule makes short are made so
// (rule_coding.hpp), and the rest is packed as other data; the input is packed
// as it is too, and the smaller kept.
std::vector<std::uint8_t> encode_rules(std::span<const std::uint8_t> input, const CompressOptions& options, bool both_ways, Pace* pace = nullptr)
{
    constexpr std::size_t kLeast = std::size_t{1} << 14, kParts = 4, kPart = std::size_t{1} << 15;
    // With no limit at all, the coding beside the paced one does it.
    const bool twice = pace != nullptr && pace->beside_another;
    if (goes_slowest(options, pace) && !twice && input.size() >= kLeast && may_transform(input, options) && text_bytes(input) * 100 < std::uint64_t{input.size()} * 99) {
        // What rows may start after: the pairs of bytes that the record coder would try.
        std::vector<std::span<const std::uint8_t>> parts;
        for (const SampleRange& p : spread_parts(input, {}, input.size(), kParts, kPart))
            parts.push_back(input.subspan(p.begin, p.end - p.begin));
        std::vector<std::uint32_t> markers;
        for (const RecordLayout& layout : record_detail::find_layouts(parts))
            if (layout.kind == LayoutKind::kAfterPair)
                markers.push_back(layout.marker);
        RuleTransform t = take_rules(input, markers, options.member_starts);
        const std::int64_t time = static_cast<std::int64_t>(t.numbers) * unpack_time::kRuleNumber;
        const std::uint64_t memory = std::uint64_t{input.size()} + 16 * t.numbers;
        if (t.numbers != 0 && (pace == nullptr || (time <= pace->left() && pace->memory_fits(memory)))) {
            // The addresses in a program can look like a shuffled list, and a
            // program with bytes taken out is no longer coded as one: the
            // input is packed as it is too, under a copy of the pace, and the
            // smaller is kept: on a thread of its own, or, as the slow models
            // of a large input take gigabytes, after the other.
            constexpr std::size_t kSideBySide = std::size_t{16} << 20;
            const ProgressShares shares(options.progress, {work_of(options, t.rest.size()), work_of(options, input.size())});
            Pace as_it_is_pace = pace != nullptr ? *pace : Pace{};
            auto as_it_is = std::async(input.size() <= kSideBySide ? std::launch::async : std::launch::deferred, [&] {
                return encode_samples(input, telling(options, shares, 1), both_ways, pace != nullptr ? &as_it_is_pace : nullptr);
            });
            std::vector<std::uint8_t> out{static_cast<std::uint8_t>(kByteCodes | kCodeRegions)};
            write_code_regions(out, {CodeRegion{0, input.size(), CodeKind::kRules}});
            write_rule_table(out, t);
            CompressOptions inner = telling(options, shares, 0);
            inner.member_starts = std::move(t.member_starts);
            if (pace != nullptr)
                pace->take(time);
            {
                const Holding holding(pace, memory);
                const std::vector<std::uint8_t> packed = encode_samples(t.rest, inner, both_ways, pace);
                out.insert(out.end(), packed.begin(), packed.end());
            }
            std::vector<std::uint8_t> other = as_it_is.get();
            if (other.size() <= out.size()) {
                if (pace != nullptr)
                    *pace = as_it_is_pace;
                return other;
            }
            return out;
        }
        if (t.numbers != 0)
            pace->fell_short();
    }
    return encode_samples(input, options, both_ways, pace);
}

// The packed stream of `input`, as encode_rules makes it, once the strings
// that a generator of random numbers wrote are replaced by their seeds
// (generated_coding.hpp); `both_ways` as for encode_input.
std::vector<std::uint8_t> encode_generated(std::span<const std::uint8_t> input, const CompressOptions& options, bool both_ways, Pace* pace = nullptr)
{
    constexpr std::size_t kLeast = std::size_t{1} << 14;
    // With no limit at all, the coding beside the paced one does it.
    const bool twice = pace != nullptr && pace->beside_another;
    if (!twice && input.size() >= kLeast && may_transform(input, options) && (pace == nullptr || pace->left() > 0)) {
        GeneratedTransform t = take_generated(input, options.member_starts);
        if (!t.fields.empty()) {
            const std::int64_t time = static_cast<std::int64_t>(t.fields.size()) * unpack_time::kGeneratedField + static_cast<std::int64_t>(input.size() / 2);
            const std::uint64_t memory = unpack_memory::generated(t.fields.size());
            Pace as_it_is = pace != nullptr ? *pace : Pace{};
            if (pace == nullptr || (pace->memory_fits(memory) && pace->fits(time))) {
                if (pace != nullptr)
                    pace->take(time);
                std::vector<std::uint8_t> out{static_cast<std::uint8_t>(kByteCodes | kCodeRegions)};
                write_code_regions(out, {CodeRegion{0, input.size(), CodeKind::kGenerated}});
                write_generated_table(out, t);
                {
                    const Holding holding(pace, memory);
                    const std::vector<std::uint8_t> packed = encode_rules(t.rest, options, both_ways, pace);
                    out.insert(out.end(), packed.begin(), packed.end());
                }
                // As in encode_databases.
                if (input.size() > out.size() * kMaxExpansion) {
                    if (pace != nullptr)
                        *pace = as_it_is;
                    return encode_rules(input, options, both_ways, pace);
                }
                if (pace != nullptr && pace->was_short()) {
                    std::vector<std::uint8_t> other = encode_rules(input, options, both_ways, &as_it_is);
                    if (other.size() <= out.size()) {
                        *pace = as_it_is;
                        return other;
                    }
                }
                return out;
            }
        }
    }
    return encode_rules(input, options, both_ways, pace);
}

// The packed stream of `input`, as encode_stream makes it once the text of
// PDF documents is dealt with; `both_ways` as for encode_input. Where
// unpacking may take long, the tables of molecules of chemical files are
// taken out and coded (molecule_coding.hpp), and the rest is packed as text.
std::vector<std::uint8_t> encode_molecules(std::span<const std::uint8_t> input, const CompressOptions& options, bool both_ways, Pace* pace = nullptr)
{
    // With no limit at all, the coding beside the paced one does it.
    const bool twice = pace != nullptr && pace->beside_another;
    if (goes_slowest(options, pace) && !twice && may_transform(input, options) && (holds(input, "V2000\n") || holds(input, "V2000\r\n"))) {
        MoleculeTransform t = take_molecules(input, options.member_starts);
        const std::int64_t time = static_cast<std::int64_t>(t.bytes) * unpack_time::kMoleculeByte;
        const std::uint64_t memory = molecule_memory() + t.bytes + t.rest.size() + sizeof(std::size_t) * t.count;
        if (t.count != 0 && (pace == nullptr || (time <= pace->left() && pace->memory_fits(memory)))) {
            std::vector<std::uint8_t> out{static_cast<std::uint8_t>(kByteCodes | kCodeRegions)};
            write_code_regions(out, {CodeRegion{0, input.size(), CodeKind::kMolecules}});
            write_molecule_table(out, t);
            CompressOptions inner = options;
            inner.member_starts = std::move(t.member_starts);
            if (pace != nullptr)
                pace->take(time);
            const Holding holding(pace, memory);
            const std::vector<std::uint8_t> packed = encode_numbers(t.rest, inner, true, pace);
            out.insert(out.end(), packed.begin(), packed.end());
            return out;
        }
        if (t.count != 0)
            pace->fell_short();
    }
    return encode_generated(input, options, both_ways, pace);
}

// The packed stream of `input`, as encode_stream makes it once the text of
// PDF documents is taken out of its drawing operators (pdf_text_coding.hpp):
// the stream of the rest of the input, then that of the text, after the table
// that holds the code of the numbers between the strings. The input is packed
// as it is too, on a thread of its own, and the smaller is kept. Not where
// the unpacking time is held to a limit.
std::vector<std::uint8_t> encode_pdf_text(std::span<const std::uint8_t> input, const CompressOptions& options, bool both_ways, Pace* pace = nullptr)
{
    // With a pace, only where more time than xz's is allowed: taking the text
    // apart fits only then.
    if ((pace == nullptr || (pace->allowed > 100 && pace->slower)) && may_transform(input, options) && holds(input, "%PDF-")) {
        PdfTextTransform t = transform_pdf_text(input, options.member_starts);
        const auto time_of = [&] { return static_cast<std::int64_t>(t.text.size()) * ((t.flags & kPdfTextFollowed) != 0 ? unpack_time::kPdfTextFollowed : unpack_time::kPdfText); };
        const auto memory_of = [&] { return unpack_memory::pdf_text(t.text.size(), t.rest.size(), (t.flags & kPdfTextFollowed) != 0); };
        const auto fits = [&] { return pace == nullptr || (time_of() <= pace->left() && pace->memory_fits(memory_of())); };
        // Following the lines takes longer, and more memory.
        if ((t.flags & kPdfTextFollowed) != 0 && !fits())
            t.unfollow();
        if (t.literals != 0 && fits()) {
            std::int64_t time = time_of();
            std::uint64_t memory = memory_of();
            // The places that the strings are moved to, where they follow from the letters' widths.
            if (PdfMoves moves = take_pdf_moves(t.rest, t.mark, t.text, t.member_starts); moves.taken != 0) {
                const std::int64_t longer = time + static_cast<std::int64_t>(moves.taken) * unpack_time::kPdfMove;
                const std::uint64_t larger = memory + unpack_memory::pdf_moves(t.literals, moves.rest.size());
                if (pace == nullptr || (longer <= pace->left() && pace->memory_fits(larger))) {
                    t.take(std::move(moves));
                    time = longer;
                    memory = larger;
                }
            }
            const ProgressShares shares(options.progress, {work_of(options, t.rest.size()), work_of(options, t.text.size()), work_of(options, input.size())});
            // Under a pace, the input as it is gets a copy of it; the text and
            // then the rest share the time that is left after the text's own.
            Pace as_it_is_pace = pace != nullptr ? *pace : Pace{}, taken_pace = as_it_is_pace;
            taken_pace.take(time);
            Pace* const whole = pace != nullptr ? &as_it_is_pace : nullptr;
            Pace* const parts = pace != nullptr ? &taken_pace : nullptr;
            auto as_it_is = std::async(std::launch::async, [&] { return encode_samples(input, telling(options, shares, 2), both_ways, whole); });
            CompressOptions inner = telling(options, shares, 0);
            inner.member_starts = std::move(t.member_starts);
            CompressOptions text_options = telling(options, shares, 1);
            text_options.member_starts.clear();
            std::vector<std::uint8_t> packed_text, rest;
            if (pace != nullptr) {
                // The text and the rest unpack side by side: under a memory
                // limit, each has a share of what is left after both,
                // after their sizes, and the other's share is held meanwhile.
                const Holding holding(parts, memory);
                const std::uint64_t left = parts->memory != 0 ? parts->memory_left() : 0;
                const std::uint64_t text_share = left / 1024 * (t.text.size() * 1024 / (t.text.size() + t.rest.size()));
                {
                    const Holding others(parts, left - text_share);
                    packed_text = encode_input(t.text, text_options, true, parts);
                }
                const Holding others(parts, text_share);
                rest = encode_samples(t.rest, inner, both_ways, parts);
            } else if (options.time_allowed == kNoTimeLimit && shares_letters(t.text, t.rest)) {
                // Where other files say what the documents say, one coder reads it all.
                t.flags |= kPdfTextJoined;
                std::vector<std::uint8_t> both = t.rest;
                both.insert(both.end(), t.text.begin(), t.text.end());
                rest = encode_samples(both, inner, both_ways);
            } else {
                auto text = std::async(std::launch::async, [&] { return encode_input(t.text, text_options, true); });
                rest = encode_samples(t.rest, inner, both_ways);
                packed_text = text.get();
            }
            std::vector<std::uint8_t> out{static_cast<std::uint8_t>(kByteCodes | kCodeRegions)};
            write_code_regions(out, {CodeRegion{0, input.size(), CodeKind::kPdfText}});
            write_pdf_text_table(out, t);
            write_varint(out, rest.size());
            out.insert(out.end(), rest.begin(), rest.end());
            out.insert(out.end(), packed_text.begin(), packed_text.end());
            std::vector<std::uint8_t> other = as_it_is.get();
            if (other.size() <= out.size()) {
                if (pace != nullptr)
                    *pace = as_it_is_pace;
                return other;
            }
            if (pace != nullptr)
                *pace = taken_pace;
            return out;
        }
    }
    return encode_molecules(input, options, both_ways, pace);
}

// The packed stream of `input`, as encode_stream makes it once the zlib streams
// of PDF documents are decompressed; `both_ways` as for encode_input. Where
// unpacking may take long, black-and-white pictures, those in a fax code too,
// are taken out and coded pixel by pixel (bitmap_coding.hpp), and `next` packs
// the rest. A picture is taken only when a part of it, tried, comes out smaller
// than any other coding makes it; none is taken from a file that is packed whole.
std::vector<std::uint8_t> encode_bitmaps(std::span<const std::uint8_t> input, const CompressOptions& options, bool both_ways, Pace* pace,
                                         std::vector<std::uint8_t> (*next)(std::span<const std::uint8_t>, const CompressOptions&, bool, Pace*))
{
    using bitmap_detail::Bitmap;
    const auto otherwise = [&] { return next(input, options, both_ways, pace); };
    // With no limit at all, the coding beside the paced one does it.
    const bool twice = pace != nullptr && pace->beside_another;
    if (!goes_slowest(options, pace) || twice || !may_transform(input, options))
        return otherwise();
    BitmapTransform t;
    t.pictures = find_fax_bitmaps(input, options.member_starts);
    // What looks like a picture by its bytes is none where a fax code is.
    for (const std::size_t faxes = t.pictures.size(); Bitmap& p : find_bitmaps(input, options.member_starts))
        if (std::none_of(t.pictures.begin(), t.pictures.begin() + static_cast<std::ptrdiff_t>(faxes), [&](const Bitmap& f) { return f.begin < p.begin + p.bytes() && p.begin < f.begin + f.fax_bytes; }))
            t.pictures.push_back(std::move(p));
    if (t.pictures.empty())
        return otherwise();
    std::sort(t.pictures.begin(), t.pictures.end(), [](const Bitmap& a, const Bitmap& b) { return a.begin < b.begin; });
    const std::vector<SampleRange> skip = files_kept_whole(input, options.member_starts);
    std::erase_if(t.pictures, [&](const Bitmap& p) { return std::any_of(skip.begin(), skip.end(), [&](const SampleRange& r) { return p.begin < r.end && r.begin < p.begin + p.in_input(); }); });
    // The trial, on whole rows from the middle, against the slowest coders,
    // which a pace that gets here has time for, too.
    constexpr std::size_t kTried = std::size_t{1} << 17, kEntry = 16;  // bytes, of the table
    CompressOptions slowest;
    slowest.context_model = true;
    slowest.level = kMaxLevel;
    std::vector<char> pays(t.pictures.size(), 0);
    const auto attempt = [&](std::size_t k) {
        Bitmap part = t.pictures[k];
        if (part.fax_bytes != 0) {
            // Against its fax code, which no coder here makes much smaller.
            const std::vector<std::uint8_t> rows = bitmap_detail::rows_of(part, input);
            const std::size_t all = part.rows;
            part.rows = std::min(all, std::max<std::size_t>(kTried / part.row, 16));
            const std::uint8_t* const middle = rows.data() + (all - part.rows) / 2 * part.row;
            bitmap_detail::look_at(part, middle);
            const std::size_t size = bitmap_detail::encode_bitmap(part, middle).size() + kEntry;
            FaxForm form;
            form.columns = part.fax.columns;
            const std::vector<std::uint8_t> fax = write_fax(form, middle, part.rows);
            pays[k] = size * 20 < fax.size() * 19 && size * 20 < modelled_size(fax) * 19;
            t.pictures[k].ones = part.ones;
            return;
        }
        part.rows = std::min(part.rows, std::max<std::size_t>(kTried / part.row, 16));
        part.begin += (t.pictures[k].rows - part.rows) / 2 * part.row;
        const std::span<const std::uint8_t> bytes = input.subspan(static_cast<std::size_t>(part.begin), static_cast<std::size_t>(part.bytes()));
        bitmap_detail::look_at(part, bytes.data());
        const std::size_t size = bitmap_detail::encode_bitmap(part, bytes.data()).size() + kEntry;
        pays[k] = size * 20 < modelled_size(bytes) * 19 && size * 20 < encode_samples(bytes, slowest, both_ways).size() * 19;
        t.pictures[k].ones = part.ones;
    };
    // The largest first, some at a time, until none of them pays: an input may
    // hold thousands of stretches that look like pictures and are tables.
    constexpr std::size_t kAtATime = 16;
    std::vector<std::size_t> order(t.pictures.size());
    std::iota(order.begin(), order.end(), std::size_t{0});
    std::stable_sort(order.begin(), order.end(), [&](std::size_t a, std::size_t b) { return t.pictures[a].bytes() > t.pictures[b].bytes(); });
    for (std::size_t done = 0; done < order.size();) {
        const std::span<const std::size_t> now = std::span(order).subspan(done, std::min(kAtATime, order.size() - done));
        bitmap_detail::for_each_bitmap(now.size(), bitmap_detail::kBitmapThreads, [&](std::size_t k) { attempt(now[k]); });
        if (std::none_of(now.begin(), now.end(), [&](std::size_t k) { return pays[k] != 0; }))
            break;
        done += now.size();
    }
    for (std::size_t k = t.pictures.size(); k-- > 0;)
        if (pays[k] == 0)
            t.pictures.erase(t.pictures.begin() + static_cast<std::ptrdiff_t>(k));
    bound_faxes(t.pictures, input.size());
    if (t.pictures.empty())
        return otherwise();
    join_bitmaps(t.pictures);
    // The memory of the largest sheets that unpack at the same time, or, under a limit, of one.
    std::vector<std::uint64_t> each;
    for (const bitmap_detail::Sheet& s : bitmap_detail::sheets_of(t.pictures))
        each.push_back(bitmap_detail::Coder<true>::memory(s.all.row, s.all.rows) + s.all.bytes());
    std::sort(each.begin(), each.end(), std::greater<>());
    const std::size_t at_once = pace != nullptr && pace->memory != 0 ? 1 : std::min(bitmap_detail::kBitmapThreads, each.size());
    const std::uint64_t memory = std::accumulate(each.begin(), each.begin() + static_cast<std::ptrdiff_t>(at_once), std::uint64_t{input.size()});
    if (pace != nullptr && !pace->memory_fits(memory)) {
        pace->fell_short();
        return otherwise();
    }
    take_bitmaps(input, options.member_starts, bitmap_detail::kBitmapThreads, t);
    if (pace != nullptr) {
        std::int64_t all = 0, longest = 0;
        for (const Bitmap& p : t.pictures)
            all += static_cast<std::int64_t>(p.fax_bytes) * unpack_time::kFaxByte;
        for (const std::uint64_t pixels : t.pixels) {
            const std::int64_t time = static_cast<std::int64_t>(pixels) * unpack_time::kBitmapPixel;
            all += time;
            longest = std::max(longest, time);
        }
        const std::int64_t time = at_once == 1 ? all : unpack_time::spread(all, longest);
        if (!pace->fits(time))
            return otherwise();
        pace->take(time);
    }
    std::vector<std::uint8_t> out{static_cast<std::uint8_t>(kByteCodes | kCodeRegions)};
    write_code_regions(out, {CodeRegion{0, input.size(), CodeKind::kBitmaps}});
    write_bitmap_table(out, t, at_once);
    if (!t.rest.empty()) {
        CompressOptions inner = options;
        inner.member_starts = std::move(t.member_starts);
        const Holding holding(pace, memory);
        const std::vector<std::uint8_t> packed = next(t.rest, inner, both_ways, pace);
        out.insert(out.end(), packed.begin(), packed.end());
    }
    return out;
}

// Takes off `pace` what writing the deflate data of `streams` again takes,
// and unpacking `more` bytes more; false, and nothing is taken, when it does
// not reach.
template <class Stream>
bool take_replays(const std::vector<Stream>& streams, std::size_t more, Pace& pace)
{
    Load load;
    for (const Stream& s : streams)
        load = load + replay_load(deflate_replay(s.code), s.decoded);
    const std::int64_t time = load.time() + unpack_time::byte_codes(0, more);
    if (!pace.fits(time))
        return false;
    pace.take(time);
    return true;
}

// The packed stream of `input`, as encode_stream makes it once the deflate
// members of ZIP and gzip files are decompressed; `both_ways` as for
// encode_input.
std::vector<std::uint8_t> encode_documents(std::span<const std::uint8_t> input, const CompressOptions& options, bool both_ways, Pace* pace = nullptr)
{
    // PDF documents (pdf_coding.hpp): the stream of the input with its zlib
    // streams decompressed in place, after the table that writes them again.
    // Context models, for the smallest output, take every stream; the other
    // codings leave as they are the streams that decompress into 8 times
    // their size or more, which pack much more slowly decompressed for
    // little gain.
    if (may_transform(input, options) && (pace == nullptr || (holds(input, "%PDF-") && pace->left() > 0))) {
        constexpr std::size_t kMaxRatio = 8;
        const bool models = options.context_model && !options.token_cells;
        PdfTransform pdf = transform_pdf(input, options.member_starts, models ? SIZE_MAX : kMaxRatio);
        Pace as_it_is = pace != nullptr ? *pace : Pace{};
        if (pace != nullptr && (!pace->memory_fits(unpack_memory::pdf(pdf.transformed.size())) ||
                                !take_replays(pdf.streams, pdf.transformed.size() - std::min(pdf.transformed.size(), input.size()), *pace)))
            pdf.streams.clear();
        if (!pdf.streams.empty()) {
            CompressOptions inner = options;
            inner.member_starts = std::move(pdf.member_starts);
            // The decompressed streams of a document are text here and
            // other data there: what is text is coded both ways, as in the
            // decompressed members of ZIP files.
            std::vector<std::uint8_t> packed;
            {
                const Holding holding(pace, unpack_memory::pdf(pdf.transformed.size()));
                packed = encode_bitmaps(pdf.transformed, inner, true, pace, encode_pdf_text);
            }
            std::vector<std::uint8_t> out{static_cast<std::uint8_t>(kByteCodes | kCodeRegions)};
            write_code_regions(out, {CodeRegion{0, input.size(), CodeKind::kPdf}});
            write_pdf_table(out, pdf);
            out.insert(out.end(), packed.begin(), packed.end());
            // Without the time that writing the streams again takes, coders
            // that did not fit may.
            if (pace != nullptr && pace->was_short()) {
                std::vector<std::uint8_t> other = encode_bitmaps(input, options, both_ways, &as_it_is, encode_samples);
                if (other.size() <= out.size()) {
                    *pace = as_it_is;
                    return other;
                }
            }
            return out;
        }
    }
    return encode_bitmaps(input, options, both_ways, pace, encode_pdf_text);
}

// GIF images (gif_coding.hpp): the stream of the input with the LZW data of
// its pictures decompressed in place, after the table that writes it again;
// the transformed input is coded as the input would be, its PDF documents
// included. Every picture whose LZW data is written again exactly is taken:
// LZW packs pictures far less than the coders after it. Where the unpacking
// time is held to a limit, only when writing the LZW data again and byte
// codes for the larger input fit into it.
std::vector<std::uint8_t> encode_gifs(std::span<const std::uint8_t> input, const CompressOptions& options, bool both_ways, Pace* pace = nullptr)
{
    if (may_transform(input, options) && holds(input, "GIF8") && (pace == nullptr || pace->left() > 0)) {
        GifTransform gifs = transform_gifs(input, options.member_starts);
        if (pace != nullptr && !gifs.pictures.empty()) {
            std::uint64_t pixels = 0;
            for (const GifPicture& g : gifs.pictures)
                pixels += g.pixels;
            const std::int64_t time = static_cast<std::int64_t>(pixels) * unpack_time::kGifPixel +
                                      unpack_time::byte_codes(0, gifs.transformed.size() - std::min(gifs.transformed.size(), input.size()));
            if (pace->memory_fits(unpack_memory::gif(gifs.transformed.size())) && pace->fits(time))
                pace->take(time);
            else
                gifs.pictures.clear();
        }
        if (!gifs.pictures.empty()) {
            // The pixels, where they are coded apart, and everything.
            const std::int64_t work = work_of(options, gifs.transformed.size());
            const ProgressShares shares(options.progress, {goes_slowest(options, pace) ? work : 0, work});
            CompressOptions inner = telling(options, shares, 1);
            std::uint64_t held = unpack_memory::gif(gifs.transformed.size());
            std::vector<std::uint8_t> rest;
            // The pixels by the model of pictures, where unpacking may take
            // long and it codes them smaller than the context models do.
            if (goes_slowest(options, pace)) {
                std::vector<std::uint64_t> starts = gifs.member_starts;
                std::vector<std::uint8_t> without = without_pictures(gifs, starts);
                const std::vector<PalettePicture> pictures = pictures_of(gifs, without);
                std::vector<std::uint8_t> pixels;
                for (const PalettePicture& p : pictures)
                    pixels.insert(pixels.end(), p.pixels.begin(), p.pixels.end());
                // As colours, or else by the indices alone, which takes less time.
                for (const bool colours : {true, false}) {
                    const std::int64_t time = static_cast<std::int64_t>(pixels.size()) * (colours ? unpack_time::kColourPixel : unpack_time::kPalettePixel);
                    // The tables, which gain little from their size, leave most of
                    // the memory to the coder of what stands around the pictures.
                    const auto memory_fits = [&](int b) { return pace == nullptr || pace->memory == 0 || pace->memory_fits(held + palette_detail::memory(b, colours) * 8); };
                    int bits = palette_detail::table_bits(pixels.size());
                    while (bits > palette_detail::kMinTableBits && !memory_fits(bits))
                        --bits;
                    if (!memory_fits(bits) || (pace != nullptr && !leaves_enough(*pace, input, time)))
                        continue;
                    auto rival = std::async(std::launch::async, [&] { return modelled_size(pixels, shares, 0); });
                    gifs.palette_code = encode_palette_pictures(pictures, bits, colours);
                    if (gifs.palette_code.size() < rival.get()) {
                        gifs.palette_bits = bits;
                        gifs.colours = colours;
                        held += palette_detail::memory(bits, colours);
                        for (GifPicture& g : gifs.pictures)
                            g.flags |= kGifApart;
                        rest = std::move(without);
                        gifs.member_starts = std::move(starts);
                        if (pace != nullptr)
                            pace->take(time);
                    }
                    break;
                }
            }
            inner.member_starts = std::move(gifs.member_starts);
            std::vector<std::uint8_t> packed;
            {
                const Holding holding(pace, held);
                packed = encode_documents(rest.empty() ? gifs.transformed : rest, inner, both_ways, pace);
            }
            std::vector<std::uint8_t> out{static_cast<std::uint8_t>(kByteCodes | kCodeRegions)};
            write_code_regions(out, {CodeRegion{0, input.size(), CodeKind::kGif}});
            write_gif_table(out, gifs);
            out.insert(out.end(), packed.begin(), packed.end());
            return out;
        }
    }
    return encode_documents(input, options, both_ways, pace);
}

// Which tables of Alpha programs in `input` are coded by coders of their own
// (object_tables.hpp): where unpacking may take long, as far as the memory and
// the time reach; the time they take is taken off the pace.
TableChoice choose_tables(const TableSizes& sizes, std::span<const std::uint8_t> input, const CompressOptions& options, Pace* pace)
{
    if (!goes_slowest(options, pace))
        return {};
    if (pace == nullptr)
        return {true, true};
    const auto take = [&](std::uint64_t memory, std::int64_t time) {
        if (!pace->memory_fits(memory + input.size()) || !leaves_enough(*pace, input, time))
            return false;
        pace->take(time);
        return true;
    };
    TableChoice choice;
    choice.others = take(table_memory(sizes), static_cast<std::int64_t>(sizes.functions) * unpack_time::kTableFunction + static_cast<std::int64_t>(sizes.symbols) * unpack_time::kTableSymbolByte +
                                                  static_cast<std::int64_t>(sizes.words) * unpack_time::kTableDataByte + static_cast<std::int64_t>(sizes.relocations) * unpack_time::kTableRelocation);
    choice.names = take(table_name_memory(sizes), static_cast<std::int64_t>(sizes.names) * unpack_time::kTableNameByte);
    return choice;
}

// SQLite databases (database_coding.hpp): the stream of the input with each
// database as the columns of its tables, after the table that says where they
// stood; the transformed input is coded as the input would be. Every database
// that comes back exactly is taken, unless its streams look to pack no
// smaller. Where the unpacking time or memory is held to a limit, only when
// putting them together again fits into it.
std::vector<std::uint8_t> encode_databases(std::span<const std::uint8_t> input, const CompressOptions& options, bool both_ways, Pace* pace = nullptr)
{
    if (may_transform(input, options) && holds(input, database_detail::kMagic) && (pace == nullptr || pace->left() > 0)) {
        // Rows or columns, and whether to open a database at all, by what the
        // lowest level packs them to: texts as words where they may be coded so,
        // which finds repeats among keys that byte codes do not.
        CompressOptions quick;
        quick.level = kMinLevel;
        (options.token_cells || options.context_model || goes_slowest(options, pace) ? quick.token_cells : quick.byte_codes) = true;
        const auto size_of = [&](std::span<const std::uint8_t> bytes) -> std::uint64_t { return encode_gifs(bytes, quick, false).size(); };
        DatabaseTransform t = transform_databases(input, options.member_starts, size_of);
        Pace as_it_is = pace != nullptr ? *pace : Pace{};
        if (pace != nullptr && !t.databases.empty()) {
            std::uint64_t size = 0;
            for (const DatabaseEntry& e : t.databases)
                size += e.size;
            const std::int64_t time = static_cast<std::int64_t>(size) * unpack_time::kDatabaseByte +
                                      static_cast<std::int64_t>(t.values) * unpack_time::kDatabaseValue + static_cast<std::int64_t>(t.sorted) * unpack_time::kSortedValue +
                                      unpack_time::byte_codes(0, t.transformed.size() - std::min(t.transformed.size(), input.size()));
            if (pace->memory_fits(unpack_memory::databases(t.transformed.size(), t.held)) && pace->fits(time))
                pace->take(time);
            else
                t.databases.clear();
        }
        if (!t.databases.empty()) {
            CompressOptions inner = options;
            inner.member_starts = std::move(t.member_starts);
            std::vector<std::uint8_t> packed;
            {
                const Holding holding(pace, unpack_memory::opened_databases(t.transformed.size()));
                packed = encode_gifs(t.transformed, inner, both_ways, pace);
            }
            std::vector<std::uint8_t> out{static_cast<std::uint8_t>(kByteCodes | kCodeRegions)};
            write_code_regions(out, {CodeRegion{0, input.size(), CodeKind::kDatabases}});
            write_database_table(out, t);
            out.insert(out.end(), packed.begin(), packed.end());
            // Without the databases where the packed file may not be as small
            // (kMaxExpansion), and as in encode_documents.
            if (input.size() > out.size() * kMaxExpansion) {
                if (pace != nullptr)
                    *pace = as_it_is;
                return encode_gifs(input, options, both_ways, pace);
            }
            if (pace != nullptr && pace->was_short()) {
                std::vector<std::uint8_t> other = encode_gifs(input, options, both_ways, &as_it_is);
                if (other.size() <= out.size()) {
                    *pace = as_it_is;
                    return other;
                }
            }
            return out;
        }
    }
    return encode_gifs(input, options, both_ways, pace);
}

// The ECOFF files of Alpha programs in `input` (object_coding.hpp): the
// streams of their sections by kind, each coded as an input of its own, up to
// four at once. Under a pace they are coded one after the other, as each
// takes its time off it; under a memory limit they are unpacked so too.
std::vector<std::uint8_t> encode_objects(std::span<const std::uint8_t> input, const CompressOptions& options, bool both_ways, Pace* pace = nullptr)
{
    std::optional<ObjectStreams> streams;
    if (may_transform(input, options))
        streams = split_objects(input, find_programs(input), [&](const TableSizes& sizes) { return choose_tables(sizes, input, options, pace); });
    std::uint64_t held = 0;
    if (streams)
        for (const std::vector<std::uint8_t>& stream : *streams)
            held += stream.size();
    if (pace != nullptr && !pace->memory_fits(held + unpack_memory::kLittle))
        held += unpack_memory::kGivenBack;
    if (!streams || (pace != nullptr && !pace->memory_fits(unpack_memory::byte_codes_with(held))))
        return encode_databases(input, options, both_ways, pace);
    CompressOptions inner = options;
    inner.member_starts.clear();
    std::vector<std::int64_t> work_of_streams;
    for (const std::vector<std::uint8_t>& stream : *streams)
        work_of_streams.push_back(work_of(options, stream.size()));
    const ProgressShares shares(options.progress, std::move(work_of_streams));
    std::array<std::vector<std::uint8_t>, kPackedObjectStreams> packed;
    std::atomic<std::size_t> next{0};
    const auto work = [&] {
        for (std::size_t n; (n = next++) < kPackedObjectStreams;) {
            const std::size_t k = object_detail::kStreamOrder[n];
            if (!(*streams)[k].empty())
                packed[k] = encode_databases((*streams)[k], telling(inner, shares, k), both_ways, pace);
        }
    };
    {
        const Holding holding(pace, held);
        std::vector<std::future<void>> others;
        if (pace == nullptr)
            for (std::size_t t = 1; t < kMaxObjectThreads; ++t)
                others.push_back(std::async(std::launch::async, work));
        work();
        for (std::future<void>& f : others)
            f.get();
    }
    std::vector<std::uint8_t> out{static_cast<std::uint8_t>(kByteCodes | kCodeRegions)};
    write_code_regions(out, {CodeRegion{0, input.size(), CodeKind::kObjects}});
    const bool tables = !(*streams)[static_cast<std::size_t>(ObjectStream::kBegins)].empty();
    out.push_back(static_cast<std::uint8_t>((pace != nullptr && pace->memory != 0 ? std::uint8_t{1} : kMaxObjectThreads) | (tables ? kTableStreams : 0)));
    for (std::size_t k = 0; k < (tables ? kObjectStreams : kPlainObjectStreams); ++k) {
        write_varint(out, (*streams)[k].size());
        if (k < kPackedObjectStreams && !(*streams)[k].empty())
            write_varint(out, packed[k].size());
    }
    for (std::size_t k = 0; k < kObjectStreams; ++k) {
        const std::vector<std::uint8_t>& stream = k < kPackedObjectStreams ? packed[k] : (*streams)[k];
        out.insert(out.end(), stream.begin(), stream.end());
    }
    return out;
}

// Programs (program_coding.hpp): the stream of the input with zeros in place
// of the checksums that follow from its pages, of the relocation tables that
// follow from the programs and, where unpacking may take long (the context
// models at the highest level, or a pace with time over), of its Arm, Intel
// and Alpha code, after the table with the code of the instructions, and with
// marks in place of the addresses of functions in the data of these programs.
// The code for a machine is kept only where it is smaller than what the
// context models make of the same bytes; the rest of the input, which nearly
// always goes with it, is packed meanwhile.
std::vector<std::uint8_t> encode_programs(std::span<const std::uint8_t> input, const CompressOptions& options, bool both_ways, Pace* pace = nullptr)
{
    // Less code than this gains too little for a model of its own.
    constexpr std::uint64_t kMinCode = std::uint64_t{1} << 14;
    if (!may_transform(input, options))
        return encode_objects(input, options, both_ways, pace);
    const std::vector<ProgramFile> programs = find_programs(input);
    ProgramTable t;
    t.sums = find_page_sums(input, programs);
    if (pace != nullptr && !t.sums.empty()) {
        std::uint64_t covered = 0;
        for (const program_detail::PageSums& s : t.sums)
            covered += s.covered;
        const std::int64_t time = static_cast<std::int64_t>(covered) * unpack_time::kSummedByte / unpack_time::kCores;
        if (time <= pace->left())
            pace->take(time);
        else
            t.sums.clear();
    }
    std::uint64_t held = 0;  // the memory that unpacking what is coded here takes
    t.relocations = find_relocations(input, programs);
    if (!t.relocations.empty()) {
        t.relocation_code = encode_relocations(input, t.relocations);
        std::int64_t time = 0;
        std::uint64_t largest = 0;
        for (const FileRange& f : t.relocations) {
            const FileRange table = relocation_table(input, f);
            largest = std::max(largest, table.end - table.begin);
            time += static_cast<std::int64_t>(f.end - f.begin) * unpack_time::kSearchedByte + static_cast<std::int64_t>((table.end - table.begin) / 2) * unpack_time::kRelocation;
        }
        if (pace != nullptr) {
            if (time <= pace->left() && pace->memory_fits(relocation_detail::memory(largest))) {
                pace->take(time);
                held += relocation_detail::memory(largest);
            } else {
                t.relocations.clear();
                t.relocation_code.clear();
            }
        }
    }
    // The code of one machine: the sections found by the headers of programs
    // for the first of these, the Alpha files' for the last. It is coded by
    // the light, the plain or the ranked version of the model, which weighs
    // candidates; each of them has smaller code than the one before, for
    // which it takes more memory or more time, and so has the wide model of each.
    struct Version {
        bool light = false, ranked = false, wide = false;
        int bits = 0;  // the size of the tables
        bool operator==(const Version&) const = default;
    };
    struct Part {
        std::vector<std::uint8_t> bytes;
        Version version;
        bool taken = false;
        std::uint64_t instructions = 0;  // known with the code; 0: not yet
        std::future<std::vector<std::uint8_t>> code;
        std::future<std::size_t> rival;
    };
    constexpr std::size_t kAlpha = kMachines;
    std::array<Part, kMachines + 1> parts;
    const auto drop = [&](std::size_t k) {
        parts[k].taken = false;
        if (k == kAlpha) {
            t.alpha.clear();
            t.alpha_code.clear();
        } else {
            t.machines[k] = {};
        }
    };
    const auto of_4_bytes = [](std::size_t k) { return k == kAlpha || static_cast<Machine>(k) == Machine::kArm; };  // all instructions
    const auto time_of = [&](const Part& part, std::size_t k) {
        const unpack_time::CodeTimes& ranked = k == kAlpha ? unpack_time::kAlphaInstruction : of_4_bytes(k) ? unpack_time::kArmInstruction : unpack_time::kX86Byte;
        const unpack_time::CodeTimes& each = part.version.ranked ? ranked : of_4_bytes(k) ? unpack_time::kPlainInstruction : unpack_time::kPlainX86Byte;
        return static_cast<std::int64_t>(of_4_bytes(k) ? part.bytes.size() / 4 : part.bytes.size()) * (part.version.wide ? each.wide : each.narrow);
    };
    std::uint64_t alpha_tables = 0;  // the memory beside the model for Alpha's code
    const auto time_fits = [&] {
        std::int64_t all = 0;
        for (std::size_t k = 0; k < parts.size(); ++k)
            all += parts[k].taken ? time_of(parts[k], k) : 0;
        return pace == nullptr || all + unpack_time::context_models(pace->packed()) <= pace->left();
    };
    const auto memory_fits = [&] {
        std::uint64_t all = unpack_memory::kByteCodes + held;
        for (std::size_t k = 0; k < parts.size(); ++k) {
            const Part& part = parts[k];
            const Version& v = part.version;
            if (!part.taken)
                continue;
            if (k == kAlpha) {
                all += alpha_tables + alpha_memory(part.bytes.size(), v.bits, v.wide, v.light);
            } else {
                MachineCode m;
                m.light = v.light, m.ranked = v.ranked, m.wide = v.wide, m.bits = v.bits;
                all += code_memory(static_cast<Machine>(k), m, part.bytes.size(), part.instructions);
            }
        }
        return pace == nullptr || pace->memory_fits(all);
    };
    // Chooses the versions for all code in `parts` that is `taken`, and
    // whether it still is. Under a pace, each gets the best one for which the
    // time left is enough, and for the context models of all the rest, and
    // for which the memory is. No code gets a better one before all others
    // have got the one below it, where they can: it gains more there.
    const auto choose = [&] {
        std::array<bool, kMachines + 1> wanted{};
        std::array<int, kMachines + 1> usual{};
        for (std::size_t k = 0; k < parts.size(); ++k) {
            wanted[k] = parts[k].taken;
            usual[k] = program_detail::table_bits(of_4_bytes(k) ? Machine::kArm : Machine::kX86, parts[k].bytes.size());
            parts[k].taken = false;
        }
        enum Round { kLightOnes, kPlainOnes, kRankedOnes, kWideOnes };
        for (const Round round : {kLightOnes, kPlainOnes, kRankedOnes, kWideOnes})
            for (std::size_t k = 0; k < parts.size(); ++k) {
                Part& part = parts[k];
                if (!wanted[k] || (k == kAlpha && round == kPlainOnes) || (round == kWideOnes && (!part.taken || !may_go_wide(options, pace))))
                    continue;
                const bool was_taken = part.taken;
                const Version old = part.version;
                if (round == kWideOnes)
                    part.version.wide = true;
                else
                    part.version = {.light = round == kLightOnes, .ranked = round == kRankedOnes};
                // The wide model of the ranked version gains no more than half the tables cost: it is taken with whole ones only.
                part.version.bits = part.version.ranked && part.version.wide ? usual[k] : program_detail::kMinTableBits;
                part.taken = true;
                if (!time_fits() || !memory_fits()) {
                    part.taken = was_taken;
                    part.version = old;
                }
            }
        // The largest tables that fit: halved as often for each machine, and then larger one by one.
        std::array<int, kMachines + 1> least{};
        for (std::size_t k = 0; k < parts.size(); ++k)
            least[k] = parts[k].version.bits;
        for (int less = 0; less <= instruction_detail::kMaxTableBits; ++less) {
            for (std::size_t k = 0; k < parts.size(); ++k)
                parts[k].version.bits = std::max(usual[k] - less, least[k]);
            if (memory_fits())
                break;
        }
        for (std::size_t k = 0; k < parts.size(); ++k)
            while (parts[k].taken && parts[k].version.bits < usual[k]) {
                ++parts[k].version.bits;
                if (!memory_fits()) {
                    --parts[k].version.bits;
                    break;
                }
            }
        for (std::size_t k = 0; k < parts.size(); ++k) {
            const Version& v = parts[k].version;
            if (!parts[k].taken) {
                drop(k);
                continue;
            }
            if (pace != nullptr)
                pace->take(time_of(parts[k], k));
            if (k == kAlpha) {
                t.alpha_light = v.light, t.alpha_wide = v.wide, t.alpha_bits = v.bits;
            } else {
                MachineCode& m = t.machines[k];
                m.light = v.light, m.ranked = v.ranked, m.wide = v.wide, m.bits = v.bits;
            }
        }
    };
    const Pace before = pace != nullptr ? *pace : Pace{};
    if (goes_slowest(options, pace) && !programs.empty()) {
        const auto gather = [&](const auto& sections, std::uint64_t unit) {
            std::vector<std::uint8_t> bytes;
            for (const auto& s : sections) {
                const std::span<const std::uint8_t> b = input.subspan(static_cast<std::size_t>(s.offset), static_cast<std::size_t>(s.size / unit * unit));
                bytes.insert(bytes.end(), b.begin(), b.end());
            }
            return bytes;
        };
        auto sections = find_code_sections(input, programs);
        for (std::size_t k = 0; k < kMachines; ++k) {
            parts[k].bytes = gather(sections[k], 1);
            t.machines[k].sections = std::move(sections[k]);
        }
        for (const ProgramFile& f : programs)
            if (f.format == ProgramFormat::kEcoff)
                t.alpha.push_back(f.range);
        const std::vector<AlphaCode> alpha = find_alpha_code(input, t.alpha, false);
        parts[kAlpha].bytes = gather(alpha, 4);
        // While the code is unpacked, what the tables of the files took is not all given back: up to the size of the files and 4 MiB.
        alpha_tables = std::uint64_t{4} << 20;
        for (const AlphaCode& c : alpha)
            alpha_tables += c.memory();
        for (const FileRange& f : t.alpha)
            alpha_tables += f.end - f.begin;
        for (Part& part : parts)
            part.taken = part.bytes.size() >= kMinCode;
        choose();
    }
    if (t.empty())
        return encode_objects(input, options, both_ways, pace);
    // What is unpacked before the code, and what it says of it.
    static_assert(kAlpha == kMachines);
    const auto leave_out = [&] {
        std::vector<std::uint8_t> now = without_programs(input, t);
        t.names.clear();
        if (!t.asks())
            return now;
        t.names = take_name_tables(now, programs);
        std::uint64_t symbols = 0, most = 0;
        for (const NameTables& n : t.names) {
            symbols += n.symbols;
            most = std::max(most, n.symbols);
        }
        if (const std::int64_t time = static_cast<std::int64_t>(symbols) * unpack_time::kSymbol; pace != nullptr) {
            if (time + unpack_time::context_models(pace->packed()) <= pace->left() && pace->memory_fits(unpack_memory::kByteCodes + name_memory(most))) {
                pace->take(time);
            } else {
                t.names.clear();
                now = without_programs(input, t);
            }
        }
        return now;
    };
    std::vector<std::uint8_t> rest = leave_out();
    std::vector<CodeHints> hints;
    if (t.asks())
        hints = find_code_hints(rest);
    // The code of each machine by its own model and by the context models, and the rest.
    CompressOptions models;
    models.level = options.level;
    models.context_model = true;
    std::vector<std::int64_t> work;
    for (const Part& part : parts)
        work.push_back(part.taken ? static_cast<std::int64_t>(part.bytes.size()) * (options.level == kMaxLevel ? 2 * kFieldWork : kFieldWork) : 0);
    for (const Part& part : parts)
        work.push_back(part.taken ? work_of(models, part.bytes.size()) : 0);
    work.push_back(work_of(options, rest.size()));
    const ProgressShares shares(options.progress, std::move(work));
    const auto rest_of = [&] {
        // The code asks for the addresses of functions around it, which `rest` keeps.
        std::vector<std::uint8_t> marked = rest;
        t.addresses = {};
        if (t.asks()) {
            std::uint64_t functions = 0;
            for (const CodeHints& p : hints)
                functions += p.starts.size();
            const std::size_t addresses = take_addresses(marked, hints, t.addresses);
            const std::int64_t time = static_cast<std::int64_t>(addresses) * unpack_time::kAddress;
            if (addresses != 0 && pace != nullptr) {
                if (time + unpack_time::context_models(pace->packed()) <= pace->left() && pace->memory_fits(unpack_memory::kByteCodes + address_memory(addresses, functions))) {
                    pace->take(time);
                } else {
                    t.addresses = {};
                    marked = rest;
                }
            }
        }
        take_name_places(marked, t.names);
        // What is coded here is unpacked after the rest: the two are never in memory at once.
        return encode_objects(marked, telling(options, shares, 2 * parts.size()), both_ways, pace);
    };
    std::array<std::uint64_t, kMachines + 1> instructions{};
    for (std::size_t k = 0; k < parts.size(); ++k) {
        Part& part = parts[k];
        if (!part.taken)
            continue;
        if (k == kAlpha)
            part.code = std::async(std::launch::async, [&, k] {
                std::vector<std::uint8_t> code = encode_alpha(input, t.alpha, t.alpha_bits, t.alpha_wide, t.alpha_light, shares[k]);
                shares.finish(k);
                return code;
            });
        else
            part.code = std::async(std::launch::async, [&, k] {
                std::vector<std::uint8_t> code = encode_machine_code(static_cast<Machine>(k), t.machines[k], part.bytes, hints, shares[k], &instructions[k]);
                shares.finish(k);
                return code;
            });
        // The context models get Arm code transformed (code_filter.hpp), as in an input of its own.
        part.rival = std::async(std::launch::async, [&, k] {
            std::vector<std::uint8_t> bytes = part.bytes;
            if (k == static_cast<std::size_t>(Machine::kArm))
                filter_code(bytes, {CodeRegion{0, bytes.size(), CodeKind::kArm64}}, true);
            return modelled_size(bytes, shares, parts.size() + k);
        });
    }
    // Waits for the code, and leaves in the input what the context models make
    // smaller, as they do of code of which there are several copies. Then, and
    // where some code has so many instructions that the memory allowed is not
    // enough, the versions are chosen again. Returns whether `rest` has to be packed again.
    const auto settle = [&] {
        bool dropped = false;
        std::array<Version, kMachines + 1> old{};
        for (std::size_t k = 0; k < parts.size(); ++k) {
            Part& part = parts[k];
            if (!part.taken)
                continue;
            std::vector<std::uint8_t>& code = k == kAlpha ? t.alpha_code : t.machines[k].code;
            code = part.code.get();
            part.instructions = instructions[k];
            old[k] = part.version;
            if (code.size() >= part.rival.get()) {
                drop(k);
                dropped = true;
            }
        }
        if (!dropped && memory_fits())
            return false;
        if (pace != nullptr) {
            *pace = before;
            choose();
        }
        // A header may lie in what it calls code: it is there only where that code is left in the input.
        std::vector<std::uint8_t> now = leave_out();
        std::vector<CodeHints> other = t.asks() ? find_code_hints(now) : std::vector<CodeHints>();
        const bool same = same_code_hints(hints, other);
        for (std::size_t k = 0; k < kMachines; ++k)
            if (parts[k].taken && (!same || parts[k].version != old[k]))
                t.machines[k].code = encode_machine_code(static_cast<Machine>(k), t.machines[k], parts[k].bytes, other);
        if (parts[kAlpha].taken && parts[kAlpha].version != old[kAlpha])
            t.alpha_code = encode_alpha(input, t.alpha, t.alpha_bits, t.alpha_wide, t.alpha_light);
        rest = std::move(now);
        hints = std::move(other);
        return true;
    };
    // Little code is waited for, as packing the rest twice would take longer.
    std::uint64_t code_bytes = 0;
    for (const Part& part : parts)
        code_bytes += part.taken ? part.bytes.size() : 0;
    std::vector<std::uint8_t> packed;
    const bool little = code_bytes * 8 <= input.size();
    if (!little)
        packed = rest_of();
    if (settle() || little) {
        if (t.empty())
            return encode_objects(input, options, both_ways, pace);
        packed = rest_of();
    }
    std::vector<std::uint8_t> out{static_cast<std::uint8_t>(kByteCodes | kCodeRegions)};
    write_code_regions(out, {CodeRegion{0, input.size(), CodeKind::kMachineCode}});
    write_program_table(out, t);
    out.insert(out.end(), packed.begin(), packed.end());
    return out;
}

// A tar archive (tar_coding.hpp): the stream of the archive with its files
// sorted by kind, after the table that says how they were. For the smallest
// code only, where nothing limits unpacking.
std::vector<std::uint8_t> encode_archive(std::span<const std::uint8_t> input, const CompressOptions& options, bool both_ways, Pace* pace = nullptr)
{
    if (pace == nullptr && options.time_allowed == kNoTimeLimit && options.member_starts.size() <= 1 && may_transform(input, options)) {
        const TarTransform t = sort_tar(input);
        if (!t.transformed.empty()) {
            const std::vector<std::uint8_t> packed = encode_programs(t.transformed, options, both_ways, pace);
            std::vector<std::uint8_t> out{static_cast<std::uint8_t>(kByteCodes | kCodeRegions)};
            write_code_regions(out, {CodeRegion{0, input.size(), CodeKind::kTarOrder}});
            write_tar_table(out, t.table);
            out.insert(out.end(), packed.begin(), packed.end());
            return out;
        }
    }
    return encode_programs(input, options, both_ways, pace);
}

// ZIP and gzip files (zip_coding.hpp): the stream of the input with the
// deflate data of its members decompressed in place, after the table that
// writes them again; the transformed input is coded the same way, looking
// for members only inside the members decompressed (`within`; everywhere
// when null), as long as fewer than kMaxZipLayers transforms nest (`layer`
// of them already do). Then the PDF documents are coded as those of any
// input, and the decompressed members' text both ways. Every member is
// taken, however much it decompresses into: unlike a PDF stream, a member is
// mostly whole files that a general compressor packed.
std::vector<std::uint8_t> encode_members(std::span<const std::uint8_t> input, const CompressOptions& options, const std::vector<ZipRange>* within,
                                         int layer, Pace* pace = nullptr)
{
    if (layer < zip_detail::kMaxZipLayers && may_transform(input, options) &&
        (pace == nullptr || ((holds(input, "PK\x03\x04") || holds(input, "\x1F\x8B\x08")) && pace->left() > 0))) {
        ZipTransform zip = transform_zip(input, options.member_starts, within);
        Pace as_it_is = pace != nullptr ? *pace : Pace{};
        if (pace != nullptr && (!pace->memory_fits(unpack_memory::zip(zip.transformed.size())) ||
                                !take_replays(zip.members, zip.transformed.size() - std::min(zip.transformed.size(), input.size()), *pace)))
            zip.members.clear();
        if (!zip.members.empty()) {
            CompressOptions inner = options;
            inner.member_starts = std::move(zip.member_starts);
            std::vector<std::uint8_t> packed;
            {
                const Holding holding(pace, unpack_memory::zip(zip.transformed.size()));
                packed = encode_members(zip.transformed, inner, &zip.decompressed, layer + 1, pace);
            }
            std::vector<std::uint8_t> out{static_cast<std::uint8_t>(kByteCodes | kCodeRegions)};
            write_code_regions(out, {CodeRegion{0, input.size(), CodeKind::kZip}});
            write_zip_table(out, zip);
            out.insert(out.end(), packed.begin(), packed.end());
            // As in encode_documents.
            if (pace != nullptr && pace->was_short()) {
                std::vector<std::uint8_t> other = encode_programs(input, options, layer > 0, &as_it_is);
                if (other.size() <= out.size()) {
                    *pace = as_it_is;
                    return other;
                }
            }
            return out;
        }
    }
    return encode_archive(input, options, layer > 0, pace);
}

// The packed stream of `input` with the slices of its H.264 videos coded by
// their model (video_coding.hpp): the input without their slice data, after
// the table that holds the code of their decisions. Nothing when it holds
// none.
std::vector<std::uint8_t> encode_video(std::span<const std::uint8_t> input, const CompressOptions& options, Pace* pace = nullptr)
{
    // A byte of a video takes about as long as two of other data.
    const std::int64_t work = work_of(options, input.size());
    const ProgressShares shares(options.progress, {2 * work, work / 16});
    VideoTransform video = transform_video(input, options.member_starts, video_detail::segment_bytes_for(input.size()), shares[0]);
    if (video.entries.empty())
        return {};
    if (pace != nullptr) {
        const auto slices = static_cast<std::int64_t>(input.size() - video.reduced.size());
        const Load load{slices * unpack_time::kVideoByte,
                        std::min(slices, static_cast<std::int64_t>(video_detail::segment_bytes_for(input.size()))) * unpack_time::kVideoByte};
        if (load.time() > pace->left() || !pace->memory_fits(unpack_memory::kVideo))
            return {};
        pace->take(load.time());
    }
    CompressOptions inner = telling(options, shares, 1);
    const VideoPlaces places(video);
    for (std::uint64_t& s : inner.member_starts)
        s = places.reduced(static_cast<std::size_t>(s));
    const std::vector<std::uint8_t> packed = encode_input(video.reduced, inner, false, pace);
    std::vector<std::uint8_t> out{static_cast<std::uint8_t>(kByteCodes | kCodeRegions)};
    write_code_regions(out, {CodeRegion{0, input.size(), CodeKind::kVideo}});
    write_video_table(out, video);
    out.insert(out.end(), packed.begin(), packed.end());
    return out;
}

// About how small a general coder packs `input`, for an estimate of xz's
// time: byte codes at the lowest level pack it, or four parts of `part`
// bytes of a larger input, less a tenth, which the higher levels and xz
// save beyond.
std::uint64_t packed_estimate(std::span<const std::uint8_t> input, std::size_t part)
{
    constexpr std::size_t kParts = 4;
    CompressOptions fast;
    fast.level = kMinLevel;
    fast.byte_codes = true;
    if (input.size() <= part * kParts)
        return encode_unfiltered(input, fast).size() * std::uint64_t{9} / 10;
    std::vector<std::future<std::size_t>> parts;
    for (std::size_t k = 0; k < kParts; ++k)
        parts.push_back(std::async(std::launch::async, [&, k] {
            return encode_unfiltered(input.subspan((input.size() - part) / (kParts - 1) * k, part), fast).size();
        }));
    std::uint64_t packed = 0;
    for (std::future<std::size_t>& p : parts)
        packed += p.get();
    return packed * 9 / 10 * (input.size() / 1024) / (part * kParts / 1024);
}

// xz's estimated time for `input`, less what byte codes take for all of it
// when they pack it to `packed` bytes (0: to be estimated). A twentieth of
// xz's time stays unused, as the estimates are not exact.
std::int64_t Pace::time_beyond_byte_codes(std::span<const std::uint8_t> input, std::uint64_t packed, std::uint32_t allowed)
{
    std::uint64_t stored = 0;
    for (const SampleRange& r : random_runs(input))
        stored += r.end - r.begin;
    packed = std::max(packed != 0 ? packed : packed_estimate(input), stored);
    return unpack_time::xz(input.size(), packed, stored) * 19 / 20 * allowed / 100 - unpack_time::byte_codes(packed, input.size());
}

// Whether neither the time nor the memory of unpacking is limited: the input
// is then coded twice, at a pace and without one (encode_stream).
bool without_limits(const CompressOptions& options)
{
    return options.xz_speed && options.time_allowed == kNoTimeLimit && options.memory_allowed == 0 && !options.raw_speed;
}

// The packed stream of `input` that unpacks no slower than xz does
// (CompressOptions::xz_speed): how small a general coder packs it says how
// long xz would unpack, and what byte codes leave of that time goes to the
// other coders.
std::vector<std::uint8_t> encode_at_xz_speed(std::span<const std::uint8_t> input, const CompressOptions& options)
{
    CompressOptions codes = options;
    codes.xz_speed = codes.token_cells = codes.context_model = false;
    codes.byte_codes = true;
    codes.spare_time = nullptr;
    if (!may_transform(input, codes) || input.empty())
        return encode_input(input, codes);
    Pace pace(input, options.spare_time != nullptr ? *options.spare_time : 0);
    pace.raws = options.raw_speed;
    pace.allowed = std::clamp<std::uint32_t>(options.time_allowed, 100, 10'000'000);
    pace.memory = options.memory_allowed;
    pace.beside_another = without_limits(options);
    pace.no_time_limit = options.time_allowed == kNoTimeLimit;
    pace.spare_unused = options.spare_time == nullptr || options.last_input;
    std::vector<std::uint8_t> out;
    // Videos never fit into the time of their own file. Coding their slices
    // takes much longer than finding that they do not fit, so they are tried
    // only where half the input would.
    if (pace.has_more() && static_cast<std::int64_t>(input.size() / 2) * unpack_time::kVideoByte / unpack_time::kCores <= pace.left())
        out = encode_video(input, codes, &pace);
    if (out.empty())
        out = encode_members(input, codes, nullptr, 0, &pace);
    if (options.spare_time != nullptr)
        *options.spare_time = std::max<std::int64_t>(pace.left_for(out.size()), 0);
    return out;
}

// encode_stream, which tells the progress as one share of one: so it is told
// by one thread at a time, whichever of them tells it.
std::vector<std::uint8_t> encode_told(std::span<const std::uint8_t> input, const CompressOptions& options)
{
    // Without a limit on the time (or the memory): the input is coded with
    // context models at the highest level too, on a thread of its own, and
    // the smaller kept. That coding keeps the slower coders of pictures and
    // arrays, which the paced one leaves to the quick ones.
    if (without_limits(options)) {
        CompressOptions models = options;
        models.xz_speed = models.token_cells = models.byte_codes = false;
        models.context_model = true;
        models.level = kMaxLevel;
        models.time_allowed = kNoTimeLimit;  // the slowest word code
        models.spare_time = nullptr;
        const ProgressShares shares(options.progress, {work_of(models, input.size()) * 3, work_of(models, input.size())});
        auto rival = std::async(std::launch::async, [&] { return encode_told(input, telling(models, shares, 0)); });
        std::vector<std::uint8_t> paced = encode_at_xz_speed(input, telling(options, shares, 1));
        std::vector<std::uint8_t> other = rival.get();
        return other.size() < paced.size() ? other : paced;
    }
    if (options.xz_speed)
        return encode_at_xz_speed(input, options);
    if (may_transform(input, options)) {
        std::vector<std::uint8_t> video = encode_video(input, options);
        if (!video.empty())
            return video;
    }
    return encode_members(input, options, nullptr, 0);
}

}  // namespace

std::vector<std::uint8_t> encode_stream(std::span<const std::uint8_t> input, const CompressOptions& options)
{
    if (!options.progress)
        return encode_told(input, options);
    const ProgressShares shares(options.progress, {1});
    return encode_told(input, telling(options, shares, 0));
}

bool is_executable(std::span<const std::uint8_t> input)
{
    return !find_code_regions(input).empty();
}

bool is_text(std::span<const std::uint8_t> input)
{
    return looks_like_text(input);
}

bool is_raw_photograph(std::span<const std::uint8_t> input)
{
    return !find_sensor_regions(input).empty();
}

}  // namespace flz
