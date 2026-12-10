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
#include <cmath>
#include <cstring>
#include <functional>
#include <future>
#include <limits>

#include "code_filter.hpp"
#include "flz/flz.hpp"
#include "format.hpp"
#include "model.hpp"
#include "table_coding.hpp"
#include "match_finder.hpp"

namespace flz {
namespace {

using namespace detail;

constexpr std::int64_t kTreeResetInterval = std::int64_t{8} << 20;  // the match finder restarts every 8 MiB
constexpr std::int64_t kInsertAhead = 48;     // positions indexed ahead of the parse point, for the lookahead
constexpr int kMaxEntriesPerKey = 16 * 1024;  // positions kept per three-byte key
constexpr int kPruneInterval = 1024;          // insertions between removals of out-of-reach positions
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

    bool context_model() const { return literal_cost != nullptr; }

    std::uint8_t header_flags(bool alphabet) const
    {
        return static_cast<std::uint8_t>((fields[0].length_bits > 3 ? kLongLengths1 : 0) |
                                         (fields[1].offset_bits > 15 ? kWideOffsets2 : 0) |
                                         (alphabet ? kHasAlphabet : 0));
    }
};

// Estimated cost of each byte as a literal of the context model, from its
// information under the input's static order 1 statistics: 0.7 times that, less one bit,
// clamped to 0.25..15.9 bits. The adaptive model of orders up to 4 codes most
// literals far below their order 1 information; the factor and offset are the
// ones that gave the smallest output on text, source code and executables.
// (Pricing each byte by the adaptive model itself, run over the whole input,
// did worse: trained on every byte, it finds the bytes of repeats nearly free.)
std::vector<std::uint8_t> estimate_literal_costs(std::span<const std::uint8_t> input, double factor = 0.7,
                                                 double offset = -1.0)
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
        const double bits = count[i] ? factor * std::log2(static_cast<double>(total[i >> 8]) / count[i]) + offset : 15.9;
        pair_cost[i] = static_cast<std::uint8_t>(std::clamp(std::lround(bits * kCostScale), long{kCostScale / 4}, long{255}));
    }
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
           const std::uint8_t* literal_cost)
        : in_(data), literal_cost_(literal_cost), end_(end), fields_(fields),
          max_distance_((std::int64_t{1} << fields.offset_bits) - 1 + kMinMatchLength - kFirstOffset),
          max_length_((std::int64_t{1} << fields.length_bits) - 1 + kMinMatchLength),
          max_run_((std::int64_t{1} << fields.length_bits) - 1 + kMinRunLength),
          max_candidates_(max_candidates(level, context, fields.length_bits, end)),
          retry_lookahead_(level != 0)
    {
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
            finder_.insert(in_ + position, static_cast<std::uint32_t>(position), kMaxEntriesPerKey);
            // Now and then drop positions that fell out of reach.
            if (position - max_distance_ >= 0 && prune_counter_++ >= kPruneInterval) {
                if (std::uint32_t* slot = finder_.find(in_ + position - max_distance_))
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
        std::uint32_t* slot = finder_.find(in_ + pos);
        if (!slot)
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
                                          const std::function<void(double)>& progress)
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
            Parser parser(input.data(), end, static_cast<int>(c + 1), s.fields[c], s.level, s.literal_cost);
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
            progress(static_cast<double>(sum) / static_cast<double>(enabled * (end - start)));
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

// Context model: codes the symbols of one parse through the models of
// model.hpp into one range-coded stream, without the header byte.
template <LiteralContexts kContexts>
std::vector<std::uint8_t> emit_modelled_stream(std::span<const std::uint8_t> input, std::int64_t start,
                                               std::int64_t end, const Parse& parse)
{
    const ContextFields f = kModelledFields;
    StreamModels m(static_cast<std::size_t>(end - start));
    LiteralModel<kContexts> literals(static_cast<std::size_t>(end - start));
    RangeEncoder coder;
    std::uint32_t base_band = 0;
    std::int64_t pos = start;
    std::int64_t recent_distance = 0;  // distance of the most recent match, 1 after a run
    std::array<std::uint32_t, kRecentDistances> recent{};
    SymbolKind previous = kKindLiteral;
    std::size_t mi = 0;

    for (const std::uint8_t flag : parse.flags) {
        const auto position = static_cast<std::size_t>(pos - start);
        m.flags.set_context(pos > start ? input[static_cast<std::size_t>(pos - 1)] : 0);
        coder.flag(m.flags, flag);
        if (flag == kFlagLiteral) {
            LiteralContext c;
            c.history = byte_history(input.data(), static_cast<std::size_t>(pos));
            c.expected = recent_distance ? input[static_cast<std::size_t>(pos - recent_distance)] : -1;
            c.after_match = previous != kKindLiteral;
            c.word_position = static_cast<std::uint32_t>(position & 3);
            literals.prepare(input.data(), static_cast<std::size_t>(pos), c);
            literals.code(coder, c, input[static_cast<std::size_t>(pos)]);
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
            if (k < kRecentDistances) {
                m.codes.code(coder, code_selector, f.offset_bits, repeat_code(k));
                m.lengths.code(coder, StreamModels::length_selector(repeat_code(k), position), f.length_bits, field);
                use_recent(recent, k);
            } else if (band == base_band && relative_cost < value_cost(code, f.offset_bits)) {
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
    }
    assert(pos == end);
    return coder.finish();
}

// The modelled stream of one parse behind its header byte. `literal_flags`
// is 0, kWordContexts, kTextContexts or kRichTextContexts.
std::vector<std::uint8_t> emit_modelled(std::span<const std::uint8_t> input, std::int64_t start, std::int64_t end,
                                        const Parse& parse, std::uint8_t literal_flags)
{
    std::vector<std::uint8_t> out{static_cast<std::uint8_t>(kModelled | literal_flags)};
    const std::vector<std::uint8_t> stream =
        literal_flags == kWordContexts   ? emit_modelled_stream<LiteralContexts::kWords>(input, start, end, parse)
        : literal_flags == kTextContexts ? emit_modelled_stream<LiteralContexts::kText>(input, start, end, parse)
        : literal_flags == kRichTextContexts
            ? emit_modelled_stream<LiteralContexts::kRichText>(input, start, end, parse)
                                         : emit_modelled_stream<LiteralContexts::kPlain>(input, start, end, parse);
    out.insert(out.end(), stream.begin(), stream.end());
    return out;
}

// Byte codes (CompressOptions::byte_codes): the symbols of one parse as
// sequences (literal count, distance, length) in blocks of about
// kByteCodeBlock input bytes; every block carries its own Huffman tables
// (table_coding.hpp).
constexpr std::int64_t kByteCodeBlock = std::int64_t{1} << 20;
constexpr std::size_t kModelledSideStream = std::size_t{1} << 16;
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

// n log2 n, the building block of the coded size of a group of counts.
double n_log2_n(std::uint64_t n)
{
    static const std::vector<double> table = [] {
        std::vector<double> t(std::size_t{1} << 16);
        for (std::size_t i = 1; i < t.size(); ++i)
            t[i] = static_cast<double>(i) * std::log2(static_cast<double>(i));
        return t;
    }();
    return n < table.size() ? table[n] : static_cast<double>(n) * std::log2(static_cast<double>(n));
}

struct LiteralGrouping {
    std::array<std::uint8_t, kLiteralContexts> group{};  // literal table of each context
    std::size_t tables = 1;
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
        double bits = 0;  // coded size under its own statistics
        mutable double coded = -1;  // coded_bits, once known; -1 until then
        std::vector<std::uint16_t> members;
    };
    const auto size_of = [](const std::array<std::uint32_t, 256>& c, std::uint64_t total) {
        double sum = 0;
        for (std::uint32_t x : c)
            if (x)
                sum += n_log2_n(x);
        return n_log2_n(total) - sum;
    };
    const auto description_bits = [](const Group& g) {
        return 16.0 + 4.0 * static_cast<double>(std::count_if(g.count.begin(), g.count.end(), [](std::uint32_t x) { return x != 0; }));
    };
    // Literal bits under the group's own Huffman code, plus its description
    // (about 3.5 bits per length token and the tokens' extra bits); kept in
    // the group until it changes.
    std::vector<LengthToken> tokens;
    const auto coded_bits = [&](const Group& g) {
        if (g.coded >= 0)
            return g.coded;
        const std::vector<std::uint8_t> lengths = huffman_lengths(g.count, kMaxCodeLength);
        double bits = 0;
        const bool lone = std::count_if(lengths.begin(), lengths.end(), [](std::uint8_t l) { return l != 0; }) == 1;
        if (!lone)
            for (std::size_t k = 0; k < 256; ++k)
                bits += static_cast<double>(g.count[k]) * lengths[k];
        tokens.clear();
        append_length_tokens(lengths, tokens);
        for (const LengthToken& t : tokens)
            bits += 3.5 + kLengthTokenExtraBits[t.symbol];
        g.coded = bits;
        return bits;
    };
    // Merges the cheapest pair while `go_on(groups left, its cost, the pair)`
    // holds; `visit(groups, alive, left)` sees every state. Returns the survivors.
    const auto merge = [&](std::vector<Group> g, auto&& go_on, auto&& visit) {
        const std::size_t n = g.size();
        std::vector<bool> alive(n, true);
        std::vector<double> cost(n * n, 0.0);
        const auto pair_cost = [&](std::size_t i, std::size_t j) {
            std::array<std::uint32_t, 256> c;
            for (std::size_t k = 0; k < 256; ++k)
                c[k] = g[i].count[k] + g[j].count[k];
            return size_of(c, g[i].total + g[j].total) - g[i].bits - g[j].bits;
        };
        for (std::size_t i = 0; i < n; ++i)
            for (std::size_t j = i + 1; j < n; ++j)
                cost[i * n + j] = pair_cost(i, j);
        for (std::size_t left = n;; --left) {
            visit(g, alive, left);
            if (left == 1)
                break;
            std::size_t bi = 0, bj = 0;
            double low = 0;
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
    if (groups.size() <= 1)
        return best;

    // 1. Within chunks.
    if (groups.size() > kGroupingChunk) {
        std::vector<Group> survivors;
        for (std::size_t first = 0; first < groups.size(); first += kGroupingChunk) {
            std::vector<Group> chunk(std::make_move_iterator(groups.begin() + static_cast<std::ptrdiff_t>(first)),
                                     std::make_move_iterator(groups.begin() + static_cast<std::ptrdiff_t>(std::min(groups.size(), first + kGroupingChunk))));
            auto kept = merge(
                std::move(chunk),
                [&](std::size_t left, double cost, const Group& x, const Group& y) {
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
    double best_bits = -1;
    std::vector<std::vector<std::uint16_t>> chosen;
    merge(
        std::move(groups), [](std::size_t, double, const Group&, const Group&) { return true; },
        [&](const std::vector<Group>& g, const std::vector<bool>& alive, std::size_t left) {
            if (left > kMaxLiteralTables || std::find(kCandidates.begin(), kCandidates.end(), left) == kCandidates.end())
                return;
            double bits = left > 1 ? static_cast<double>(map_entries) * std::bit_width(left - 1) : 0.0;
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

    // 3. Every context to its cheapest table.
    std::vector<std::array<double, 256>> cost_of(chosen.size());
    for (std::size_t t = 0; t < chosen.size(); ++t) {
        std::array<std::uint64_t, 256> sum{};
        std::uint64_t total = 0;
        for (std::uint16_t c : chosen[t])
            for (std::size_t k = 0; k < 256; ++k) {
                sum[k] += counts[c][k];
                total += counts[c][k];
            }
        for (std::size_t k = 0; k < 256; ++k)
            cost_of[t][k] = -std::log2((static_cast<double>(sum[k]) + 0.5) / (static_cast<double>(total) + 128.0));
    }
    std::vector<std::size_t> table_of(counts.size(), 0);
    std::vector<bool> used(chosen.size(), false);
    for (std::size_t c = 0; c < counts.size(); ++c) {
        double low = -1;
        for (std::size_t t = 0; t < chosen.size(); ++t) {
            double bits = 0;
            for (std::size_t k = 0; k < 256; ++k)
                if (counts[c][k])
                    bits += counts[c][k] * cost_of[t][k];
            if (low < 0 || bits < low) {
                low = bits;
                table_of[c] = t;
            }
        }
        if (std::any_of(counts[c].begin(), counts[c].end(), [](std::uint32_t x) { return x != 0; }))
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
struct LiteralPlan {
    bool differences = false;  // literals coded as differences
    std::uint32_t mode = kContextPrevious;
    LiteralGrouping grouping;
    std::vector<std::array<std::uint32_t, 256>> frequency;

    std::size_t table(std::span<const std::uint8_t> input, std::int64_t p) const
    {
        const std::uint8_t previous = p >= 1 ? input[static_cast<std::size_t>(p - 1)] : 0;
        const std::uint8_t before = p >= 2 ? input[static_cast<std::size_t>(p - 2)] : 0;
        const std::uint8_t fourth = p >= 4 ? input[static_cast<std::size_t>(p - 4)] : 0;
        return grouping.group[literal_context(previous, before, fourth, static_cast<std::uint64_t>(p), mode)];
    }
};

// Estimated literal bits of a block under a context mode: every byte context
// either keeps one table (its own or the block's) or, unless the mode is
// kContextPrevious, splits into its four sub-contexts, each with its own table
// or the byte context's.
double context_mode_bits(const std::vector<std::array<std::uint32_t, 256>>& counts, std::uint32_t mode)
{
    // log2(q + 0.5) of a count q.
    static const std::vector<double> kLogHalf = [] {
        std::vector<double> t(std::size_t{1} << 16);
        for (std::size_t i = 0; i < t.size(); ++i)
            t[i] = std::log2(static_cast<double>(i) + 0.5);
        return t;
    }();
    const auto log_half = [](std::uint64_t q) {
        return q < kLogHalf.size() ? kLogHalf[q] : std::log2(static_cast<double>(q) + 0.5);
    };
    // Size of counts `c` under their own statistics, plus a description.
    const auto own = [](const auto& c) {
        std::uint64_t total = 0;
        double sum = 0, used = 0;
        for (const auto x : c)
            if (x) {
                total += x;
                sum += n_log2_n(x);
                ++used;
            }
        return total ? n_log2_n(total) - sum + 16 + 4 * used : 0.0;
    };
    // Size of counts `c` under the statistics whose log2(q + 0.5) are `log_q`
    // and whose total is q_total: -log2((q + 0.5) / (q_total + 128)) each.
    const auto cross = [](const auto& c, const std::array<double, 256>& log_q, std::uint64_t q_total) {
        const double log_total = std::log2(static_cast<double>(q_total) + 128.0);
        double bits = 0;
        for (std::size_t k = 0; k < 256; ++k)
            bits += static_cast<double>(c[k]) * (log_total - log_q[k]);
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
    std::array<double, 256> block_log{};
    for (std::size_t k = 0; k < 256; ++k) {
        block_total += block[k];
        block_log[k] = log_half(block[k]);
    }
    double bits = mode == kContextPrevious ? 0.0 : static_cast<double>(kLiteralContexts - 256) * 6;
    std::array<double, 256> parent_log{};
    for (std::size_t b = 0; b < 256; ++b) {
        const auto& parent = byte_context[b];
        std::uint64_t parent_total = 0;
        for (const auto x : parent)
            parent_total += x;
        if (!parent_total)
            continue;
        const double whole = std::min(own(parent), cross(parent, block_log, block_total));
        if (mode == kContextPrevious) {
            bits += whole;
            continue;
        }
        for (std::size_t k = 0; k < 256; ++k)
            parent_log[k] = log_half(parent[k]);
        double split = 0;
        bool shares = false;
        for (std::size_t sub = 0; sub < 4; ++sub) {
            const auto& child = counts[b << 2 | sub];
            const double o = own(child), x = cross(child, parent_log, parent_total);
            split += std::min(o, x);
            shares = shares || x <= o;
        }
        if (shares)
            split += 16 + 4 * static_cast<double>(std::count_if(parent.begin(), parent.end(), [](std::uint64_t x) { return x != 0; }));
        bits += std::min(whole, split);
    }
    return bits;
}

// Chooses how a block codes its literals, which sit at `positions`: as
// `bytes` or as `differences` (when given), with the context mode the
// estimate of context_mode_bits favours; then groups the contexts into tables.
// Blocks with fewer than kModeChoiceLiterals literals keep kContextPrevious:
// a context map four times as long cannot pay there.
LiteralPlan plan_literals(std::span<const std::uint8_t> input, const std::vector<std::int64_t>& positions,
                          const std::vector<std::uint8_t>& bytes, const std::vector<std::uint8_t>& differences = {})
{
    constexpr std::size_t kModeChoiceLiterals = 4096;
    const std::uint32_t modes = positions.size() < kModeChoiceLiterals ? 1 : kContextModes;
    const std::size_t streams = differences.empty() ? 1 : 2;
    std::array<std::array<std::vector<std::array<std::uint32_t, 256>>, kContextModes>, 2> counts;
    for (std::size_t s = 0; s < streams; ++s)
        for (std::uint32_t m = 0; m < modes; ++m)
            counts[s][m].assign(kLiteralContexts, std::array<std::uint32_t, 256>{});
    for (std::size_t i = 0; i < positions.size(); ++i) {
        const std::int64_t p = positions[i];
        const std::uint8_t previous = p >= 1 ? input[static_cast<std::size_t>(p - 1)] : 0;
        const std::uint8_t before = p >= 2 ? input[static_cast<std::size_t>(p - 2)] : 0;
        const std::uint8_t fourth = p >= 4 ? input[static_cast<std::size_t>(p - 4)] : 0;
        for (std::uint32_t m = 0; m < modes; ++m) {
            const std::size_t c = literal_context(previous, before, fourth, static_cast<std::uint64_t>(p), m);
            ++counts[0][m][c][bytes[i]];
            if (streams > 1)
                ++counts[1][m][c][differences[i]];
        }
    }
    LiteralPlan plan;
    std::size_t stream = 0;
    double low = -1;
    for (std::size_t s = 0; s < streams; ++s)
        for (std::uint32_t m = 0; m < modes; ++m) {
            if (modes == 1 && streams == 1)
                break;
            const double bits = context_mode_bits(counts[s][m], m);
            if (low < 0 || bits < low) {
                low = bits;
                plan.mode = m;
                stream = s;
            }
        }
    plan.differences = stream == 1;
    const auto& chosen = counts[stream][plan.mode];
    plan.grouping = group_literal_contexts(chosen, context_map_entries(plan.mode));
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
double table_bits(const std::array<std::uint32_t, N>& frequency)
{
    const std::vector<std::uint8_t> lengths = huffman_lengths(frequency, kMaxCodeLength);
    double bits = 0;
    if (std::count_if(lengths.begin(), lengths.end(), [](std::uint8_t l) { return l != 0; }) > 1)
        for (std::size_t k = 0; k < N; ++k)
            bits += static_cast<double>(frequency[k]) * lengths[k];
    std::vector<LengthToken> tokens;
    append_length_tokens(lengths, tokens);
    for (const LengthToken& t : tokens)
        bits += 3.5 + kLengthTokenExtraBits[t.symbol];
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
    double split_bits = 0;
    for (const auto& f : command_frequency)
        split_bits += table_bits(f);
    const bool by_position = split_bits < table_bits(all_commands);
    // Likewise one distance table, or one per class of match length.
    std::array<std::uint32_t, kDistanceSymbols> all_distances{};
    double class_bits = 0;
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
    w.put(grouping.tables - 1, 8);
    if (grouping.tables > 1) {
        const int width = static_cast<int>(std::bit_width(grouping.tables - 1));
        const std::size_t step = kLiteralContexts / context_map_entries(plan.mode);
        for (std::size_t c = 0; c < kLiteralContexts; c += step)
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
            literal_tables[plan.table(input, pos)].put(w, differences ? static_cast<std::uint8_t>(byte - base(recent, pos)) : byte);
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
double estimate_block(const Counts& counts)
{
    // As context_mode_bits for kContextPrevious: each previous byte's counts
    // under their own table or under the block's.
    const auto literal_bits = [](const std::vector<std::array<std::uint32_t, 256>>& by_previous) {
        std::array<std::uint64_t, 256> block{};
        std::uint64_t block_total = 0;
        for (const auto& c : by_previous)
            for (std::size_t k = 0; k < 256; ++k)
                block[k] += c[k];
        std::array<double, 256> log_q{};
        for (std::size_t k = 0; k < 256; ++k) {
            block_total += block[k];
            log_q[k] = std::log2(static_cast<double>(block[k]) + 0.5);
        }
        const double log_total = std::log2(static_cast<double>(block_total) + 128.0);
        double bits = 0;
        for (const auto& c : by_previous) {
            std::uint64_t total = 0;
            double sum = 0, used = 0, cross = 0;
            for (std::size_t k = 0; k < 256; ++k)
                if (c[k]) {
                    total += c[k];
                    sum += n_log2_n(c[k]);
                    ++used;
                    cross += static_cast<double>(c[k]) * (log_total - log_q[k]);
                }
            if (total)
                bits += std::min(n_log2_n(total) - sum + 16 + 4 * used, cross);
        }
        return bits;
    };
    double bits = 200 + std::min(literal_bits(counts.bytes), literal_bits(counts.differences));
    std::array<std::uint32_t, kCommandSymbols> all_commands{};
    double split = 0;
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
        const std::function<double(std::size_t, std::size_t)> choose = [&](std::size_t i, std::size_t j) {
            Counts sum;
            for (std::size_t k = i; k < j; ++k)
                sum.add(pieces[k].counts);
            const double whole = estimate_block(sum);
            if (j - i == 1) {
                runs.emplace_back(i, j);
                return whole;
            }
            const std::size_t mark = runs.size();
            const std::size_t m = (i + j) / 2;
            const double halves = choose(i, m) + choose(m, j);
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
    std::vector<std::uint16_t> literal;  // per input position, as a byte
    // Blocks whose literals are differences: their price tables, and the
    // table of each position; a literal's price there depends on the most
    // recent distance of the parse that reaches it (literal_price).
    std::int64_t origin = 0;  // input position of the first block
    std::vector<std::uint8_t> literal_table;
    std::vector<std::vector<std::array<std::uint16_t, 256>>> difference_price;  // per block; empty for byte blocks

    std::int64_t literal_price(std::span<const std::uint8_t> input, std::int64_t p, std::uint32_t recent) const
    {
        const auto& tables = difference_price[static_cast<std::size_t>((p - origin) / kByteCodeBlock)];
        if (tables.empty())
            return literal[static_cast<std::size_t>(p)];
        const std::uint8_t base = recent && recent <= p ? input[static_cast<std::size_t>(p - recent)] : std::uint8_t{0};
        return tables[literal_table[static_cast<std::size_t>(p)]][static_cast<std::uint8_t>(input[static_cast<std::size_t>(p)] - base)];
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

constexpr double kPriorWeight = 16.0;  // weight of the block's byte frequencies in literal prices

// -log2 of the smoothed frequency, in sixteenths of a bit.
int symbol_price(std::uint64_t count, std::uint64_t total, std::size_t symbols)
{
    const double p = (static_cast<double>(count) + 0.5) / (static_cast<double>(total) + 0.5 * static_cast<double>(symbols));
    return static_cast<int>(std::lround(std::min(-std::log2(p), 24.0) * kCostScale));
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
    prices.literal.resize(input.size());
    prices.literal_table.resize(input.size());
    prices.origin = start;
    const auto blocks = static_cast<std::size_t>((end - start + kByteCodeBlock - 1) / kByteCodeBlock);
    prices.difference_price.resize(blocks);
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
        const auto block_bytes = static_cast<double>(block_end - block);
        std::vector<std::array<std::uint16_t, 256>> price(tables);
        for (std::size_t g = 0; g < tables; ++g)
            for (std::size_t k = 0; k < 256; ++k) {
                const double prior = (static_cast<double>(overall[k]) + 0.5) / (block_bytes + 128.0);
                const double q = (static_cast<double>(plan.frequency[g][k]) + kPriorWeight * prior) /
                                 (static_cast<double>(total[g]) + kPriorWeight);
                price[g][k] = static_cast<std::uint16_t>(std::lround(std::min(-std::log2(q), 24.0) * kCostScale));
            }
        for (std::int64_t p = block; p < block_end; ++p) {
            const std::size_t t = plan.table(input, p);
            prices.literal[static_cast<std::size_t>(p)] = price[t][symbol(p)];
            prices.literal_table[static_cast<std::size_t>(p)] = static_cast<std::uint8_t>(t);
        }
        if (use_differences)
            prices.difference_price[index] = std::move(price);
    });
    return prices;
}

// Binary-tree match finder, as in LZMA's bt modes: the positions whose
// first three bytes hash alike form a binary search tree ordered by the
// strings that start there, the newest at the root. Inserting a position walks
// down from the root, so it meets the closest strings first, re-links the tree
// around the new root, and reports every match longer than those before it.
// The number of bytes from `len` on, up to `limit`, in which `a` and `b`
// agree, plus `len`; compared 8 bytes at a time, never reading at or past
// `limit`.
inline std::int64_t extend_match(const std::uint8_t* a, const std::uint8_t* b, std::int64_t len, std::int64_t limit)
{
    while (len + 8 <= limit) {
        std::uint64_t x, y;
        std::memcpy(&x, a + len, 8);
        std::memcpy(&y, b + len, 8);
        if (x != y) {
            const std::uint64_t d = x ^ y;
            if constexpr (std::endian::native == std::endian::little)
                return len + std::countr_zero(d) / 8;
            else
                return len + std::countl_zero(d) / 8;
        }
        len += 8;
    }
    while (len < limit && a[len] == b[len])
        ++len;
    return len;
}

class TreeFinder {
public:
    struct Match {
        std::int64_t length;
        std::uint32_t distance;
    };

    TreeFinder(const std::uint8_t* data, std::int64_t end, int depth)
        : in_(data), window_(std::min(end, kWindow)), mask_(end > kWindow ? kWindow - 1 : ~std::int64_t{0}), depth_(depth),
          hash_bits_(std::clamp(static_cast<int>(std::bit_width(static_cast<std::uint64_t>(end))), 16, 22)),
          head_(std::size_t{1} << hash_bits_, kEmpty), child_(static_cast<std::size_t>(window_) * 2, kEmpty)
    {
    }

    // Asks the processor to fetch what inserting position `p` reads first:
    // with `node`, the newest position of its hash and that position's bytes
    // and children (call it one position ahead, after a call without `node`
    // two positions ahead); a hint, which changes nothing found.
    void prefetch(std::int64_t p, bool node) const
    {
        const std::size_t h = hash(p);
        if (!node) {
            __builtin_prefetch(&head_[h]);
            return;
        }
        const std::uint32_t candidate = head_[h];
        if (candidate != kEmpty) {
            __builtin_prefetch(&child_[slot(candidate)]);
            __builtin_prefetch(in_ + candidate);
        }
    }

    // Adds position `p` (which has three bytes) and, when `out` is given,
    // lists its matches of up to `limit` bytes, shortest first, each the
    // closest found for its length.
    void insert(std::int64_t p, std::int64_t limit, std::vector<Match>* out)
    {
        if (out)
            out->clear();
        const std::uint8_t* cur = in_ + p;
        const std::size_t h = hash(p);
        std::uint32_t candidate = head_[h];
        head_[h] = static_cast<std::uint32_t>(p);
        std::uint32_t* smaller = &child_[slot(p)];      // where the next smaller string goes
        std::uint32_t* larger = &child_[slot(p) + 1];   // where the next larger string goes
        std::int64_t smaller_len = 0, larger_len = 0, best = kMinMatchLength - 1;
        for (int depth = depth_;; --depth) {
            if (candidate == kEmpty || p - candidate >= window_ || depth == 0) {
                *smaller = *larger = kEmpty;
                return;
            }
            std::uint32_t* pair = &child_[slot(candidate)];
            const std::uint8_t* other = in_ + candidate;
            const std::int64_t len = extend_match(other, cur, std::min(smaller_len, larger_len), limit);
            if (out && len > best) {
                best = len;
                out->push_back({len, static_cast<std::uint32_t>(p - candidate)});
            }
            if (len >= limit) {
                // Equal as far as the tree looks: the new position replaces the old one.
                *smaller = pair[0];
                *larger = pair[1];
                return;
            }
            if (other[len] < cur[len]) {
                *smaller = candidate;
                smaller = &pair[1];
                candidate = *smaller;
                smaller_len = len;
            } else {
                *larger = candidate;
                larger = &pair[0];
                candidate = *larger;
                larger_len = len;
            }
        }
    }

private:
    static constexpr std::uint32_t kEmpty = 0xFFFFFFFFu;
    static constexpr std::int64_t kWindow = std::int64_t{1} << 24;

    // Positions below the input's end are their own slot when the input fits
    // the window; a larger input has a window of kWindow, a power of 2.
    std::size_t slot(std::int64_t p) const { return static_cast<std::size_t>(p & mask_) * 2; }

    std::size_t hash(std::int64_t p) const
    {
        const std::uint8_t* cur = in_ + p;
        return (static_cast<std::uint32_t>(cur[0] | cur[1] << 8 | cur[2] << 16) * 0x9E3779B1u) >> (32 - hash_bits_);
    }

    const std::uint8_t* in_;
    std::int64_t window_;
    std::int64_t mask_;
    int depth_;
    int hash_bits_;
    std::vector<std::uint32_t> head_;
    std::vector<std::uint32_t> child_;  // smaller and larger child of each position in the window
};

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
//   (shortest match at a recent distance), max_length(), max_run(), max_distance().
constexpr std::int64_t kOptimalWindow = 4096;
constexpr std::int64_t kNiceLength = 128;
constexpr std::int64_t kMaxMatchLength = std::int64_t{1} << 24;

// Tree nodes a search may visit, by compression level.
// The matches of every position from `start` on, listed by a TreeFinder on
// a thread of its own for `readers` readers (optimal parses with different
// prices) while they work on earlier positions: chunks of kStreamChunk
// positions, at most kStreamAhead of them ahead of the slowest reader. Every
// position is listed with the limit an optimal parse gives it (kNiceLength,
// or the bytes left), so the tree grows exactly as it would in a single
// parser's own hands.
class MatchStream {
public:
    MatchStream(const std::uint8_t* data, std::int64_t start, std::int64_t end, int depth, std::size_t readers)
        : end_(end), readers_(readers), worker_([this, data, start, depth] { produce(data, start, depth); })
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
    std::span<const TreeFinder::Match> at(std::size_t r, std::int64_t p)
    {
        Reader& reader = readers_[r];
        while (!reader.current || p >= reader.current->first + static_cast<std::int64_t>(reader.current->offsets.size()) - 1) {
            std::unique_lock<std::mutex> lock(mutex_);
            changed_.wait(lock, [&] { return reader.taken < produced_; });
            reader.current = ready_[reader.taken - base_];
            ++reader.taken;
            std::size_t slowest = reader.taken;
            for (const Reader& other : readers_)
                slowest = std::min(slowest, other.taken);
            while (base_ < slowest) {
                ready_.pop_front();
                ++base_;
            }
            lock.unlock();
            changed_.notify_all();
        }
        const Chunk& c = *reader.current;
        const auto i = static_cast<std::size_t>(p - c.first);
        return std::span<const TreeFinder::Match>(c.list).subspan(c.offsets[i], c.offsets[i + 1] - c.offsets[i]);
    }

private:
    static constexpr std::int64_t kStreamChunk = 8192;
    static constexpr std::size_t kStreamAhead = 8;

    struct Chunk {
        std::int64_t first = 0;
        std::vector<std::uint32_t> offsets{0};  // where each position's matches start, then the end
        std::vector<TreeFinder::Match> list;
    };
    struct Reader {
        std::shared_ptr<const Chunk> current;
        std::size_t taken = 0;  // chunks taken so far
    };

    void produce(const std::uint8_t* data, std::int64_t start, int depth)
    {
        TreeFinder finder(data, end_, depth);
        std::vector<TreeFinder::Match> found;
        const std::int64_t last = end_ - kMinMatchLength;  // the last position with matches
        for (std::int64_t first = start; first <= last; first += kStreamChunk) {
            auto chunk = std::make_shared<Chunk>();
            chunk->first = first;
            const std::int64_t stop = std::min(first + kStreamChunk, last + 1);
            chunk->offsets.reserve(static_cast<std::size_t>(stop - first) + 1);
            for (std::int64_t p = first; p < stop; ++p) {
                if (p + 2 <= last)
                    finder.prefetch(p + 2, false);
                if (p + 1 <= last)
                    finder.prefetch(p + 1, true);
                finder.insert(p, std::min(end_ - p, kNiceLength), &found);
                chunk->list.insert(chunk->list.end(), found.begin(), found.end());
                chunk->offsets.push_back(static_cast<std::uint32_t>(chunk->list.size()));
            }
            std::unique_lock<std::mutex> lock(mutex_);
            changed_.wait(lock, [this] { return stop_ || produced_ - base_ < kStreamAhead; });
            if (stop_)
                return;
            ready_.push_back(std::move(chunk));
            ++produced_;
            lock.unlock();
            changed_.notify_all();
        }
    }

    std::int64_t end_;
    std::vector<Reader> readers_;
    std::mutex mutex_;
    std::condition_variable changed_;
    std::deque<std::shared_ptr<const Chunk>> ready_;  // chunks base_ .. produced_ - 1
    std::size_t base_ = 0, produced_ = 0;
    bool stop_ = false;
    std::thread worker_;  // last: started once the members above exist
};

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
                    const std::span<const TreeFinder::Match> matches = stream.at(reader, p);
                    std::int64_t shorter = kMinMatchLength - 1;
                    for (TreeFinder::Match c : matches) {
                        if (c.distance > prices.max_distance())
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
        return prices.literal_price(input, p, recent) + prices.count_price(start, literals + 1) - prices.count_price(start, literals);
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
    // Every match length keeps the offset code within its field.
    std::int64_t max_distance() const { return (std::int64_t{1} << kModelledFields.offset_bits) - 1 - kFirstOffset + kMinMatchLength; }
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
bool looks_like_text(std::span<const std::uint8_t> input)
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
    return text * 4 >= input.size() * 3;
}

// A coder that codes nothing and only adds up the information of the bits
// it is given: what they would cost in a range-coded stream.
class CostMeter {
public:
    static constexpr bool kEncodes = true;

    int bit(int bit, int p)
    {
        bits_ += kBitCost[static_cast<std::size_t>(bit ? p : kProbabilityOne - p)];
        return bit;
    }

    float bits() const { return bits_; }

private:
    // -log2(p / kProbabilityOne) for every 12-bit probability p.
    static inline const std::array<float, kProbabilityOne> kBitCost = [] {
        std::array<float, kProbabilityOne> t{};
        for (std::size_t p = 1; p < t.size(); ++p)
            t[p] = static_cast<float>(-std::log2(static_cast<double>(p) / kProbabilityOne));
        return t;
    }();

    float bits_ = 0;
};

// What the literal model with the contexts kModel spends on each byte of
// `input`, in bits, when every byte is a literal. Unlike the estimate of
// estimate_literal_costs, it sees what the model knows: repeated phrases and
// familiar words cost little, other bytes much more.
template <LiteralContexts kModel>
std::vector<float> text_literal_bits(std::span<const std::uint8_t> input)
{
    LiteralModel<kModel> model(input.size());
    std::vector<float> bits(input.size());
    for (std::size_t pos = 0; pos < input.size(); ++pos) {
        LiteralContext c;
        c.history = byte_history(input.data(), pos);
        model.prepare(input.data(), pos, c);
        CostMeter meter;
        model.code(meter, c, input[pos]);
        bits[pos] = meter.bits();
    }
    return bits;
}

// Literal prices for the optimal parse: `factor` times `bits`, in units of
// 1 / kCostScale bit.
std::vector<std::uint8_t> literal_prices(const std::vector<float>& bits, double factor)
{
    std::vector<std::uint8_t> prices(bits.size());
    for (std::size_t i = 0; i < bits.size(); ++i)
        prices[i] = static_cast<std::uint8_t>(
            std::clamp(std::lround(factor * bits[i] * kCostScale), long{kCostScale / 8}, long{255}));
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
                                  const std::function<void(double)>& progress, double from, double to)
{
    // One finder lists the matches for all the parses, which run side by side.
    const auto size = static_cast<std::int64_t>(input.size());
    MatchStream stream(input.data(), 0, size, tree_depth(level), prices.size());
    std::vector<std::atomic<std::int64_t>> done(prices.size());
    std::vector<std::future<Parse>> jobs;
    for (std::size_t k = 0; k < prices.size(); ++k)
        jobs.push_back(std::async(std::launch::async, [&, k] {
            OptimalParser<Pricing> parser(input.data(), size);
            return parser.run(stream, k, 0, prices[k], done[k]);
        }));
    const auto progress_of = [&] {
        std::int64_t sum = 0;
        for (const auto& d : done)
            sum += d.load(std::memory_order_relaxed);
        return static_cast<double>(sum) / static_cast<double>(size * static_cast<std::int64_t>(prices.size()));
    };
    while (progress && jobs.back().wait_for(std::chrono::milliseconds(100)) != std::future_status::ready)
        progress(from + (to - from) * progress_of());
    std::vector<Parse> parses;
    for (auto& j : jobs)
        parses.push_back(j.get());
    return parses;
}

template <class Pricing>
Parse optimal_pass(std::span<const std::uint8_t> input, int level, const Pricing& prices,
                   const std::function<void(double)>& progress, double from, double to)
{
    return std::move(optimal_passes(input, level, std::vector<Pricing>{prices}, progress, from, to).front());
}

std::vector<std::uint8_t> encode_range(std::span<const std::uint8_t> input, const Settings& s, std::int64_t start,
                                       std::int64_t end, const std::function<void(double)>& progress)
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

}  // namespace

namespace {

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
        const std::vector<std::uint8_t> literal_cost = estimate_literal_costs(input);
        s.literal_cost = literal_cost.data();
        s.fields[kNumContexts - 1] = kModelledFields;
        s.enabled = {false, false, true};
        Settings seed = s;
        if (size >= kGreedyCandidateSize)
            seed.level = std::min(s.level, 1);
        const auto progress = options.progress;
        // What the text model spends on each byte prices the literals of
        // text at levels 3 and 4; it is worked out while the greedy parse runs.
        const bool text = looks_like_text(input);
        auto model_bits_job = std::async(std::launch::async, [&] {
            if (s.level >= 4 && text)
                return text_literal_bits<LiteralContexts::kRichText>(input);
            if (s.level == 3 && text)
                return text_literal_bits<LiteralContexts::kText>(input);
            return std::vector<float>{};
        });
        const auto greedy = parse_all(input, seed, 0, size, progress ? [&](double f) { progress(f / 8); } : std::function<void(double)>{});
        ModelPricing pricing = model_pricing(greedy[kNumContexts - 1], nullptr);
        std::vector<std::uint8_t> out;
        std::vector<std::uint8_t> literal_choices{0};
        if (pricing.word_aligned)
            literal_choices.push_back(kWordContexts);
        // Level 4 takes the rich text contexts, smaller but much slower to
        // decode; lower levels the (fast) text contexts.
        if (text)
            literal_choices.push_back(s.level >= 4 ? kRichTextContexts : kTextContexts);
        const auto candidate = [&](const Parse& parse) {
            std::vector<std::future<std::vector<std::uint8_t>>> others;
            for (std::size_t k = 1; k < literal_choices.size(); ++k)
                others.push_back(std::async(std::launch::async, [&, k] {
                    return emit_modelled(input, 0, size, parse, literal_choices[k]);
                }));
            std::vector<std::uint8_t> coded = emit_modelled(input, 0, size, parse, literal_choices[0]);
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
            candidate(greedy[kNumContexts - 1]);
        // Literal prices of the candidate parses: the order 1 estimate with
        // several offsets. For text, level 4 prices literals instead by what
        // the rich text model spends on them, at two factors below 1: the
        // parse then turns many short matches into literals, which makes text
        // smaller but much slower to decompress, as literals cost far more to
        // decode than copies (the order 1 estimate at offset 0 stays as a
        // fallback). Level 3 prices text once by what the fast text model
        // spends, at a factor above 1, which keeps the literals few.
        struct Prices {
            double factor;  // 0: the order 1 estimate
            double offset;
        };
        const std::vector<Prices> price_sets = s.level >= 4 && text ? std::vector<Prices>{{0.8, 0}, {0.6, 0}, {0, 0.0}}
                                               : s.level >= 4        ? std::vector<Prices>{{0, -1.0}, {0, -0.5}, {0, 0.0}}
                                               : s.level == 3 && text ? std::vector<Prices>{{0, -0.5}, {1.2, 0}}
                                               : s.level == 3        ? std::vector<Prices>{{0, -0.5}, {0, 0.0}}
                                                                     : std::vector<Prices>{{0, -0.5}};
        const std::vector<float> model_bits = model_bits_job.get();
        // The candidate parses, one per price set, are found side by side
        // (they share their matches), then coded in order.
        std::vector<std::vector<std::uint8_t>> literal_price_sets;
        std::vector<ModelPricing> pricings;
        for (const Prices& set : price_sets)
            literal_price_sets.push_back(set.factor > 0 ? literal_prices(model_bits, set.factor) : estimate_literal_costs(input, 0.7, set.offset));
        for (const auto& literal_prices_of_set : literal_price_sets) {
            pricings.push_back(pricing);
            pricings.back().literal_cost = literal_prices_of_set.data();
        }
        for (const Parse& parse : optimal_passes(input, s.level, pricings, progress, 1.0 / 8, 7.0 / 8))
            candidate(parse);
        if (progress)
            progress(1.0);
        return out;
    }
    if (options.byte_codes) {
        // One parse with the widest fields: the parser that would run for context 3.
        // Byte codes price a literal near its order 1 information, the size a
        // Huffman table chosen by the previous byte gives it (1.2 times that,
        // less half a bit, gave the smallest output).
        s.byte_codes = options.byte_codes;
        const std::vector<std::uint8_t> literal_cost =
            options.byte_codes ? estimate_literal_costs(input, 1.2, -0.5) : estimate_literal_costs(input);
        s.literal_cost = literal_cost.data();
        s.fields[kNumContexts - 1] = kModelledFields;
        s.enabled = {false, false, true};
        if (options.byte_codes) {
            // The greedy parse prices the first optimal pass; each pass prices the next.
            const auto progress = options.progress;
            Settings seed = s;
            if (size >= kQuickSeedSize)
                seed.level = std::min(s.level, kSeedLevel);
            const auto greedy = parse_all(input, seed, 0, size, progress ? [&](double f) { progress(f / 3); } : std::function<void(double)>{});
            Parse parse = greedy[kNumContexts - 1];
            std::vector<std::uint8_t> out;
            if (size < kQuickSeedSize)
                out = emit_byte_coded(input, 0, size, parse, false);
            // Level 4 takes a third pass and tries the distances near the recent ones.
            const int passes = s.level >= 4 ? kOptimalPasses + 1 : kOptimalPasses;
            for (int pass = 0; pass < passes; ++pass) {
                const Prices prices = prices_from(input, 0, size, make_sequences(parse, 0));
                parse = optimal_pass(input, s.level, BytePricing(input, prices, s.level >= 4), progress, (1.0 + 2.0 * pass / passes) / 3,
                                     (1.0 + 2.0 * (pass + 1) / passes) / 3);
                // Large inputs code the last parse only; block lengths are
                // chosen for the last parse only, which is almost always the
                // smallest: choosing them costs time.
                if (pass + 1 < passes && size >= kQuickSeedSize)
                    continue;
                std::vector<std::uint8_t> coded = emit_byte_coded(input, 0, size, parse, pass + 1 == passes);
                if (out.empty() || coded.size() < out.size())
                    out = std::move(coded);
            }
            if (progress)
                progress(1.0);
            return out;
        }
        auto out = encode_range(input, s, 0, size, options.progress);
        if (options.progress)
            options.progress(1.0);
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
    if (options.progress)
        options.progress(1.0);
    return out;
}

}  // namespace

std::vector<std::uint8_t> encode_stream(std::span<const std::uint8_t> input, const CompressOptions& options)
{
    // Streams with context models or byte codes carry the machine code of an
    // executable transformed (code_filter.hpp); classic streams stay readable
    // by FLZ 1.0.
    if (options.context_model || options.byte_codes) {
        const std::vector<CodeRegion> regions = find_code_regions(input);
        if (!regions.empty()) {
            std::vector<std::uint8_t> filtered(input.begin(), input.end());
            filter_code(filtered, regions, true);
            std::vector<std::uint8_t> table;
            write_code_regions(table, regions);
            if (!has_split_regions(regions)) {
                std::vector<std::uint8_t> packed = encode_unfiltered(filtered, options);
                packed[0] |= kCodeRegions;
                packed.insert(packed.begin() + 1, table.begin(), table.end());
                return packed;
            }
            // Branch streams (format.hpp): calls hold target positions and
            // conditional jumps displacements; jumps are coded both ways and
            // the smaller kept. They are coded on one thread of their own
            // while the bytes left are coded on this one.
            BranchStreams streams, relative_jumps;
            streams.relative = {false, false, true};
            relative_jumps.relative = {false, true, true};
            const std::vector<std::uint8_t> rest = split_branches(filtered, regions, streams);
            (void)split_branches(filtered, regions, relative_jumps);
            filtered = {};
            CompressOptions quiet = options;
            quiet.progress = {};
            // With byte codes, a branch stream of up to kModelledSideStream
            // bytes also tries context models, whose decoding costs little
            // there while Huffman tables weigh on so few bytes; the smaller wins.
            const auto code_side = [&](const std::vector<std::uint8_t>& data) {
                std::vector<std::uint8_t> packed = encode_unfiltered(data, quiet);
                if (quiet.byte_codes && data.size() <= kModelledSideStream) {
                    CompressOptions modelled = quiet;
                    modelled.byte_codes = false;
                    modelled.context_model = true;
                    std::vector<std::uint8_t> other = encode_unfiltered(data, modelled);
                    if (other.size() < packed.size())
                        packed = std::move(other);
                }
                return packed;
            };
            auto side = std::async(std::launch::async, [&] {
                std::array<std::vector<std::uint8_t>, kBranchStreams> packed;
                for (std::size_t k = 0; k < kBranchStreams; ++k)
                    if (!streams.data[k].empty())
                        packed[k] = code_side(streams.data[k]);
                const std::size_t jumps = branch_stream(Branch::kJump);
                if (!relative_jumps.data[jumps].empty()) {
                    std::vector<std::uint8_t> other = code_side(relative_jumps.data[jumps]);
                    if (other.size() < packed[jumps].size()) {
                        packed[jumps] = std::move(other);
                        streams.relative[jumps] = true;
                    }
                }
                return packed;
            });
            std::vector<std::uint8_t> packed = encode_unfiltered(rest, options);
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
    return encode_unfiltered(input, options);
}

}  // namespace flz
