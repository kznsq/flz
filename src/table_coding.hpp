// Whole-byte coding of packed streams with header flag kByteCodes (see
// format.hpp): canonical Huffman codes of at most kMaxCodeLength bits, packed
// least significant bit first, so a decoder finds each symbol with one table
// lookup on the next kMaxCodeLength bits.
//
// Numbers (literal counts, lengths, distances) are coded as a bucket symbol
// and raw extra bits: a value below 16 is its own symbol; a larger value keeps
// the position of its leading one and the bit below it in the symbol, and
// sends the bits below those raw.
//
// The code lengths of a table are sent in a run-length form (LengthToken),
// whose symbols are themselves Huffman coded with lengths of at most
// kMaxLengthCodeLength bits.
#pragma once

#include <algorithm>
#include <array>
#include <bit>
#include <cstddef>
#include <cstdint>
#include <queue>
#include <span>
#include <utility>
#include <vector>

#include "format.hpp"

namespace flz::detail {

inline constexpr int kMaxCodeLength = 11;
inline constexpr std::size_t kTableEntries = std::size_t{1} << kMaxCodeLength;
inline constexpr int kMaxLengthCodeLength = 7;
inline constexpr std::size_t kLengthCodeSymbols = 15;  // lengths 0..11, repeat, two zero runs
inline constexpr std::size_t kValueSymbols = 72;       // bucket symbols of a 32-bit value
inline constexpr std::size_t kMaxLiteralTables = 256;

// Commands: one symbol per sequence holds its literal count, the kind of its
// distance and its length. A literal count below kCountEscape and a length
// less one below kLengthEscape are held whole; the escape codes stand for
// larger ones, sent after the command as a value (count less
// kMinEscapedCount, length less kMinEscapedLength). Kinds 0..2 repeat the most recent, second and
// third most recent distinct match distances (the one used moves to the
// front; an explicit distance enters at the front and the third drops out);
// kDistanceRun copies from distance 1 and leaves the recent distances alone;
// kDistanceExplicit is followed by a distance symbol.
inline constexpr std::uint32_t kCommandCounts = 8;
inline constexpr std::uint32_t kCommandKinds = 5;
inline constexpr std::uint32_t kCommandLengths = 16;
inline constexpr std::uint32_t kCountEscape = kCommandCounts - 1;
inline constexpr std::uint32_t kLengthEscape = kCommandLengths - 1;
inline constexpr std::uint32_t kDistanceRun = 3;
inline constexpr std::uint32_t kDistanceExplicit = 4;
inline constexpr std::size_t kCommandSymbols = std::size_t{kCommandCounts} * kCommandKinds * kCommandLengths;
inline constexpr std::uint32_t kMinEscapedCount = kCountEscape;
inline constexpr std::uint32_t kMinEscapedLength = kLengthEscape + 1;
// Command tables: one per block, or one per position modulo 4 of the first
// byte of the sequence.
inline constexpr std::size_t kCommandContexts = 4;

// Explicit distances: the distance less one, v. A value below 16 is its own
// symbol; for a larger one the symbol holds its bucket (as in bucket()) and its
// two lowest bits, 16 + 4 (bucket - 16) + (v & 3), and the bits between them
// go raw. Symbols from kNearDistanceSymbol up are near repeats instead: the
// recent distance k plus a small offset (near_distance). A block has one
// distance table, or one per class of match length (distance_class).
inline constexpr std::uint32_t kNearDistanceSymbol = 16 + 4 * (kValueSymbols - 16);
inline constexpr std::uint32_t kNearOffsets = 16;  // -8..-1 and 1..8
inline constexpr std::size_t kDistanceSymbols = kNearDistanceSymbol + kRecentDistances * kNearOffsets;
inline constexpr std::size_t kDistanceClasses = 4;

// Literal contexts: the byte before the literal times 4, plus a two-bit
// sub-context that the block's context mode picks.
inline constexpr std::size_t kLiteralContexts = 1024;
enum ContextMode : std::uint32_t {
    kContextPrevious,   // no sub-context: the byte before alone
    kContextPosition,   // the literal's position modulo 4 (instruction words of machine code)
    kContextTextClass,  // the class of the byte two before (kTextClass)
    kContextHighBits,   // the top two bits of the byte two before
    kContextWord,       // instruction words: the byte four before at the start of a word, else the byte before
    kContextRecord,     // records of one length: the place in the record and the top bits of the byte before
    kContextAbove,      // the byte at the most recent distance and the place in the run of literals
    kContextClasses,    // the same place, and the kinds (kByteKind) of that byte, the byte before and, roughly, the one before it
    kContextModes
};

// 0: letters and bytes from 0x80 up; 1: digits and white space; 2: other
// printable characters; 3: control characters.
inline constexpr std::array<std::uint8_t, 256> kTextClass = [] {
    std::array<std::uint8_t, 256> c{};
    for (int b = 0; b < 256; ++b) {
        if ((b >= 'a' && b <= 'z') || (b >= 'A' && b <= 'Z') || b >= 0x80)
            c[static_cast<std::size_t>(b)] = 0;
        else if ((b >= '0' && b <= '9') || b == ' ' || b == '\t' || b == '\n' || b == '\r')
            c[static_cast<std::size_t>(b)] = 1;
        else if (b > ' ' && b < 0x7F)
            c[static_cast<std::size_t>(b)] = 2;
        else
            c[static_cast<std::size_t>(b)] = 3;
    }
    return c;
}();

// 0: zero; 1: white space; 2: digits; 3: small letters; 4: capital letters;
// 5: other printable characters; 6: other control characters; 7: bytes from 0x80 up.
inline constexpr std::array<std::uint8_t, 256> kByteKind = [] {
    std::array<std::uint8_t, 256> c{};
    for (int b = 1; b < 256; ++b) {
        std::uint8_t kind = 5;
        if (b == ' ' || (b >= '\t' && b <= '\r'))
            kind = 1;
        else if (b >= '0' && b <= '9')
            kind = 2;
        else if (b >= 'a' && b <= 'z')
            kind = 3;
        else if (b >= 'A' && b <= 'Z')
            kind = 4;
        else if (b < ' ' || b == 0x7F)
            kind = 6;
        else if (b >= 0x80)
            kind = 7;
        c[static_cast<std::size_t>(b)] = kind;
    }
    return c;
}();

// The record length of kContextRecord, which the block states, and as many top
// bits of the byte before as leave all contexts within kLiteralContexts.
inline constexpr std::uint32_t kMinRecord = 3, kMaxRecord = 256;
struct Record {
    std::uint32_t length = 1;
    int bits = 8;

    Record() = default;
    explicit Record(std::uint32_t n)
        : length(n), bits(std::min(8, static_cast<int>(std::bit_width(static_cast<std::uint32_t>(kLiteralContexts) / n)) - 1))
    {
    }
    std::size_t context(std::uint64_t position, std::uint8_t previous) const
    {
        return static_cast<std::size_t>(position % length) << bits | static_cast<std::size_t>(previous >> (8 - bits));
    }
};

// What the context of a literal may look at: its position in the output, the
// bytes one, two and four before it, the byte at the most recent distance
// before it (`above`; zero where there is none), and how many literals stand
// directly before it, after the last copy or the start of the block.
struct LiteralPlace {
    std::uint64_t position;
    std::uint8_t previous, second, fourth, above;
    std::uint64_t run;
};

inline std::size_t literal_context(const LiteralPlace& at, std::uint32_t mode, const Record& record)
{
    const std::size_t run = std::min<std::uint64_t>(at.run, 3);
    switch (mode) {
    case kContextPosition:
        return std::size_t{at.previous} << 2 | (at.position & 3);
    case kContextTextClass:
        return std::size_t{at.previous} << 2 | kTextClass[at.second];
    case kContextHighBits:
        return std::size_t{at.previous} << 2 | at.second >> 6;
    case kContextWord:
        return std::size_t{(at.position & 3) == 0 ? at.fourth : at.previous} << 2 | (at.position & 3);
    case kContextRecord:
        return record.context(at.position, at.previous);
    case kContextAbove:
        return std::size_t{at.above} << 2 | run;
    case kContextClasses:
        return std::size_t{kByteKind[at.previous]} << 7 | std::size_t{kByteKind[at.above]} << 4 | run << 2 | kTextClass[at.second];
    default:
        return std::size_t{at.previous} << 2;
    }
}

// Contexts a block's context map has an entry for, and how many contexts in a
// row share one: kContextPrevious has four equal contexts per byte.
inline std::size_t context_map_end(std::uint32_t mode, const Record& record)
{
    return mode == kContextRecord ? std::size_t{record.length} << record.bits : kLiteralContexts;
}
inline std::size_t context_map_step(std::uint32_t mode) { return mode == kContextPrevious ? 4 : 1; }

struct Bucket {
    std::uint32_t symbol;
    int extra_bits;
    std::uint32_t extra;
};

inline Bucket bucket(std::uint32_t value)
{
    if (value < 16)
        return {value, 0, 0};
    const int top = static_cast<int>(std::bit_width(value)) - 1;  // 4..31
    return {static_cast<std::uint32_t>(16 + (top - 4) * 2) + ((value >> (top - 1)) & 1), top - 1,
            value & ((std::uint32_t{1} << (top - 1)) - 1)};
}

inline int bucket_extra_bits(std::uint32_t symbol)
{
    return symbol < 16 ? 0 : static_cast<int>((symbol - 16) / 2 + 3);
}

inline std::uint32_t bucket_base(std::uint32_t symbol)
{
    if (symbol < 16)
        return symbol;
    const int top = static_cast<int>((symbol - 16) / 2 + 4);
    return (2u | ((symbol - 16) & 1)) << (top - 1);
}

struct Command {
    std::uint32_t count;   // literal count, or kCountEscape
    std::uint32_t kind;
    std::uint32_t length;  // length less one, or kLengthEscape
};

inline std::uint32_t command_symbol(std::uint32_t literals, std::uint32_t kind, std::uint64_t length)
{
    const std::uint32_t c = std::min(literals, kCountEscape);
    const auto l = static_cast<std::uint32_t>(std::min<std::uint64_t>(length - 1, kLengthEscape));
    return (c * kCommandKinds + kind) * kCommandLengths + l;
}

inline Command split_command(std::uint32_t symbol)
{
    return {symbol / (kCommandKinds * kCommandLengths), symbol / kCommandLengths % kCommandKinds, symbol % kCommandLengths};
}

inline std::size_t distance_class(std::uint64_t length)
{
    return length <= 3 ? 0 : length <= 4 ? 1 : length <= 7 ? 2 : 3;
}

struct DistanceCode {
    std::uint32_t symbol;
    int extra_bits;
    std::uint32_t extra;
};

inline DistanceCode distance_code(std::uint32_t v)
{
    if (v < 16)
        return {v, 0, 0};
    const Bucket b = bucket(v);
    return {16 + 4 * (b.symbol - 16) + (v & 3), b.extra_bits - 2, b.extra >> 2};
}

inline int distance_extra_bits(std::uint32_t symbol)
{
    return symbol < 16 ? 0 : bucket_extra_bits(16 + (symbol - 16) / 4) - 2;
}

// The value of `symbol` with no extra bits; the extra bits go above its two lowest bits.
inline std::uint32_t distance_base(std::uint32_t symbol)
{
    return symbol < 16 ? symbol : bucket_base(16 + (symbol - 16) / 4) | ((symbol - 16) & 3);
}

// The distance of near-repeat symbol `symbol` (kNearDistanceSymbol and up):
// recent distance k = (symbol - kNearDistanceSymbol) / 16 plus offset
// -8..-1 or 1..8 for (symbol - kNearDistanceSymbol) mod 16 = 0..7 or 8..15;
// 0 when there is no such recent distance or the result is below 1.
inline std::uint64_t near_distance(std::uint32_t symbol, const std::array<std::uint32_t, kRecentDistances>& recent)
{
    const std::uint32_t n = symbol - kNearDistanceSymbol;
    const std::uint64_t base = recent[n / kNearOffsets];
    const std::uint32_t j = n % kNearOffsets;
    if (base == 0)
        return 0;
    if (j < kNearOffsets / 2)
        return base > j + 1 ? base - (j + 1) : 0;
    return base + (j - kNearOffsets / 2 + 1);
}

// The code of explicit `distance` (not one of `recent`): a near repeat when
// it lies within 8 of a recent distance and would otherwise send raw bits
// (the nearest such, the most recent first), else distance_code.
inline DistanceCode explicit_distance_code(std::uint32_t distance, const std::array<std::uint32_t, kRecentDistances>& recent)
{
    if (distance - 1 >= 16) {
        std::uint32_t best = 0, gap = kNearOffsets;
        for (std::uint32_t k = 0; k < kRecentDistances; ++k) {
            if (!recent[k] || recent[k] == distance)
                continue;
            const std::uint32_t d = distance > recent[k] ? distance - recent[k] : recent[k] - distance;
            if (d <= kNearOffsets / 2 && d < gap) {
                gap = d;
                best = kNearDistanceSymbol + k * kNearOffsets + (distance > recent[k] ? kNearOffsets / 2 + d - 1 : d - 1);
            }
        }
        if (best)
            return {best, 0, 0};
    }
    return distance_code(distance - 1);
}

// Least-significant-bit-first writer.
class LsbWriter {
public:
    // n <= 32
    void put(std::uint64_t value, int n)
    {
        acc_ |= value << count_;
        count_ += n;
        while (count_ >= 8) {
            bytes_.push_back(static_cast<std::uint8_t>(acc_));
            acc_ >>= 8;
            count_ -= 8;
        }
    }

    // Bits written so far.
    std::size_t bits() const { return bytes_.size() * 8 + static_cast<std::size_t>(count_); }

    // Writes the bits of `other` after these.
    void append(const LsbWriter& other)
    {
        for (const std::uint8_t b : other.bytes_)
            put(b, 8);
        if (other.count_ > 0)
            put(other.acc_ & ((std::uint64_t{1} << other.count_) - 1), other.count_);
    }

    std::vector<std::uint8_t> finish()
    {
        if (count_ > 0)
            bytes_.push_back(static_cast<std::uint8_t>(acc_));
        acc_ = 0;
        count_ = 0;
        return std::move(bytes_);
    }

private:
    std::vector<std::uint8_t> bytes_;
    std::uint64_t acc_ = 0;
    int count_ = 0;
};

// Least-significant-bit-first reader. Past the end of its data it reads zero
// bytes and counts them, so a caller checks consumed_beyond_end() once at the end.
class LsbReader {
public:
    explicit LsbReader(std::span<const std::uint8_t> data) : data_(data) {}

    // Makes at least 56 bits available.
    void refill()
    {
        if (data_.size() - position_ >= 8) {
            std::uint64_t v = 0;
            for (int i = 7; i >= 0; --i)
                v = v << 8 | data_[position_ + static_cast<std::size_t>(i)];
            // Bits above the new count are the next bytes' own bits, so later
            // refills write the same values over them.
            acc_ |= v << count_;
            position_ += static_cast<std::size_t>((63 - count_) >> 3);
            count_ |= 56;
        } else {
            while (count_ < 56) {
                std::uint64_t byte = 0;
                if (position_ < data_.size())
                    byte = data_[position_++];
                else
                    ++overrun_;
                acc_ |= byte << count_;
                count_ += 8;
            }
        }
    }

    int available() const { return count_; }
    std::uint32_t peek(int n) const { return static_cast<std::uint32_t>(acc_ & ((std::uint64_t{1} << n) - 1)); }
    void skip(int n)
    {
        acc_ >>= n;
        count_ -= n;
    }
    // n <= 32, with at least n bits available.
    std::uint32_t bits(int n)
    {
        const std::uint32_t v = peek(n);
        skip(n);
        return v;
    }

    // Whether more bits were consumed than the data holds.
    bool consumed_beyond_end() const
    {
        return (position_ + overrun_) * 8 - static_cast<std::size_t>(count_) > data_.size() * 8;
    }

private:
    std::span<const std::uint8_t> data_;
    std::size_t position_ = 0, overrun_ = 0;
    std::uint64_t acc_ = 0;
    int count_ = 0;
};

// Code lengths of a Huffman code for `frequency`, at most `max_length` bits.
// A single used symbol gets length 1 and is then read as a code of zero bits.
inline std::vector<std::uint8_t> huffman_lengths(std::span<const std::uint32_t> frequency, int max_length)
{
    const std::size_t n = frequency.size();
    std::vector<std::uint8_t> lengths(n, 0);
    std::vector<std::uint32_t> used;
    for (std::size_t i = 0; i < n; ++i)
        if (frequency[i])
            used.push_back(static_cast<std::uint32_t>(i));
    if (used.empty())
        return lengths;
    if (used.size() == 1) {
        lengths[used[0]] = 1;
        return lengths;
    }

    // Plain Huffman tree; ties broken by node number, so the result is deterministic.
    using Item = std::pair<std::uint64_t, std::uint32_t>;
    std::priority_queue<Item, std::vector<Item>, std::greater<>> queue;
    std::vector<std::uint32_t> parent(used.size() * 2, 0);
    for (std::uint32_t i = 0; i < used.size(); ++i)
        queue.emplace(frequency[used[i]], i);
    auto next = static_cast<std::uint32_t>(used.size());
    while (queue.size() > 1) {
        const Item a = queue.top();
        queue.pop();
        const Item b = queue.top();
        queue.pop();
        parent[a.second] = next;
        parent[b.second] = next;
        queue.emplace(a.first + b.first, next++);
    }
    const std::uint32_t root = next - 1;
    std::vector<int> depth(next, 0);
    for (std::uint32_t i = root; i-- > 0;)
        depth[i] = depth[parent[i]] + 1;

    std::vector<int> count(64, 0);
    int deepest = 0;
    for (std::uint32_t i = 0; i < used.size(); ++i) {
        ++count[static_cast<std::size_t>(depth[i])];
        deepest = std::max(deepest, depth[i]);
    }
    if (deepest > max_length) {
        // Move the deep leaves up to max_length, then lengthen shallower leaves
        // until the code fits again; each step frees one unit of 2^-max_length.
        for (int d = max_length + 1; d <= deepest; ++d) {
            count[static_cast<std::size_t>(max_length)] += count[static_cast<std::size_t>(d)];
            count[static_cast<std::size_t>(d)] = 0;
        }
        std::uint64_t kraft = 0;
        for (int d = 1; d <= max_length; ++d)
            kraft += static_cast<std::uint64_t>(count[static_cast<std::size_t>(d)]) << (max_length - d);
        while (kraft > (std::uint64_t{1} << max_length)) {
            int d = max_length - 1;
            while (count[static_cast<std::size_t>(d)] == 0)
                --d;
            --count[static_cast<std::size_t>(d)];
            count[static_cast<std::size_t>(d) + 1] += 2;
            --count[static_cast<std::size_t>(max_length)];
            --kraft;
        }
    }

    // The most frequent symbols take the shortest lengths.
    std::vector<std::uint32_t> order = used;
    std::stable_sort(order.begin(), order.end(),
                     [&](std::uint32_t a, std::uint32_t b) { return frequency[a] > frequency[b]; });
    std::size_t k = 0;
    for (int d = 1; d <= std::min(deepest, max_length); ++d)
        for (int c = 0; c < count[static_cast<std::size_t>(d)]; ++c)
            lengths[order[k++]] = static_cast<std::uint8_t>(d);
    return lengths;
}

inline std::uint32_t reverse_bits(std::uint32_t code, int length)
{
    std::uint32_t r = 0;
    for (int i = 0; i < length; ++i)
        r = r << 1 | ((code >> i) & 1);
    return r;
}

// Canonical codes for `lengths`, bit-reversed for least-significant-bit-first
// writing. A lone used symbol gets a code of zero bits.
struct EncodeTable {
    std::vector<std::uint16_t> code;
    std::vector<std::uint8_t> length;

    explicit EncodeTable(std::span<const std::uint8_t> lengths) : code(lengths.size(), 0), length(lengths.begin(), lengths.end())
    {
        if (std::count_if(lengths.begin(), lengths.end(), [](std::uint8_t l) { return l != 0; }) == 1) {
            std::fill(length.begin(), length.end(), std::uint8_t{0});
            return;
        }
        std::array<std::uint32_t, 33> count{}, next{};
        for (std::uint8_t l : lengths)
            ++count[l];
        count[0] = 0;
        std::uint32_t c = 0;
        for (std::size_t l = 1; l < next.size(); ++l) {
            c = (c + count[l - 1]) << 1;
            next[l] = c;
        }
        for (std::size_t s = 0; s < lengths.size(); ++s)
            if (lengths[s])
                code[s] = static_cast<std::uint16_t>(reverse_bits(next[lengths[s]]++, lengths[s]));
    }

    void put(LsbWriter& w, std::uint32_t symbol) const { w.put(code[symbol], length[symbol]); }
};

// Fills `table` (kTableEntries entries of symbol << 4 | length) from code
// lengths of at most kMaxCodeLength bits. Returns false for an empty table and
// for lengths that do not form a complete code; a lone used symbol becomes a
// code of zero bits.
inline bool build_decode_table(std::span<const std::uint8_t> lengths, std::uint16_t* table, int table_bits = kMaxCodeLength)
{
    const std::size_t entries = std::size_t{1} << table_bits;
    std::size_t used = 0, lone = 0;
    std::uint64_t kraft = 0;
    for (std::size_t s = 0; s < lengths.size(); ++s) {
        if (!lengths[s])
            continue;
        ++used;
        lone = s;
        kraft += std::uint64_t{1} << (table_bits - lengths[s]);
    }
    if (used == 0) {
        std::fill(table, table + entries, std::uint16_t{0});
        return false;
    }
    if (used == 1) {
        std::fill(table, table + entries, static_cast<std::uint16_t>(lone << 4));
        return true;
    }
    if (kraft != entries)
        return false;
    std::array<std::uint32_t, 33> count{}, next{};
    for (std::uint8_t l : lengths)
        ++count[l];
    count[0] = 0;
    std::uint32_t c = 0;
    for (std::size_t l = 1; l < next.size(); ++l) {
        c = (c + count[l - 1]) << 1;
        next[l] = c;
    }
    for (std::size_t s = 0; s < lengths.size(); ++s) {
        const int l = lengths[s];
        if (!l)
            continue;
        const std::uint32_t r = reverse_bits(next[static_cast<std::size_t>(l)]++, l);
        for (std::size_t j = r; j < entries; j += std::size_t{1} << l)
            table[j] = static_cast<std::uint16_t>(s << 4 | static_cast<std::size_t>(l));
    }
    return true;
}

// Run-length form of code lengths: symbols 0..11 are lengths; 12 repeats the
// previous length 3..6 times (2 extra bits); 13 writes 3..10 zeros (3 extra
// bits); 14 writes 11..138 zeros (7 extra bits).
struct LengthToken {
    std::uint8_t symbol;
    std::uint8_t extra;
};
inline constexpr std::array<int, kLengthCodeSymbols> kLengthTokenExtraBits{0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 2, 3, 7};

inline void append_length_tokens(std::span<const std::uint8_t> lengths, std::vector<LengthToken>& out)
{
    // Every token stands for one length or more, so there are no more tokens
    // than lengths: the space is made once and the tokens written by index.
    std::size_t k = out.size();
    out.resize(k + lengths.size());
    for (std::size_t i = 0; i < lengths.size();) {
        const std::uint8_t l = lengths[i];
        std::size_t run = 1;
        while (i + run < lengths.size() && lengths[i + run] == l)
            ++run;
        i += run;
        if (l == 0) {
            while (run >= 11) {
                const std::size_t n = std::min<std::size_t>(run, 138);
                out[k++] = {14, static_cast<std::uint8_t>(n - 11)};
                run -= n;
            }
            if (run >= 3) {
                out[k++] = {13, static_cast<std::uint8_t>(run - 3)};
                run = 0;
            }
        } else {
            out[k++] = {l, 0};
            --run;
            while (run >= 3) {
                const std::size_t n = std::min<std::size_t>(run, 6);
                out[k++] = {12, static_cast<std::uint8_t>(n - 3)};
                run -= n;
            }
        }
        for (; run > 0; --run)
            out[k++] = {l, 0};
    }
    out.resize(k);
}

}  // namespace flz::detail
