// Adaptive models and the range coder of modelled streams (header flag
// kModelled, see format.hpp).
//
// Every decision of the stream is a binary one, coded with a probability the
// models predict from what came before, in symbol order:
//   * the symbol flag (literal or match), from the flags of the symbols
//     before and, in larger streams, the byte before the symbol (FlagModel);
//   * a literal byte, most significant bit first (LiteralModel). The
//     probability of every bit comes from a small context model that sees the
//     bytes already decoded:
//       - order 0: the bits of the byte coded so far;
//       - orders 1 to 4: the one to four bytes before the literal. Every
//         context keeps its counters in blocks of 16 slots (one cache line):
//         one block for the first half of the byte and one for the second
//         half, chosen by the first half. Orders 0 and 1 index their blocks
//         directly; orders 2 to 4 hash them into tables sized for the input,
//         keyed by the context (and the first half). A hashed block's first
//         slot holds a tag of its context; a context takes the block of its
//         two candidates that carries its tag, or else clears the less used
//         one and tags it;
//       - match: the byte at the distance of the most recent match ("expected
//         byte"), while the bits coded so far agree with it.
//     A gated linear mixer in the logistic domain combines these predictions;
//     its weight set is chosen by the bit position and the state of the match
//     input. A final adaptive probability map, keyed by the previous byte and
//     the bits coded so far, refines the mixed probability.
//     With word contexts (header flag kWordContexts, for machine code and
//     other data in 4-byte words) the position of the literal modulo 4 joins
//     the order 1 context and the choice of mixer weights, and order 0 is
//     keyed by that position and the byte four before the literal (the same
//     byte of the previous word) instead; one more input, the instruction
//     context, reads the words as 64-bit Arm instructions stored most
//     significant byte first (as the code filter of code_filter.hpp leaves
//     them): it hashes the opcode bits of the current word coded so far and
//     the opcode bits and destination register of the word before, without
//     the immediate fields, so that instructions that differ only in those
//     share statistics. With text contexts (header flag
//     kTextContexts) a hashed context of the letters of the word the literal
//     continues (set_text_word) takes the place of order 0, and the mixer
//     weights are chosen by all the bits of the byte so far instead of the
//     bit position. With rich text contexts (kRichTextContexts) order 0
//     stays and three inputs join: the word context, a hashed order 5 and
//     the context match (ContextMatcher), whose counters are keyed by how
//     long its prediction has held; the mixer weights are then chosen by that
//     trust and by all the bits of the byte so far. Each set of contexts has
//     a model of its own, compiled for it;
//   * the code, length and index of a match-class symbol, each a number in the
//     exponent and mantissa form of format.hpp (ValueModel). Codes are modelled
//     by the kind of the symbol before; lengths by their code and by the
//     position of the symbol modulo 4, which follows the instruction words of
//     machine code. The two lowest bits of a wide offset come after the length
//     instead, as the two lowest bits of the distance (DistanceLowModel):
//     machine code copies whole instruction words, so its distances are
//     multiples of 4, which the offset (distance - length) would hide.
// All arithmetic is integer, so encoder and decoder agree exactly.
#pragma once

#include <algorithm>
#include <array>
#include <bit>
#include <cstddef>
#include <cstdint>
#include <span>
#include <utility>
#include <vector>

#include "format.hpp"
#include "page_memory.hpp"

// Forced inlining for the per-bit steps of the literal model: called as
// functions, they would pass the model's state through memory on every bit.
#if defined(_MSC_VER)
#define FLZ_ALWAYS_INLINE __forceinline
#elif defined(__GNUC__)
#define FLZ_ALWAYS_INLINE inline __attribute__((always_inline))
#else
#define FLZ_ALWAYS_INLINE inline
#endif

namespace flz::detail {

// Probabilities of a 1 bit are 12-bit numbers; the logistic domain ("stretch")
// is scaled so that +-2047 covers the probabilities 1/4096 .. 4095/4096.
inline constexpr int kProbabilityBits = 12;
inline constexpr int kProbabilityOne = 1 << kProbabilityBits;

// Asks the processor to start loading the cache line at `address`: a hint
// for speed only, without effect on any result.
inline void prefetch(const void* address)
{
#if defined(__GNUC__)
    __builtin_prefetch(address);
#else
    (void)address;
#endif
}

// 1 / (1 + e^(-d / 256)) as a 12-bit probability, interpolated from 33 points.
constexpr int squash(int d)
{
    if (d > 2047)
        return kProbabilityOne - 1;
    if (d < -2047)
        return 1;
    constexpr std::array<int, 33> t{1,    2,    3,    6,    10,   16,   27,   45,   73,   120,  194,
                                    310,  488,  747,  1101, 1546, 2047, 2549, 2994, 3348, 3607, 3785,
                                    3901, 3975, 4022, 4050, 4068, 4079, 4085, 4089, 4092, 4093, 4094};
    const int w = d & 127;
    const auto i = static_cast<std::size_t>((d >> 7) + 16);
    return (t[i] * (128 - w) + t[i + 1] * w + 64) >> 7;
}

// squash(d) for every d in -2047..2047.
inline constexpr std::array<std::int16_t, 4095> kSquash = [] {
    std::array<std::int16_t, 4095> t{};
    for (int d = -2047; d <= 2047; ++d)
        t[static_cast<std::size_t>(d + 2047)] = static_cast<std::int16_t>(squash(d));
    return t;
}();

// Inverse of squash: the smallest d with squash(d) >= p.
inline constexpr std::array<std::int16_t, kProbabilityOne> kStretch = [] {
    std::array<std::int16_t, kProbabilityOne> s{};
    int next = 0;
    for (int d = -2047; d <= 2047; ++d)
        for (int p = squash(d); next <= p; ++next)
            s[static_cast<std::size_t>(next)] = static_cast<std::int16_t>(d);
    for (; next < kProbabilityOne; ++next)
        s[static_cast<std::size_t>(next)] = 2047;
    return s;
}();

constexpr int stretch(int p) { return kStretch[static_cast<std::size_t>(p)]; }

// Costs that steer the encoder are integers in units of 2^-kCostBits bits
// (kBit is one bit): no choice depends on floating point, so the output is
// the same on every machine and with every compiler.
inline constexpr int kCostBits = 16;
inline constexpr std::int64_t kBit = std::int64_t{1} << kCostBits;

// log2(x) in units of 2^-kCostBits bits, rounded down, for x >= 1: the
// leading one gives the whole bits; squaring the mantissa, kept to 31 bits
// below its point, gives the fraction one bit at a time.
constexpr std::int64_t compute_log2(std::uint64_t x)
{
    const int top = static_cast<int>(std::bit_width(x)) - 1;
    std::uint64_t y = top >= 31 ? x >> (top - 31) : x << (31 - top);  // 1 <= y / 2^31 < 2
    std::int64_t result = std::int64_t{top} << kCostBits;
    for (int bit = kCostBits - 1; bit >= 0; --bit) {
        y = (y * y) >> 31;
        if (y >= (std::uint64_t{1} << 32)) {
            y >>= 1;
            result |= std::int64_t{1} << bit;
        }
    }
    return result;
}

// -log2(p / kProbabilityOne) for every 12-bit probability p from 1 on, in units of 2^-kCostBits bits.
inline constexpr std::array<std::int32_t, kProbabilityOne> kBitCost = [] {
    std::array<std::int32_t, kProbabilityOne> t{};
    for (std::size_t p = 1; p < t.size(); ++p)
        t[p] = static_cast<std::int32_t>(compute_log2(kProbabilityOne) - compute_log2(p));
    return t;
}();

// What coding `bit` takes at probability `p` (12 bits, 1..4095) of a one, in units of 2^-kCostBits bits.
inline std::int64_t bit_cost(int bit, int p) { return kBitCost[static_cast<std::size_t>(bit ? p : kProbabilityOne - p)]; }

// An adaptive bit probability packed in 32 bits: a 22-bit probability of a 1
// above a 10-bit count of updates. The adaptation rate is 1 / (count + 1.5)
// until the count reaches the counter's limit, so a fresh counter learns fast
// and a busy one settles.
class Counters {
public:
    // The slots start on a 64-byte boundary, so aligned blocks of 16 slots
    // each fill one cache line.
    Counters(std::size_t size, std::uint32_t limit) : slots_(size + 15, kInitial), limit_(limit) { align(); }
    // A copy holds the same slots at an aligned place of its own.
    Counters(const Counters& other) : slots_(other.slots_.size(), kInitial), limit_(other.limit_)
    {
        align();
        std::copy(other.data_, other.data_ + (other.slots_.size() - 15), data_);
    }
    Counters& operator=(const Counters&) = delete;

    int p(std::size_t i) const { return static_cast<int>(data_[i] >> 20); }

    void prefetch(std::size_t i) const { detail::prefetch(data_ + i); }

    // Checked blocks: slot 0 of a 16-slot block holds a tag naming the
    // context that owns the block. Returns the block, of `first` and its
    // neighbour, tagged `tag`; failing that, the less used of the two (by the
    // update count of its first node) is cleared and given to `tag`.
    std::size_t claim(std::size_t first, std::uint32_t tag)
    {
        const std::size_t other = first ^ 16;
        if (data_[first] == tag)
            return first;
        if (data_[other] == tag)
            return other;
        const std::size_t victim = (data_[first + 1] & 1023) <= (data_[other + 1] & 1023) ? first : other;
        data_[victim] = tag;
        std::fill(data_ + victim + 1, data_ + victim + 16, kInitial);
        return victim;
    }

    void update(std::size_t i, int bit)
    {
        std::uint32_t& s = data_[i];
        const std::uint32_t n = s & 1023;
        const std::int64_t p = s >> 10;
        const std::int64_t target = bit ? (std::int64_t{1} << 22) - 1 : 0;
        const std::int64_t next = p + (((target - p) * kRate[n]) >> 16);
        s = static_cast<std::uint32_t>(next) << 10 | std::min(n + 1, limit_);
    }

private:
    void align()
    {
        const auto misalignment = reinterpret_cast<std::uintptr_t>(slots_.data()) % 64;
        data_ = slots_.data() + (64 - misalignment) % 64 / sizeof(std::uint32_t);
    }

    static constexpr std::uint32_t kInitial = std::uint32_t{1} << 31;  // probability 1/2, count 0
    static constexpr std::array<std::int32_t, 1024> kRate = [] {
        std::array<std::int32_t, 1024> r{};
        for (std::size_t n = 0; n < r.size(); ++n)
            r[n] = static_cast<std::int32_t>(131072 / (2 * n + 3));  // 65536 / (n + 1.5), rounded down
        return r;
    }();

    PageVector<std::uint32_t> slots_;
    std::uint32_t* data_;  // first slot, 64-byte aligned
    std::uint32_t limit_;
};

// What the model knows about the position of a literal.
struct LiteralContext {
    std::uint32_t history = 0;  // the four bytes before the literal, the nearest in the low byte (0 before the start)
    int expected = -1;          // byte at the most recent match distance, or -1
    bool after_match = false;   // the literal directly follows a match or a run
    std::uint32_t word_position = 0;  // position of the literal modulo 4 (word contexts)
    // Set by LiteralModel::prepare: with rich text contexts,
    std::size_t position = 0;        // position of the literal
    std::uint64_t long_history = 0;  // the eight bytes before the literal, the nearest in the low byte
    // with word contexts, the bytes of the literal's 4-byte word before it
    // and the word before that, first byte most significant;
    std::uint32_t word_so_far = 0;
    std::uint32_t word_before = 0;
    // with either kind of text contexts, the context of the word the literal
    // continues, and the hash and count of that word's letters (set_text_word);
    std::uint32_t text_word = 0;
    std::uint32_t letters_hash = 0;
    std::uint32_t letters = 0;
    // with rich text contexts, the context match (ContextMatcher): the byte
    // it predicts, or -1, and for how many bytes in a row its prediction has
    // held (1 after a lookup).
    int context_expected = -1;
    std::uint32_t context_length = 0;
};

// Letters of text words: ASCII letters and every byte of a multi-byte UTF-8 character.
constexpr bool is_word_letter(std::uint8_t b) { return static_cast<unsigned>((b | 0x20) - 'a') < 26u || b >= 0x80; }

// Text words are hashed letter by letter, the nearest letter first:
// h = (h + letter + 1) * kLetterFactor. A word of n letters therefore hashes
// to the sum of (letter + 1) * kLetterFactor^k, where k counts from the
// farthest letter (k = 1) to the nearest (k = n), so one more letter at the
// end adds (letter + 1) * kLetterFactor^(n + 1) and leaves the rest alone.
inline constexpr std::uint32_t kLetterFactor = 0x2F0B4C35u;
inline constexpr std::size_t kMaxWordLetters = 24;

// kLetterFactor^k for k = 0 .. kMaxWordLetters + 1.
inline constexpr std::array<std::uint32_t, kMaxWordLetters + 2> kLetterPowers = [] {
    std::array<std::uint32_t, kMaxWordLetters + 2> t{};
    std::uint32_t v = 1;
    for (auto& x : t) {
        x = v;
        v *= kLetterFactor;
    }
    return t;
}();

// Context of a byte with no letter before it: the byte before (none at the start).
constexpr std::uint32_t non_letter_word(std::uint32_t previous_plus_one) { return previous_plus_one * 0x9E3779B1u; }

// Text contexts of the byte `data[pos]`: the hash and count of the letters,
// case folded, of the word it continues (up to kMaxWordLetters of them), and
// the context of the literal, which is that hash, or after a byte that is no
// letter a hash of that byte instead.
inline void set_text_word(LiteralContext& c, const std::uint8_t* data, std::size_t pos)
{
    std::uint32_t h = 0;
    std::size_t n = 0;
    for (; n < pos && n < kMaxWordLetters && is_word_letter(data[pos - 1 - n]); ++n)
        h = (h + (data[pos - 1 - n] | 0x20u) + 1) * kLetterFactor;
    c.letters_hash = h;
    c.letters = static_cast<std::uint32_t>(n);
    c.text_word = n > 0 ? h : non_letter_word(pos > 0 ? data[pos - 1] + 1u : 0u);
}

// The four bytes before `data[pos]`, the nearest in the low byte.
inline std::uint32_t byte_history(const std::uint8_t* data, std::size_t pos)
{
    std::uint32_t h = 0;
    for (std::size_t k = std::min<std::size_t>(pos, 4); k >= 1; --k)
        h = h << 8 | data[pos - k];
    return h;
}

// The eight bytes before `data[pos]`, the nearest in the low byte.
inline std::uint64_t long_byte_history(const std::uint8_t* data, std::size_t pos)
{
    std::uint64_t h = 0;
    for (std::size_t k = std::min<std::size_t>(pos, 8); k >= 1; --k)
        h = h << 8 | data[pos - k];
    return h;
}

// Rich text contexts: the context match. A hash table keeps, for the six bytes
// before every position, the latest position they came before and the byte
// found there; the literal model predicts that byte. While the prediction
// holds, the match moves on byte by byte without the table; a failed
// prediction, or a match-class symbol, makes the next literal look its
// context up again. A table entry holds the position, the byte and a check
// of the context, so a lookup reads one entry and nothing else.
class ContextMatcher {
public:
    static constexpr std::size_t kOrder = 6;
    static constexpr std::size_t kMaxLength = 32;  // the length of a held prediction is counted up to here

    explicit ContextMatcher(std::size_t stream_size)
        : bits_(std::clamp(static_cast<int>(std::bit_width(stream_size)), 12, 21)), table_(std::size_t{1} << bits_, 0)
    {
    }

    // The six bytes before a position, the nearest in the low byte, out of its eight.
    static std::uint64_t context(std::uint64_t long_history) { return long_history & 0xFFFFFFFFFFFFull; }

    // Records the positions before `pos` and sets the context match of the
    // literal at `pos` in `c` (c.long_history must be set).
    void find(const std::uint8_t* data, std::size_t pos, LiteralContext& c)
    {
        if (done_ < pos) {
            std::uint64_t recorded = context(long_byte_history(data, done_));  // the six bytes before done_
            for (; done_ < pos; ++done_) {
                if (done_ >= kOrder) {
                    const std::uint64_t h = hash(recorded);
                    table_[index(h)] = std::uint64_t{done_} << 32 | std::uint64_t{data[done_]} << 24 | check(h);
                }
                recorded = context(recorded << 8 | data[done_]);
            }
        }
        if (next_ == pos && length_ > 0) {
            expected_ = data[pointer_];
        } else {
            length_ = 0;
            if (pos < kOrder)
                return;
            const std::uint64_t h = hash(context(c.long_history));
            const std::uint64_t entry = table_[index(h)];
            if ((entry & 0xFFFFFF) != check(h))
                return;
            pointer_ = static_cast<std::size_t>(entry >> 32);
            expected_ = static_cast<int>(entry >> 24 & 0xFF);
            length_ = 1;
        }
        c.context_expected = expected_;
        c.context_length = static_cast<std::uint32_t>(length_);
    }

    // The literal at `pos` was `b`.
    void coded(std::size_t pos, std::uint8_t b)
    {
        if (length_ > 0 && expected_ == b) {
            ++pointer_;
            length_ = std::min(length_ + 1, kMaxLength);
        } else {
            length_ = 0;
        }
        next_ = pos + 1;
    }

    // Prefetches the table entry of the six bytes `context`.
    void prefetch(std::uint64_t context) const { detail::prefetch(table_.data() + index(hash(context))); }

private:
    static std::uint64_t hash(std::uint64_t context) { return context * 0x9E3779B97F4A7C15ull; }
    std::size_t index(std::uint64_t h) const { return static_cast<std::size_t>(h >> (64 - bits_)); }
    // Never 0, the value of an empty entry.
    static std::uint64_t check(std::uint64_t h) { return (h >> 8 & 0xFFFFFF) | 1; }

    int bits_;
    PageVector<std::uint64_t> table_;
    std::size_t done_ = 0;     // positions recorded so far
    std::size_t pointer_ = 0;  // position of the predicted byte
    std::size_t length_ = 0;   // for how many bytes the prediction has held, 0 without one
    std::size_t next_ = 0;     // position of the literal the prediction is for
    int expected_ = -1;
};

// Which contexts the literal model uses besides orders 1 to 4 (header flags
// kWordContexts, kTextContexts and kRichTextContexts).
enum class LiteralContexts { kPlain, kWords, kText, kRichText };

template <LiteralContexts kContexts>
class LiteralModel {
public:
    // `stream_size` is the unpacked size: it sets the table sizes, so small
    // inputs do not pay for large tables.
    explicit LiteralModel(std::size_t stream_size)
        : hashed_bits_(std::clamp(static_cast<int>(std::bit_width(stream_size)) + 1, 12, 22)),
          refine_bits_(std::clamp(static_cast<int>(std::bit_width(stream_size)), 8, 16)),
          order0_((kWords ? 1024 : 1) * kDirectSlots, 30), order1_((kWords ? 1024 : 256) * kDirectSlots, 127),
          order2_(std::size_t{1} << hashed_bits_, 127), order3_(std::size_t{1} << hashed_bits_, 127),
          order4_(std::size_t{1} << hashed_bits_, 127),
          text_(kWordContext ? std::size_t{1} << hashed_bits_ : 16, 127),
          order5_(kRich ? std::size_t{1} << hashed_bits_ : 16, 127),
          instruction_(kWords ? std::size_t{1} << hashed_bits_ : 16, 127), match_(32, 255),
          context_match_(kRich ? kContextMatchSlots : 16, 255),
          refine_((std::size_t{1} << refine_bits_) * kRefineBuckets), matcher_(kRich ? stream_size : 0)
    {
        weights_.fill(kInitialWeight);
        for (std::size_t i = 0; i < refine_.size(); ++i)
            refine_[i] = static_cast<std::uint16_t>(squash((static_cast<int>(i % kRefineBuckets) - 16) * 128) * 16);
    }

    // Sets the contexts of the literal at `pos` in `data` that only text
    // contexts use (c.history and the other general fields are the caller's).
    // With rich text contexts, call it for every literal, in order.
    void prepare(const std::uint8_t* data, std::size_t pos, LiteralContext& c)
    {
        if constexpr (kWordContext)
            set_text_word(c, data, pos);
        if constexpr (kRich) {
            c.position = pos;
            c.long_history = long_byte_history(data, pos);
            matcher_.find(data, pos, c);
        }
        if constexpr (kWords) {
            const std::size_t start = pos - (pos & 3);
            c.word_so_far = 0;
            for (std::size_t i = start; i < pos; ++i)
                c.word_so_far = c.word_so_far << 8 | data[i];
            c.word_before = 0;
            if (start >= 4)
                for (std::size_t i = start - 4; i < start; ++i)
                    c.word_before = c.word_before << 8 | data[i];
        }
    }

    // Codes the literal `value` through `coder`, a RangeEncoder or a
    // RangeDecoder, and returns the literal coded: `value` itself when
    // encoding, the decoded byte when decoding.
    //
    // The bits go most significant first, in two halves of four. Hashed
    // tables are far larger than the processor's caches, so each half asks
    // the processor early for the blocks it will need next: the blocks of the
    // second half, and those of a literal that follows this one. The encoder
    // knows the byte and asks for exactly those; the decoder asks for the
    // blocks of every value that the bits it has not decoded yet can take,
    // two bits ahead (four blocks per table).
    template <class Coder>
    std::uint8_t code(Coder& coder, const LiteralContext& c, std::uint8_t value = 0)
    {
        Literal l;
        begin(l, c);
        if constexpr (Coder::kEncodes) {
            prefetch_second_half(l, value >> 4, 1);
            prefetch_next(l, value, 1);
        }
        code_bit(coder, l, value);
        code_bit(coder, l, value);
        if constexpr (!Coder::kEncodes)
            prefetch_second_half(l, static_cast<std::uint32_t>(l.partial & 3) << 2, 4);
        code_bit(coder, l, value);
        code_bit(coder, l, value);
        begin_second_half(l);
        code_bit(coder, l, value);
        code_bit(coder, l, value);
        if constexpr (!Coder::kEncodes)
            prefetch_next(l, static_cast<std::uint32_t>(l.partial & 63) << 2, 4);
        code_bit(coder, l, value);
        code_bit(coder, l, value);
        if constexpr (kRich)
            matcher_.coded(c.position, static_cast<std::uint8_t>(l.partial));
        return static_cast<std::uint8_t>(l.partial);
    }

private:
    static constexpr bool kWords = kContexts == LiteralContexts::kWords;
    static constexpr bool kFastText = kContexts == LiteralContexts::kText;
    static constexpr bool kRich = kContexts == LiteralContexts::kRichText;
    // The word context: in place of order 0 with (fast) text contexts, an input
    // of its own with rich text contexts.
    static constexpr bool kWordContext = kFastText || kRich;
    // Slots of a directly indexed context (orders 0 and 1): a block of 16
    // for the first half of the byte, then one for the second half after each
    // first half, so that each half byte stays within one cache line.
    static constexpr std::size_t kDirectSlots = 17 * 16;
    // Order 0 (or the word with text contexts), orders 1 to 4, match, bias;
    // with word contexts also the instruction context; with rich text
    // contexts also the word, order 5 and the context match.
    static constexpr std::size_t kInputs = kRich ? 10 : kWords ? 8 : 7;
    // Weight sets: match state (none, agreeing after a match, agreeing later)
    // x position in the word (with rich text contexts: the trust in the
    // context match) x bit position (with either kind of text contexts: the
    // bits of the byte so far).
    static constexpr std::size_t kSets = 3 * 4 * (kWordContext ? 256 : 8);
    // Context match counters: length held (16 steps) x bit position x predicted bit.
    static constexpr std::size_t kContextMatchSlots = 16 * 8 * 2 * 2;
    static constexpr std::int32_t kInitialWeight = 1 << 14;  // 0.25 in 16.16 fixed point
    static constexpr int kMixerRate = 16;
    static constexpr std::size_t kRefineBuckets = 33;
    static constexpr int kRefineRate = 7;

    // The literal being coded. It is a local variable of code(), apart from
    // the tables, so that the compiler can keep it in registers: the counter
    // updates write memory that could otherwise hold any of these fields.
    struct Literal {
        std::size_t partial = 1;  // 1 followed by the bits of the byte coded so far
        std::size_t nibble = 1;   // 1 followed by the bits of the current half byte coded so far
        int bit = 0;              // bits of the byte coded so far
        std::uint32_t history = 0;                    // the four bytes before the literal
        std::uint32_t letters_hash = 0, letters = 0;  // letters of the word before the literal (text contexts)
        std::uint32_t key2 = 0, key3 = 0, key4 = 0, key_text = 0;  // hashed contexts of orders 2 to 4 and of text
        std::size_t word = 0;  // position of the literal in its 4-byte word (word contexts)
        std::size_t base0 = 0, base1 = 0, base2 = 0, base3 = 0, base4 = 0, base_text = 0;  // current blocks
        std::size_t refine_base = 0, refine_index = 0, match_slot = 0, set = 0;
        int expected = -1;  // byte at the most recent match distance while the bits agree with it, else -1
        bool after_match = false;
        int mixed = kProbabilityOne / 2;
        std::array<int, kInputs> inputs{};
        std::uint64_t long_history = 0;  // text contexts: the eight bytes before the literal
        std::uint32_t key5 = 0;          // hashed context of order 5 (text contexts)
        std::size_t base5 = 0;
        std::uint32_t word_so_far = 0, word_before = 0;  // word contexts: as in LiteralContext
        std::uint32_t key_instruction = 0;                // word contexts: the instruction context
        std::size_t base_instruction = 0;
        std::size_t context_extra = 0;
        int context_expected = -1;  // byte the context match predicts while the bits agree with it, else -1
        std::size_t context_length = 0, context_slot = 0;
    };

    // Hashed contexts of orders 2 to 4, of the four bytes `h` before a literal.
    static std::uint32_t key2(std::uint32_t h) { return (h & 0xFFFF) * 0x9E3779B1u; }
    static std::uint32_t key3(std::uint32_t h) { return (h & 0xFFFFFF) * 0x2545F491u; }
    static std::uint32_t key4(std::uint32_t h) { return h * 0x6C8E9CF5u; }
    // Hashed context of order 5, of the eight bytes `h` before a literal (text contexts).
    static std::uint32_t key5(std::uint64_t h) { return static_cast<std::uint32_t>(((h & 0xFFFFFFFFFFull) * 0x9E3779B97F4A7C15ull) >> 32); }
    // Instruction context (word contexts) of the byte at position `k` (0..3)
    // of its word, after the bytes `so_far` of that word and the word
    // `before`: of the current word the opcode bits (31-21) and the top two
    // bits of the first source register (9-8), as far as they are coded; of
    // the word before the opcode bits and the destination register (4-0).
    static std::uint32_t instruction_key(std::size_t k, std::uint32_t so_far, std::uint32_t before)
    {
        static constexpr std::array<std::uint32_t, 4> kKnown{0, 0xFF, 0xFFE0, 0xFFE003};  // those bits among k bytes
        const std::uint64_t x = std::uint64_t{before & 0xFFE0001Fu} * 0x9E3779B97F4A7C15ull ^
                                (std::uint64_t{so_far & kKnown[k]} << 3 | k) * 0xC2B2AE3D27D4EB4Full;
        return static_cast<std::uint32_t>(x >> 32) ^ static_cast<std::uint32_t>(x);
    }
    // Hashed context of a text word context.
    static std::uint32_t text_key(std::uint32_t text_word) { return text_word * 0x7FEB352Du; }

    // Check tag of the context hashed to `h`, independent of its block number; never a fresh slot's value.
    static std::uint32_t tag(std::uint32_t h) { return ((h * 0x9E3779B1u) >> 16) + 1; }

    // Hash of the context hashed to `key` and the first half `high` (1..16) of the byte.
    static std::uint32_t second_half(std::uint32_t key, std::uint32_t high) { return (key ^ high * 0x85EBCA6Bu) * 0xC2B2AE35u; }

    // First slot of the 16-slot block that the top bits of the hash `h` pick.
    std::size_t block(std::uint32_t h) const
    {
        return static_cast<std::size_t>(h >> (32 - (hashed_bits_ - 4))) << 4;
    }

    FLZ_ALWAYS_INLINE void begin(Literal& l, const LiteralContext& c)
    {
        const std::uint32_t h = c.history;
        l.history = h;
        if constexpr (kWords) {
            l.word = c.word_position;
            l.base0 = (l.word << 8 | (h >> 24)) * kDirectSlots;
        }
        if constexpr (kWordContext) {
            l.key_text = text_key(c.text_word);
            l.letters_hash = c.letters_hash;
            l.letters = c.letters;
            l.base_text = text_.claim(block(l.key_text), tag(l.key_text));
        }
        if constexpr (kRich) {
            l.long_history = c.long_history;
            l.key5 = key5(c.long_history);
            l.base5 = order5_.claim(block(l.key5), tag(l.key5));
            l.context_expected = c.context_expected;
            l.context_length = c.context_length;
            l.context_extra = is_word_letter(static_cast<std::uint8_t>(c.history & 0xFF)) ? 1 : 0;
            // The entry the context matcher records for this position.
            matcher_.prefetch(ContextMatcher::context(c.long_history));
        }
        if constexpr (kWords) {
            l.word_so_far = c.word_so_far;
            l.word_before = c.word_before;
            l.key_instruction = instruction_key(l.word, c.word_so_far, c.word_before);
            l.base_instruction = instruction_.claim(block(l.key_instruction), tag(l.key_instruction));
        }
        l.base1 = (l.word << 8 | (h & 0xFF)) * kDirectSlots;
        l.key2 = key2(h);
        l.key3 = key3(h);
        l.key4 = key4(h);
        l.base2 = order2_.claim(block(l.key2), tag(l.key2));
        l.base3 = order3_.claim(block(l.key3), tag(l.key3));
        l.base4 = order4_.claim(block(l.key4), tag(l.key4));
        l.refine_base = std::size_t{(h & 0xFF) >> (16 - refine_bits_)} << 8;
        l.expected = c.expected;
        l.after_match = c.after_match;
    }

    // Second half of the byte: blocks keyed by the context and the first half.
    FLZ_ALWAYS_INLINE void begin_second_half(Literal& l)
    {
        const std::uint32_t high = static_cast<std::uint32_t>(l.partial & 15) + 1;
        l.base0 += std::size_t{high} * 16;
        l.base1 += std::size_t{high} * 16;
        l.base2 = order2_.claim(block(second_half(l.key2, high)), tag(second_half(l.key2, high)));
        l.base3 = order3_.claim(block(second_half(l.key3, high)), tag(second_half(l.key3, high)));
        l.base4 = order4_.claim(block(second_half(l.key4, high)), tag(second_half(l.key4, high)));
        if constexpr (kWordContext)
            l.base_text = text_.claim(block(second_half(l.key_text, high)), tag(second_half(l.key_text, high)));
        if constexpr (kRich)
            l.base5 = order5_.claim(block(second_half(l.key5, high)), tag(second_half(l.key5, high)));
        if constexpr (kWords)
            l.base_instruction = instruction_.claim(block(second_half(l.key_instruction, high)), tag(second_half(l.key_instruction, high)));
        l.nibble = 1;
    }

    // Prefetches the second-half blocks for the first halves `first` .. `first + count - 1`.
    FLZ_ALWAYS_INLINE void prefetch_second_half(const Literal& l, std::uint32_t first, std::uint32_t count) const
    {
        for (std::uint32_t high = first + 1; high <= first + count; ++high) {
            order2_.prefetch(block(second_half(l.key2, high)));
            order3_.prefetch(block(second_half(l.key3, high)));
            order4_.prefetch(block(second_half(l.key4, high)));
            if constexpr (kWordContext)
                text_.prefetch(block(second_half(l.key_text, high)));
            if constexpr (kRich)
                order5_.prefetch(block(second_half(l.key5, high)));
            if constexpr (kWords)
                instruction_.prefetch(block(second_half(l.key_instruction, high)));
        }
    }

    // Prefetches the first-half blocks of a literal right after this one, for
    // the values `first` .. `first + count - 1` of this literal. For a word
    // longer than kMaxWordLetters the text block is a guess (the hash then
    // drops a letter), which costs a useless load at most.
    FLZ_ALWAYS_INLINE void prefetch_next(const Literal& l, std::uint32_t first, std::uint32_t count) const
    {
        for (std::uint32_t b = first; b < first + count; ++b) {
            const std::uint32_t h = l.history << 8 | b;
            order2_.prefetch(block(key2(h)));
            order3_.prefetch(block(key3(h)));
            order4_.prefetch(block(key4(h)));
            if constexpr (kWordContext) {
                const std::uint32_t word = is_word_letter(static_cast<std::uint8_t>(b))
                                               ? l.letters_hash + ((b | 0x20u) + 1) * kLetterPowers[l.letters + 1]
                                               : non_letter_word(b + 1);
                text_.prefetch(block(text_key(word)));
            }
            if constexpr (kWords) {
                const std::uint32_t word = l.word_so_far << 8 | b;
                const std::uint32_t key =
                    l.word == 3 ? instruction_key(0, 0, word) : instruction_key(l.word + 1, word, l.word_before);
                instruction_.prefetch(block(key));
            }
            if constexpr (kRich) {
                const std::uint64_t next = l.long_history << 8 | b;
                order5_.prefetch(block(key5(next)));
                matcher_.prefetch(ContextMatcher::context(next));  // a lookup for the next literal
            }
        }
    }

    template <class Coder>
    FLZ_ALWAYS_INLINE void code_bit(Coder& coder, Literal& l, std::uint8_t value)
    {
        update(l, coder.bit((value >> (7 - l.bit)) & 1, p(l)));
    }

    // Probability that the next bit is 1, 12 bits, never 0 or 4096.
    FLZ_ALWAYS_INLINE int p(Literal& l)
    {
        l.inputs[0] = kFastText ? stretch(text_.p(l.base_text | l.nibble)) : stretch(order0_.p(l.base0 + l.nibble));
        l.inputs[1] = stretch(order1_.p(l.base1 + l.nibble));
        l.inputs[2] = stretch(order2_.p(l.base2 | l.nibble));
        l.inputs[3] = stretch(order3_.p(l.base3 | l.nibble));
        l.inputs[4] = stretch(order4_.p(l.base4 | l.nibble));
        int state = 0;
        if (l.expected >= 0) {
            const int expected_bit = (l.expected >> (7 - l.bit)) & 1;
            l.match_slot = (static_cast<std::size_t>(l.after_match) * 8 + static_cast<std::size_t>(l.bit)) * 2 +
                           static_cast<std::size_t>(expected_bit);
            l.inputs[5] = stretch(match_.p(l.match_slot));
            state = 1 + l.after_match;
        } else {
            l.inputs[5] = 0;
        }
        l.inputs[6] = 256;
        if constexpr (kFastText) {
            l.set = (static_cast<std::size_t>(state) * 4 * 256 + l.partial) * kInputs;
        } else if constexpr (kRich) {
            l.inputs[7] = stretch(text_.p(l.base_text | l.nibble));
            l.inputs[8] = stretch(order5_.p(l.base5 | l.nibble));
            std::size_t trust = 0;
            if (l.context_expected >= 0) {
                const int expected_bit = (l.context_expected >> (7 - l.bit)) & 1;
                const std::size_t n = l.context_length;
                l.context_slot = ((l.context_extra * 16 + std::min<std::size_t>(n - 1, 15)) * 8 + static_cast<std::size_t>(l.bit)) * 2 +
                                 static_cast<std::size_t>(expected_bit);
                l.inputs[9] = stretch(context_match_.p(l.context_slot));
                trust = n < 7 ? 1 : n < 19 ? 2 : 3;
            } else {
                l.inputs[9] = 0;
            }
            l.set = ((static_cast<std::size_t>(state) * 4 + trust) * 256 + l.partial) * kInputs;
        } else {
            if constexpr (kWords)
                l.inputs[7] = stretch(instruction_.p(l.base_instruction | l.nibble));
            l.set = ((static_cast<std::size_t>(state) * 4 + l.word) * 8 + static_cast<std::size_t>(l.bit)) * kInputs;
        }
        std::int64_t dot = 0;
        for (std::size_t i = 0; i < kInputs; ++i)
            dot += std::int64_t{weights_[l.set + i]} * l.inputs[i];
        l.mixed = kSquash[static_cast<std::size_t>(std::clamp<std::int64_t>(dot >> 16, -2047, 2047) + 2047)];

        // Interpolate between the two refinement buckets around the mixed probability.
        const int position = (stretch(l.mixed) + 2048) * 32;
        const int weight = position & 0xFFF;
        const std::size_t bucket = (l.refine_base | l.partial) * kRefineBuckets + static_cast<std::size_t>(position >> 12);
        l.refine_index = bucket + static_cast<std::size_t>(weight >> 11);
        const int refined = (refine_[bucket] * (4096 - weight) + refine_[bucket + 1] * weight) >> 16;
        return std::clamp((l.mixed + 3 * refined) / 4, 1, kProbabilityOne - 1);
    }

    FLZ_ALWAYS_INLINE void update(Literal& l, int bit)
    {
        const int error = ((bit << kProbabilityBits) - l.mixed) * kMixerRate;
        for (std::size_t i = 0; i < kInputs; ++i)
            weights_[l.set + i] += (l.inputs[i] * error) >> 16;
        if constexpr (!kFastText)
            order0_.update(l.base0 + l.nibble, bit);
        if constexpr (kWordContext)
            text_.update(l.base_text | l.nibble, bit);
        if constexpr (kWords)
            instruction_.update(l.base_instruction | l.nibble, bit);
        if constexpr (kRich) {
            order5_.update(l.base5 | l.nibble, bit);
            if (l.context_expected >= 0) {
                context_match_.update(l.context_slot, bit);
                if (((l.context_expected >> (7 - l.bit)) & 1) != bit)
                    l.context_expected = -1;  // the byte left the predicted one
            }
        }
        order1_.update(l.base1 + l.nibble, bit);
        order2_.update(l.base2 | l.nibble, bit);
        order3_.update(l.base3 | l.nibble, bit);
        order4_.update(l.base4 | l.nibble, bit);
        if (l.expected >= 0) {
            match_.update(l.match_slot, bit);
            if (((l.expected >> (7 - l.bit)) & 1) != bit)
                l.expected = -1;  // the byte left the expected one: no more match input
        }
        const int target = (bit << 16) + (bit << kRefineRate) - bit - bit;
        std::uint16_t& r = refine_[l.refine_index];
        r = static_cast<std::uint16_t>(r + ((target - r) >> kRefineRate));
        l.partial = l.partial << 1 | static_cast<std::size_t>(bit);
        l.nibble = l.nibble << 1 | static_cast<std::size_t>(bit);
        if (++l.bit < 8)
            prefetch(refine_.data() + (l.refine_base | l.partial) * kRefineBuckets);  // the next bit's row
    }

    int hashed_bits_;  // log2 of the slots of each hashed table
    int refine_bits_;  // log2 of the contexts of the refinement map
    Counters order0_, order1_, order2_, order3_, order4_, text_, order5_, instruction_, match_, context_match_;
    PageVector<std::uint16_t> refine_;
    ContextMatcher matcher_;
    std::array<std::int32_t, kSets * kInputs> weights_{};
};

// Probability of the symbol flags (kFlagLiteral or kFlagMatch), keyed by the
// flags of the six symbols before; in streams of at least kByteContextSize
// bytes, by the flags of the four symbols before and the byte before the
// symbol instead (in smaller ones its 4096 contexts learn too slowly).
class FlagModel {
public:
    // `stream_size` is the unpacked size.
    explicit FlagModel(std::size_t stream_size) : byte_context_(stream_size >= kByteContextSize) {}

    // Sets the context of the next flag: the byte before its symbol (0 at the
    // start of the stream).
    void set_context(std::uint8_t previous) { slot_ = byte_context_ ? (history_ & 15) << 8 | previous : history_; }

    int p() const { return std::clamp(counters_.p(slot_), 1, kProbabilityOne - 1); }

    void update(int flag)
    {
        counters_.update(slot_, flag);
        history_ = (history_ << 1 | static_cast<std::size_t>(flag)) & 63;
    }

    static constexpr std::size_t kByteContextSize = std::size_t{1} << 18;

private:
    bool byte_context_;
    Counters counters_{16 * 256, 255};
    std::size_t history_ = 0, slot_ = 0;
};

// A gated linear mixer in the logistic domain: N predictions and a bias,
// weighted by the weights of a set the caller chooses.
template <std::size_t N>
class Mixer {
public:
    explicit Mixer(std::size_t sets) : weights_(sets * (N + 1), kInitialWeight)
    {
        for (std::size_t s = 0; s < sets; ++s)
            weights_[s * (N + 1) + N] = 0;
    }

    FLZ_ALWAYS_INLINE int p(std::size_t set, const std::array<int, N>& probabilities)
    {
        set_ = set * (N + 1);
        std::int64_t dot = 0;
        for (std::size_t i = 0; i < N; ++i) {
            inputs_[i] = stretch(probabilities[i]);
            dot += std::int64_t{weights_[set_ + i]} * inputs_[i];
        }
        inputs_[N] = 256;
        dot += std::int64_t{weights_[set_ + N]} * inputs_[N];
        mixed_ = kSquash[static_cast<std::size_t>(std::clamp<std::int64_t>(dot >> 16, -2047, 2047) + 2047)];
        return std::clamp(mixed_, 1, kProbabilityOne - 1);
    }

    FLZ_ALWAYS_INLINE void update(int bit)
    {
        const int error = ((bit << kProbabilityBits) - mixed_) * kRate;
        for (std::size_t i = 0; i <= N; ++i)
            weights_[set_ + i] += (inputs_[i] * error) >> 16;
    }

private:
    static constexpr std::int32_t kInitialWeight = static_cast<std::int32_t>(65536 * 6 / (5 * N));
    static constexpr int kRate = 12;

    std::vector<std::int32_t> weights_;
    std::array<int, N + 1> inputs_{};
    std::size_t set_ = 0;
    int mixed_ = kProbabilityOne / 2;
};

// Adaptive coding of a number in the exponent and mantissa form of format.hpp.
// The exponent (the bit width of the value) is coded most significant bit
// first along a binary tree; the first kModelledMantissaBits bits below the
// leading one along a tree chosen by the exponent; any further bits at
// probability one half. A selector picks one of several independent sets of
// trees, so values met in different situations keep separate statistics.
class ValueModel {
public:
    static constexpr std::uint32_t kInvalid = 0xFFFFFFFFu;  // decoded exponent wider than the field

    explicit ValueModel(std::size_t selectors)
        : exponent_(selectors * kExponentNodes, kLimit), mantissa_(selectors * kExponentNodes * kMantissaNodes, kLimit)
    {
    }

    // Codes `value` in a field of up to `max_value_bits` bits (at most 31)
    // through `coder`, a RangeEncoder or a RangeDecoder, and returns the value
    // coded: `value` itself when encoding, the decoded value (or kInvalid) when
    // decoding.
    //
    // With `split` given, the two lowest bits of a value whose exponent is at
    // least kSplitExponent are left out, so the caller can code them with a
    // model of their own: the value returned has them cleared, and `*split`
    // says whether they were left out.
    template <class Coder>
    std::uint32_t code(Coder& coder, std::size_t selector, int max_value_bits, std::uint32_t value = 0,
                       bool* split = nullptr)
    {
        const int exponent_bits = exponent_width(max_value_bits);
        const int width = bit_width(value);
        std::size_t node = 1;
        for (int i = exponent_bits - 1; i >= 0; --i) {
            const std::size_t slot = selector * kExponentNodes + node;
            const int b = coder.bit((width >> i) & 1, clamped(exponent_.p(slot)));
            exponent_.update(slot, b);
            node = node << 1 | static_cast<std::size_t>(b);
        }
        const auto exponent = static_cast<int>(node - (std::size_t{1} << exponent_bits));
        if (exponent == 0)
            return 0;
        if (exponent > max_value_bits)
            return kInvalid;

        const int mantissa_bits = exponent - 1;
        const int modelled = std::min(mantissa_bits, kModelledMantissaBits);
        const std::size_t tree = (selector * kExponentNodes + static_cast<std::size_t>(exponent)) * kMantissaNodes;
        std::uint32_t v = 1;
        node = 1;
        for (int i = mantissa_bits - 1; i >= mantissa_bits - modelled; --i) {
            const int b = coder.bit((value >> i) & 1, clamped(mantissa_.p(tree + node)));
            mantissa_.update(tree + node, b);
            node = node << 1 | static_cast<std::size_t>(b);
            v = v << 1 | static_cast<std::uint32_t>(b);
        }
        const int low = split != nullptr && exponent >= kSplitExponent ? kSplitBits : 0;
        if (split != nullptr)
            *split = low > 0;
        for (int i = mantissa_bits - modelled - 1; i >= low; --i)
            v = v << 1 | static_cast<std::uint32_t>(coder.bit((value >> i) & 1, kProbabilityOne / 2));
        return v << low;
    }

    // What code() would take for `value` as the models stand, in units of
    // 2^-kCostBits bits, without coding it or learning from it; with `split`,
    // as code() given a split pointer (the low bits it leaves out are not
    // counted).
    std::int64_t cost(std::size_t selector, int max_value_bits, std::uint32_t value, bool split = false) const
    {
        const int exponent_bits = exponent_width(max_value_bits);
        const int width = bit_width(value);
        std::int64_t bits = 0;
        std::size_t node = 1;
        for (int i = exponent_bits - 1; i >= 0; --i) {
            const int b = (width >> i) & 1;
            bits += bit_cost(b, clamped(exponent_.p(selector * kExponentNodes + node)));
            node = node << 1 | static_cast<std::size_t>(b);
        }
        if (width == 0)
            return bits;
        const int mantissa_bits = width - 1;
        const int modelled = std::min(mantissa_bits, kModelledMantissaBits);
        const std::size_t tree = (selector * kExponentNodes + static_cast<std::size_t>(width)) * kMantissaNodes;
        node = 1;
        for (int i = mantissa_bits - 1; i >= mantissa_bits - modelled; --i) {
            const int b = (value >> i) & 1;
            bits += bit_cost(b, clamped(mantissa_.p(tree + node)));
            node = node << 1 | static_cast<std::size_t>(b);
        }
        const int low = split && width >= kSplitExponent ? kSplitBits : 0;
        return bits + (mantissa_bits - modelled - low) * kBit;
    }

    static constexpr int kModelledMantissaBits = 4;
    // Values of at least this exponent have kSplitBits raw low bits to split off.
    static constexpr int kSplitBits = 2;
    static constexpr int kSplitExponent = 1 + kModelledMantissaBits + kSplitBits;

private:
    static constexpr std::size_t kExponentNodes = 32;  // a tree of up to 5 exponent bits
    static constexpr std::size_t kMantissaNodes = std::size_t{1} << kModelledMantissaBits;
    static constexpr std::uint32_t kLimit = 255;

    static int clamped(int p) { return std::clamp(p, 1, kProbabilityOne - 1); }

    Counters exponent_, mantissa_;
};

// The two lowest bits of a match distance (its position in a 4-byte word,
// which machine code keeps), keyed by those of the most recent distance.
class DistanceLowModel {
public:
    // Codes the two bits `value` (0..3) and returns the value coded, like
    // ValueModel::code.
    template <class Coder>
    std::uint32_t code(Coder& coder, std::uint32_t recent_distance, std::uint32_t value = 0)
    {
        const std::size_t context = static_cast<std::size_t>(recent_distance & 3) * 4;
        std::size_t node = 1;
        for (int i = 1; i >= 0; --i) {
            const int b = coder.bit((value >> i) & 1, std::clamp(counters_.p(context + node), 1, kProbabilityOne - 1));
            counters_.update(context + node, b);
            node = node << 1 | static_cast<std::size_t>(b);
        }
        return static_cast<std::uint32_t>(node - 4);
    }

    // What code() would take for `value`, like ValueModel::cost.
    std::int64_t cost(std::uint32_t recent_distance, std::uint32_t value) const
    {
        const std::size_t context = static_cast<std::size_t>(recent_distance & 3) * 4;
        std::int64_t bits = 0;
        std::size_t node = 1;
        for (int i = 1; i >= 0; --i) {
            const int b = (value >> i) & 1;
            bits += bit_cost(b, std::clamp(counters_.p(context + node), 1, kProbabilityOne - 1));
            node = node << 1 | static_cast<std::size_t>(b);
        }
        return bits;
    }

private:
    Counters counters_{16, 255};
};

// Kinds of symbol, as the models of the next match-class symbol see the one before it.
enum SymbolKind : std::size_t { kKindLiteral, kKindMatch, kKindRun, kKinds };

// Every model of a modelled stream. The encoder and the decoder pick the
// value models' selectors with the same functions.
struct StreamModels {
    // Code of a match-class symbol: by the kind of the symbol before.
    static std::size_t code_selector(SymbolKind previous) { return previous; }

    // Length: by code (run, repeated distance, relative offset, head, or the
    // width of the offset) and by the position of the symbol modulo 4.
    static std::size_t length_selector(std::uint32_t code, std::size_t position)
    {
        std::size_t bucket = 0;
        if (is_repeat_code(code))
            bucket = 1;
        else if (code == kBaseOffset)
            bucket = 2;
        else if (code == kHeadMatch)
            bucket = 7;
        else if (code != kRun)
            bucket = 3 + static_cast<std::size_t>(std::clamp((bit_width(code) - 5) / 4, 0, 3));
        return bucket * 4 + (position & 3);
    }

    static constexpr std::size_t kLengthBuckets = 8;

    // Rank of a head-named source (kHeadMatch): by the length of the match.
    static std::size_t rank_selector(std::uint64_t length) { return length <= 3 ? 0 : length <= 4 ? 1 : length <= 7 ? 2 : 3; }

    static constexpr std::size_t kRankSelectors = 4;

    // `stream_size` is the unpacked size.
    explicit StreamModels(std::size_t stream_size) : flags(stream_size) {}

    FlagModel flags;
    ValueModel codes{kKinds};
    ValueModel lengths{kLengthBuckets * 4};
    ValueModel indexes{1};
    DistanceLowModel distance_low;
    ValueModel ranks{kRankSelectors};
};

// Binary range coder in the style of LZMA: a 32-bit range, renormalised a
// byte at a time once it falls below 2^24, and a 64-bit low end whose carry is
// propagated into the bytes already produced. The first byte of such a code is
// always 0, so it is not stored.
class RangeEncoder {
public:
    void encode(int bit, int p)
    {
        const std::uint32_t bound = (range_ >> kProbabilityBits) * static_cast<std::uint32_t>(p);
        if (bit) {
            range_ = bound;
        } else {
            low_ += bound;
            range_ -= bound;
        }
        while (range_ < kTop) {
            range_ <<= 8;
            shift_low();
        }
    }

    static constexpr bool kEncodes = true;

    // Codes `bit` and returns it; the decoder's bit() has the same shape.
    int bit(int bit, int p)
    {
        encode(bit, p);
        return bit;
    }

    void flag(FlagModel& model, int flag)
    {
        encode(flag, model.p());
        model.update(flag);
    }

    // Codes the low `count` bits of `value` (at most 16) as they are, in one
    // step, and returns them; the decoder's plain() has the same shape.
    std::uint32_t plain(std::uint32_t value, int count)
    {
        value &= (std::uint32_t{1} << count) - 1;
        range_ >>= count;
        low_ += static_cast<std::uint64_t>(value) * range_;
        while (range_ < kTop) {
            range_ <<= 8;
            shift_low();
        }
        return value;
    }

    std::vector<std::uint8_t> finish()
    {
        for (int i = 0; i < 5; ++i)
            shift_low();
        return std::move(bytes_);
    }

    // Bytes produced so far.
    std::size_t size() const { return bytes_.size(); }

private:
    static constexpr std::uint32_t kTop = std::uint32_t{1} << 24;

    // Moves the top byte of `low_` out. A byte is held back while it could
    // still change: it and the 0xFF bytes after it wait until a carry has been
    // ruled out or has arrived.
    void shift_low()
    {
        if (low_ < 0xFF000000u || low_ > 0xFFFFFFFFu) {
            const auto carry = static_cast<std::uint8_t>(low_ >> 32);
            std::uint8_t held = cache_;
            do {
                if (first_)
                    first_ = false;  // the leading 0 byte is implied
                else
                    bytes_.push_back(static_cast<std::uint8_t>(held + carry));
                held = 0xFF;
            } while (--cache_size_ != 0);
            cache_ = static_cast<std::uint8_t>(low_ >> 24);
        }
        ++cache_size_;
        low_ = (low_ & 0x00FFFFFFu) << 8;
    }

    std::uint64_t low_ = 0;
    std::uint32_t range_ = 0xFFFFFFFFu;
    std::uint8_t cache_ = 0;
    std::uint64_t cache_size_ = 1;
    bool first_ = true;
    std::vector<std::uint8_t> bytes_;
};

class RangeDecoder {
public:
    explicit RangeDecoder(std::span<const std::uint8_t> data) : data_(data)
    {
        // The implied leading 0 byte, then four bytes.
        for (int i = 0; i < 4; ++i)
            code_ = code_ << 8 | next();
    }

    int decode(int p)
    {
        const std::uint32_t bound = (range_ >> kProbabilityBits) * static_cast<std::uint32_t>(p);
        int bit;
        if (code_ < bound) {
            range_ = bound;
            bit = 1;
        } else {
            code_ -= bound;
            range_ -= bound;
            bit = 0;
        }
        while (range_ < kTop) {
            range_ <<= 8;
            code_ = code_ << 8 | next();
        }
        return bit;
    }

    static constexpr bool kEncodes = false;

    // Decodes a bit; the first argument is ignored (see RangeEncoder::bit).
    int bit(int, int p) { return decode(p); }

    int flag(FlagModel& model)
    {
        const int flag = decode(model.p());
        model.update(flag);
        return flag;
    }

    // Decodes `count` bits (at most 16) coded as they are; the first
    // argument is ignored (see RangeEncoder::plain). Damaged data may hold a
    // value beyond those bits: it reads as the largest.
    std::uint32_t plain(std::uint32_t, int count)
    {
        range_ >>= count;
        const std::uint32_t value = std::min(code_ / range_, (std::uint32_t{1} << count) - 1);
        code_ -= value * range_;
        while (range_ < kTop) {
            range_ <<= 8;
            code_ = code_ << 8 | next();
        }
        return value;
    }

    // Bytes read beyond the end of the data (each read as 0).
    std::size_t overrun() const { return overrun_; }

private:
    std::uint32_t next()
    {
        if (position_ < data_.size())
            return data_[position_++];
        ++overrun_;
        return 0;
    }

    static constexpr std::uint32_t kTop = std::uint32_t{1} << 24;

    std::span<const std::uint8_t> data_;
    std::size_t position_ = 0, overrun_ = 0;
    std::uint32_t range_ = 0xFFFFFFFFu, code_ = 0;
};

// Runs models on bits that are already known, without coding them: how a
// decoder learns bytes it has copied. It has the shape of an encoder.
struct LearningCoder {
    static constexpr bool kEncodes = true;
    int bit(int bit, int) { return bit; }
};

// Runs models on known bits and keeps each bit with its probability, so that
// they can be coded later through a RangeEncoder (replay) exactly as the
// models saw them; cost() is what coding them takes, in units of 2^-kCostBits
// bits.
class RecordingCoder {
public:
    static constexpr bool kEncodes = true;

    int bit(int bit, int p)
    {
        bits_.push_back({bit, p});
        cost_ += bit_cost(bit, p);
        return bit;
    }

    std::int64_t cost() const { return cost_; }

    void replay(RangeEncoder& coder) const
    {
        for (const auto& [bit, p] : bits_)
            coder.encode(bit, p);
    }

    void clear()
    {
        bits_.clear();
        cost_ = 0;
    }

private:
    std::vector<std::pair<int, int>> bits_;
    std::int64_t cost_ = 0;
};

}  // namespace flz::detail
