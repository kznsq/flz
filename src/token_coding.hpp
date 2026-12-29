// Token cells: packed streams whose header byte is kTokenCells (see
// format.hpp), made for text.
//
// The data is cut into tokens: runs of word bytes (letters, digits, '_' and
// bytes from 0x80 up) and runs of all other bytes, of at most kMaxTokenLength
// bytes each. A token spelled for the first time gets the next number, from 1,
// while fewer than 2^vocabulary_bits - 1 are numbered; later new tokens stay
// without a number (number 0) and are spelled each time they come.
//
// Layout after byte 0: the model version (kTokenModelVersion), then the
// number of contexts, the slot bits, the vocabulary bits and the window bits
// (TokenLimits), one byte each, then blocks until the output is complete. A
// block is a varint of its size and that many bytes, read through one coder
// state (TokenDecoder); it ends after the event that brings its number of
// coding steps to kBlockSteps, or with the output. The models carry over from
// block to block.
//
// The coder is an asymmetric numeral system with a 32-bit state x kept in
// [kStateFloor, kStateFloor << 8). A step divides 2^bits cells among the
// outcomes: the low `bits` bits of x name a cell and with it the outcome; with
// `freq` cells of the outcome, of which the named one is number `rank`, x
// becomes freq * (x >> bits) + rank, and bytes are shifted in from the block
// while x is below kStateFloor. A block starts with the 4 bytes of x, most
// significant first, and x is kStateFloor again when the block ends. The
// encoder writes a block backwards, from its last step to its first.
//
// Each event is a token or a repeat. A token is coded at the first of these
// levels that has it:
//
//   1. The cells. A context is some of the eight tokens before: the first
//      contexts of kContexts, as many as the stream says (the 1, 2, 3 and 4
//      tokens before, then those that skip the separators between words),
//      with the kind of token expected (a word after
//      anything else and the reverse, the same kind again after a token of
//      kMaxTokenLength bytes); its slot keeps the numbers of the last
//      kSlotDepth tokens that followed it, the newest first. The slots
//      found, from the last context of kContexts to the first, share
//      2^kCellBits cells: some are kept for "none of these" (a share learnt
//      per situation), the rest are split among the slots by the square of
//      how often slots in that state held the token, and each slot deals its
//      cells out one per follower in turn. The cell named by x is the token.
//   2. The tokens used lately, kept by expected kind with the latest first:
//      a 16-way table codes the bit width of the token's place (0..8), then
//      the bits below the leading one follow. The place is counted without
//      the tokens that had cells at level 1, which this token cannot be.
//      Value kStartsRepeat of the
//      same table starts a repeat and kPassOn passes to the next level.
//   3. The rank of the token among all numbered tokens ordered by use: a
//      16-way table codes its width class, then the rank's bits follow;
//      kPassOn passes on.
//   4. The spelling: the length less one as two 16-way values, then every
//      byte as two 16-way values, each through a mix of the table chosen by
//      the kind and the byte before and the one chosen by a hash of the kind
//      and the two bytes before.
//
// A repeat says that the next tokens are those that stood a number of tokens
// back, in the same order: the count less kMinRepeat (values 0..7 whole, then
// a width class and bits), and the distance (the same as the repeat before,
// or a width class and bits). Its tokens are copied without being coded; they
// enter the slots, the tokens used lately and the order by use as coded tokens
// do. A repeat never reaches back 2^window_bits tokens or more, nor to a token
// without a number.
//
// A 16-way table (Shares) divides 2^kShareBits among its values and moves
// towards each value that comes: by 1/2, 1/4, ... for its first values and by
// 1 / 2^kFullRate from then on; every value keeps at least kMinShare.
#pragma once

#include <algorithm>
#include <array>
#include <bit>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <span>
#include <vector>

#include "format.hpp"
#include "page_memory.hpp"

namespace flz::detail {

inline constexpr std::size_t kMaxTokenLength = 32;
inline constexpr std::uint8_t kTokenModelVersion = 1;
// The contexts, in the order a stream takes them: bit k set for the token
// k + 1 back. The first four are the 1, 2, 3 and 4 tokens before; the others
// skip the tokens 1, 3, 5 and 7 back, which before a word are usually
// separators: the two words before, the word before alone, and the three and
// four words before.
inline constexpr std::array<std::uint8_t, 8> kContexts{0x01, 0x03, 0x07, 0x0F, 0x0A, 0x02, 0x2A, 0xAA};
inline constexpr std::size_t kTokenOrders = kContexts.size();  // the most contexts a stream may take
inline constexpr std::size_t kTokenHistory = 8;  // tokens before that the contexts reach
inline constexpr unsigned kSlotDepth = 14;      // followers a slot keeps
inline constexpr int kCellBits = 10;
inline constexpr std::uint32_t kCells = std::uint32_t{1} << kCellBits;
inline constexpr int kShareBits = 15;
inline constexpr int kFullRate = 5;
inline constexpr std::uint32_t kMinShare = 32;
inline constexpr unsigned kPassOn = 15;         // in a 16-way table: not at this level
inline constexpr unsigned kStartsRepeat = 9;    // among the places of tokens used lately: a repeat starts
inline constexpr unsigned kRecentTokens = 256;  // tokens kept as used lately, per expected kind
inline constexpr std::uint32_t kMostUses = 65535;  // uses counted per token for the order by use
inline constexpr std::uint32_t kMinRepeat = 2;     // tokens in the shortest repeat
inline constexpr std::uint32_t kMaxRepeat = kMinRepeat + 1024 + 65535;
inline constexpr std::uint32_t kStateFloor = std::uint32_t{1} << 23;
inline constexpr std::uint32_t kBlockSteps = std::uint32_t{1} << 18;

// Parameters of a stream.
struct TokenLimits {
    int slot_bits;        // 2^slot_bits slots for each context
    int vocabulary_bits;  // at most 2^vocabulary_bits - 1 tokens are numbered
    int window_bits;      // a repeat reaches less than 2^window_bits tokens back
    int contexts = static_cast<int>(kTokenOrders);  // the first contexts of kContexts taken
};

inline constexpr int kMinSlotBits = 8, kMaxSlotBits = 18;
inline constexpr int kMinVocabularyBits = 4, kMaxVocabularyBits = 22;
inline constexpr int kMinWindowBits = 4, kMaxWindowBits = 24;

// Whether a stream that unpacks to `size` bytes may carry these limits. The
// slots are bounded by the size, so that a small damaged stream cannot ask
// for large tables.
constexpr bool valid_limits(const TokenLimits& l, std::size_t size)
{
    return l.slot_bits >= kMinSlotBits && l.slot_bits <= kMaxSlotBits &&
           l.slot_bits <= std::max(kMinSlotBits, static_cast<int>(std::bit_width(size)) - 2) &&
           l.vocabulary_bits >= kMinVocabularyBits && l.vocabulary_bits <= kMaxVocabularyBits &&
           l.window_bits >= kMinWindowBits && l.window_bits <= kMaxWindowBits && l.contexts >= 1 &&
           l.contexts <= static_cast<int>(kTokenOrders);
}

constexpr bool word_byte(std::uint8_t b)
{
    return static_cast<unsigned>((b | 0x20) - 'a') < 26u || static_cast<unsigned>(b - '0') < 10u || b >= 0x80 || b == '_';
}

// The length of the token that starts at `pos`.
inline std::size_t token_length(std::span<const std::uint8_t> data, std::size_t pos)
{
    const bool word = word_byte(data[pos]);
    const std::size_t limit = std::min(data.size(), pos + kMaxTokenLength);
    std::size_t end = pos + 1;
    while (end < limit && word_byte(data[end]) == word)
        ++end;
    return end - pos;
}

// Sixteen values share 2^kShareBits: start[i] is where the share of value i
// begins, for i from 1 (value 0 begins at 0); start[0] counts the uses of the
// table, up to 255.
struct alignas(32) Shares {
    std::uint16_t start[16];
};

inline void reset(Shares& s)
{
    s.start[0] = 0;
    for (unsigned i = 1; i < 16; ++i)
        s.start[i] = static_cast<std::uint16_t>(i << (kShareBits - 4));
}

// What a table moves towards when value v comes: every other value at kMinShare.
inline constexpr std::array<std::array<std::uint16_t, 16>, 16> kToward = [] {
    std::array<std::array<std::uint16_t, 16>, 16> t{};
    for (unsigned v = 0; v < 16; ++v)
        for (unsigned i = 1; i < 16; ++i)
            t[v][i] = static_cast<std::uint16_t>(i <= v ? i * kMinShare : (1u << kShareBits) - (16 - i) * kMinShare);
    return t;
}();

inline void learn(Shares& s, unsigned v)
{
    const unsigned uses = s.start[0];
    const int rate = static_cast<int>(std::min<unsigned>(uses + 1, kFullRate));
    const std::uint16_t* toward = kToward[v].data();
    // Starts stay below 2^15, so their differences fit 16 bits. The count in
    // start[0] goes through the loop with the rest and is set after it.
    for (unsigned i = 0; i < 16; ++i) {
        const auto step = static_cast<std::int16_t>(toward[i] - s.start[i]);
        s.start[i] = static_cast<std::uint16_t>(s.start[i] + (step >> rate));
    }
    s.start[0] = static_cast<std::uint16_t>(std::min<unsigned>(uses + 1, 255));
}

// Codes one of 16 values whose shares begin at start[1..15]. Encoding: `value`
// is the value. Returns the value.
template <class Coder>
inline unsigned code_shared(Coder& coder, const std::uint16_t* start, unsigned value)
{
    if constexpr (!Coder::kEncodes) {
        // The last value whose share begins at or before the cell, found
        // by halving.
        const std::uint32_t cell = coder.cell(kShareBits);
        value = start[8] <= cell ? 8 : 0;
        value += start[value + 4] <= cell ? 4 : 0;
        value += start[value + 2] <= cell ? 2 : 0;
        value += start[value + 1] <= cell ? 1 : 0;
        const std::uint32_t from = value ? start[value] : 0u;
        const std::uint32_t to = value == 15 ? std::uint32_t{1} << kShareBits : start[value + 1];
        coder.take(to - from, cell - from, kShareBits);
    } else {
        const std::uint32_t from = value ? start[value] : 0u;
        const std::uint32_t to = value == 15 ? std::uint32_t{1} << kShareBits : start[value + 1];
        coder.range(from, to - from, kShareBits);
    }
    return value;
}

template <class Coder>
inline unsigned code_with(Coder& coder, Shares& s, unsigned value)
{
    value = code_shared(coder, s.start, value);
    learn(s, value);
    return value;
}

// Through a mix of two tables: the second weighs w = 0, 1, 2 or 3 quarters
// when it was used 0 times, once, 2 or 3 times, or more.
template <class Coder>
inline unsigned code_with(Coder& coder, Shares& a, Shares& b, unsigned value)
{
    // Each start is (4 - w) quarters of the first table's and w quarters of
    // the second's, rounded down: the first plus w quarters of the difference,
    // which fits 16 bits.
    const unsigned uses = b.start[0];
    std::uint16_t mixed[16];
    if (uses == 0) {
        std::memcpy(mixed, a.start, sizeof mixed);
    } else if (uses < 4) {
        const int shift = uses < 2 ? 2 : 1;
        for (unsigned i = 0; i < 16; ++i) {
            const auto d = static_cast<std::int16_t>(b.start[i] - a.start[i]);
            mixed[i] = static_cast<std::uint16_t>(a.start[i] + (d >> shift));
        }
    } else {
        for (unsigned i = 0; i < 16; ++i) {
            const auto d = static_cast<std::int16_t>(b.start[i] - a.start[i]);
            mixed[i] = static_cast<std::uint16_t>(a.start[i] + d - ((d + 3) >> 2));
        }
    }
    value = code_shared(coder, mixed, value);
    learn(a, value);
    learn(b, value);
    return value;
}

// `bits` bits as they are, at most 16.
template <class Coder>
inline std::uint32_t code_bits(Coder& coder, std::uint32_t value, int bits)
{
    if (bits == 0)
        return 0;
    if constexpr (!Coder::kEncodes) {
        value = coder.cell(bits);
        coder.take(1, 0, bits);
    } else {
        coder.range(value, 1, bits);
    }
    return value;
}

// Reads the blocks of a stream. kEncodes and Byte tell TokenModel::code that
// it decodes into writable bytes.
class TokenDecoder {
public:
    static constexpr bool kEncodes = false;
    using Byte = std::uint8_t;

    // Starts a block; false when its first state is out of range.
    bool start(std::span<const std::uint8_t> block)
    {
        p_ = block.data();
        end_ = p_ + block.size();
        missing_ = 0;
        steps_ = 0;
        x_ = 0;
        for (int i = 0; i < 4; ++i)
            x_ = x_ << 8 | next();
        return x_ >= kStateFloor && x_ < kStateFloor << 8;
    }

    std::uint32_t cell(int bits) const { return x_ & ((std::uint32_t{1} << bits) - 1); }

    // rank < freq <= 2^bits
    void take(std::uint32_t freq, std::uint32_t rank, int bits)
    {
        x_ = freq * (x_ >> bits) + rank;
        while (x_ < kStateFloor)
            x_ = x_ << 8 | next();
        ++steps_;
    }

    std::uint32_t steps() const { return steps_; }

    // Whether the block was read exactly to its end and left the state where
    // the encoder started.
    bool finished() const { return p_ == end_ && missing_ == 0 && x_ == kStateFloor; }

private:
    std::uint32_t next()
    {
        if (p_ < end_)
            return *p_++;
        ++missing_;
        return 0;
    }

    const std::uint8_t* p_ = nullptr;
    const std::uint8_t* end_ = nullptr;
    std::size_t missing_ = 0;
    std::uint32_t steps_ = 0;
    std::uint32_t x_ = 0;
};

// The models of a stream. The encoder and the decoder run the same code on
// the same events, so their models stay equal.
class TokenModel {
public:
    // `size`: the unpacked size.
    TokenModel(const TokenLimits& limits, std::size_t size)
        : size_(size),
          slot_bits_(limits.slot_bits),
          pair_bits_(std::clamp(limits.slot_bits - 3, 8, 13)),
          contexts_(static_cast<std::size_t>(limits.contexts)),
          most_tokens_((std::uint32_t{1} << limits.vocabulary_bits) - 1),
          slots_(contexts_ << limits.slot_bits),
          reliable_(kTokenOrders * 256, 20000),
          held_rate_((kTokenOrders + 1) * 4096, 40000),
          first_with_(kMostUses + 1, 0),
          after_byte_(2 * 256 * 17),
          after_pair_((std::size_t{1} << pair_bits_) * 17),
          ring_(std::min(std::size_t{1} << limits.window_bits, std::bit_ceil(std::max<std::size_t>(size, 1))), 0)
    {
        for (auto* tables : {&after_byte_, &after_pair_})
            for (Shares& s : *tables)
                reset(s);
        for (Shares& s : lately_)
            reset(s);
        for (Shares& s : ranks_)
            reset(s);
        for (Shares& s : length_high_)
            reset(s);
        for (Shares& s : length_low_)
            reset(s);
        reset(run_);
        reset(far_);
        places_.push_back({0, 0, 0});  // number 0 is no token
        prepare_slots(expected_kind(), before_);
    }

    // Codes the event at `pos` of `data`. Encoding: the token there has number
    // `id` (0: not numbered) and `length` bytes; with `far`, a repeat is coded
    // instead: the `run` tokens from here are those `far` tokens back.
    // Decoding: writes the event's bytes at `pos`; returns 0 for an event that
    // no encoder produces. Returns the bytes covered.
    template <class Coder>
    std::size_t code(Coder& coder, typename Coder::Byte* data, std::size_t pos, std::uint32_t id, std::size_t length,
                     std::uint32_t far, std::uint32_t run)
    {
        const unsigned kind = expected_kind();
        std::array<Slot*, kTokenOrders> slot = next_slot_;
        std::array<std::uint32_t, kTokenOrders> check = next_check_;

        // 1. The cells.
        std::array<const Slot*, kTokenOrders> part;
        std::array<std::uint32_t, kTokenOrders> fill, state, cells, weight, held{};
        unsigned parts = 0, heaviest = 0;
        std::uint32_t weight_sum = 0;
        for (std::size_t i = contexts_; i-- > 0;) {
            const Slot& s = *slot[i];
            if (s.check != check[i] || s.fill == 0)
                continue;
            // The slot's state: its context length, how many followers it
            // holds, and how many of the newest are the same token.
            part[parts] = &s;
            fill[parts] = s.fill;
            state[parts] = (static_cast<std::uint32_t>(i) * 16 + s.fill) * 16 + s.same;
            const std::uint64_t w = static_cast<std::uint64_t>(reliable_[state[parts]]) + 64;
            weight[parts] = static_cast<std::uint32_t>(w * w >> 12) + 1;
            weight_sum += weight[parts];
            if (weight[parts] > weight[heaviest])
                heaviest = parts;
            ++parts;
        }
        bool repeat = false;
        if constexpr (Coder::kEncodes)
            repeat = far != 0;
        bool found = false;
        std::size_t situation = 0;
        escape_cells_ = 0;
        if (parts) {
            situation = static_cast<std::size_t>(parts) * 4096 + state[heaviest];
            const std::uint32_t miss = 65535 - static_cast<std::uint32_t>(held_rate_[situation]);
            const std::uint32_t escape = std::clamp<std::uint32_t>((kCells * miss + 32768) >> 16, 1, kCells / 2);
            const std::uint32_t share = kCells - escape;
            std::uint32_t shared = 0;
            for (unsigned p = 0; p < parts; ++p) {
                cells[p] = share * weight[p] / weight_sum;  // below 2^10 * 2^21
                shared += cells[p];
            }
            cells[heaviest] += share - shared;
            escape_cells_ = escape;
            if constexpr (Coder::kEncodes) {
                std::array<std::uint32_t, kTokenOrders> mask{};
                std::uint32_t freq = 0;
                if (id && !repeat)
                    for (unsigned p = 0; p < parts; ++p) {
                        mask[p] = holders(*part[p], id);
                        held[p] = static_cast<std::uint32_t>(std::popcount(mask[p]));
                        freq += cells_of(cells[p], fill[p], mask[p]);
                    }
                if (freq) {
                    coder.cells(freq, parts, cells, fill, mask);
                    found = true;
                } else {
                    coder.range(share, escape, kCellBits);
                }
            } else {
                const std::uint32_t cell = coder.cell(kCellBits);
                if (cell >= share) {
                    coder.take(escape, cell - share, kCellBits);
                } else {
                    unsigned p = 0;
                    std::uint32_t c = cell;
                    while (c >= cells[p])
                        c -= cells[p++];
                    const std::uint32_t round = c / fill[p], j = c % fill[p];
                    id = part[p]->token[j];
                    std::uint32_t freq = 0, rank = 0;
                    for (unsigned q = 0; q < parts; ++q) {
                        const std::uint32_t m = holders(*part[q], id);
                        held[q] = static_cast<std::uint32_t>(std::popcount(m));
                        const std::uint32_t mine = cells_of(cells[q], fill[q], m);
                        if (q < p)
                            rank += mine;
                        if (q == p)
                            rank += round * held[q] + static_cast<std::uint32_t>(std::popcount(m & ((1u << j) - 1)));
                        freq += mine;
                    }
                    coder.take(freq, rank, kCellBits);
                    found = true;
                }
            }
        }

        bool in_cells = found;
        unsigned place = kRecentTokens;  // the token's place among those used lately, when known
        std::size_t source = 0;          // a repeat: the index of the token its first token copies
        if (!found) {
            // 2. The tokens used lately, or a repeat. The tokens that had
            // cells are left out of the count.
            // An open-addressed table of their numbers (0 is never a
            // follower), large enough for every follower of every slot.
            std::array<std::uint32_t, kCellTable> had{};
            for (unsigned p = 0; p < parts; ++p) {
                const std::uint32_t each = cells[p] / fill[p], extra = cells[p] % fill[p];
                for (std::uint32_t m = each ? (1u << fill[p]) - 1 : (1u << extra) - 1; m; m &= m - 1) {
                    const std::uint32_t t = part[p]->token[std::countr_zero(m)];
                    std::uint32_t at = cell_table_index(t);
                    while (had[at] != 0 && had[at] != t)
                        at = (at + 1) & (kCellTable - 1);
                    had[at] = t;
                }
            }
            const auto had_cells = [&](std::uint32_t t) {
                for (std::uint32_t at = cell_table_index(t);; at = (at + 1) & (kCellTable - 1)) {
                    if (had[at] == t)
                        return true;
                    if (had[at] == 0)
                        return false;
                }
            };
            const std::uint32_t* list = recent_[kind].data();
            unsigned band = kPassOn;
            unsigned counted = 0;  // the place without the tokens that had cells
            if constexpr (Coder::kEncodes) {
                if (repeat) {
                    band = kStartsRepeat;
                } else {
                    if (id)
                        place = recent_place(kind, id);
                    if (place != kRecentTokens) {
                        counted = place;
                        if (parts)
                            for (unsigned j = 0; j < place; ++j)
                                counted -= had_cells(list[j]);
                        band = static_cast<unsigned>(std::bit_width(counted));
                    }
                }
            }
            band = code_with(coder, lately_[kind], band);
            if (band == kStartsRepeat) {
                const std::uint32_t more = run - kMinRepeat;
                unsigned v = 0;
                if constexpr (Coder::kEncodes)
                    v = more < 8 ? more : more < 1024 ? 4 + static_cast<unsigned>(std::bit_width(more)) : 15;
                v = code_with(coder, run_, v);
                if (v < 8) {
                    run = kMinRepeat + v;
                } else if (v < 15) {
                    const int below = static_cast<int>(v) - 5;
                    run = kMinRepeat + (std::uint32_t{1} << below | code_bits(coder, more & ((1u << below) - 1), below));
                } else {
                    run = kMinRepeat + 1024 + code_bits(coder, more - 1024, 16);
                }
                // The distance: 0 for that of the repeat before, 1 for one
                // below 256, then by its bit width, 15 for 22 bits and more.
                unsigned w = 0;
                if constexpr (Coder::kEncodes)
                    w = far == last_far_ ? 0 : static_cast<unsigned>(std::clamp(static_cast<int>(std::bit_width(far)) - 7, 1, 15));
                w = code_with(coder, far_, w);
                if (w == 0) {
                    far = last_far_;
                } else if (w == 1) {
                    far = code_bits(coder, far, 8);
                } else if (w < 15) {
                    const int below = static_cast<int>(w) + 6;
                    const int low_bits = std::min(below, 16);
                    const std::uint32_t low = code_bits(coder, far & ((1u << low_bits) - 1), low_bits);
                    const std::uint32_t high = below > 16 ? code_bits(coder, (far >> 16) & ((1u << (below - 16)) - 1), below - 16) : 0;
                    far = std::uint32_t{1} << below | high << 16 | low;
                } else {
                    const std::uint32_t low = code_bits(coder, far & 0xFFFF, 16);
                    far = code_bits(coder, far >> 16, 12) << 16 | low;
                }
                if constexpr (!Coder::kEncodes)
                    if (far == 0 || far > reach())
                        return 0;
                repeat = true;
                last_far_ = far;
                source = count_ - far;
                id = ring_[source & (ring_.size() - 1)];
                if (id == 0)
                    return 0;
                found = true;
            } else if (band != kPassOn) {
                if constexpr (!Coder::kEncodes)
                    if (band > 8)
                        return 0;
                if (band >= 2) {
                    const int below = static_cast<int>(band) - 1;
                    counted = 1u << below | code_bits(coder, counted & ((1u << below) - 1), below);
                } else {
                    counted = band;
                }
                if constexpr (!Coder::kEncodes) {
                    place = 0;
                    for (unsigned left = counted;; ++place) {
                        if (place >= recent_count_[kind])
                            return 0;
                        if (parts && had_cells(list[place]))
                            continue;
                        if (left-- == 0)
                            break;
                    }
                    id = list[place];
                }
                found = true;
            }
        }
        if (!found) {
            // 3. The rank by use, plus one: class 0 for less than 64, then by
            // bit width, class 14 for 20 bits and more.
            unsigned width = kPassOn;
            std::uint32_t r = 0;
            if constexpr (Coder::kEncodes)
                if (id) {
                    r = rank_[id] + 1;
                    width = static_cast<unsigned>(std::clamp(static_cast<int>(std::bit_width(r)) - 6, 0, 14));
                }
            width = code_with(coder, ranks_[kind], width);
            if (width != kPassOn) {
                if (width == 0) {
                    r = code_bits(coder, r, 6);
                } else if (width < 14) {
                    const int below = static_cast<int>(width) + 5;
                    const int low_bits = std::min(below, 16);
                    const std::uint32_t low = code_bits(coder, r & ((1u << low_bits) - 1), low_bits);
                    const std::uint32_t high = below > 16 ? code_bits(coder, (r >> 16) & ((1u << (below - 16)) - 1), below - 16) : 0;
                    r = std::uint32_t{1} << below | high << 16 | low;
                } else {
                    const std::uint32_t low = code_bits(coder, r & 0xFFFF, 16);
                    r = code_bits(coder, r >> 16, 6) << 16 | low;
                }
                if constexpr (!Coder::kEncodes)
                    if (r == 0 || r > by_rank_.size())
                        return 0;
                id = by_rank_[r - 1];
                found = true;
            }
        }
        unsigned token_kind;
        if (found) {
            const Place first = places_[id];
            length = first.length;
            token_kind = first.kind;
            if constexpr (!Coder::kEncodes) {
                if (length > size_ - pos)
                    return 0;
                copy_token(data, pos, first.pos, length);
            }
            if (!in_cells)
                for (unsigned p = 0; p < parts; ++p)
                    held[p] = static_cast<std::uint32_t>(std::popcount(holders(*part[p], id)));
        } else {
            // 4. The spelling.
            const auto less = static_cast<unsigned>(length - 1);
            const unsigned high = code_with(coder, length_high_[kind], less >> 4);
            const unsigned low = code_with(coder, length_low_[kind * 2 + (high & 1)], less & 15);
            length = (high << 4 | low) + 1;
            if constexpr (!Coder::kEncodes)
                if (length > kMaxTokenLength || length > size_ - pos)
                    return 0;
            std::uint32_t before = pos > 0 ? std::uint32_t{data[pos - 1]} : 0u;
            std::uint32_t second = pos > 1 ? std::uint32_t{data[pos - 2]} : 0u;
            for (std::size_t i = 0; i < length; ++i) {
                std::uint32_t value = 0;
                if constexpr (Coder::kEncodes)
                    value = data[pos + i];
                const std::size_t byte_row = (static_cast<std::size_t>(kind) * 256 + before) * 17;
                const std::size_t pair_row =
                    static_cast<std::size_t>(((second << 8 | before) * 0x9E3779B1u + kind * 0x85EBCA6Bu) >> (32 - pair_bits_)) * 17;
                const unsigned h = code_with(coder, after_byte_[byte_row], after_pair_[pair_row], value >> 4);
                const unsigned l = code_with(coder, after_byte_[byte_row + 1 + h], after_pair_[pair_row + 1 + h], value & 15);
                second = before;
                before = h << 4 | l;
                if constexpr (!Coder::kEncodes)
                    data[pos + i] = static_cast<std::uint8_t>(before);
            }
            token_kind = word_byte(data[pos]);
            if (places_.size() <= most_tokens_) {
                id = static_cast<std::uint32_t>(places_.size());
                places_.push_back({static_cast<std::uint32_t>(pos), static_cast<std::uint8_t>(length), static_cast<std::uint8_t>(token_kind)});
                rank_.push_back(id - 1);  // last, with no uses yet
                uses_.push_back(0);
                listed_.push_back(0);
                by_rank_.push_back(id);
            } else {
                id = 0;
            }
        }

        prepare_after(id, token_kind, length);

        // Learn how much of each slot was the token, and whether the cells had it.
        for (unsigned p = 0; p < parts; ++p) {
            std::int32_t& r = reliable_[state[p]];
            r += (static_cast<std::int32_t>(65535u * held[p] / fill[p]) - r) >> 5;
        }
        if (parts) {
            std::int32_t& r = held_rate_[situation];
            r += ((in_cells ? 65535 : 0) - r) >> 5;
        }
        if (id) {
            follow(slot, check, id);
            // A token passed on by the tokens used lately is not among them;
            // one from the cells or a repeat may be.
            if (in_cells || repeat)
                place = recent_place(kind, id);
            use(kind, id, place);
        }
        pass(id, token_kind, length);
        last_run_ = 1;
        if (!repeat)
            return length;

        // The rest of a repeat.
        std::size_t total = length;
        for (std::uint32_t k = 1; k < run; ++k) {
            const std::uint32_t t = ring_[(source + k) & (ring_.size() - 1)];
            if (t == 0)
                return 0;
            const Place first = places_[t];
            if constexpr (!Coder::kEncodes) {
                if (first.length > size_ - pos - total)
                    return 0;
                copy_token(data, pos + total, first.pos, first.length);
            }
            const unsigned expected = expected_kind();
            slot = next_slot_;
            check = next_check_;
            prepare_after(t, first.kind, first.length);
            follow(slot, check, t);
            use(expected, t, recent_place(expected, t));
            pass(t, first.kind, first.length);
            total += first.length;
        }
        last_run_ = run;
        return total;
    }

    // Of the last call to code(): the tokens covered, and the cells kept for
    // "none of these" (0 when no slot was found).
    std::uint32_t last_run() const { return last_run_; }
    std::uint32_t escape_cells() const { return escape_cells_; }
    // The distance of the last repeat, 0 before the first.
    std::uint32_t last_far() const { return last_far_; }
    // The farthest a repeat may reach back now, in tokens.
    std::size_t reach() const { return std::min<std::size_t>(count_, ring_.size() - 1); }
    // The tokens whose numbers are kept for repeats.
    std::size_t window() const { return ring_.size(); }

private:
    // The followers of one context, the newest first: `fill` of them, of
    // which the newest `same` are one token. One cache line.
    struct alignas(64) Slot {
        std::uint32_t check;
        std::uint16_t fill, same;
        std::uint32_t token[kSlotDepth];
    };
    // Where a numbered token first stood.
    struct Place {
        std::uint32_t pos;
        std::uint8_t length, kind;
    };

    // The kind of token expected next: the other kind than the one before,
    // unless that one was cut at the longest length.
    unsigned expected_kind() const { return last_length_ == kMaxTokenLength ? last_kind_ : last_kind_ ^ 1u; }

    // Bit j set for every follower j of the slot that is `id`.
    static std::uint32_t holders(const Slot& s, std::uint32_t id)
    {
        std::uint32_t m = 0;
        for (unsigned j = 0; j < kSlotDepth; ++j)
            m |= static_cast<std::uint32_t>(s.token[j] == id) << j;
        return m & ((1u << s.fill) - 1);
    }

    // Of `cells` dealt one per follower in turn to a slot of `fill`
    // followers, those of the followers in `mask`.
    static std::uint32_t cells_of(std::uint32_t cells, std::uint32_t fill, std::uint32_t mask)
    {
        const std::uint32_t each = cells / fill, extra = cells % fill;
        return each * static_cast<std::uint32_t>(std::popcount(mask)) + static_cast<std::uint32_t>(std::popcount(mask & ((1u << extra) - 1)));
    }

    // The table of the tokens that had cells: twice as many places as followers.
    static constexpr std::size_t kCellTable = std::bit_ceil(2 * kTokenOrders * kSlotDepth);
    static std::uint32_t cell_table_index(std::uint32_t t) { return (t * 0x9E3779B1u) >> (32 - std::countr_zero(kCellTable)); }

    // The slots of the contexts of the token that follows the tokens
    // `history` (the latest first), of kind `kind`, into next_slot_ and
    // next_check_, and asks the processor to fetch them: they are read by the
    // next call to code(), or by the next token of a repeat.
    void prepare_slots(unsigned kind, const std::array<std::uint32_t, kTokenHistory>& history)
    {
        const std::uint64_t seed = kind ? 0x9E3779B97F4A7C15ull : 0xC2B2AE3D27D4EB4Full;
        for (std::size_t i = 0; i < contexts_; ++i) {
            std::uint64_t key = seed ^ std::uint64_t{kContexts[i]} << 40;
            for (std::size_t b = 0; b < kTokenHistory; ++b)
                if (kContexts[i] >> b & 1)
                    key = (key ^ history[b]) * 0x9E3779B97F4A7C15ull;
            const std::uint64_t x = (key + i) * 0xD6E8FEB86659FD93ull;
            next_slot_[i] = &slots_[(i << slot_bits_) + static_cast<std::size_t>(x >> (64 - slot_bits_))];
            next_check_[i] = static_cast<std::uint32_t>(x >> 8) | 1;
            __builtin_prefetch(next_slot_[i]);
        }
    }

    // Prepares the slots of the token after this one, which has number `id`,
    // kind `kind` and `length` bytes: what pass() will make of them.
    void prepare_after(std::uint32_t id, unsigned kind, std::size_t length)
    {
        std::array<std::uint32_t, kTokenHistory> history;
        history[0] = id;
        for (std::size_t b = 1; b < kTokenHistory; ++b)
            history[b] = before_[b - 1];
        prepare_slots(length == kMaxTokenLength ? kind : kind ^ 1u, history);
    }

    // The token becomes the newest follower of each of its contexts.
    void follow(const std::array<Slot*, kTokenOrders>& slot, const std::array<std::uint32_t, kTokenOrders>& check, std::uint32_t id)
    {
        for (std::size_t i = 0; i < contexts_; ++i) {
            Slot& s = *slot[i];
            if (s.check != check[i]) {
                s.check = check[i];
                s.fill = 0;
            }
            s.same = s.fill != 0 && s.token[0] == id ? static_cast<std::uint16_t>(std::min<unsigned>(s.same + 1u, kSlotDepth)) : std::uint16_t{1};
            std::memmove(s.token + 1, s.token, sizeof(std::uint32_t) * (kSlotDepth - 1));
            s.token[0] = id;
            if (s.fill < kSlotDepth)
                ++s.fill;
        }
    }

    // The place of `id` among the tokens used lately, or kRecentTokens.
    unsigned recent_place(unsigned kind, std::uint32_t id) const
    {
        if ((listed_[id] >> kind & 1) == 0)
            return kRecentTokens;
        const std::uint32_t* list = recent_[kind].data();
        const unsigned n = recent_count_[kind];
        for (unsigned k = 0; k < n; k += 16) {
            bool here = false;
            for (unsigned j = 0; j < 16; ++j)
                here |= list[k + j] == id;
            if (here)
                for (unsigned j = k; j < n; ++j)
                    if (list[j] == id)
                        return j;
        }
        return kRecentTokens;
    }

    // The token moves to the front of the tokens used lately, where it stood
    // at `place` (kRecentTokens: nowhere), and up in the order by use.
    void use(unsigned kind, std::uint32_t id, unsigned place)
    {
        std::uint32_t* list = recent_[kind].data();
        if (place == kRecentTokens) {
            // It takes the last place, which the token used longest ago leaves
            // when the list is full.
            if (recent_count_[kind] < kRecentTokens)
                ++recent_count_[kind];
            else
                listed_[list[kRecentTokens - 1]] &= static_cast<std::uint8_t>(~(1u << kind));
            place = recent_count_[kind] - 1;
            listed_[id] |= static_cast<std::uint8_t>(1u << kind);
        }
        std::memmove(list + 1, list, sizeof(std::uint32_t) * place);
        list[0] = id;
        // A token used once more changes places with the first of those used
        // as often, which keeps the tokens ordered by use.
        if (const std::uint32_t c = uses_[id]; c < kMostUses) {
            const std::uint32_t r = rank_[id], first = first_with_[c], other = by_rank_[first];
            by_rank_[first] = id;
            rank_[id] = first;
            by_rank_[r] = other;
            rank_[other] = r;
            first_with_[c] = first + 1;
            uses_[id] = c + 1;
        }
    }

    // The token is behind: it joins the tokens before and the window.
    void pass(std::uint32_t id, unsigned kind, std::size_t length)
    {
        for (std::size_t b = kTokenHistory - 1; b > 0; --b)
            before_[b] = before_[b - 1];
        before_[0] = id;
        last_kind_ = kind;
        last_length_ = length;
        ring_[count_ & (ring_.size() - 1)] = id;
        ++count_;
    }

    // Copies a token of `length` bytes from `from` to `to`; the two do not
    // overlap. Away from the end of the output it copies kMaxTokenLength
    // bytes, and what comes next overwrites the excess.
    void copy_token(std::uint8_t* data, std::size_t to, std::size_t from, std::size_t length) const
    {
        static_assert(kMaxTokenLength == 32);
        if (size_ - to >= kMaxTokenLength) {
            std::uint64_t a, b, c, d;
            std::memcpy(&a, data + from, 8);
            std::memcpy(&b, data + from + 8, 8);
            std::memcpy(&c, data + from + 16, 8);
            std::memcpy(&d, data + from + 24, 8);
            std::memcpy(data + to, &a, 8);
            std::memcpy(data + to + 8, &b, 8);
            std::memcpy(data + to + 16, &c, 8);
            std::memcpy(data + to + 24, &d, 8);
        } else {
            std::memcpy(data + to, data + from, length);
        }
    }

    std::size_t size_;
    int slot_bits_, pair_bits_;
    std::size_t contexts_;
    std::uint32_t most_tokens_;
    PageVector<Slot> slots_;
    std::vector<std::int32_t> reliable_;   // per slot state: the share of its followers that were the token, of 65535
    std::vector<std::int32_t> held_rate_;  // per situation: how often the cells had the token, of 65535
    std::array<std::array<std::uint32_t, kRecentTokens>, 2> recent_{};
    std::array<unsigned, 2> recent_count_{};
    std::vector<std::uint32_t> rank_{0}, uses_{0};  // per token number
    std::vector<std::uint8_t> listed_{0};           // per token number: bit k while it is among the tokens used lately of expected kind k
    std::vector<std::uint32_t> by_rank_;            // the token at each rank
    std::vector<std::uint32_t> first_with_;         // the first rank with that many uses
    std::array<Shares, 2> lately_{}, ranks_{}, length_high_{};
    std::array<Shares, 4> length_low_{};
    Shares run_{}, far_{};
    PageVector<Shares> after_byte_;  // per kind and byte before: the high half, then the low half per high half
    PageVector<Shares> after_pair_;  // the same per hash of the two bytes before
    PageVector<Place> places_;
    PageVector<std::uint32_t> ring_;  // the numbers of the latest tokens
    std::size_t count_ = 0;            // tokens so far
    std::array<std::uint32_t, kTokenHistory> before_{};
    std::array<Slot*, kTokenOrders> next_slot_{};  // the slots of the next token's contexts
    std::array<std::uint32_t, kTokenOrders> next_check_{};
    unsigned last_kind_ = 1;
    std::size_t last_length_ = 0;
    std::uint32_t last_far_ = 0, last_run_ = 1, escape_cells_ = 0;
};

// The packed stream of `input` as token cells: byte 0, the model version, the limits, the
// blocks. Levels as in CompressOptions; level 0 codes no repeats.
std::vector<std::uint8_t> encode_token_cells(std::span<const std::uint8_t> input, int level, const TokenLimits& limits);

}  // namespace flz::detail
