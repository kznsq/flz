// Lossless coding of deflate streams (RFC 1951) given the bytes they
// decompress into: the stream is parsed into its blocks and tokens (literals
// and matches), and the code keeps only what a replay of an encoder does not
// predict, so that, with the decompressed bytes known, the stream is written
// again byte for byte.
//
// The replay is zlib's: its match search (the hash of three bytes, chains of
// earlier positions with the same hash, the chain lengths, the lazy and the
// nice lengths of each level), its strategies (filtered, run lengths, Huffman
// codes only), its block size and the Huffman trees it builds. Fed the
// stream's own tokens, a replay of the encoder that wrote the stream predicts
// every token; a replay of a different encoder still predicts most of them.
// The encoder tries every level, hash size and strategy on the first tokens
// and keeps the replay whose code is smallest.
//
// Per token the code holds whether the replay predicted it; when it did not,
// whether it is a match, its length, and its distance as the rank of its
// position among the earlier positions with the same hash that match at
// least as long, in chain order (or the distance itself when the chain does
// not reach it). Per block: its type and its number of tokens, each against
// the replay's choice; for a block with Huffman codes of its own, whether its
// code lengths are those zlib builds from the block's symbol counts, and
// whether its header writes them as zlib does, else the lengths and the
// header themselves. All of it through the range coder of model.hpp, with
// adaptive bit models.
//
// A long stream whose replay searches lazily (levels 4 to 9, where the search
// takes most of the time) is coded in pieces: runs of whole blocks of about
// kPieceBytes decompressed bytes each, every piece with a range code and
// models of its own, so that the pieces are coded and written back on all
// threads. The replay of a piece starts as zlib stands after a match that
// ends where the piece begins: the window before the piece in the hash
// chains and no match pending. The encoder and the decoder start it the same
// way, so the code stays exact wherever the pieces are cut.
#pragma once

#include <algorithm>
#include <array>
#include <atomic>
#include <bit>
#include <cstdint>
#include <cstring>
#include <iterator>
#include <optional>
#include <span>
#include <vector>

#include "code_filter.hpp"
#include "model.hpp"
#include "sensor_coding.hpp"

namespace flz::detail {

namespace deflate_detail {

inline constexpr std::array<std::uint16_t, 29> kLengthBase = {3,  4,  5,  6,  7,  8,  9,  10, 11,  13,  15,  17,  19,  23, 27,
                                                              31, 35, 43, 51, 59, 67, 83, 99, 115, 131, 163, 195, 227, 258};
inline constexpr std::array<std::uint8_t, 29> kLengthExtra = {0, 0, 0, 0, 0, 0, 0, 0, 1, 1, 1, 1, 2, 2, 2,
                                                              2, 3, 3, 3, 3, 4, 4, 4, 4, 5, 5, 5, 5, 0};
inline constexpr std::array<std::uint16_t, 30> kDistanceBase = {1,   2,   3,   4,   5,   7,    9,    13,   17,   25,   33,   49,   65,    97,    129,
                                                                193, 257, 385, 513, 769, 1025, 1537, 2049, 3073, 4097, 6145, 8193, 12289, 16385, 24577};
inline constexpr std::array<std::uint8_t, 30> kDistanceExtra = {0, 0, 0, 0, 1, 1, 2, 2, 3, 3, 4, 4, 5, 5, 6, 6, 7, 7, 8, 8, 9, 9, 10, 10, 11, 11, 12, 12, 13, 13};
// The order in which a dynamic block's header gives the code length code's lengths.
inline constexpr std::array<std::uint8_t, 19> kCodeLengthOrder = {16, 17, 18, 0, 8, 7, 9, 6, 10, 5, 11, 4, 12, 3, 13, 2, 14, 1, 15};

inline constexpr int kLiteralCodes = 286, kDistanceCodes = 30, kCodeLengthCodes = 19;
inline constexpr int kEndOfBlock = 256;
inline constexpr std::uint32_t kMaxMatch = 258, kMinMatch = 3;

// The length code (0..28) of each match length minus 3.
inline constexpr std::array<std::uint8_t, 256> kLengthCode = [] {
    std::array<std::uint8_t, 256> c{};
    for (std::size_t code = 0; code < 28; ++code)
        for (std::uint32_t l = kLengthBase[code]; l < kLengthBase[code + 1]; ++l)
            c[l - 3] = static_cast<std::uint8_t>(code);
    c[255] = 28;
    return c;
}();

inline int distance_code(std::uint32_t distance)
{
    const std::uint32_t d = distance - 1;
    if (d < 4)
        return static_cast<int>(d);
    const int top = std::bit_width(d) - 1;  // d in [2^top, 2^(top+1))
    return 2 * top + static_cast<int>((d >> (top - 1)) & 1);
}

struct Token {
    std::uint16_t length = 0;  // 0 for a literal
    std::uint16_t distance = 0;
    bool operator==(const Token&) const = default;
};

struct Block {
    std::uint8_t type = 0;   // 0 stored, 1 fixed codes, 2 codes of its own
    std::uint32_t size = 0;  // tokens; for a stored block, bytes
    std::uint8_t pad = 0;    // stored: the bits written before its byte boundary
    // Codes of its own: the code lengths of the literal and length codes,
    // then of the distance codes, and how the header writes them.
    std::uint16_t literals = 0, distances = 0;  // codes in the header (HLIT + 257, HDIST + 1)
    std::uint8_t code_length_codes = 0;         // HCLEN + 4
    std::array<std::uint8_t, kCodeLengthCodes> code_length_lengths{};
    std::vector<std::uint16_t> runs;  // the code length symbols, each symbol | extra bits << 5
    std::array<std::uint8_t, kLiteralCodes + kDistanceCodes> lengths{};
};

struct Stream {
    std::vector<Token> tokens;  // a stored block's bytes count as literals
    std::vector<Block> blocks;
    std::uint8_t tail = 0;  // the bits after the last block in its last byte
    std::size_t size = 0;   // bytes the stream takes
};

// Reads bits least significant first.
class BitReader {
public:
    explicit BitReader(std::span<const std::uint8_t> data) : data_(data) {}

    std::uint32_t peek(int n)
    {
        refill(n);
        return static_cast<std::uint32_t>(buffer_ & ((std::uint64_t{1} << n) - 1));
    }

    void skip(int n)
    {
        refill(n);
        buffer_ >>= n;
        count_ -= n;
        if (position() > data_.size() * 8)
            overrun_ = true;
    }

    std::uint32_t bits(int n)
    {
        if (n == 0)
            return 0;
        const std::uint32_t v = peek(n);
        skip(n);
        return v;
    }

    // Bits read so far.
    std::size_t position() const { return at_ * 8 - static_cast<std::size_t>(count_); }
    bool overrun() const { return overrun_; }

private:
    void refill(int n)
    {
        while (count_ < n) {
            if (at_ < data_.size())
                buffer_ |= std::uint64_t{data_[at_]} << count_;
            ++at_;
            count_ += 8;
        }
    }

    std::span<const std::uint8_t> data_;
    std::size_t at_ = 0;
    std::uint64_t buffer_ = 0;
    int count_ = 0;
    bool overrun_ = false;
};

// Writes bits least significant first.
class BitWriter {
public:
    explicit BitWriter(std::vector<std::uint8_t>& out) : out_(out) {}

    void put(std::uint32_t bits, int n)
    {
        buffer_ |= std::uint64_t{bits} << count_;
        count_ += n;
        while (count_ >= 8) {
            out_.push_back(static_cast<std::uint8_t>(buffer_));
            buffer_ >>= 8;
            count_ -= 8;
        }
    }

    int pending() const { return count_; }

    // Writes the bits waiting in a last byte, `fill` above them.
    void finish(std::uint32_t fill)
    {
        if (count_ > 0)
            put(fill, 8 - count_);
    }

private:
    std::vector<std::uint8_t>& out_;
    std::uint64_t buffer_ = 0;
    int count_ = 0;
};

inline std::uint32_t reverse_bits(std::uint32_t v, int n)
{
    std::uint32_t r = 0;
    for (int i = 0; i < n; ++i, v >>= 1)
        r = r << 1 | (v & 1);
    return r;
}

// The canonical codes of `n` code lengths, bit reversed for least significant
// first writing; false when the lengths are more than a code can hold.
inline bool canonical_codes(const std::uint8_t* lengths, int n, std::uint16_t* codes)
{
    std::array<std::uint16_t, 16> count{}, next{};
    for (int i = 0; i < n; ++i)
        ++count[lengths[i]];
    count[0] = 0;
    int left = 1;
    for (std::size_t l = 1; l < 16; ++l) {
        left = (left << 1) - count[l];
        if (left < 0)
            return false;
    }
    std::uint32_t code = 0;
    for (std::size_t l = 1; l < 16; ++l) {
        code = (code + count[l - 1]) << 1;
        next[l] = static_cast<std::uint16_t>(code);
    }
    for (int i = 0; i < n; ++i)
        if (lengths[i] != 0)
            codes[i] = static_cast<std::uint16_t>(reverse_bits(next[lengths[i]]++, lengths[i]));
    return true;
}

// Decodes a canonical Huffman code: the codes of up to 9 bits by a table of
// the next 9 bits, the longer ones bit by bit.
class Decoder {
public:
    bool build(const std::uint8_t* lengths, int n)
    {
        std::array<std::uint16_t, 320> codes{};
        if (!canonical_codes(lengths, n, codes.data()))
            return false;
        fast_.fill(0);
        count_.fill(0);
        for (int i = 0; i < n; ++i)
            ++count_[lengths[i]];
        count_[0] = 0;
        std::array<std::uint16_t, 16> offset{};
        for (std::size_t l = 1; l < 16; ++l)
            offset[l] = static_cast<std::uint16_t>(offset[l - 1] + count_[l - 1]);
        for (int i = 0; i < n; ++i) {
            const std::size_t l = lengths[i];
            if (l == 0)
                continue;
            sorted_[offset[l]++] = static_cast<std::uint16_t>(i);
            if (l <= kFastBits)
                for (std::uint32_t r = codes[static_cast<std::size_t>(i)]; r < (1u << kFastBits); r += 1u << l)
                    fast_[r] = static_cast<std::uint16_t>(l << 9 | static_cast<std::size_t>(i));
        }
        return true;
    }

    // The next symbol, or -1 for bits that are no code.
    int decode(BitReader& r) const
    {
        const std::uint16_t e = fast_[r.peek(kFastBits)];
        if (e != 0) {
            r.skip(e >> 9);
            return e & 511;
        }
        int code = 0, first = 0, index = 0;
        for (std::size_t l = 1; l < 16; ++l) {
            code |= static_cast<int>(r.bits(1));
            const int c = count_[l];
            if (code - first < c)
                return sorted_[static_cast<std::size_t>(index + code - first)];
            index += c;
            first = (first + c) << 1;
            code <<= 1;
        }
        return -1;
    }

private:
    static constexpr int kFastBits = 9;
    std::array<std::uint16_t, 1 << kFastBits> fast_{};
    std::array<std::uint16_t, 16> count_{};
    std::array<std::uint16_t, 320> sorted_{};
};

// The fixed code's lengths: literal and length codes, then distance codes.
inline void fixed_lengths(std::array<std::uint8_t, kLiteralCodes + kDistanceCodes>& lengths)
{
    for (int i = 0; i < kLiteralCodes; ++i)
        lengths[static_cast<std::size_t>(i)] = i < 144 ? 8 : i < 256 ? 9 : i < 280 ? 7 : 8;
    for (int i = 0; i < kDistanceCodes; ++i)
        lengths[static_cast<std::size_t>(kLiteralCodes + i)] = 5;
}

// The fixed literal and length code has 288 symbols (286 and 287 unused);
// their codes, and those of 30 and 31 for distances, set the others'.
inline constexpr std::array<std::uint8_t, 288> kFixedLiteralLengths = [] {
    std::array<std::uint8_t, 288> l{};
    for (std::size_t i = 0; i < 288; ++i)
        l[i] = i < 144 ? 8 : i < 256 ? 9 : i < 280 ? 7 : 8;
    return l;
}();

// Parses the deflate stream at the start of `data` into `stream` and its
// decompressed bytes into `raw`; false for a stream that is damaged or that
// uses what no encoder writes (symbols 286, 287, distance codes 30, 31, the
// length 258 by code 284).
inline bool parse(std::span<const std::uint8_t> data, Stream& stream, std::vector<std::uint8_t>& raw, std::size_t max_raw)
{
    BitReader r(data);
    stream = Stream{};
    raw.clear();
    for (bool last = false; !last;) {
        Block b;
        last = r.bits(1) != 0;
        b.type = static_cast<std::uint8_t>(r.bits(2));
        if (b.type == 0) {
            const int pad = static_cast<int>((8 - r.position() % 8) % 8);
            b.pad = static_cast<std::uint8_t>(r.bits(pad));
            const std::uint32_t length = r.bits(16), check = r.bits(16);
            if ((length ^ 0xFFFF) != check || raw.size() + length > max_raw)
                return false;
            for (std::uint32_t i = 0; i < length; ++i) {
                raw.push_back(static_cast<std::uint8_t>(r.bits(8)));
                stream.tokens.push_back({});  // a stored byte counts as a literal
            }
            b.size = length;
        } else if (b.type == 1 || b.type == 2) {
            if (b.type == 1)
                fixed_lengths(b.lengths);
            else {
                b.literals = static_cast<std::uint16_t>(r.bits(5) + 257);
                b.distances = static_cast<std::uint16_t>(r.bits(5) + 1);
                b.code_length_codes = static_cast<std::uint8_t>(r.bits(4) + 4);
                if (b.literals > kLiteralCodes || b.distances > kDistanceCodes)
                    return false;
                for (int i = 0; i < b.code_length_codes; ++i)
                    b.code_length_lengths[kCodeLengthOrder[static_cast<std::size_t>(i)]] = static_cast<std::uint8_t>(r.bits(3));
                Decoder lengths_code;
                if (!lengths_code.build(b.code_length_lengths.data(), kCodeLengthCodes))
                    return false;
                std::array<std::uint8_t, kLiteralCodes + kDistanceCodes> l{};
                const int total = b.literals + b.distances;
                for (int i = 0; i < total;) {
                    const int s = lengths_code.decode(r);
                    if (s < 0 || r.overrun())
                        return false;
                    int extra = 0;
                    if (s < 16) {
                        l[static_cast<std::size_t>(i++)] = static_cast<std::uint8_t>(s);
                    } else {
                        int repeat = 0;
                        std::uint8_t value = 0;
                        if (s == 16) {
                            if (i == 0)
                                return false;
                            value = l[static_cast<std::size_t>(i - 1)];
                            extra = static_cast<int>(r.bits(2));
                            repeat = 3 + extra;
                        } else if (s == 17) {
                            extra = static_cast<int>(r.bits(3));
                            repeat = 3 + extra;
                        } else {
                            extra = static_cast<int>(r.bits(7));
                            repeat = 11 + extra;
                        }
                        if (i + repeat > total)
                            return false;
                        for (; repeat > 0; --repeat)
                            l[static_cast<std::size_t>(i++)] = value;
                    }
                    b.runs.push_back(static_cast<std::uint16_t>(s | extra << 5));
                }
                std::copy(l.begin(), l.begin() + b.literals, b.lengths.begin());
                std::copy(l.begin() + b.literals, l.begin() + total, b.lengths.begin() + kLiteralCodes);
                if (b.lengths[kEndOfBlock] == 0)
                    return false;
            }
            Decoder literal, distance;
            std::array<std::uint8_t, 32> fixed_distances;
            fixed_distances.fill(5);
            if (b.type == 1 ? !literal.build(kFixedLiteralLengths.data(), 288) || !distance.build(fixed_distances.data(), 32)
                            : !literal.build(b.lengths.data(), kLiteralCodes) || !distance.build(b.lengths.data() + kLiteralCodes, kDistanceCodes))
                return false;
            for (;;) {
                const int s = literal.decode(r);
                if (s < 0 || r.overrun())
                    return false;
                if (s < 256) {
                    if (raw.size() >= max_raw)
                        return false;
                    raw.push_back(static_cast<std::uint8_t>(s));
                    stream.tokens.push_back({});
                    ++b.size;
                    continue;
                }
                if (s == kEndOfBlock)
                    break;
                if (s >= kLiteralCodes)
                    return false;
                const auto code = static_cast<std::size_t>(s - 257);
                const std::uint32_t length = kLengthBase[code] + r.bits(kLengthExtra[code]);
                if (code == 27 && length == 258)
                    return false;  // 258 by code 284
                const int ds = distance.decode(r);
                if (ds < 0 || ds >= kDistanceCodes)
                    return false;
                const auto dc = static_cast<std::size_t>(ds);
                const std::uint32_t d = kDistanceBase[dc] + r.bits(kDistanceExtra[dc]);
                if (d > raw.size() || raw.size() + length > max_raw)
                    return false;
                for (std::uint32_t i = 0; i < length; ++i)
                    raw.push_back(raw[raw.size() - d]);
                stream.tokens.push_back({static_cast<std::uint16_t>(length), static_cast<std::uint16_t>(d)});
                ++b.size;
            }
        } else {
            return false;
        }
        if (r.overrun())
            return false;
        stream.blocks.push_back(std::move(b));
    }
    const int tail = static_cast<int>((8 - r.position() % 8) % 8);
    stream.tail = static_cast<std::uint8_t>(r.bits(tail));
    stream.size = r.position() / 8;
    return !r.overrun();
}

// Writes `stream`, whose decompressed bytes are `raw`, after the bytes in
// `out`; false when its code lengths make no code.
inline bool write(const Stream& stream, std::span<const std::uint8_t> raw, std::vector<std::uint8_t>& out)
{
    BitWriter w(out);
    std::size_t t = 0, at = 0;
    for (std::size_t bi = 0; bi < stream.blocks.size(); ++bi) {
        const Block& b = stream.blocks[bi];
        w.put(bi + 1 == stream.blocks.size() ? 1 : 0, 1);
        w.put(b.type, 2);
        if (b.type == 0) {
            w.put(b.pad, (8 - w.pending()) % 8);
            w.put(b.size, 16);
            w.put(b.size ^ 0xFFFF, 16);
            for (std::uint32_t i = 0; i < b.size; ++i)
                w.put(raw[at++], 8);
            t += b.size;
            continue;
        }
        if (b.type == 2) {
            w.put(b.literals - 257u, 5);
            w.put(b.distances - 1u, 5);
            w.put(b.code_length_codes - 4u, 4);
            for (int i = 0; i < b.code_length_codes; ++i)
                w.put(b.code_length_lengths[kCodeLengthOrder[static_cast<std::size_t>(i)]], 3);
            std::array<std::uint16_t, kCodeLengthCodes> cl_codes{};
            if (!canonical_codes(b.code_length_lengths.data(), kCodeLengthCodes, cl_codes.data()))
                return false;
            for (const std::uint16_t run : b.runs) {
                const int s = run & 31, extra = run >> 5;
                if (b.code_length_lengths[static_cast<std::size_t>(s)] == 0)
                    return false;
                w.put(cl_codes[static_cast<std::size_t>(s)], b.code_length_lengths[static_cast<std::size_t>(s)]);
                if (s >= 16)
                    w.put(static_cast<std::uint32_t>(extra), s == 16 ? 2 : s == 17 ? 3 : 7);
            }
        }
        std::array<std::uint16_t, kLiteralCodes + kDistanceCodes> codes{};
        if (b.type == 1) {
            std::array<std::uint16_t, 288> fixed_codes{};
            canonical_codes(kFixedLiteralLengths.data(), 288, fixed_codes.data());
            std::copy(fixed_codes.begin(), fixed_codes.begin() + kLiteralCodes, codes.begin());
            for (int i = 0; i < kDistanceCodes; ++i)
                codes[static_cast<std::size_t>(kLiteralCodes + i)] = static_cast<std::uint16_t>(reverse_bits(static_cast<std::uint32_t>(i), 5));
        } else if (!canonical_codes(b.lengths.data(), kLiteralCodes, codes.data()) ||
                   !canonical_codes(b.lengths.data() + kLiteralCodes, kDistanceCodes, codes.data() + kLiteralCodes)) {
            return false;
        }
        const auto put_symbol = [&](int s) {
            const auto u = static_cast<std::size_t>(s);
            if (b.lengths[u] == 0)
                return false;
            w.put(codes[u], b.lengths[u]);
            return true;
        };
        for (std::uint32_t i = 0; i < b.size; ++i, ++t) {
            const Token& k = stream.tokens[t];
            if (k.length == 0) {
                if (!put_symbol(raw[at]))
                    return false;
                ++at;
                continue;
            }
            const std::size_t lc = kLengthCode[k.length - 3u];
            if (!put_symbol(257 + static_cast<int>(lc)))
                return false;
            w.put(k.length - kLengthBase[lc], kLengthExtra[lc]);
            const auto dc = static_cast<std::size_t>(distance_code(k.distance));
            if (!put_symbol(kLiteralCodes + static_cast<int>(dc)))
                return false;
            w.put(k.distance - kDistanceBase[dc], kDistanceExtra[dc]);
            at += k.length;
        }
        if (!put_symbol(kEndOfBlock))
            return false;
    }
    w.finish(stream.tail);
    return true;
}

// zlib's Huffman tree construction (trees.c): from symbol counts, the code
// lengths it gives, limited to `max_length`, with the same order among equal
// counts; also the bits of the block with these lengths (`bits`, with extra
// bits) and with the fixed code (`fixed_bits`, when `fixed` is given). Returns
// the highest symbol with a code.
inline int build_tree(const std::uint32_t* counts, int elements, int max_length, const std::uint8_t* extra, int extra_base,
                      const std::uint8_t* fixed, std::uint8_t* lengths, std::uint64_t& bits, std::uint64_t& fixed_bits)
{
    constexpr int kHeapSize = 2 * kLiteralCodes + 1;
    std::array<std::uint32_t, kHeapSize> freq{};
    std::array<std::uint16_t, kHeapSize> dad{}, len{};
    std::array<std::uint8_t, kHeapSize> depth{};
    std::array<int, kHeapSize> heap{};
    std::array<int, 16> bl_count{};
    int heap_len = 0, heap_max = kHeapSize, max_code = -1;
    for (int n = 0; n < elements; ++n) {
        freq[static_cast<std::size_t>(n)] = counts[n];
        if (counts[n] != 0) {
            heap[static_cast<std::size_t>(++heap_len)] = max_code = n;
            depth[static_cast<std::size_t>(n)] = 0;
        }
        lengths[n] = 0;
    }
    while (heap_len < 2) {
        const int node = heap[static_cast<std::size_t>(++heap_len)] = max_code < 2 ? ++max_code : 0;
        freq[static_cast<std::size_t>(node)] = 1;
        depth[static_cast<std::size_t>(node)] = 0;
        // zlib takes the forced symbol out of both sums.
        bits -= 1;
        if (fixed != nullptr)
            fixed_bits -= fixed[node];
    }
    const auto smaller = [&](int n, int m) {
        const auto un = static_cast<std::size_t>(n), um = static_cast<std::size_t>(m);
        return freq[un] < freq[um] || (freq[un] == freq[um] && depth[un] <= depth[um]);
    };
    const auto down = [&](int k) {
        const int v = heap[static_cast<std::size_t>(k)];
        int j = k << 1;
        while (j <= heap_len) {
            if (j < heap_len && smaller(heap[static_cast<std::size_t>(j + 1)], heap[static_cast<std::size_t>(j)]))
                ++j;
            if (smaller(v, heap[static_cast<std::size_t>(j)]))
                break;
            heap[static_cast<std::size_t>(k)] = heap[static_cast<std::size_t>(j)];
            k = j;
            j <<= 1;
        }
        heap[static_cast<std::size_t>(k)] = v;
    };
    for (int n = heap_len / 2; n >= 1; --n)
        down(n);
    int node = elements;
    do {
        const int n = heap[1];
        heap[1] = heap[static_cast<std::size_t>(heap_len--)];
        down(1);
        const int m = heap[1];
        heap[static_cast<std::size_t>(--heap_max)] = n;
        heap[static_cast<std::size_t>(--heap_max)] = m;
        const auto un = static_cast<std::size_t>(n), um = static_cast<std::size_t>(m), unode = static_cast<std::size_t>(node);
        freq[unode] = freq[un] + freq[um];
        depth[unode] = static_cast<std::uint8_t>(std::max(depth[un], depth[um]) + 1);
        dad[un] = dad[um] = static_cast<std::uint16_t>(node);
        heap[1] = node++;
        down(1);
    } while (heap_len >= 2);
    heap[static_cast<std::size_t>(--heap_max)] = heap[1];
    // gen_bitlen: depths from the root down, limited to max_length.
    int overflow = 0;
    len[static_cast<std::size_t>(heap[static_cast<std::size_t>(heap_max)])] = 0;
    int h = heap_max + 1;
    for (; h < kHeapSize; ++h) {
        const int n = heap[static_cast<std::size_t>(h)];
        const auto un = static_cast<std::size_t>(n);
        int b = len[dad[un]] + 1;
        if (b > max_length) {
            b = max_length;
            ++overflow;
        }
        len[un] = static_cast<std::uint16_t>(b);
        if (n > max_code)
            continue;
        ++bl_count[static_cast<std::size_t>(b)];
        const int xbits = n >= extra_base ? extra[n - extra_base] : 0;
        bits += std::uint64_t{freq[un]} * static_cast<std::uint64_t>(b + xbits);
        if (fixed != nullptr)
            fixed_bits += std::uint64_t{freq[un]} * static_cast<std::uint64_t>(fixed[n] + xbits);
    }
    if (overflow != 0) {
        do {
            int b = max_length - 1;
            while (bl_count[static_cast<std::size_t>(b)] == 0)
                --b;
            --bl_count[static_cast<std::size_t>(b)];
            bl_count[static_cast<std::size_t>(b + 1)] += 2;
            --bl_count[static_cast<std::size_t>(max_length)];
            overflow -= 2;
        } while (overflow > 0);
        h = kHeapSize;
        for (int b = max_length; b != 0; --b) {
            int n = bl_count[static_cast<std::size_t>(b)];
            while (n != 0) {
                const int m = heap[static_cast<std::size_t>(--h)];
                if (m > max_code)
                    continue;
                const auto um = static_cast<std::size_t>(m);
                if (len[um] != b) {
                    bits += (static_cast<std::uint64_t>(b) - len[um]) * freq[um];
                    len[um] = static_cast<std::uint16_t>(b);
                }
                --n;
            }
        }
    }
    for (int n = 0; n <= max_code; ++n)
        lengths[n] = static_cast<std::uint8_t>(len[static_cast<std::size_t>(n)]);
    return max_code;
}

// zlib's run length coding of code lengths (scan_tree and send_tree) for
// lengths[0..=max_code]: appends the symbols to `runs` (as Block::runs) and
// counts them in `counts`.
inline void length_runs(const std::uint8_t* lengths, int max_code, std::vector<std::uint16_t>& runs, std::uint32_t* counts)
{
    int prevlen = -1, nextlen = lengths[0], count = 0, max_count = 7, min_count = 4;
    if (nextlen == 0) {
        max_count = 138;
        min_count = 3;
    }
    const auto emit = [&](int symbol, int extra) {
        runs.push_back(static_cast<std::uint16_t>(symbol | extra << 5));
        ++counts[symbol];
    };
    for (int n = 0; n <= max_code; ++n) {
        const int curlen = nextlen;
        nextlen = n + 1 <= max_code ? lengths[n + 1] : 0xFFFF;
        if (++count < max_count && curlen == nextlen)
            continue;
        if (count < min_count) {
            for (; count > 0; --count)
                emit(curlen, 0);
        } else if (curlen != 0) {
            if (curlen != prevlen) {
                emit(curlen, 0);
                --count;
            }
            emit(16, count - 3);
        } else if (count <= 10) {
            emit(17, count - 3);
        } else {
            emit(18, count - 11);
        }
        count = 0;
        prevlen = curlen;
        if (nextlen == 0) {
            max_count = 138;
            min_count = 3;
        } else if (curlen == nextlen) {
            max_count = 6;
            min_count = 3;
        } else {
            max_count = 7;
            min_count = 4;
        }
    }
}

// What zlib writes for a block of these tokens: the type (0 stored, 1 fixed,
// 2 own codes) and, for its own codes, the header.
inline void zlib_block(std::span<const Token> tokens, std::span<const std::uint8_t> raw, std::size_t at, Block& b)
{
    std::array<std::uint32_t, kLiteralCodes> literal_counts{};
    std::array<std::uint32_t, kDistanceCodes> distance_counts{};
    std::uint64_t stored = 0;
    for (const Token& k : tokens) {
        if (k.length == 0) {
            ++literal_counts[raw[at++]];
            ++stored;
            continue;
        }
        ++literal_counts[257 + kLengthCode[k.length - 3u]];
        ++distance_counts[static_cast<std::size_t>(distance_code(k.distance))];
        at += k.length;
        stored += k.length;
    }
    literal_counts[kEndOfBlock] = 1;
    std::array<std::uint8_t, kLiteralCodes + kDistanceCodes> fixed{};
    fixed_lengths(fixed);
    std::uint64_t bits = 0, fixed_bits = 0;
    const int lmax = build_tree(literal_counts.data(), kLiteralCodes, 15, kLengthExtra.data(), 257, fixed.data(), b.lengths.data(), bits, fixed_bits);
    const int dmax = build_tree(distance_counts.data(), kDistanceCodes, 15, kDistanceExtra.data(), 0, fixed.data() + kLiteralCodes,
                                b.lengths.data() + kLiteralCodes, bits, fixed_bits);
    b.literals = static_cast<std::uint16_t>(lmax + 1);
    b.distances = static_cast<std::uint16_t>(dmax + 1);
    std::array<std::uint32_t, kCodeLengthCodes> cl_counts{};
    b.runs.clear();
    length_runs(b.lengths.data(), lmax, b.runs, cl_counts.data());
    length_runs(b.lengths.data() + kLiteralCodes, dmax, b.runs, cl_counts.data());
    constexpr std::array<std::uint8_t, kCodeLengthCodes> cl_extra = {0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 2, 3, 7};
    std::uint64_t unused_fixed = 0;
    build_tree(cl_counts.data(), kCodeLengthCodes, 7, cl_extra.data(), 0, nullptr, b.code_length_lengths.data(), bits, unused_fixed);
    int max_index = kCodeLengthCodes - 1;
    for (; max_index >= 3; --max_index)
        if (b.code_length_lengths[kCodeLengthOrder[static_cast<std::size_t>(max_index)]] != 0)
            break;
    b.code_length_codes = static_cast<std::uint8_t>(max_index + 1);
    bits += 3 * (static_cast<std::uint64_t>(max_index) + 1) + 5 + 5 + 4;
    const std::uint64_t own = (bits + 3 + 7) >> 3, fixed_bytes = (fixed_bits + 3 + 7) >> 3;
    const std::uint64_t best = std::min(own, fixed_bytes);
    if (stored + 4 <= best)
        b.type = 0;
    else
        b.type = fixed_bytes == best ? 1 : 2;
}

// zlib's level parameters: good length, lazy length (the longest match
// inserted whole, for the fast levels), nice length, chain length.
struct Level {
    std::uint16_t good, lazy, nice, chain;
    bool lazy_search;
};
inline constexpr std::array<Level, 10> kLevels = {{{0, 0, 0, 0, false},
                                                   {4, 4, 8, 4, false},
                                                   {4, 5, 16, 8, false},
                                                   {4, 6, 32, 32, false},
                                                   {4, 4, 16, 16, true},
                                                   {8, 16, 32, 32, true},
                                                   {8, 16, 128, 128, true},
                                                   {8, 32, 128, 256, true},
                                                   {32, 128, 258, 1024, true},
                                                   {32, 258, 258, 4096, true}}};

enum Strategy : std::uint8_t { kDefault = 0, kFiltered = 1, kHuffmanOnly = 2, kRunLength = 3 };

struct Replay {
    std::uint8_t level = 6, memory = 8, window = 15, strategy = kDefault;
};

// zlib's encoder replayed along a stream's tokens: predict() gives the token
// zlib would write at the current position, advance() moves past the token
// the stream has there, whatever it is, keeping zlib's state as if zlib had
// written it.
class ZlibReplay {
public:
    ZlibReplay(std::span<const std::uint8_t> raw, Replay r)
        : raw_(raw), r_(r), level_(kLevels[r.level]), hash_bits_(r.memory + 7), shift_((hash_bits_ + 2) / 3),
          mask_((1u << hash_bits_) - 1), wsize_(std::size_t{1} << r.window), wmask_(wsize_ - 1), max_dist_(wsize_ - 262),
          head_(std::size_t{1} << hash_bits_, 0), prev_(wsize_, 0)
    {
    }

    std::size_t position() const { return at_; }

    // Whether a replay with these parameters can start in the middle of a
    // stream (start_at): one that searches lazily, which keeps every position
    // in its chains and nothing else after a match.
    static bool starts_anywhere(Replay r)
    {
        return kLevels[r.level].lazy_search && (r.strategy == kDefault || r.strategy == kFiltered);
    }

    // Moves a new replay to `position`, as zlib stands after a match that
    // ends there: the window before it in the chains, no match pending.
    void start_at(std::size_t position)
    {
        at_ = position;
        const std::size_t n = raw_.size();
        for (std::size_t p = position > wsize_ ? position - wsize_ : 0; p < position && n - p >= kMinMatch; ++p)
            insert(p);
    }

    Token predict()
    {
        if (predicted_)
            return prediction_;
        predicted_ = true;
        prediction_ = Token{};
        const std::size_t n = raw_.size();
        if (r_.strategy == kHuffmanOnly || r_.level == 0)
            return prediction_;
        if (r_.strategy == kRunLength) {
            if (at_ > 0 && n - at_ >= kMinMatch) {
                const std::uint8_t c = raw_[at_ - 1];
                std::uint32_t run = 0;
                while (run < kMaxMatch && at_ + run < n && raw_[at_ + run] == c)
                    ++run;
                if (run >= kMinMatch)
                    prediction_ = {static_cast<std::uint16_t>(run), 1};
            }
            return prediction_;
        }
        if (!level_.lazy_search) {
            std::size_t head = 0;
            if (n - at_ >= kMinMatch)
                head = insert(at_);
            std::uint32_t length = 2;
            if (head != 0 && at_ - head <= max_dist_)
                length = longest(at_, head, 2);
            if (length >= kMinMatch)
                prediction_ = {static_cast<std::uint16_t>(length), static_cast<std::uint16_t>(at_ - match_start_)};
            return prediction_;
        }
        // Lazy: the token at `at_` is decided at at_ + 1.
        if (!available_) {
            step(at_);
            available_ = true;
            if (at_ + 1 >= n)
                return prediction_;  // the last byte: a literal
        }
        step(at_ + 1);
        if (prev_length_ >= kMinMatch && match_length_ <= prev_length_)
            prediction_ = {static_cast<std::uint16_t>(prev_length_), static_cast<std::uint16_t>(at_ - prev_match_)};
        return prediction_;
    }

    void advance(const Token& actual)
    {
        predict();
        predicted_ = false;
        const std::size_t n = raw_.size();
        if (r_.strategy == kHuffmanOnly || r_.strategy == kRunLength || r_.level == 0) {
            at_ += actual.length != 0 ? actual.length : 1;
            return;
        }
        if (!level_.lazy_search) {
            if (actual.length != 0) {
                if (actual.length <= level_.lazy && n - at_ - actual.length >= kMinMatch)
                    for (std::size_t p = at_ + 1; p < at_ + actual.length; ++p)
                        insert(p);
                at_ += actual.length;
            } else {
                at_ += 1;
            }
            return;
        }
        if (actual.length != 0) {
            // As zlib after writing a match at at_: at_ + 1 is in the chains
            // already, the rest of the match goes in.
            const std::size_t max_insert = n >= kMinMatch ? n - kMinMatch : 0;
            for (std::size_t p = at_ + 2; p < at_ + actual.length; ++p)
                if (p <= max_insert)
                    insert(p);
            at_ += actual.length;
            available_ = false;
            match_length_ = 2;
            return;
        }
        // A literal at at_: the match found at at_ + 1 carries on, unless
        // zlib would have written the match before, so that its search
        // there found no match of its own.
        if (prediction_.length != 0 && !found_)
            match_length_ = 2;
        at_ += 1;
        if (at_ >= n)
            available_ = false;
    }

    // Calls f(distance, length) for the earlier positions in the chain of
    // the current position, newest first, up to 32 KiB back and `hops` of
    // them; stops when f returns false.
    template <class F>
    void chain(std::size_t hops, F&& f) const
    {
        const std::size_t q = at_, n = raw_.size();
        if (n - q < kMinMatch)
            return;
        std::size_t cur = head_[hash(q)];
        for (int skip = 0; cur >= q && skip < 4 && cur != 0; ++skip)
            cur = prev_[cur & wmask_];
        const std::size_t limit = q > 32768 ? q - 32768 : 0;
        for (; cur > limit && cur < q && hops > 0; --hops, cur = prev_[cur & wmask_]) {
            const std::uint32_t length = match_length(cur, q);
            if (!f(static_cast<std::uint32_t>(q - cur), length))
                return;
        }
    }

    // Before predict(), the hash chains must hold the positions up to the
    // current one; predict() itself takes care of that.
    void prepare() { predict(); }

private:
    std::uint32_t hash(std::size_t p) const
    {
        return ((static_cast<std::uint32_t>(raw_[p]) << (2 * shift_)) ^ (static_cast<std::uint32_t>(raw_[p + 1]) << shift_) ^ raw_[p + 2]) &
               mask_;
    }

    std::size_t insert(std::size_t p)
    {
        const std::uint32_t h = hash(p);
        const std::size_t old = head_[h];
        prev_[p & wmask_] = static_cast<std::uint32_t>(old);
        head_[h] = static_cast<std::uint32_t>(p);
        return old;
    }

    std::uint32_t match_length(std::size_t from, std::size_t at) const
    {
        const std::size_t limit = std::min<std::size_t>(kMaxMatch, raw_.size() - at);
        const std::uint8_t* a = raw_.data() + from;
        const std::uint8_t* b = raw_.data() + at;
        std::size_t l = 0;
        // Eight bytes at a time; `from` is before `at`, so both reads stay
        // inside the data.
        for (; l + 8 <= limit; l += 8) {
            std::uint64_t x = 0, y = 0;
            std::memcpy(&x, a + l, 8);
            std::memcpy(&y, b + l, 8);
            if (x != y)
                return static_cast<std::uint32_t>(
                    l + static_cast<std::size_t>(std::endian::native == std::endian::little ? std::countr_zero(x ^ y) : std::countl_zero(x ^ y)) / 8);
        }
        while (l < limit && a[l] == b[l])
            ++l;
        return static_cast<std::uint32_t>(l);
    }

    // zlib's longest_match, comparisons stopping at the end of the data.
    std::uint32_t longest(std::size_t strstart, std::size_t cur, std::uint32_t best)
    {
        std::uint32_t chain = level_.chain;
        const auto lookahead = static_cast<std::uint32_t>(raw_.size() - strstart);
        std::uint32_t nice = std::min<std::uint32_t>(level_.nice, lookahead);
        const std::size_t limit = strstart > max_dist_ ? strstart - max_dist_ : 0;
        if (best >= level_.good)
            chain >>= 2;
        const std::uint8_t* scan = raw_.data() + strstart;
        do {
            const std::uint8_t* m = raw_.data() + cur;
            if (best >= lookahead || m[best] != scan[best] || m[best - 1] != scan[best - 1] || m[0] != scan[0] || m[1] != scan[1])
                continue;
            const std::uint32_t length = match_length(cur, strstart);
            if (length > best) {
                match_start_ = cur;
                best = length;
                if (length >= nice)
                    break;
            }
        } while ((cur = prev_[cur & wmask_]) > limit && --chain != 0);
        return std::min(best, lookahead);
    }

    // zlib's deflate_slow at position p: the match there, the one before
    // becoming the previous.
    void step(std::size_t p)
    {
        std::size_t head = 0;
        if (raw_.size() - p >= kMinMatch)
            head = insert(p);
        prev_length_ = match_length_;
        prev_match_ = match_start_;
        match_length_ = 2;
        found_ = false;
        if (head != 0 && prev_length_ < level_.lazy && p - head <= max_dist_) {
            const std::size_t before = match_start_;
            match_length_ = longest(p, head, prev_length_);
            found_ = match_start_ != before || match_length_ > prev_length_;
            if (match_length_ <= 5 && (r_.strategy == kFiltered || (match_length_ == kMinMatch && p - match_start_ > 4096)))
                match_length_ = 2;
        }
    }

    std::span<const std::uint8_t> raw_;
    Replay r_;
    Level level_;
    int hash_bits_, shift_;
    std::uint32_t mask_;
    std::size_t wsize_, wmask_, max_dist_;
    std::vector<std::uint32_t> head_, prev_;
    std::size_t at_ = 0, match_start_ = 0, prev_match_ = 0;
    std::uint32_t match_length_ = 2, prev_length_ = 2;
    bool available_ = false, predicted_ = false, found_ = false;
    Token prediction_;
};

inline constexpr std::size_t kMaxHops = 8192;  // chain positions a distance's rank counts

// The adaptive models of the code: bits in slots of one table.
class Models {
public:
    Models() : bits_(kSize, kLimit) {}

    template <class Coder>
    int bit(Coder& c, std::size_t slot, int bit)
    {
        const int b = c.bit(bit, std::clamp(bits_.p(slot), 1, kProbabilityOne - 1));
        bits_.update(slot, b);
        return b;
    }

    // A number of `n` bits through a binary tree of 2^n slots at `base`.
    template <class Coder>
    std::uint32_t tree(Coder& c, std::size_t base, int n, std::uint32_t v)
    {
        std::size_t node = 1;
        for (int i = n - 1; i >= 0; --i)
            node = node << 1 | static_cast<std::size_t>(bit(c, base + node, static_cast<int>((v >> i) & 1)));
        return static_cast<std::uint32_t>(node - (std::size_t{1} << n));
    }

    // A number from 1 to 2^31 - 1: its width in unary, then its bits below
    // the leading one; kNumber slots at `base`.
    template <class Coder>
    std::uint32_t number(Coder& c, std::size_t base, std::uint32_t v)
    {
        const int width = Coder::kEncodes ? std::bit_width(v) : 0;
        int w = 1;
        while (w < 31 && bit(c, base + static_cast<std::size_t>(w), width > w))
            ++w;
        std::uint32_t value = 1;
        for (int i = w - 2; i >= 0; --i)
            value = value << 1 |
                    static_cast<std::uint32_t>(bit(c, base + 32 + static_cast<std::size_t>(w) * 32 + static_cast<std::size_t>(i), static_cast<int>((v >> i) & 1)));
        return value;
    }

    static constexpr std::size_t kNumber = 32 + 32 * 32;
    static constexpr std::size_t kHit = 0;                                  // 4 predicted kinds x 2 last outcomes
    static constexpr std::size_t kType = kHit + 8;                          // 4
    static constexpr std::size_t kSameLength = kType + 4;                   // 4
    static constexpr std::size_t kLength = kSameLength + 4;                 // 4 trees of 256
    static constexpr std::size_t kEscape = kLength + 4 * 256;               // 4
    static constexpr std::size_t kRank = kEscape + 4;                       // 4 numbers
    static constexpr std::size_t kDistance = kRank + 4 * kNumber;           // a number
    static constexpr std::size_t kBlockCount = kDistance + kNumber;         // a number
    static constexpr std::size_t kBlockType = kBlockCount + kNumber;        // 3 trees of 4
    static constexpr std::size_t kPad = kBlockType + 12;                    // a tree of 128
    static constexpr std::size_t kTail = kPad + 128;                        // a tree of 128
    static constexpr std::size_t kSameSize = kTail + 128;                   // 2
    static constexpr std::size_t kSize_ = kSameSize + 2;                    // a number
    static constexpr std::size_t kStoredSize = kSize_ + kNumber;            // a number
    static constexpr std::size_t kSameLengths = kStoredSize + kNumber;      // 1
    static constexpr std::size_t kLengths = kSameLengths + 1;               // 16 trees of 16
    static constexpr std::size_t kSameHeader = kLengths + 16 * 16;          // 1
    static constexpr std::size_t kCounts = kSameHeader + 1;                 // trees of 32, 32, 16
    static constexpr std::size_t kCodeLengthLengths = kCounts + 80;         // 19 trees of 8
    static constexpr std::size_t kRunCount = kCodeLengthLengths + 19 * 8;   // a number
    static constexpr std::size_t kRunSymbol = kRunCount + kNumber;          // a tree of 32
    static constexpr std::size_t kRunExtra = kRunSymbol + 32;               // 3 trees of 128
    static constexpr std::size_t kSize = kRunExtra + 3 * 128;

private:
    static constexpr std::uint32_t kLimit = 255;
    Counters bits_;
};

inline std::size_t length_bucket(std::uint32_t length)
{
    return length == 0 ? 0 : length < 6 ? 1 : length < 16 ? 2 : 3;
}

// Codes `count` tokens against the replay: encoding, those of `tokens` from
// `first`; decoding, appended to `tokens` (with `to_end`, as many as cover
// the data up to `end`). `at` follows the data; false when a decoded token
// does not fit before `end`.
template <class Coder>
bool code_tokens(Coder& c, Models& m, ZlibReplay& replay, std::size_t end, std::vector<Token>& tokens, std::size_t first, std::size_t count,
                 std::size_t& at, bool to_end = false)
{
    constexpr bool kEncodes = Coder::kEncodes;
    int last_hit = 1;
    for (std::size_t i = 0; !kEncodes && to_end ? at < end : i < count; ++i) {
        const Token predicted = replay.predict();
        const Token actual = kEncodes ? tokens[first + i] : Token{};
        const std::size_t pb = length_bucket(predicted.length);
        Token t = predicted;
        const int hit = m.bit(c, Models::kHit + pb * 2 + static_cast<std::size_t>(last_hit), kEncodes ? actual == predicted : 0);
        if (!hit) {
            t = Token{};
            if (m.bit(c, Models::kType + pb, kEncodes ? actual.length != 0 : 0)) {
                std::uint32_t length = predicted.length;
                if (predicted.length == 0 || !m.bit(c, Models::kSameLength + pb, kEncodes ? actual.length == predicted.length : 0))
                    length = 3 + m.tree(c, Models::kLength + pb * 256, 8, kEncodes ? actual.length - 3u : 0);
                if (length > kMaxMatch || length > end - at)
                    return false;
                t.length = static_cast<std::uint16_t>(length);
                // The distance: its rank among the chain's positions that
                // match at least as long, or the distance itself.
                std::uint32_t rank = 0;
                if (kEncodes) {
                    std::uint32_t r = 1;
                    replay.chain(kMaxHops, [&](std::uint32_t d, std::uint32_t l) {
                        if (l < length)
                            return true;
                        if (d == actual.distance) {
                            rank = r;
                            return false;
                        }
                        ++r;
                        return true;
                    });
                }
                const std::size_t lb = length_bucket(length);
                if (!m.bit(c, Models::kEscape + lb, kEncodes ? rank == 0 : 0)) {
                    rank = m.number(c, Models::kRank + lb * Models::kNumber, rank);
                    std::uint32_t r = 1, distance = 0;
                    replay.chain(kMaxHops, [&](std::uint32_t d, std::uint32_t l) {
                        if (l < length)
                            return true;
                        if (r++ == rank) {
                            distance = d;
                            return false;
                        }
                        return true;
                    });
                    t.distance = static_cast<std::uint16_t>(distance);
                } else {
                    const std::uint32_t d = m.number(c, Models::kDistance, kEncodes ? actual.distance : 1);
                    t.distance = static_cast<std::uint16_t>(std::min<std::uint32_t>(d, 32769));
                }
                if (t.distance == 0 || t.distance > 32768 || t.distance > at)
                    return false;
            }
        }
        if (t.length == 0 && at >= end)
            return false;
        if (!kEncodes)
            tokens.push_back(t);
        last_hit = hit;
        at += t.length != 0 ? t.length : 1;
        replay.advance(t);
    }
    return true;
}

// The header zlib writes for a block's code lengths `lengths`.
inline void zlib_header(Block& b)
{
    int lmax = kLiteralCodes - 1, dmax = kDistanceCodes - 1;
    while (lmax > 0 && b.lengths[static_cast<std::size_t>(lmax)] == 0)
        --lmax;
    while (dmax > 0 && b.lengths[static_cast<std::size_t>(kLiteralCodes + dmax)] == 0)
        --dmax;
    b.literals = static_cast<std::uint16_t>(std::max(lmax + 1, 257));
    b.distances = static_cast<std::uint16_t>(dmax + 1);
    std::array<std::uint32_t, kCodeLengthCodes> counts{};
    b.runs.clear();
    length_runs(b.lengths.data(), b.literals - 1, b.runs, counts.data());
    length_runs(b.lengths.data() + kLiteralCodes, b.distances - 1, b.runs, counts.data());
    constexpr std::array<std::uint8_t, kCodeLengthCodes> extra = {0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 2, 3, 7};
    std::uint64_t bits = 0, unused = 0;
    build_tree(counts.data(), kCodeLengthCodes, 7, extra.data(), 0, nullptr, b.code_length_lengths.data(), bits, unused);
    int max_index = kCodeLengthCodes - 1;
    for (; max_index >= 3; --max_index)
        if (b.code_length_lengths[kCodeLengthOrder[static_cast<std::size_t>(max_index)]] != 0)
            break;
    b.code_length_codes = static_cast<std::uint8_t>(max_index + 1);
}

// Codes a block's own code lengths, against those zlib builds for its
// tokens (`zlib`), then its header, against the header zlib writes for them.
template <class Coder>
bool code_header(Coder& c, Models& m, Block& b, const Block& zlib)
{
    constexpr bool kEncodes = Coder::kEncodes;
    if (m.bit(c, Models::kSameLengths, kEncodes ? b.lengths == zlib.lengths : 0))
        b.lengths = zlib.lengths;
    else
        for (std::size_t i = 0; i < b.lengths.size(); ++i)
            b.lengths[i] = static_cast<std::uint8_t>(m.tree(c, Models::kLengths + zlib.lengths[i] * 16u, 4, kEncodes ? b.lengths[i] : 0));
    Block expected;
    expected.lengths = b.lengths;
    zlib_header(expected);
    const bool same = kEncodes && b.literals == expected.literals && b.distances == expected.distances &&
                      b.code_length_codes == expected.code_length_codes && b.code_length_lengths == expected.code_length_lengths &&
                      b.runs == expected.runs;
    if (m.bit(c, Models::kSameHeader, same)) {
        b.literals = expected.literals;
        b.distances = expected.distances;
        b.code_length_codes = expected.code_length_codes;
        b.code_length_lengths = expected.code_length_lengths;
        b.runs = expected.runs;
        return true;
    }
    b.literals = static_cast<std::uint16_t>(257 + m.tree(c, Models::kCounts, 5, kEncodes ? b.literals - 257u : 0));
    b.distances = static_cast<std::uint16_t>(1 + m.tree(c, Models::kCounts + 32, 5, kEncodes ? b.distances - 1u : 0));
    b.code_length_codes = static_cast<std::uint8_t>(4 + m.tree(c, Models::kCounts + 64, 4, kEncodes ? b.code_length_codes - 4u : 0));
    if (b.literals > kLiteralCodes || b.distances > kDistanceCodes)
        return false;
    for (std::size_t i = 0; i < kCodeLengthCodes; ++i) {
        const std::size_t symbol = kCodeLengthOrder[i];
        b.code_length_lengths[symbol] = i < b.code_length_codes
                                            ? static_cast<std::uint8_t>(m.tree(c, Models::kCodeLengthLengths + i * 8, 3,
                                                                               kEncodes ? b.code_length_lengths[symbol] : 0))
                                            : 0;
    }
    const std::size_t total = std::size_t{b.literals} + b.distances;
    const std::size_t count = m.number(c, Models::kRunCount, kEncodes ? static_cast<std::uint32_t>(b.runs.size() + 1) : 1) - 1;
    if (count > total)
        return false;
    if (!kEncodes)
        b.runs.assign(count, 0);
    std::array<std::uint8_t, kLiteralCodes + kDistanceCodes> l{};
    std::size_t filled = 0;
    for (std::uint16_t& run : b.runs) {
        const auto s = static_cast<int>(m.tree(c, Models::kRunSymbol, 5, kEncodes ? run & 31u : 0));
        if (s > 18)
            return false;
        int extra = 0, repeat = 1;
        auto value = static_cast<std::uint8_t>(s);
        if (s >= 16) {
            extra = static_cast<int>(m.tree(c, Models::kRunExtra + static_cast<std::size_t>(s - 16) * 128, s == 16 ? 2 : s == 17 ? 3 : 7,
                                            kEncodes ? static_cast<std::uint32_t>(run >> 5) : 0));
            repeat = (s == 18 ? 11 : 3) + extra;
            if (s == 16 && filled == 0)
                return false;
            value = s == 16 ? l[filled - 1] : 0;
        }
        if (filled + static_cast<std::size_t>(repeat) > total)
            return false;
        for (; repeat > 0; --repeat)
            l[filled++] = value;
        run = static_cast<std::uint16_t>(s | extra << 5);
    }
    if (filled != total)
        return false;
    // The runs must give the lengths coded above.
    std::array<std::uint8_t, kLiteralCodes + kDistanceCodes> given{};
    std::copy(l.begin(), l.begin() + b.literals, given.begin());
    std::copy(l.begin() + b.literals, l.begin() + static_cast<std::ptrdiff_t>(total), given.begin() + kLiteralCodes);
    return given == b.lengths;
}

// Codes the blocks of a stream that decompress into the bytes of `raw` from
// `begin` to `end` (a whole stream, or one piece of it), given all of `raw`:
// the number of blocks; per block its type, its size (a stored block's
// always, another's when it is not the last of them, against the size
// before), its tokens and, for a block with codes of its own, its code
// lengths and header; with `tail`, then the bits after the stream's last
// block. `stream` holds these blocks and their tokens only; decoding fills
// it. False when the code does not fit.
template <class Coder>
bool code_blocks(Coder& c, Replay r, std::span<const std::uint8_t> raw, std::size_t begin, std::size_t end, bool tail, Stream& stream)
{
    constexpr bool kEncodes = Coder::kEncodes;
    Models m;
    ZlibReplay replay(raw, r);
    if (begin != 0)
        replay.start_at(begin);
    const std::size_t count = m.number(c, Models::kBlockCount, kEncodes ? static_cast<std::uint32_t>(stream.blocks.size()) : 1);
    if (!kEncodes) {
        if (count > end - begin + 1)
            return false;
        stream.blocks.assign(count, Block{});
        stream.tokens.clear();
    }
    std::size_t at = begin, token = 0;
    std::uint32_t previous_size = (std::uint32_t{1} << (r.memory + 6)) - 1;  // zlib's block
    std::uint8_t previous_type = 2;
    for (std::size_t bi = 0; bi < count; ++bi) {
        Block& b = stream.blocks[bi];
        const bool last = bi + 1 == count;
        b.type = static_cast<std::uint8_t>(m.tree(c, Models::kBlockType + previous_type * 4u, 2, kEncodes ? b.type : 0));
        if (b.type == 3)
            return false;
        previous_type = b.type;
        if (b.type == 0) {
            b.pad = static_cast<std::uint8_t>(m.tree(c, Models::kPad, 7, kEncodes ? b.pad : 0));
            b.size = m.number(c, Models::kStoredSize, kEncodes ? b.size + 1 : 1) - 1;
            if (b.size > 65535 || b.size > end - at)
                return false;
            // The replay goes along the stored bytes as along literals.
            for (std::uint32_t i = 0; i < b.size; ++i) {
                replay.advance(Token{});
                if (!kEncodes)
                    stream.tokens.push_back(Token{});
            }
            at += b.size;
            token += b.size;
            continue;
        }
        if (!last) {
            if (m.bit(c, Models::kSameSize + (b.type == 1 ? 1u : 0u), kEncodes ? b.size == previous_size : 0))
                b.size = previous_size;
            else
                b.size = m.number(c, Models::kSize_, kEncodes ? b.size + 1 : 1) - 1;
            previous_size = b.size;
        }
        const std::size_t start = at, first = token;
        if (!code_tokens(c, m, replay, end, stream.tokens, first, b.size, at, last))
            return false;
        if (!kEncodes)
            b.size = static_cast<std::uint32_t>(stream.tokens.size() - first);
        token += b.size;
        if (b.type == 2) {
            Block zlib;
            zlib_block(std::span<const Token>(stream.tokens).subspan(first, b.size), raw, start, zlib);
            if (!code_header(c, m, b, zlib))
                return false;
        } else {
            fixed_lengths(b.lengths);
        }
    }
    if (tail)
        stream.tail = static_cast<std::uint8_t>(m.tree(c, Models::kTail, 7, kEncodes ? stream.tail : 0));
    return at == end;
}

// Codes a whole stream in one code.
template <class Coder>
bool code_stream(Coder& c, Replay r, std::span<const std::uint8_t> raw, Stream& stream)
{
    return code_blocks(c, r, raw, 0, raw.size(), true, stream);
}

// Decompressed bytes in a piece, about; a stream of less than two pieces is
// coded whole.
inline constexpr std::size_t kPieceBytes = std::size_t{1} << 19;
// In the first byte of a code: the stream is coded in pieces.
inline constexpr std::uint8_t kInPieces = 0x40;

// One piece of a stream: its blocks and tokens, and where its decompressed
// bytes begin.
struct Piece {
    Stream stream;
    std::size_t begin = 0;
};

// Cuts `stream` into pieces for a code with replay `r`: at the first block
// boundary kPieceBytes or more after the cut before, as long as half a piece
// or more is left. One piece (the stream itself is not copied then: the
// result is empty) when the replay cannot start in the middle or the stream
// is short.
inline std::vector<Piece> cut_in_pieces(const Stream& stream, std::size_t raw_size, Replay r)
{
    std::vector<Piece> pieces;
    if (!ZlibReplay::starts_anywhere(r) || raw_size < 2 * kPieceBytes)
        return pieces;
    std::vector<std::size_t> blocks{0}, tokens{0}, begins{0};
    std::size_t at = 0, token = 0;
    for (std::size_t bi = 0; bi < stream.blocks.size(); ++bi) {
        if (at - begins.back() >= kPieceBytes && raw_size - at >= kPieceBytes / 2) {
            blocks.push_back(bi);
            tokens.push_back(token);
            begins.push_back(at);
        }
        const Block& b = stream.blocks[bi];
        if (b.type == 0)
            at += b.size;
        else
            for (std::uint32_t i = 0; i < b.size; ++i)
                at += std::max<std::size_t>(stream.tokens[token + i].length, 1);
        token += b.size;
    }
    if (blocks.size() < 2)
        return pieces;
    pieces.resize(blocks.size());
    for (std::size_t i = 0; i < pieces.size(); ++i) {
        const bool last = i + 1 == pieces.size();
        const std::size_t block_end = last ? stream.blocks.size() : blocks[i + 1], token_end = last ? stream.tokens.size() : tokens[i + 1];
        pieces[i].begin = begins[i];
        pieces[i].stream.blocks.assign(stream.blocks.begin() + static_cast<std::ptrdiff_t>(blocks[i]),
                                       stream.blocks.begin() + static_cast<std::ptrdiff_t>(block_end));
        pieces[i].stream.tokens.assign(stream.tokens.begin() + static_cast<std::ptrdiff_t>(tokens[i]),
                                       stream.tokens.begin() + static_cast<std::ptrdiff_t>(token_end));
    }
    pieces.back().stream.tail = stream.tail;
    return pieces;
}

// How many of the first tokens of `stream`, at most `limit`, decompress into
// at most `max_bytes` bytes (at least one token).
inline std::size_t tokens_within(const Stream& stream, std::size_t limit, std::size_t max_bytes)
{
    std::size_t n = 0, bytes = 0;
    for (; n < std::min(limit, stream.tokens.size()); ++n) {
        bytes += std::max<std::size_t>(stream.tokens[n].length, 1);
        if (bytes > max_bytes && n > 0)
            break;
    }
    return n;
}

// The cost in bytes of the first `limit` tokens of `stream` with replay `r`.
inline std::size_t replay_cost(const Stream& stream, std::span<const std::uint8_t> raw, Replay r, std::size_t limit)
{
    RangeEncoder coder;
    Models m;
    ZlibReplay replay(raw, r);
    std::size_t at = 0;
    std::vector<Token> tokens(stream.tokens.begin(), stream.tokens.begin() + static_cast<std::ptrdiff_t>(std::min(limit, stream.tokens.size())));
    (void)code_tokens(coder, m, replay, raw.size(), tokens, 0, tokens.size(), at);
    return coder.finish().size();
}

// The replays tried, those the zlib header's level hint names first.
inline std::vector<Replay> replays(std::uint8_t window, int hint)
{
    std::vector<Replay> out;
    constexpr std::array<std::array<int, 9>, 4> kOrder = {{{1, 2, 3, 4, 5, 6, 7, 8, 9}, {2, 3, 4, 5, 6, 1, 7, 8, 9}, {6, 5, 7, 4, 8, 9, 3, 2, 1}, {9, 8, 7, 6, 5, 4, 3, 2, 1}}};
    for (const int level : kOrder[static_cast<std::size_t>(std::clamp(hint, 0, 3))])
        for (const std::uint8_t memory : {std::uint8_t{8}, std::uint8_t{9}}) {
            out.push_back({static_cast<std::uint8_t>(level), memory, window, kDefault});
            if (level >= 4)
                out.push_back({static_cast<std::uint8_t>(level), memory, window, kFiltered});
        }
    out.push_back({1, 8, window, kRunLength});
    out.push_back({1, 8, window, kHuffmanOnly});
    return out;
}

}  // namespace deflate_detail

// The replay a code of encode_deflate names.
inline deflate_detail::Replay deflate_replay(std::span<const std::uint8_t> code)
{
    deflate_detail::Replay r;
    r.level = code[0] & 15;
    r.strategy = static_cast<std::uint8_t>((code[0] >> 4) & 3);
    r.memory = code[1] & 15;
    r.window = static_cast<std::uint8_t>(code[1] >> 4);
    return r;
}

// Writes the deflate stream of a code of encode_deflate after the bytes in
// `out`, given its decompressed bytes; false when the code does not fit them.
inline bool decode_deflate(std::span<const std::uint8_t> code, std::span<const std::uint8_t> raw, std::vector<std::uint8_t>& out)
{
    using namespace deflate_detail;
    if (code.size() < 2 || (code[0] & 0x80) != 0)
        return false;
    const Replay r = deflate_replay(code);
    if (r.level < 1 || r.level > 9 || r.memory < 1 || r.memory > 9 || r.window < 8 || r.window > 15)
        return false;
    Stream stream;
    if ((code[0] & kInPieces) == 0) {
        RangeDecoder coder(code.subspan(2));
        if (!code_stream(coder, r, raw, stream) || coder.overrun() != 0)
            return false;
        return write(stream, raw, out);
    }
    // The pieces: where each begins in the decompressed bytes, the sizes of
    // their codes (the last takes the rest), the codes.
    if (!ZlibReplay::starts_anywhere(r))
        return false;
    std::size_t at = 2;
    std::uint64_t count = 0;
    if (!read_varint(code, at, count) || count < 2 || count > raw.size() || count > code.size())
        return false;
    std::vector<Piece> pieces(static_cast<std::size_t>(count));
    for (std::size_t i = 1; i < pieces.size(); ++i) {
        std::uint64_t step = 0;
        if (!read_varint(code, at, step) || step == 0 || step > raw.size() - pieces[i - 1].begin)
            return false;
        pieces[i].begin = pieces[i - 1].begin + static_cast<std::size_t>(step);
    }
    std::vector<std::uint64_t> sizes(pieces.size() - 1);
    for (std::uint64_t& size : sizes)
        if (!read_varint(code, at, size) || size > code.size())
            return false;
    std::vector<std::span<const std::uint8_t>> codes;
    for (const std::uint64_t size : sizes) {
        if (size > code.size() - at)
            return false;
        codes.push_back(code.subspan(at, static_cast<std::size_t>(size)));
        at += static_cast<std::size_t>(size);
    }
    codes.push_back(code.subspan(at));
    std::atomic<bool> good{true};
    sensor_detail::for_each_band(pieces.size(), [&](std::size_t i) {
        const bool last = i + 1 == pieces.size();
        RangeDecoder coder(codes[i]);
        if (!code_blocks(coder, r, raw, pieces[i].begin, last ? raw.size() : pieces[i + 1].begin, last, pieces[i].stream) || coder.overrun() != 0)
            good = false;
    });
    if (!good)
        return false;
    stream.tail = pieces.back().stream.tail;
    for (Piece& piece : pieces) {
        stream.tokens.insert(stream.tokens.end(), piece.stream.tokens.begin(), piece.stream.tokens.end());
        std::move(piece.stream.blocks.begin(), piece.stream.blocks.end(), std::back_inserter(stream.blocks));
        piece.stream = Stream{};
    }
    return write(stream, raw, out);
}

// The code of the deflate stream at the start of `data`, made with zlib's
// window of 2^`window` bytes (8 to 15) and level hint `hint` (0 to 3, from a
// zlib header); its decompressed bytes go to `raw` (at most `max_raw`), the
// bytes it takes to `size`. Empty when it is not a stream this coder takes
// or writes back exactly. The code: a byte with the replay's level (4 bits)
// and strategy (2 bits) and whether the stream is in pieces (kInPieces), a
// byte with its hash size and window, then the range code; or, in pieces: a
// varint with their number, for every piece after the first a varint with
// the decompressed bytes of the piece before, for every piece but the last
// a varint with the size of its range code, then the range codes.
// The replays in `first` with this window are tried before the others (those
// that other streams of the same document took, say): the one whose code of
// the first tokens is smallest, when that code is small, is taken without
// trying the others, unless its code of the whole stream is large.
inline std::vector<std::uint8_t> encode_deflate(std::span<const std::uint8_t> data, std::uint8_t window, int hint, std::vector<std::uint8_t>& raw,
                                                std::size_t& size, std::size_t max_raw, std::span<const deflate_detail::Replay> first = {})
{
    using namespace deflate_detail;
    Stream stream;
    if (window < 8 || window > 15 || !parse(data, stream, raw, max_raw))
        return {};
    std::vector<std::uint8_t> again;
    if (!write(stream, raw, again) || again.size() != stream.size || !std::equal(again.begin(), again.end(), data.begin()))
        return {};
    // The code of the whole stream with replay `r`; empty when the stream
    // does not fit it.
    const auto code_with = [&](const Replay& r) {
        std::vector<std::uint8_t> code;
        std::vector<Piece> pieces = cut_in_pieces(stream, raw.size(), r);
        if (pieces.empty()) {
            RangeEncoder coder;
            if (!code_stream(coder, r, raw, stream))
                return code;
            code = {static_cast<std::uint8_t>(r.level | r.strategy << 4), static_cast<std::uint8_t>(r.memory | r.window << 4)};
            const std::vector<std::uint8_t> body = coder.finish();
            code.insert(code.end(), body.begin(), body.end());
            return code;
        }
        std::vector<std::vector<std::uint8_t>> codes(pieces.size());
        std::atomic<bool> good{true};
        sensor_detail::for_each_band(pieces.size(), [&](std::size_t i) {
            const bool last = i + 1 == pieces.size();
            RangeEncoder coder;
            if (!code_blocks(coder, r, raw, pieces[i].begin, last ? raw.size() : pieces[i + 1].begin, last, pieces[i].stream))
                good = false;
            codes[i] = coder.finish();
        });
        if (!good)
            return code;
        code = {static_cast<std::uint8_t>(r.level | r.strategy << 4 | kInPieces), static_cast<std::uint8_t>(r.memory | r.window << 4)};
        write_varint(code, pieces.size());
        for (std::size_t i = 1; i < pieces.size(); ++i)
            write_varint(code, pieces[i].begin - pieces[i - 1].begin);
        for (std::size_t i = 0; i + 1 < pieces.size(); ++i)
            write_varint(code, codes[i].size());
        for (const std::vector<std::uint8_t>& piece : codes)
            code.insert(code.end(), piece.begin(), piece.end());
        return code;
    };
    // The trials take up to 8,192 tokens (65,536 for the longer ones), but
    // no more than decompress into 32 KiB (128 KiB), so that data that packs
    // very well does not make them as long as the stream.
    const std::size_t short_trial = tokens_within(stream, std::size_t{1} << 13, std::size_t{1} << 15);
    const std::size_t long_trial = tokens_within(stream, std::size_t{1} << 16, std::size_t{1} << 17);
    std::vector<std::uint8_t> out;
    // Of the replays in `first`, the one whose code of the first tokens is
    // smallest, if that code is small. A replay that predicts the first
    // tokens may not predict the rest: when the code of the whole stream is
    // not small either, the search below runs too, and the smaller code is
    // kept.
    std::optional<Replay> chosen;
    std::size_t chosen_cost = 16 + short_trial / 256 + 1;  // above a small code
    for (const Replay& r : first) {
        if (r.window != window)
            continue;
        const std::size_t cost = replay_cost(stream, raw, r, short_trial);
        if (cost < chosen_cost) {
            chosen = r;
            chosen_cost = cost;
        }
    }
    if (chosen)
        out = code_with(*chosen);
    if (out.empty() || out.size() > 18 + stream.tokens.size() / 256) {
        // The replay whose code of the first tokens is smallest: every
        // replay on a few tokens, in the order of the level hint (one whose
        // code is small is taken at once), the three best on more.
        const std::size_t small = 16 + short_trial / 256;
        std::vector<std::pair<std::size_t, Replay>> tried;
        for (const Replay& r : replays(window, hint)) {
            const std::size_t cost = replay_cost(stream, raw, r, short_trial);
            tried.push_back({cost, r});
            if (cost <= small)
                break;
        }
        std::stable_sort(tried.begin(), tried.end(), [](const auto& a, const auto& b) { return a.first < b.first; });
        Replay best = tried[0].second;
        if (tried[0].first > small && long_trial > short_trial) {
            std::size_t best_cost = SIZE_MAX;
            for (std::size_t i = 0; i < std::min<std::size_t>(3, tried.size()); ++i) {
                const std::size_t cost = replay_cost(stream, raw, tried[i].second, long_trial);
                if (cost < best_cost) {
                    best_cost = cost;
                    best = tried[i].second;
                }
            }
        }
        std::vector<std::uint8_t> searched = code_with(best);
        if (out.empty() || (!searched.empty() && searched.size() < out.size()))
            out = std::move(searched);
    }
    if (out.empty())
        return {};
    // The code must give the stream back.
    again.clear();
    if (!decode_deflate(out, raw, again) || again.size() != stream.size || !std::equal(again.begin(), again.end(), data.begin()))
        return {};
    size = stream.size;
    return out;
}

}  // namespace flz::detail
