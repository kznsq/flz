// Nikon's compressed NEF data (compression 34713), lossless and lossy: the
// difference of each sample from its prediction is coded with a Huffman code
// for its size, then its bits.
//
// The data is one stream of bits, the most significant first in each byte,
// with no byte stuffing; the rows of `width` samples follow each other. The
// first two samples of a row are predicted from the first two of the row two
// rows above (for the first two rows, from the four starting predictions the
// file gives in its maker notes, row parity first), the others from the sample
// two to the left. One of six fixed code tables, chosen by the bits per sample
// and the kind of compression, gives each size its code; the lossy kinds may
// change to a second table from a given row on (the split).
//
// A code's symbol holds the size `len` in its low four bits and a shift `shl`
// in its high ones; len - shl bits follow. With those bits as b, the
// difference is b * 2^shl + 2^shl / 2 (b alone when shl is 0); when its bit
// len - 1 is clear, 2^len is taken off it (2^len - 1 when shl is 0). A size of
// 0 has no bits and a difference of 0. The predicted values may go below 0 in
// the lossy kinds, and are held as they are; what the samples mean is a curve
// the maker notes give, which coding does not need.
#pragma once

#include <algorithm>
#include <array>
#include <bit>
#include <cstdint>
#include <span>
#include <vector>

#include "bit_run.hpp"
#include "jpeg_coding.hpp"

namespace flz::detail {

struct NikonParams {
    std::uint32_t table = 0;  // 0 to 5, see kNikonTables
    std::uint64_t split = 0;  // the row from which table + 1 is used; 0 for none
    std::array<std::int32_t, 4> start{};  // starting predictions: row parity 0 columns 0 and 1, then parity 1
};

namespace nikon_detail {

// Counts of codes by length (16) and their symbols, as Nikon's format has
// them: 12-bit lossy, 12-bit lossy after the split, 12-bit lossless, then the
// same three for 14 bits.
struct Table {
    std::array<std::uint8_t, 16> counts;
    std::array<std::uint8_t, 16> symbols;
    std::size_t symbol_count;
};

inline constexpr std::array<Table, 6> kNikonTables = {{
    {{0, 1, 5, 1, 1, 1, 1, 1, 1, 2, 0, 0, 0, 0, 0, 0}, {5, 4, 3, 6, 2, 7, 1, 0, 8, 9, 11, 10, 12}, 13},
    {{0, 1, 5, 1, 1, 1, 1, 1, 1, 2, 0, 0, 0, 0, 0, 0}, {0x39, 0x5a, 0x38, 0x27, 0x16, 5, 4, 3, 2, 1, 0, 11, 12, 12}, 14},
    {{0, 1, 4, 2, 3, 1, 2, 0, 0, 0, 0, 0, 0, 0, 0, 0}, {5, 4, 6, 3, 7, 2, 8, 1, 9, 0, 10, 11, 12}, 13},
    {{0, 1, 4, 3, 1, 1, 1, 1, 1, 2, 0, 0, 0, 0, 0, 0}, {5, 6, 4, 7, 8, 3, 9, 2, 1, 0, 10, 11, 12, 13, 14}, 15},
    {{0, 1, 5, 1, 1, 1, 1, 1, 1, 1, 2, 0, 0, 0, 0, 0}, {8, 0x5c, 0x4b, 0x3a, 0x29, 7, 6, 5, 4, 3, 2, 1, 0, 13, 14}, 15},
    {{0, 1, 4, 2, 2, 3, 1, 2, 0, 0, 0, 0, 0, 0, 0, 0}, {7, 6, 8, 5, 9, 4, 10, 3, 11, 12, 2, 0, 1, 13, 14}, 15},
}};

// A table for decoding, and per size the symbol written for it (0 for none:
// symbol 0, of size 0, is written as itself).
struct Coder {
    jpeg_detail::HuffmanTable huffman;
    std::array<std::uint8_t, 16> symbol_of{};
    std::array<bool, 16> has{};
};

inline bool make_coder(std::uint32_t table, Coder& c)
{
    const Table& t = kNikonTables[table];
    std::array<std::uint8_t, 256> symbols{};
    std::copy(t.symbols.begin(), t.symbols.begin() + static_cast<std::ptrdiff_t>(t.symbol_count), symbols.begin());
    if (!jpeg_detail::build_table(c.huffman, t.counts.data(), symbols.data(), jpeg_detail::Repeats::kFirstCode))
        return false;
    for (std::size_t i = 0; i < t.symbol_count; ++i) {
        const std::uint8_t s = t.symbols[i];
        if (!c.has[s & 15]) {
            c.has[s & 15] = true;
            c.symbol_of[s & 15] = s;
        }
    }
    return true;
}

// A stream of bits, the most significant first in each byte; past the end
// it reads 0 bits and notes the overrun.
class BitReader {
public:
    explicit BitReader(std::span<const std::uint8_t> data) : data_(data) {}

    std::uint32_t peek16()
    {
        fill();
        return static_cast<std::uint32_t>(buffer_ >> 48);
    }

    void skip(int n)
    {
        buffer_ <<= n;
        count_ -= n;
        if (count_ < 0)
            overrun_ = true;
    }

    std::uint32_t bits(int n)
    {
        if (n == 0)
            return 0;
        fill();
        const auto v = static_cast<std::uint32_t>(buffer_ >> (64 - n));
        skip(n);
        return v;
    }

    // Whether more bits were read than the data holds.
    bool overrun() const { return overrun_ || at_ * 8 - static_cast<std::size_t>(std::max(count_, 0)) > data_.size() * 8; }

    // Bytes taken by the bits read so far.
    std::size_t used() const { return at_ - static_cast<std::size_t>(std::max(count_, 0) / 8); }

private:
    void fill()
    {
        while (count_ <= 56) {
            const std::uint64_t b = at_ < data_.size() ? data_[at_] : 0;
            ++at_;
            buffer_ |= b << (56 - count_);
            count_ += 8;
        }
    }

    std::span<const std::uint8_t> data_;
    std::size_t at_ = 0;
    std::uint64_t buffer_ = 0;
    int count_ = 0;
    bool overrun_ = false;
};

inline int decode_symbol(BitReader& r, const jpeg_detail::HuffmanTable& t)
{
    const std::uint32_t next = r.peek16();
    const std::uint16_t e = t.lookup[next >> (16 - jpeg_detail::kLookupBits)];
    if (e != 0) {
        r.skip(e >> 8);
        return e & 255;
    }
    for (int len = jpeg_detail::kLookupBits + 1; len <= 16; ++len) {
        const auto code = static_cast<std::int32_t>(next >> (16 - len));
        if (code <= t.max_code[static_cast<std::size_t>(len)]) {
            r.skip(len);
            return t.symbols[static_cast<std::size_t>(t.first_index[static_cast<std::size_t>(len)] + code)];
        }
    }
    return -1;
}

// The difference a symbol and its bits stand for.
inline std::int32_t difference(int symbol, std::uint32_t b)
{
    const int len = symbol & 15, shl = symbol >> 4;
    if (len == 0)
        return 0;
    std::int32_t d = static_cast<std::int32_t>((((b << 1) + 1) << shl) >> 1);
    if ((d & (std::int32_t{1} << (len - 1))) == 0)
        d -= (std::int32_t{1} << len) - (shl == 0 ? 1 : 0);
    return d;
}

// Calls fn(row, i, prediction, value) for each sample i, row by row; fn sets
// the sample's value, which feeds the predictions after it, and returns false
// to stop.
template <class F>
bool walk(std::uint64_t width, std::uint64_t height, const NikonParams& p, F&& fn)
{
    std::array<std::int32_t, 4> start = p.start;
    for (std::uint64_t y = 0; y < height; ++y) {
        std::array<std::int32_t, 2> left{};
        const std::size_t parity = static_cast<std::size_t>(y & 1) * 2;
        for (std::uint64_t x = 0; x < width; ++x) {
            const std::size_t c = static_cast<std::size_t>(x & 1);
            const std::int32_t prediction = x < 2 ? start[parity + c] : left[c];
            std::int32_t value = 0;
            if (!fn(y, y * width + x, prediction, value))
                return false;
            left[c] = value;
            if (x < 2)
                start[parity + c] = value;
        }
    }
    return true;
}

}  // namespace nikon_detail

// Decodes `width` x `height` values from `data` into `out`; false when the
// codes do not make them, or the data runs out. `used` is set to the bytes the
// codes take.
inline bool decode_nikon(std::span<const std::uint8_t> data, std::uint64_t width, std::uint64_t height, const NikonParams& p,
                         std::vector<std::int32_t>& out, std::size_t& used)
{
    using namespace nikon_detail;
    if (p.table > 5 || (p.split != 0 && p.table % 3 == 2))
        return false;
    Coder coders[2];
    if (!make_coder(p.table, coders[0]) || (p.split != 0 && !make_coder(p.table + 1, coders[1])))
        return false;
    out.assign(static_cast<std::size_t>(width * height), 0);
    BitReader r(data);
    const bool ok = walk(width, height, p, [&](std::uint64_t y, std::uint64_t i, std::int32_t prediction, std::int32_t& value) {
        const Coder& c = coders[p.split != 0 && y >= p.split ? 1 : 0];
        const int symbol = decode_symbol(r, c.huffman);
        if (symbol < 0 || (symbol & 15) < (symbol >> 4))
            return false;
        value = prediction + difference(symbol, r.bits((symbol & 15) - (symbol >> 4)));
        out[static_cast<std::size_t>(i)] = value;
        return value > -(1 << 20) && value < (1 << 20);
    });
    used = r.used();
    return ok && !r.overrun();
}

// Appends the codes of `values` (width x height) to `out`, the whole bytes
// of them (the bits of a last byte the codes do not fill are left out, as the
// padding of that byte is the file's; with `pad`, they are written padded with
// 0 bits); false when a difference has no code in the tables.
// Codes rows y0 to y1 of the values into `run` (which is added to); row y0
// is even, and the rows above it are those the values hold.
inline bool encode_nikon_rows(const std::int32_t* values, std::uint64_t width, std::uint64_t y0, std::uint64_t y1, const NikonParams& p,
                              BitRun& run)
{
    using namespace nikon_detail;
    if (p.table > 5 || (p.split != 0 && p.table % 3 == 2) || y0 % 2 != 0 || (y0 != 0 && width < 2))
        return false;
    Coder coders[2];
    if (!make_coder(p.table, coders[0]) || (p.split != 0 && !make_coder(p.table + 1, coders[1])))
        return false;
    NikonParams here = p;
    if (y0 >= 2)
        for (std::size_t k = 0; k < 4; ++k)
            here.start[k] = values[(y0 - 2 + k / 2) * width + k % 2];
    std::uint64_t buffer = run.last;
    int count = run.count;
    PageVector<std::uint8_t>& out = run.bytes;
    out.reserve(out.size() + static_cast<std::size_t>((y1 - y0) * width * 2));
    const auto put = [&](std::uint32_t bits, int n) {
        buffer = buffer << n | bits;
        count += n;
        while (count >= 8) {
            count -= 8;
            out.push_back(static_cast<std::uint8_t>(buffer >> count));
        }
    };
    const std::int32_t* from = values + y0 * width;
    const bool ok = walk(width, y1 - y0, here, [&](std::uint64_t y, std::uint64_t i, std::int32_t prediction, std::int32_t& value) {
        const Coder& c = coders[p.split != 0 && y + y0 >= p.split ? 1 : 0];
        value = from[i];
        const std::int32_t d = value - prediction;
        const int len = d == 0 ? 0 : std::bit_width(static_cast<std::uint32_t>(d < 0 ? -d : d));
        if (len > 15 || !c.has[static_cast<std::size_t>(len)])
            return false;
        const int symbol = c.symbol_of[static_cast<std::size_t>(len)], shl = symbol >> 4;
        // The bits whose difference is d, if any.
        const std::int32_t v = d >= 0 ? d : d + (std::int32_t{1} << len) - (shl == 0 ? 1 : 0);
        const auto b = static_cast<std::uint32_t>(v) >> shl;
        if (difference(symbol, b) != d)
            return false;
        put(c.huffman.code[static_cast<std::size_t>(symbol)], c.huffman.length[static_cast<std::size_t>(symbol)]);
        if (len - shl > 0)
            put(b & ((std::uint32_t{1} << (len - shl)) - 1), len - shl);
        return true;
    });
    run.last = static_cast<std::uint32_t>(buffer & ((std::uint64_t{1} << count) - 1));
    run.count = count;
    return ok;
}

inline bool encode_nikon(const std::int32_t* values, std::uint64_t width, std::uint64_t height, const NikonParams& p,
                         std::vector<std::uint8_t>& out, bool pad = false)
{
    BitRun run;
    const bool ok = encode_nikon_rows(values, width, 0, height, p, run);
    if (pad && run.count > 0)
        run.bytes.push_back(static_cast<std::uint8_t>(run.last << (8 - run.count)));
    out.insert(out.end(), run.bytes.begin(), run.bytes.end());
    return ok;
}

}  // namespace flz::detail
