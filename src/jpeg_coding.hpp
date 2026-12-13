// Lossless coding of JPEG images through their coefficients: the Huffman
// codes of the image are decoded into the quantised DCT coefficients of its
// 8x8 blocks, the coefficients are coded by a model of their own, and on
// decoding the Huffman codes are written again, byte for byte.
//
// Images taken: sequential DCT with Huffman codes (baseline or extended,
// markers C0 and C1), 8-bit samples, 1 to 4 components with sampling factors
// of 1 to 4 and at most 10 blocks per MCU, every component in one scan, with
// or without restart markers. Previews in raw files and the photographs of
// cameras and phones are of this kind. Progressive images (marker C2) are
// taken too, as described below with their coder; arithmetic coded, lossless
// and 12-bit images are not.
//
// A region of this coder runs from the first marker after the start of image
// marker and the application segments (APPn, COM) that follow it, up to and
// including the end of image marker. Its marker segments up to and including
// the start of scan are kept in the code as they are; the entropy-coded data
// after them must be exactly what this coder writes from the coefficients:
// codes in the order of the standard (ZRL only before a non-zero coefficient,
// EOB after the last one unless it is the 63rd), each restart interval and
// the scan padded with 1 bits, restart markers numbered from D0, and the end
// of image marker straight after the scan or after one restart marker of any
// number (some encoders write one after the last MCU). The encoder checks
// this by writing the data again and comparing.
//
// The coefficients are coded block by block, component by component, every
// component's blocks row by row, through the range coder of model.hpp. Most
// decisions are binary ones whose probability a gated linear mixer makes from
// the predictions of two to three adaptive contexts. Per block:
//   * the count of its non-zero inner coefficients (neither frequency 0),
//     keyed by the counts of the blocks above and to the left;
//   * its inner coefficients in zigzag order until all the non-zero ones are
//     coded: whether the coefficient is zero, then its bit width in unary,
//     the bits below the leading one and its sign. The contexts: the position,
//     the count of non-zero ones still to come, the size of the same
//     coefficient in the neighbouring blocks (above, left, above left, above
//     right) and of the coefficients above and to the left of it in the
//     block;
//   * its first row and its first column, predicted from the block above
//     (left): the block's pixels at the boundary should continue the
//     neighbour's last two rows (columns) with their gradient, which, with
//     the inner coefficients known, gives each coefficient of the row
//     (column). Each coefficient is coded as above, keyed by the size and the
//     sign of its prediction and the size of the neighbours' coefficient;
//   * its DC coefficient, as the difference from a prediction made the same
//     way: each row and column at the boundaries with the blocks above and to
//     the left gives an estimate, their mean is the prediction and their
//     spread keys the statistics.
// The image is cut into bands of whole MCU rows coded independently, so both
// directions run on several threads; the bands depend only on the size of the
// image, so the code does not depend on the number of threads.
//
// Code: a varint with the size of the kept marker segments, those segments,
// a byte with the restart marker after the last MCU (0 for none, 1 to 8 for
// D0 to D7), a varint with the number of bands, a varint per band with the
// size of its range code, then the range codes in band order. A progressive
// image's code (see encode_progressive) keeps the marker segments of all its
// scans and has the bands of the same model.
#pragma once

#include <algorithm>
#include <array>
#include <atomic>
#include <bit>
#include <condition_variable>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <future>
#include <mutex>
#include <new>
#include <span>
#include <thread>
#include <vector>

#include "code_filter.hpp"
#include "model.hpp"
#include "sensor_coding.hpp"

namespace flz::detail {

namespace jpeg_detail {

// Position in the block (row by row) of each zigzag position.
inline constexpr std::array<std::uint8_t, 64> kZigzag = {
    0,  1,  8,  16, 9,  2,  3,  10, 17, 24, 32, 25, 18, 11, 4,  5,  12, 19, 26, 33, 40, 48,
    41, 34, 27, 20, 13, 6,  7,  14, 21, 28, 35, 42, 49, 56, 57, 50, 43, 36, 29, 22, 15, 23,
    30, 37, 44, 51, 58, 59, 52, 45, 38, 31, 39, 46, 53, 60, 61, 54, 47, 55, 62, 63};

inline constexpr int kLookupBits = 9;
inline constexpr std::size_t kMaxComponents = 4;
inline constexpr std::uint32_t kMaxBlocksPerMcu = 10;
inline constexpr std::uint64_t kBandBlocks = std::uint64_t{1} << 16;  // blocks per band, at least
inline constexpr int kMaxDc = 1 << 13;                                // largest DC coefficient taken
inline constexpr std::uint8_t kRestart0 = 0xD0, kEndOfImage = 0xD9;

struct HuffmanTable {
    bool present = false;
    std::array<std::uint16_t, 256> code{};
    std::array<std::uint8_t, 256> length{};                // of each symbol's code; 0: no code
    std::array<std::uint16_t, 1 << kLookupBits> lookup{};  // length << 8 | symbol by the next bits; 0: a longer code
    std::array<std::int32_t, 17> max_code{};               // largest code of each length, -1 for none
    std::array<std::int32_t, 17> first_index{};            // index in `symbols` of code 0 of each length
    std::array<std::uint8_t, 256> symbols{};
};

// What build_table does with a symbol that has more than one code: refuses
// the table, or writes the symbol with its first (shortest) or last code.
enum class Repeats { kRefused, kFirstCode, kLastCode };

// The canonical codes of 16 counts of codes by length and their symbols;
// false when they do not fit their lengths, or when a symbol repeats and
// `repeats` refuses that.
inline bool build_table(HuffmanTable& t, const std::uint8_t* counts, const std::uint8_t* symbols,
                        Repeats repeats = Repeats::kRefused)
{
    t = HuffmanTable{};
    std::int32_t code = 0;
    std::size_t k = 0;
    for (int len = 1; len <= 16; ++len) {
        t.max_code[static_cast<std::size_t>(len)] = -1;
        const int n = counts[len - 1];
        t.first_index[static_cast<std::size_t>(len)] = static_cast<std::int32_t>(k) - code;
        for (int i = 0; i < n; ++i, ++k, ++code) {
            if (code >= (std::int32_t{1} << len))
                return false;
            const std::uint8_t s = symbols[k];
            if (t.length[s] != 0 && repeats == Repeats::kRefused)
                return false;
            if (t.length[s] == 0 || repeats == Repeats::kLastCode) {
                t.code[s] = static_cast<std::uint16_t>(code);
                t.length[s] = static_cast<std::uint8_t>(len);
            }
            t.symbols[k] = s;
            t.max_code[static_cast<std::size_t>(len)] = code;
            if (len <= kLookupBits) {
                const std::size_t first = static_cast<std::size_t>(code) << (kLookupBits - len);
                std::fill_n(t.lookup.begin() + static_cast<std::ptrdiff_t>(first), std::size_t{1} << (kLookupBits - len),
                            static_cast<std::uint16_t>(len << 8 | s));
            }
        }
        code <<= 1;
    }
    t.present = true;
    return true;
}

struct Component {
    std::uint8_t id = 0, h = 1, v = 1, quant = 0, dc_table = 0, ac_table = 0;
    std::uint32_t blocks_x = 0, blocks_y = 0;  // the block grid of the scan
    std::uint32_t scan_x = 0, scan_y = 0;      // progressive: the blocks of a scan of this component alone
    std::size_t first = 0;                     // index of its first block
};

struct Frame {
    std::uint32_t width = 0, height = 0, mcus_x = 0, mcus_y = 0, restart = 0;
    std::vector<Component> components;  // in the order of the scan
    std::array<HuffmanTable, 4> dc, ac;
    std::array<std::array<std::uint16_t, 64>, 4> quant{};  // zigzag order
    std::size_t header_size = 0;                           // the marker segments up to the end of the start of scan
    std::uint64_t blocks = 0;
    std::uint8_t trailer = 0;  // the restart marker after the last MCU: 0 for none, 1 to 8 for D0 to D7
};

inline std::uint32_t be16(const std::uint8_t* p) { return std::uint32_t{p[0]} << 8 | p[1]; }

// Parses the marker segments at the start of `data` up to and including the
// start of scan; false for anything but an image this coder takes.
inline bool parse_frame(std::span<const std::uint8_t> data, Frame& f)
{
    f = Frame{};
    struct FrameComponent {
        std::uint8_t id, h, v, quant;
        bool used;
    };
    std::vector<FrameComponent> frame;
    std::size_t p = 0;
    for (;;) {
        if (data.size() - p < 4 || data[p] != 0xFF)
            return false;
        const std::uint8_t marker = data[p + 1];
        const std::size_t length = be16(&data[p + 2]);
        if (length < 2 || length > data.size() - p - 2)
            return false;
        const std::uint8_t* s = &data[p + 4];
        const std::size_t n = length - 2;
        if (marker == 0xC0 || marker == 0xC1) {
            if (!frame.empty() || n < 6 || s[0] != 8)
                return false;
            f.height = be16(s + 1);
            f.width = be16(s + 3);
            const std::size_t count = s[5];
            if (f.height == 0 || f.width == 0 || count == 0 || count > kMaxComponents || n != 6 + 3 * count)
                return false;
            for (std::size_t i = 0; i < count; ++i) {
                const FrameComponent c{s[6 + 3 * i], static_cast<std::uint8_t>(s[7 + 3 * i] >> 4),
                                       static_cast<std::uint8_t>(s[7 + 3 * i] & 15), s[8 + 3 * i], false};
                if (c.h < 1 || c.h > 4 || c.v < 1 || c.v > 4 || c.quant > 3)
                    return false;
                for (const FrameComponent& o : frame)
                    if (o.id == c.id)
                        return false;
                frame.push_back(c);
            }
        } else if (marker == 0xC4) {
            for (std::size_t at = 0; at < n;) {
                if (n - at < 17)
                    return false;
                const std::uint8_t kind = s[at] >> 4, index = s[at] & 15;
                if (kind > 1 || index > 3)
                    return false;
                std::size_t total = 0;
                for (int i = 0; i < 16; ++i)
                    total += s[at + 1 + static_cast<std::size_t>(i)];
                if (total > 256 || n - at - 17 < total)
                    return false;
                if (!build_table(kind == 0 ? f.dc[index] : f.ac[index], s + at + 1, s + at + 17))
                    return false;
                at += 17 + total;
            }
        } else if (marker == 0xDB) {
            for (std::size_t at = 0; at < n;) {
                const std::uint8_t precision = s[at] >> 4, index = s[at] & 15;
                const std::size_t size = precision == 0 ? 64 : 128;
                if (precision > 1 || index > 3 || n - at - 1 < size)
                    return false;
                for (std::size_t k = 0; k < 64; ++k)
                    f.quant[index][k] = static_cast<std::uint16_t>(precision == 0 ? s[at + 1 + k] : be16(s + at + 1 + 2 * k));
                at += 1 + size;
            }
        } else if (marker == 0xDD) {
            if (n != 2)
                return false;
            f.restart = be16(s);
        } else if (marker == 0xDA) {
            if (frame.empty() || n < 1)
                return false;
            const std::size_t count = s[0];
            if (count != frame.size() || n != 1 + 2 * count + 3 || s[1 + 2 * count] != 0 || s[2 + 2 * count] != 63 ||
                s[3 + 2 * count] != 0)
                return false;
            for (std::size_t i = 0; i < count; ++i) {
                const auto c = std::find_if(frame.begin(), frame.end(), [&](const FrameComponent& o) { return o.id == s[1 + 2 * i]; });
                if (c == frame.end() || c->used)
                    return false;
                c->used = true;
                Component k;
                k.id = c->id;
                k.h = c->h;
                k.v = c->v;
                k.quant = c->quant;
                k.dc_table = s[2 + 2 * i] >> 4;
                k.ac_table = s[2 + 2 * i] & 15;
                if (k.dc_table > 3 || k.ac_table > 3 || !f.dc[k.dc_table].present || !f.ac[k.ac_table].present)
                    return false;
                f.components.push_back(k);
            }
            f.header_size = p + 2 + length;
            // The block grid: one component alone is not interleaved, its MCU is one block.
            if (f.components.size() == 1) {
                Component& c = f.components[0];
                c.h = c.v = 1;
                c.blocks_x = f.mcus_x = (f.width + 7) / 8;
                c.blocks_y = f.mcus_y = (f.height + 7) / 8;
            } else {
                std::uint32_t hmax = 1, vmax = 1, per_mcu = 0;
                for (const Component& c : f.components) {
                    hmax = std::max<std::uint32_t>(hmax, c.h);
                    vmax = std::max<std::uint32_t>(vmax, c.v);
                    per_mcu += std::uint32_t{c.h} * c.v;
                }
                if (per_mcu > kMaxBlocksPerMcu)
                    return false;
                f.mcus_x = (f.width + 8 * hmax - 1) / (8 * hmax);
                f.mcus_y = (f.height + 8 * vmax - 1) / (8 * vmax);
                for (Component& c : f.components) {
                    c.blocks_x = f.mcus_x * c.h;
                    c.blocks_y = f.mcus_y * c.v;
                }
            }
            for (Component& c : f.components) {
                c.first = static_cast<std::size_t>(f.blocks);
                f.blocks += std::uint64_t{c.blocks_x} * c.blocks_y;
            }
            return true;
        } else if (!((marker >= 0xE0 && marker <= 0xEF) || marker == 0xFE)) {
            return false;
        }
        p += 2 + length;
    }
}

// Reads the entropy-coded data of a scan: bits most significant first, with
// the 00 after each FF byte dropped. At a marker it stops and reads 0 bits,
// noting when bits beyond the data were used.
class EntropyReader {
public:
    EntropyReader(const std::uint8_t* p, const std::uint8_t* end) : p_(p), end_(end) {}

    std::uint32_t peek16()
    {
        if (count_ < 16)
            fill();
        return static_cast<std::uint32_t>(buffer_ >> 48);
    }

    void skip(int n)
    {
        if (n > count_)
            overrun_ = true;
        buffer_ <<= n;
        count_ = std::max(0, count_ - n);
    }

    std::uint32_t bits(int n)
    {
        if (n == 0)
            return 0;
        if (count_ < n)
            fill();
        const auto v = static_cast<std::uint32_t>(buffer_ >> (64 - n));
        skip(n);
        return v;
    }

    // At a restart or the end of the scan: true when only the bits of the
    // last byte read are left and the marker FF `m` comes next, which is then
    // passed.
    bool marker(std::uint8_t m)
    {
        if (count_ < 16)
            fill();
        if (!at_marker_ || count_ >= 8 || end_ - p_ < 2 || p_[1] != m)
            return false;
        p_ += 2;
        at_marker_ = false;
        buffer_ = 0;
        count_ = 0;
        return true;
    }

    // At the end of a scan: true when only the bits of the last byte read are
    // left and a marker comes next, which `next` is then set to.
    bool end(const std::uint8_t*& next)
    {
        if (count_ < 16)
            fill();
        if (!at_marker_ || count_ >= 8)
            return false;
        next = p_;
        return true;
    }

    bool overrun() const { return overrun_; }
    const std::uint8_t* position() const { return p_; }

private:
    void fill()
    {
        while (count_ <= 56 && !at_marker_ && p_ < end_) {
            const std::uint8_t b = *p_;
            if (b == 0xFF) {
                if (end_ - p_ < 2 || p_[1] != 0) {
                    at_marker_ = true;
                    return;
                }
                p_ += 2;
            } else {
                ++p_;
            }
            buffer_ |= std::uint64_t{b} << (56 - count_);
            count_ += 8;
        }
    }

    const std::uint8_t* p_;
    const std::uint8_t* end_;
    std::uint64_t buffer_ = 0;
    int count_ = 0;
    bool at_marker_ = false, overrun_ = false;
};

inline int decode_symbol(EntropyReader& r, const HuffmanTable& t)
{
    const std::uint32_t next = r.peek16();
    const std::uint16_t e = t.lookup[next >> (16 - kLookupBits)];
    if (e != 0) {
        r.skip(e >> 8);
        return e & 255;
    }
    for (int len = kLookupBits + 1; len <= 16; ++len) {
        const auto code = static_cast<std::int32_t>(next >> (16 - len));
        if (code <= t.max_code[static_cast<std::size_t>(len)]) {
            r.skip(len);
            return t.symbols[static_cast<std::size_t>(t.first_index[static_cast<std::size_t>(len)] + code)];
        }
    }
    return -1;
}

inline int extend(std::uint32_t v, int size)
{
    return size == 0 ? 0 : v < (std::uint32_t{1} << (size - 1)) ? static_cast<int>(v) - (1 << size) + 1 : static_cast<int>(v);
}

// Decodes one block into `c` (zigzag order, all zero before); false for codes
// that do not make a block.
inline bool decode_block(EntropyReader& r, const HuffmanTable& dc, const HuffmanTable& ac, int& predictor, std::int16_t* c)
{
    const int size = decode_symbol(r, dc);
    if (size < 0 || size > 11)
        return false;
    const int value = predictor + extend(r.bits(size), size);
    if (value < -kMaxDc || value > kMaxDc)
        return false;
    predictor = value;
    c[0] = static_cast<std::int16_t>(value);
    for (int k = 1; k < 64;) {
        const int rs = decode_symbol(r, ac);
        if (rs < 0)
            return false;
        const int run = rs >> 4, s = rs & 15;
        if (s == 0) {
            if (run != 15)
                return run == 0;
            k += 16;
            if (k > 64)
                return false;
            continue;
        }
        k += run;
        if (k > 63 || s > 10)
            return false;
        c[k++] = static_cast<std::int16_t>(extend(r.bits(s), s));
    }
    return true;
}

// Writes entropy-coded data after the bytes already in `out`: bits most
// significant first, a 00 after each FF. Bits wait in a 64-bit buffer and
// leave it 32 at a time, as four bytes when none of them is FF; `out` grows
// ahead of them and takes its size at finish().
class EntropyWriter {
public:
    explicit EntropyWriter(std::vector<std::uint8_t>& out) : out_(out), size_(out.size()) {}

    // Up to 16 bits.
    FLZ_ALWAYS_INLINE void put(std::uint32_t bits, int n)
    {
        buffer_ = buffer_ << n | bits;
        count_ += n;
        if (count_ >= 32)
            flush_word();
    }

    // Pads the last byte with 1 bits (0 bits when `zeros`) and writes out
    // every bit put.
    void flush(bool zeros = false)
    {
        if (count_ % 8 != 0)
            put(zeros ? 0 : (std::uint32_t{1} << (8 - count_ % 8)) - 1, 8 - count_ % 8);
        room(2 * 4);
        while (count_ > 0) {
            count_ -= 8;
            byte(static_cast<std::uint8_t>(buffer_ >> count_));
        }
    }

    // Pads the last byte with 1 bits and writes the marker FF `m`.
    void mark(std::uint8_t m)
    {
        flush();
        room(2);
        out_[size_++] = 0xFF;
        out_[size_++] = m;
    }

    // The bytes written so far, `out`'s first ones included.
    std::size_t size() const { return size_; }

    void finish() { out_.resize(size_); }

private:
    void room(std::size_t n)
    {
        if (out_.size() - size_ < n)
            out_.resize(std::max<std::size_t>(out_.size() * 2, size_ + n + 4096));
    }

    void byte(std::uint8_t b)
    {
        out_[size_++] = b;
        if (b == 0xFF)
            out_[size_++] = 0;
    }

    void flush_word()
    {
        count_ -= 32;
        const auto word = static_cast<std::uint32_t>(buffer_ >> count_);
        room(8);
        const std::uint32_t inverse = ~word;
        if (((inverse - 0x01010101u) & ~inverse & 0x80808080u) == 0) {
            out_[size_] = static_cast<std::uint8_t>(word >> 24);
            out_[size_ + 1] = static_cast<std::uint8_t>(word >> 16);
            out_[size_ + 2] = static_cast<std::uint8_t>(word >> 8);
            out_[size_ + 3] = static_cast<std::uint8_t>(word);
            size_ += 4;
            return;
        }
        for (int shift = 24; shift >= 0; shift -= 8)
            byte(static_cast<std::uint8_t>(word >> shift));
    }

    std::vector<std::uint8_t>& out_;
    std::size_t size_;
    std::uint64_t buffer_ = 0;
    int count_ = 0;
};

// Writes one block; false when a code it needs is not in the tables.
inline bool encode_block(EntropyWriter& w, const HuffmanTable& dc, const HuffmanTable& ac, int& predictor, const std::int16_t* c)
{
    const int diff = c[0] - predictor;
    predictor = c[0];
    const int size = std::bit_width(static_cast<unsigned>(std::abs(diff)));
    if (size > 11 || dc.length[static_cast<std::size_t>(size)] == 0)
        return false;
    w.put(dc.code[static_cast<std::size_t>(size)], dc.length[static_cast<std::size_t>(size)]);
    if (size > 0)
        w.put(static_cast<std::uint32_t>(diff >= 0 ? diff : diff + (1 << size) - 1), size);
    int run = 0;
    for (int k = 1; k < 64; ++k) {
        const int v = c[k];
        if (v == 0) {
            ++run;
            continue;
        }
        for (; run > 15; run -= 16) {
            if (ac.length[0xF0] == 0)
                return false;
            w.put(ac.code[0xF0], ac.length[0xF0]);
        }
        const int s = std::bit_width(static_cast<unsigned>(std::abs(v)));
        const auto symbol = static_cast<std::size_t>(run << 4 | s);
        if (s > 10 || ac.length[symbol] == 0)
            return false;
        w.put(ac.code[symbol], ac.length[symbol]);
        w.put(static_cast<std::uint32_t>(v >= 0 ? v : v + (1 << s) - 1), s);
        run = 0;
    }
    if (run > 0) {
        if (ac.length[0] == 0)
            return false;
        w.put(ac.code[0], ac.length[0]);
    }
    return true;
}

// The coefficients of a band of whole MCU rows: per component, the first
// block of its first row in the band, the rows following each other.
struct BandView {
    std::array<std::int16_t*, kMaxComponents> base{};
    std::uint32_t first_row = 0, rows = 0;  // in MCU rows
};

inline BandView whole_view(const Frame& f, std::int16_t* coefficients, std::uint32_t first_row, std::uint32_t end_row)
{
    BandView v;
    v.first_row = first_row;
    v.rows = end_row - first_row;
    for (std::size_t i = 0; i < f.components.size(); ++i) {
        const Component& c = f.components[i];
        v.base[i] = coefficients + (c.first + std::size_t{first_row} * c.v * c.blocks_x) * 64;
    }
    return v;
}

// Writes the scan of an image band by band, in MCU order with its restarts.
class ScanWriter {
public:
    ScanWriter(const Frame& f, std::vector<std::uint8_t>& out) : f_(f), writer_(out) {}

    bool write(const BandView& band)
    {
        for (std::uint32_t my = 0; my < band.rows; ++my)
            for (std::uint32_t mx = 0; mx < f_.mcus_x; ++mx, ++mcu_) {
                if (f_.restart != 0 && mcu_ > 0 && mcu_ % f_.restart == 0) {
                    writer_.mark(static_cast<std::uint8_t>(kRestart0 + ((mcu_ / f_.restart - 1) & 7)));
                    predictors_ = {};
                }
                for (std::size_t i = 0; i < f_.components.size(); ++i) {
                    const Component& c = f_.components[i];
                    for (std::uint32_t y = 0; y < c.v; ++y)
                        for (std::uint32_t x = 0; x < c.h; ++x) {
                            const std::int16_t* b =
                                band.base[i] + ((std::size_t{my} * c.v + y) * c.blocks_x + std::size_t{mx} * c.h + x) * 64;
                            if (!encode_block(writer_, f_.dc[c.dc_table], f_.ac[c.ac_table], predictors_[i], b))
                                return false;
                        }
                }
            }
        return true;
    }

    // The bytes written so far.
    std::size_t size() const { return writer_.size(); }

    void finish()
    {
        if (f_.trailer != 0)
            writer_.mark(static_cast<std::uint8_t>(kRestart0 + f_.trailer - 1));
        writer_.mark(kEndOfImage);
        writer_.finish();
    }

private:
    const Frame& f_;
    EntropyWriter writer_;
    std::array<int, kMaxComponents> predictors_{};
    std::uint64_t mcu_ = 0;
};

// Decodes the scan at the start of `data` into `coefficients` and sets
// f.trailer; the size of the scan with its end of image marker, or 0 when it
// is not one this coder takes.
inline std::size_t decode_scan(std::span<const std::uint8_t> data, Frame& f, std::vector<std::int16_t>& coefficients)
{
    coefficients.assign(static_cast<std::size_t>(f.blocks) * 64, 0);
    EntropyReader r(data.data(), data.data() + data.size());
    std::array<int, kMaxComponents> predictors{};
    std::uint64_t mcu = 0;
    for (std::uint32_t my = 0; my < f.mcus_y; ++my)
        for (std::uint32_t mx = 0; mx < f.mcus_x; ++mx, ++mcu) {
            if (f.restart != 0 && mcu > 0 && mcu % f.restart == 0) {
                if (!r.marker(static_cast<std::uint8_t>(kRestart0 + ((mcu / f.restart - 1) & 7))))
                    return 0;
                predictors = {};
            }
            for (std::size_t i = 0; i < f.components.size(); ++i) {
                const Component& c = f.components[i];
                for (std::uint32_t y = 0; y < c.v; ++y)
                    for (std::uint32_t x = 0; x < c.h; ++x) {
                        const std::size_t block = c.first + (std::size_t{my} * c.v + y) * c.blocks_x + std::size_t{mx} * c.h + x;
                        if (!decode_block(r, f.dc[c.dc_table], f.ac[c.ac_table], predictors[i], &coefficients[block * 64]))
                            return 0;
                    }
            }
        }
    if (r.overrun())
        return 0;
    f.trailer = 0;
    for (std::uint8_t m = 0; m < 8 && f.trailer == 0; ++m)
        if (r.marker(static_cast<std::uint8_t>(kRestart0 + m)))
            f.trailer = static_cast<std::uint8_t>(m + 1);
    if (!r.marker(kEndOfImage))
        return 0;
    return static_cast<std::size_t>(r.position() - data.data());
}

// The first MCU row of each band.
inline std::vector<std::uint32_t> band_starts(const Frame& f)
{
    const std::uint64_t bands = std::clamp<std::uint64_t>(f.blocks / kBandBlocks, 1, f.mcus_y);
    std::vector<std::uint32_t> starts;
    for (std::uint64_t i = 0; i < bands; ++i)
        starts.push_back(static_cast<std::uint32_t>(f.mcus_y * i / bands));
    return starts;
}

inline constexpr std::array<std::uint8_t, 32> kMagnitudeBuckets = {0, 1, 2, 3, 4, 4, 5, 5, 6, 6, 6, 6, 7, 7, 7, 7,
                                                                   7, 7, 8, 8, 8, 8, 8, 8, 8, 8, 8, 8, 8, 8, 8, 8};
inline constexpr int kMagnitudeContexts = 11;  // 0..9 by size, 10: no neighbour

inline int magnitude_bucket(int m)
{
    return m < 0 ? 10 : m < 32 ? kMagnitudeBuckets[static_cast<std::size_t>(m)] : 9;
}

inline constexpr std::array<std::uint8_t, 32> kRemainingBuckets = {0, 0, 1, 2, 3, 4, 4, 5, 5, 5, 6, 6, 6, 6, 6, 7,
                                                                   7, 7, 7, 7, 7, 7, 8, 8, 8, 8, 8, 8, 8, 8, 8, 8};
inline constexpr int kRemainingContexts = 10;

inline int remaining_bucket(int n) { return n < 32 ? kRemainingBuckets[static_cast<std::size_t>(n)] : 9; }

inline constexpr std::array<std::uint8_t, 64> kCountBuckets = {
    0,  1,  2,  3,  4,  5,  5,  6,  6,  7,  7,  7,  8,  8,  8,  8,  9,  9,  9,  9,  9,  10,
    10, 10, 10, 10, 10, 10, 11, 11, 11, 11, 11, 11, 11, 11, 11, 12, 12, 12, 12, 12, 12, 12,
    12, 12, 12, 12, 12, 12, 12, 12, 12, 12, 12, 12, 12, 12, 12, 12, 12, 12, 12, 12};
inline constexpr int kCountContexts = 14;  // 0..12 by count, 13: no neighbour

inline constexpr int kClasses = 2;  // the first component, the others
inline constexpr int kUnarySteps = 16;

inline int sign_of(int v) { return v == 0 ? 0 : v > 0 ? 1 : 2; }

// Zigzag position of each position in the block (row by row).
inline constexpr std::array<std::uint8_t, 64> kUnzigzag = [] {
    std::array<std::uint8_t, 64> u{};
    for (std::size_t k = 0; k < 64; ++k)
        u[kZigzag[k]] = static_cast<std::uint8_t>(k);
    return u;
}();

inline constexpr std::array<std::uint8_t, 64> kCoarseRemaining = [] {
    std::array<std::uint8_t, 64> r{};
    for (std::size_t n = 0; n < 64; ++n)
        r[n] = static_cast<std::uint8_t>(n < 2 ? 0 : n < 3 ? 1 : n < 6 ? 2 : n < 13 ? 3 : 4);
    return r;
}();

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

// C(u) / 2 * cos((2x + 1) u pi / 16) * 2^13 for x (rows) and u (columns),
// C(0) = 1 / sqrt(2), C(u) = 1 otherwise: the inverse DCT in fixed point.
inline constexpr std::array<std::array<std::int32_t, 8>, 8> kCosines = {{
    {2896, 4017, 3784, 3406, 2896, 2276, 1567, 799},
    {2896, 3406, 1567, -799, -2896, -4017, -3784, -2276},
    {2896, 2276, -1567, -4017, -2896, 799, 3784, 3406},
    {2896, 799, -3784, -2276, 2896, 3406, -1567, -4017},
    {2896, -799, -3784, 2276, 2896, -3406, -1567, 4017},
    {2896, -2276, -1567, 4017, -2896, -799, 3784, -3406},
    {2896, -3406, 1567, 799, -2896, 4017, -3784, 2276},
    {2896, -4017, 3784, -3406, 2896, -2276, 1567, -799},
}};

// Pixels at the edges of a block, in eighths of a level, without the level
// shift: columns 0, 1, 6 and 7 and rows 0, 1, 6 and 7.
struct BlockEdges {
    std::array<std::array<std::int32_t, 8>, 4> columns, rows;
};

// Edge pixels are kept within this, whatever the coefficients.
inline std::int32_t clamp_edge(std::int64_t v) { return static_cast<std::int32_t>(std::clamp<std::int64_t>(v, -(1 << 26), 1 << 26)); }

inline constexpr std::array<int, 4> kEdgePositions = {0, 1, 6, 7};

// The edges of block `b` (zigzag order) dequantised by `quant`, without its
// DC coefficient. An eighth of a level is what the DC coefficient adds per
// unit of its quantiser.
inline void ac_edges(const std::int16_t* b, const std::uint16_t* quant, BlockEdges& e)
{
    // Per edge position, the sums over one frequency (the other remaining),
    // taken over the non-zero coefficients only; the rows (columns) of
    // frequencies with no coefficient add nothing.
    std::array<std::array<std::int64_t, 8>, 4> by_row{}, by_column{};
    unsigned rows_used = 0, columns_used = 0;
    for (std::size_t k = 1; k < 64; ++k) {
        if (b[k] == 0)
            continue;
        const std::int64_t f = std::int64_t{b[k]} * quant[k];
        const std::size_t u = kZigzag[k] % 8, v = kZigzag[k] / 8;
        rows_used |= 1u << v;
        columns_used |= 1u << u;
        for (std::size_t i = 0; i < 4; ++i) {
            const auto& position = kCosines[static_cast<std::size_t>(kEdgePositions[i])];
            by_row[i][v] += position[u] * f;     // column x = position, frequencies v remain
            by_column[i][u] += position[v] * f;  // row y = position, frequencies u remain
        }
    }
    for (std::size_t i = 0; i < 4; ++i)
        for (std::size_t y = 0; y < 8; ++y) {
            std::int64_t column = 0, row = 0;
            for (std::size_t v = 0; v < 8; ++v) {
                if (rows_used >> v & 1)
                    column += kCosines[y][v] * by_row[i][v];
                if (columns_used >> v & 1)
                    row += kCosines[y][v] * by_column[i][v];
            }
            e.columns[i][y] = clamp_edge(column >> 23);
            e.rows[i][y] = clamp_edge(row >> 23);
        }
}

inline std::int64_t divide_rounded(std::int64_t n, std::int64_t d)
{
    return n >= 0 ? (n + d / 2) / d : -((-n + d / 2) / d);
}

// Zigzag positions of the inner coefficients (neither frequency 0), in
// zigzag order.
inline constexpr std::array<std::uint8_t, 49> kInner = [] {
    std::array<std::uint8_t, 49> r{};
    std::size_t i = 0;
    for (std::size_t k = 1; k < 64; ++k)
        if (kZigzag[k] % 8 != 0 && kZigzag[k] / 8 != 0)
            r[i++] = static_cast<std::uint8_t>(k);
    return r;
}();

// Zigzag positions of the first row (edge 0) and the first column (edge 1),
// by frequency 1 to 7.
inline constexpr std::array<std::array<std::uint8_t, 8>, 2> kEdges = [] {
    std::array<std::array<std::uint8_t, 8>, 2> r{};
    for (std::size_t f = 1; f < 8; ++f) {
        r[0][f] = kUnzigzag[f];
        r[1][f] = kUnzigzag[f * 8];
    }
    return r;
}();

// Predicts the quantised coefficients 1 to 7 of the first row (edge 0, from
// the block above) or of the first column (edge 1, from the block to the
// left) of block `b`, whose inner coefficients are known: the pixels across
// the boundary continue the neighbour's last two rows (columns) with their
// gradient, as for the DC coefficient.
inline void predict_edge(std::size_t edge, const std::int16_t* b, const std::uint16_t* quant, const BlockEdges& neighbour,
                         std::array<int, 8>& predicted)
{
    const auto& outer = edge == 0 ? neighbour.rows[2] : neighbour.columns[2];
    const auto& last = edge == 0 ? neighbour.rows[3] : neighbour.columns[3];
    std::array<std::int64_t, 8> across{};
    for (std::size_t x = 0; x < 8; ++x)
        across[x] = 3 * std::int64_t{last[x]} - outer[x];
    for (std::size_t f = 1; f < 8; ++f) {
        std::int64_t d = 0, known = 0;
        for (std::size_t x = 0; x < 8; ++x)
            d += kCosines[x][f] * across[x];
        for (std::size_t g = 1; g < 8; ++g) {
            const std::size_t k = kUnzigzag[edge == 0 ? g * 8 + f : f * 8 + g];
            if (b[k] != 0)
                known += (3 * std::int64_t{kCosines[0][g]} - kCosines[1][g]) * 8 * b[k] * quant[k];
        }
        const std::int64_t q = std::max<std::uint16_t>(quant[kEdges[edge][f]], 1);
        predicted[f] = static_cast<int>(std::clamp<std::int64_t>(divide_rounded(d - known, 16 * 2896 * q), -4096, 4096));
    }
}

// Counts of a block's non-zero coefficients: inner, first row, first column.
struct BlockCounts {
    std::uint8_t inner = 0, row = 0, column = 0;
};

class CoefficientModel {
public:
    CoefficientModel()
        : count_(kClasses * kCountContexts * 64, kLimit),
          zero1_(kClasses * 64 * kRemainingContexts * kMagnitudeContexts, kLimit),
          zero2_(kClasses * 64 * kMagnitudeContexts * 5, kLimit),
          zero3_(kClasses * 64 * 64, kLimit),
          zero_mix_(kClasses * 64),
          exponent1_(kClasses * 64 * kMagnitudeContexts * kUnarySteps, kLimit),
          exponent2_(kClasses * 64 * kMagnitudeContexts * kUnarySteps, kLimit),
          exponent3_(kClasses * 64 * kRemainingContexts * kUnarySteps, kLimit),
          exponent_mix_(kClasses * kUnarySteps * 4),
          mantissa1_(kClasses * 4 * kUnarySteps * kUnarySteps, kLimit),
          mantissa2_(kClasses * kMagnitudeContexts * kUnarySteps * kUnarySteps, kLimit),
          mantissa_mix_(kClasses * kUnarySteps),
          sign_(kClasses * 64 * 9, kLimit),
          edge_zero1_(kClasses * 2 * 8 * 9 * kMagnitudeContexts, kLimit),
          edge_zero2_(kClasses * 2 * 8 * 9 * kMagnitudeContexts, kLimit),
          edge_zero_mix_(kClasses * 2 * 8),
          edge_exponent1_(kClasses * 2 * 8 * kMagnitudeContexts * kUnarySteps, kLimit),
          edge_exponent2_(kClasses * 2 * 8 * kMagnitudeContexts * kUnarySteps, kLimit),
          edge_exponent_mix_(kClasses * 2 * kUnarySteps),
          edge_sign_(kClasses * 2 * 8 * 3 * kMagnitudeContexts, kLimit),
          dc_zero_(kClasses * 16 * 4, kLimit),
          dc_sign_(kClasses * 16, kLimit),
          dc_exponent_(kClasses * 16 * kUnarySteps, kLimit),
          dc_mantissa_(kClasses * kUnarySteps * kUnarySteps, kLimit)
    {
    }

    // Codes block `b` with its neighbours above and to the left (null when
    // missing), their counts and edges, and sets `edges` to the block's own;
    // returns false when a decoded block does not fit.
    template <class Coder>
    bool code(Coder& coder, int cls, std::int16_t* b, const std::int16_t* above, const std::int16_t* left,
              const std::int16_t* above_left, const std::int16_t* above_right, const BlockCounts* counts_above,
              const BlockCounts* counts_left, const std::uint16_t* quant,
              const BlockEdges* edges_above, const BlockEdges* edges_left, BlockCounts& counts, BlockEdges& edges)
    {
        constexpr bool kEncodes = Coder::kEncodes;
        const auto ucls = static_cast<std::size_t>(cls);
        near_ = {above, left, above_left, above_right};

        // The inner coefficients.
        int count = 0;
        if constexpr (kEncodes)
            for (const std::uint8_t k : kInner)
                count += b[k] != 0;
        {
            const int a = counts_above ? counts_above->inner : -1, l = counts_left ? counts_left->inner : -1;
            const int predicted = a >= 0 && l >= 0 ? (a + l + 1) >> 1 : std::max(a, l);
            const std::size_t bucket = predicted < 0 ? 13 : kCountBuckets[static_cast<std::size_t>(predicted)];
            const std::size_t tree = (ucls * kCountContexts + bucket) * 64;
            std::size_t node = 1;
            for (int i = 5; i >= 0; --i)
                node = node << 1 | static_cast<std::size_t>(coded(coder, count_, tree + node, (count >> i) & 1));
            count = static_cast<int>(node - 64);
            if (count > 49)
                return false;
            counts.inner = static_cast<std::uint8_t>(count);
        }
        int left_count = count;
        for (std::size_t i = 0; i < kInner.size() && left_count > 0; ++i) {
            const std::size_t k = kInner[i];
            const auto mb = static_cast<std::size_t>(neighbour_bucket(k));
            // The coefficients above and to the left of this one in the block,
            // coded before it unless they are on the first row or column.
            const int n = kZigzag[k];
            int inside = -1;
            if (n >= 16)
                inside = std::abs(b[kUnzigzag[static_cast<std::size_t>(n - 8)]]);
            if (n % 8 >= 2)
                inside = std::max(inside, 0) + std::abs(b[kUnzigzag[static_cast<std::size_t>(n - 1)]]);
            const auto ib = static_cast<std::size_t>(magnitude_bucket(inside));
            const auto rb = static_cast<std::size_t>(remaining_bucket(left_count));
            const std::size_t ck = ucls * 64 + k;
            const int v = kEncodes ? b[k] : 0;
            if (kInner.size() - i > static_cast<std::size_t>(left_count)) {
                const std::size_t slots[3] = {(ck * kRemainingContexts + rb) * kMagnitudeContexts + mb,
                                              (ck * kMagnitudeContexts + ib) * 5 + kCoarseRemaining[static_cast<std::size_t>(left_count)],
                                              ck * 64 + static_cast<std::size_t>(left_count)};
                if (!mixed(coder, zero_mix_, ck, {&zero1_, &zero2_, &zero3_}, slots, v != 0))
                    continue;
            }
            --left_count;
            const int width = std::bit_width(static_cast<unsigned>(std::abs(v)));
            int e = 1;
            for (; e < 10; ++e) {
                const auto ue = static_cast<std::size_t>(e);
                const std::size_t slots[3] = {(ck * kMagnitudeContexts + mb) * kUnarySteps + ue,
                                              (ck * kMagnitudeContexts + ib) * kUnarySteps + ue,
                                              (ck * kRemainingContexts + rb) * kUnarySteps + ue};
                if (!mixed(coder, exponent_mix_, (ucls * kUnarySteps + ue) * 4 + group_of(k), {&exponent1_, &exponent2_, &exponent3_},
                           slots,
                           width > e))
                    break;
            }
            const int value = mantissa(coder, cls, k, mb, e, std::abs(v));
            const std::size_t s = ck * 9 + static_cast<std::size_t>(sign_of(above ? above[k] : 0) * 3 + sign_of(left ? left[k] : 0));
            const int negative = coded(coder, sign_, s, v < 0);
            if constexpr (!kEncodes)
                b[k] = static_cast<std::int16_t>(negative ? -value : value);
        }
        if (left_count > 0)
            return false;

        // The first row and the first column, each predicted from its neighbour.
        for (std::size_t edge = 0; edge < 2; ++edge) {
            const BlockEdges* neighbour = edge == 0 ? edges_above : edges_left;
            std::array<int, 8> predicted{};
            if (neighbour)
                predict_edge(edge, b, quant, *neighbour, predicted);
            int edge_count = 0;
            for (std::size_t f = 1; f < 8; ++f) {
                const std::size_t k = kEdges[edge][f];
                const auto mb = static_cast<std::size_t>(neighbour_bucket(k));
                const auto pb = static_cast<std::size_t>(neighbour ? magnitude_bucket(std::abs(predicted[f])) : kMagnitudeContexts - 1);
                const std::size_t ce = (ucls * 2 + edge) * 8 + f;
                const std::size_t nb = static_cast<std::size_t>(std::min(edge_count, 2) * 3 + (count == 0 ? 0 : count < 6 ? 1 : 2));
                const int v = kEncodes ? b[k] : 0;
                const std::size_t zslots[2] = {(ce * 9 + nb) * kMagnitudeContexts + pb, (ce * 9 + nb) * kMagnitudeContexts + mb};
                if (!mixed(coder, edge_zero_mix_, ce, {&edge_zero1_, &edge_zero2_}, zslots, v != 0))
                    continue;
                ++edge_count;
                const int width = std::bit_width(static_cast<unsigned>(std::abs(v)));
                int e = 1;
                for (; e < 10; ++e) {
                    const auto ue = static_cast<std::size_t>(e);
                    const std::size_t slots[2] = {(ce * kMagnitudeContexts + pb) * kUnarySteps + ue,
                                                  (ce * kMagnitudeContexts + mb) * kUnarySteps + ue};
                    if (!mixed(coder, edge_exponent_mix_, (ucls * 2 + edge) * kUnarySteps + ue, {&edge_exponent1_, &edge_exponent2_}, slots,
                               width > e))
                        break;
                }
                const int value = mantissa(coder, cls, k, pb, e, std::abs(v));
                const std::size_t s = (ce * 3 + static_cast<std::size_t>(sign_of(predicted[f]))) * kMagnitudeContexts + pb;
                const int negative = coded(coder, edge_sign_, s, v < 0);
                if constexpr (!kEncodes)
                    b[k] = static_cast<std::int16_t>(negative ? -value : value);
            }
            (edge == 0 ? counts.row : counts.column) = static_cast<std::uint8_t>(edge_count);
        }
        const int total = count + counts.row + counts.column;

        // DC: the value that continues the neighbours' edges into this block's
        // edges most smoothly, each row (column) at the boundary giving an
        // estimate; their spread chooses the statistics.
        ac_edges(b, quant, edges);
        const std::int64_t q0 = std::max<std::uint16_t>(quant[0], 1);
        std::int64_t sum = 0, low = 0, high = 0;
        int estimates = 0;
        const auto estimate = [&](std::int32_t outer, std::int32_t edge, std::int32_t inner, std::int32_t next) {
            const std::int64_t e = 3 * std::int64_t{edge} - outer - 3 * std::int64_t{inner} + next;
            sum += e;
            low = estimates == 0 ? e : std::min(low, e);
            high = estimates == 0 ? e : std::max(high, e);
            ++estimates;
        };
        if (edges_left)
            for (std::size_t y = 0; y < 8; ++y)
                estimate(edges_left->columns[2][y], edges_left->columns[3][y], edges.columns[0][y], edges.columns[1][y]);
        if (edges_above)
            for (std::size_t x = 0; x < 8; ++x)
                estimate(edges_above->rows[2][x], edges_above->rows[3][x], edges.rows[0][x], edges.rows[1][x]);
        int predicted_dc = 0, activity = 15;
        if (estimates > 0) {
            predicted_dc = static_cast<int>(std::clamp<std::int64_t>(divide_rounded(sum, 2 * q0 * estimates), -kMaxDc, kMaxDc));
            activity = std::min(14, static_cast<int>(std::bit_width(static_cast<std::uint64_t>((high - low) / (2 * q0)))));
        }
        const int residual = kEncodes ? b[0] - predicted_dc : 0;
        const auto ca = static_cast<std::size_t>(cls * 16 + activity);
        int dc = predicted_dc;
        const std::size_t cb = static_cast<std::size_t>(total == 0 ? 0 : total < 4 ? 1 : total < 16 ? 2 : 3);
        if (coded(coder, dc_zero_, ca * 4 + cb, residual != 0)) {
            const int negative = coded(coder, dc_sign_, ca, residual < 0);
            const int magnitude = std::abs(residual);
            const int width = std::bit_width(static_cast<unsigned>(magnitude));
            int e = 1;
            for (; e < kUnarySteps - 1; ++e)
                if (!coded(coder, dc_exponent_, ca * kUnarySteps + static_cast<std::size_t>(e), width > e))
                    break;
            int value = 1;
            for (int j = e - 2; j >= 0; --j)
                value = value << 1 | coded(coder, dc_mantissa_,
                                           (ucls * kUnarySteps + static_cast<std::size_t>(e)) * kUnarySteps + static_cast<std::size_t>(j),
                                           (magnitude >> j) & 1);
            dc = predicted_dc + (negative ? -value : value);
        }
        if constexpr (!kEncodes) {
            if (dc < -kMaxDc || dc > kMaxDc)
                return false;
            b[0] = static_cast<std::int16_t>(dc);
        }
        const std::int64_t shift = dc * q0;
        for (std::size_t i = 0; i < 4; ++i)
            for (std::size_t y = 0; y < 8; ++y) {
                edges.columns[i][y] = clamp_edge(edges.columns[i][y] + shift);
                edges.rows[i][y] = clamp_edge(edges.rows[i][y] + shift);
            }
        return true;
    }

private:
    static constexpr std::uint32_t kLimit = 255;

    static std::size_t group_of(std::size_t k) { return k < 3 ? 0 : k < 10 ? 1 : k < 28 ? 2 : 3; }

    // The size of coefficient k in the neighbouring blocks: twice the mean
    // of those above and to the left (weight 2) and above them to the left
    // and the right (weight 1).
    FLZ_ALWAYS_INLINE int neighbour_bucket(std::size_t k) const
    {
        int sum = 0, weight = 0;
        for (std::size_t i = 0; i < 4; ++i)
            if (near_[i] != nullptr) {
                const int w = i < 2 ? 2 : 1;
                sum += w * std::abs(near_[i][k]);
                weight += w;
            }
        return weight == 0 ? kMagnitudeContexts - 1 : magnitude_bucket((2 * sum + weight / 2) / weight);
    }

    std::array<const std::int16_t*, 4> near_{};

    // Codes the bits of `magnitude` below its leading one, of `e` bits in all.
    template <class Coder>
    int mantissa(Coder& coder, int cls, std::size_t k, std::size_t bucket, int e, int magnitude)
    {
        const auto ucls = static_cast<std::size_t>(cls);
        const auto ue = static_cast<std::size_t>(e);
        int value = 1;
        for (int j = e - 2; j >= 0; --j) {
            const auto uj = static_cast<std::size_t>(j);
            const std::size_t slots[2] = {((ucls * 4 + group_of(k)) * kUnarySteps + ue) * kUnarySteps + uj,
                                          ((ucls * kMagnitudeContexts + bucket) * kUnarySteps + ue) * kUnarySteps + uj};
            value = value << 1 |
                    mixed(coder, mantissa_mix_, ucls * kUnarySteps + ue, {&mantissa1_, &mantissa2_}, slots, (magnitude >> j) & 1);
        }
        return value;
    }

    template <class Coder>
    FLZ_ALWAYS_INLINE static int coded(Coder& coder, Counters& c, std::size_t i, int bit)
    {
        const int b = coder.bit(bit, std::clamp(c.p(i), 1, kProbabilityOne - 1));
        c.update(i, b);
        return b;
    }

    template <class Coder, std::size_t N>
    FLZ_ALWAYS_INLINE static int mixed(Coder& coder, Mixer<N>& mixer, std::size_t set, const std::array<Counters*, N>& tables, const std::size_t (&slots)[N],
                     int bit)
    {
        std::array<int, N> p;
        for (std::size_t i = 0; i < N; ++i)
            p[i] = tables[i]->p(slots[i]);
        const int q = mixer.p(set, p);
        const int b = coder.bit(bit, q);
        mixer.update(b);
        for (std::size_t i = 0; i < N; ++i)
            tables[i]->update(slots[i], b);
        return b;
    }

    Counters count_, zero1_, zero2_, zero3_;
    Mixer<3> zero_mix_;
    Counters exponent1_, exponent2_, exponent3_;
    Mixer<3> exponent_mix_;
    Counters mantissa1_, mantissa2_;
    Mixer<2> mantissa_mix_;
    Counters sign_, edge_zero1_, edge_zero2_;
    Mixer<2> edge_zero_mix_;
    Counters edge_exponent1_, edge_exponent2_;
    Mixer<2> edge_exponent_mix_;
    Counters edge_sign_, dc_zero_, dc_sign_, dc_exponent_, dc_mantissa_;
};

// Codes the blocks of a band, component by component; false when a decoded
// block does not fit.
template <class Coder>
bool code_band(Coder& coder, const Frame& f, const BandView& band)
{
    CoefficientModel model;
    for (std::size_t i = 0; i < f.components.size(); ++i) {
        const Component& c = f.components[i];
        const int cls = i == 0 ? 0 : 1;
        const std::size_t width = c.blocks_x, rows = std::size_t{band.rows} * c.v;
        const std::uint16_t* quant = f.quant[c.quant].data();
        std::vector<BlockCounts> counts_above(width), counts(width);
        std::vector<BlockEdges> edges_above(width), edges(width);
        for (std::size_t y = 0; y < rows; ++y) {
            for (std::size_t x = 0; x < width; ++x) {
                std::int16_t* b = band.base[i] + (y * width + x) * 64;
                const bool up = y > 0, back = x > 0, ahead = x + 1 < width;
                if (!model.code(coder, cls, b, up ? b - width * 64 : nullptr, back ? b - 64 : nullptr,
                                up && back ? b - width * 64 - 64 : nullptr, up && ahead ? b - width * 64 + 64 : nullptr,
                                up ? &counts_above[x] : nullptr,
                                back ? &counts[x - 1] : nullptr, quant, up ? &edges_above[x] : nullptr,
                                back ? &edges[x - 1] : nullptr, counts[x],
                                edges[x]))
                    return false;
            }
            std::swap(counts, counts_above);
            std::swap(edges, edges_above);
        }
    }
    return true;
}

// The marker of the frame header among the marker segments at the start of
// `data`, or -1 when a start of scan, an end of image or anything else comes
// first.
inline int frame_marker(std::span<const std::uint8_t> data)
{
    for (std::size_t p = 0; data.size() - p >= 4 && data[p] == 0xFF;) {
        const std::uint8_t m = data[p + 1];
        if (m >= 0xC0 && m <= 0xCF && m != 0xC4 && m != 0xC8 && m != 0xCC)
            return m;
        if (m == 0xDA || m == kEndOfImage)
            return -1;
        const std::size_t length = be16(&data[p + 2]);
        if (length < 2 || length > data.size() - p - 2)
            return -1;
        p += 2 + length;
    }
    return -1;
}

// Progressive images (marker C2): the same images in several scans, each of
// some of the coefficients (a spectral band) and some of their bits
// (successive approximation). Taken: 8-bit samples, 1 to 4 components as for
// sequential images, every scan as the standard allows it (each coefficient
// first coded once, then refined a bit at a time), every component with a
// first DC scan, quantisation tables defined before the first scan, and
// between the scans Huffman tables, restart intervals, comments and
// application segments.
//
// All but the order of the end-of-band runs follows from the coefficients
// and the scans: a run of blocks with nothing more to code in the band is
// written as one code, and an encoder may end a run early. A run ends before
// a block with codes of its own, at a restart and at the end of the scan, as
// it must; otherwise this coder ends it at 0x7FFF blocks and, in a
// refinement scan, when more correction bits wait to be written with it than
// the scan's limit: 937 as JPEG's reference encoder has it, or the limit that
// fits the image's runs best (some encoders let any number wait). The blocks
// after which an image's runs end against that rule, or go on against it,
// are kept with each scan.

inline constexpr std::size_t kMaxScans = 1024;
inline constexpr std::uint32_t kMaxRun = 0x7FFF;      // blocks in one end-of-band run
inline constexpr std::size_t kMaxWaitingBits = 937;  // correction bits waiting with a run, at most, by the rule
inline constexpr int kMaxAc = 1023;                  // largest AC coefficient taken

struct Scan {
    std::uint8_t count = 0;                               // components
    std::array<std::uint8_t, kMaxComponents> components{};  // their indices in the frame
    std::array<std::uint16_t, kMaxComponents> tables{};     // their Huffman tables in ProgressiveImage::tables
    std::uint8_t ss = 0, se = 0, ah = 0, al = 0;          // spectral band, successive approximation
    std::uint32_t restart = 0;                            // MCUs per restart interval, 0 for none
    std::size_t header_end = 0;                           // in the kept segments: just after the scan's start of scan
    std::uint8_t trailer = 0;                             // the restart marker after the last MCU: 0 for none, 1 to 8 for D0 to D7
    std::uint32_t waiting = kMaxWaitingBits;              // refinement: correction bits a run may keep waiting by the rule
    std::vector<std::uint32_t> exceptions;                // blocks after which a run ends against the rule, or goes on
};

struct ProgressiveImage {
    Frame f;  // the components in the order of the frame
    bool frame = false;
    std::array<const std::uint8_t*, 4> dc{}, ac{};  // the Huffman tables in force: their 16 counts, then their symbols
    std::uint32_t restart = 0;
    std::vector<HuffmanTable> tables;          // those the scans use
    std::vector<const std::uint8_t*> sources;  // where each of them is defined
    std::vector<Scan> scans;
    std::vector<std::array<std::int8_t, 64>> precision;  // per component, the lowest bit of each coefficient coded so far; -1 for none
};

// Reads a progressive frame header into `f`, its quantisation tables kept.
inline bool read_progressive_frame(const std::uint8_t* s, std::size_t n, Frame& f)
{
    if (n < 6 || s[0] != 8)
        return false;
    f.height = be16(s + 1);
    f.width = be16(s + 3);
    const std::size_t count = s[5];
    if (f.height == 0 || f.width == 0 || count == 0 || count > kMaxComponents || n != 6 + 3 * count)
        return false;
    std::uint32_t hmax = 1, vmax = 1, per_mcu = 0;
    for (std::size_t i = 0; i < count; ++i) {
        Component c;
        c.id = s[6 + 3 * i];
        c.h = static_cast<std::uint8_t>(s[7 + 3 * i] >> 4);
        c.v = static_cast<std::uint8_t>(s[7 + 3 * i] & 15);
        c.quant = s[8 + 3 * i];
        if (c.h < 1 || c.h > 4 || c.v < 1 || c.v > 4 || c.quant > 3)
            return false;
        for (const Component& o : f.components)
            if (o.id == c.id)
                return false;
        hmax = std::max<std::uint32_t>(hmax, c.h);
        vmax = std::max<std::uint32_t>(vmax, c.v);
        per_mcu += std::uint32_t{c.h} * c.v;
        f.components.push_back(c);
    }
    if (count == 1) {
        Component& c = f.components[0];
        c.h = c.v = 1;
        c.blocks_x = c.scan_x = f.mcus_x = (f.width + 7) / 8;
        c.blocks_y = c.scan_y = f.mcus_y = (f.height + 7) / 8;
    } else {
        if (per_mcu > kMaxBlocksPerMcu)
            return false;
        f.mcus_x = (f.width + 8 * hmax - 1) / (8 * hmax);
        f.mcus_y = (f.height + 8 * vmax - 1) / (8 * vmax);
        for (Component& c : f.components) {
            c.blocks_x = f.mcus_x * c.h;
            c.blocks_y = f.mcus_y * c.v;
            c.scan_x = ((f.width * c.h + hmax - 1) / hmax + 7) / 8;
            c.scan_y = ((f.height * c.v + vmax - 1) / vmax + 7) / 8;
        }
    }
    for (Component& c : f.components) {
        c.first = static_cast<std::size_t>(f.blocks);
        f.blocks += std::uint64_t{c.blocks_x} * c.blocks_y;
    }
    return true;
}

// Reads a progressive start of scan segment into a new scan of `im`; false
// for a scan that does not follow the ones before it as the standard has it.
inline bool read_progressive_scan(const std::uint8_t* s, std::size_t n, ProgressiveImage& im)
{
    if (!im.frame || n < 1 || im.scans.size() >= kMaxScans)
        return false;
    Scan scan;
    const std::size_t count = s[0];
    if (count == 0 || count > im.f.components.size() || n != 1 + 2 * count + 3)
        return false;
    scan.count = static_cast<std::uint8_t>(count);
    scan.ss = s[1 + 2 * count];
    scan.se = s[2 + 2 * count];
    scan.ah = static_cast<std::uint8_t>(s[3 + 2 * count] >> 4);
    scan.al = static_cast<std::uint8_t>(s[3 + 2 * count] & 15);
    scan.restart = im.restart;
    if ((scan.ss == 0 ? scan.se != 0 : (count != 1 || scan.se < scan.ss || scan.se > 63)) || scan.al > 13 ||
        (scan.ah != 0 && scan.al + 1 != scan.ah))
        return false;
    std::uint32_t per_mcu = 0;
    unsigned seen = 0;
    for (std::size_t i = 0; i < count; ++i) {
        std::size_t index = 0;
        while (index < im.f.components.size() && im.f.components[index].id != s[1 + 2 * i])
            ++index;
        if (index == im.f.components.size() || (seen >> index & 1) != 0)
            return false;
        seen |= 1u << index;
        scan.components[i] = static_cast<std::uint8_t>(index);
        const Component& c = im.f.components[index];
        per_mcu += std::uint32_t{c.h} * c.v;
        std::array<std::int8_t, 64>& precision = im.precision[index];
        if (scan.ss > 0 && precision[0] < 0)
            return false;
        for (std::size_t k = scan.ss; k <= scan.se; ++k) {
            if (scan.ah == 0 ? precision[k] >= 0 : precision[k] != scan.ah)
                return false;
            precision[k] = static_cast<std::int8_t>(scan.al);
        }
        if (scan.ss == 0 && scan.ah != 0)
            continue;  // a DC refinement scan writes plain bits
        const std::uint8_t table = scan.ss == 0 ? s[2 + 2 * i] >> 4 : s[2 + 2 * i] & 15;
        if (table > 3)
            return false;
        const std::uint8_t* source = (scan.ss == 0 ? im.dc : im.ac)[table];
        if (source == nullptr)
            return false;
        const auto known = static_cast<std::size_t>(std::find(im.sources.begin(), im.sources.end(), source) - im.sources.begin());
        if (known == im.sources.size()) {
            HuffmanTable t;
            if (!build_table(t, source, source + 16))
                return false;
            im.tables.push_back(t);
            im.sources.push_back(source);
        }
        scan.tables[i] = static_cast<std::uint16_t>(known);
    }
    if (count > 1 && per_mcu > kMaxBlocksPerMcu)
        return false;
    im.scans.push_back(std::move(scan));
    return true;
}

enum class Segments { kBad, kScan, kEnd };

// Parses the marker segments of a progressive image from data[p] on, up to
// and including a start of scan (kScan, the scan added to `im` and p after
// it), or up to an end of image marker or the end of `data` (kEnd, p there);
// kBad for anything this coder does not take.
inline Segments parse_progressive(std::span<const std::uint8_t> data, std::size_t& p, ProgressiveImage& im)
{
    for (;;) {
        if (p == data.size())
            return Segments::kEnd;
        if (data.size() - p < 2 || data[p] != 0xFF)
            return Segments::kBad;
        const std::uint8_t marker = data[p + 1];
        if (marker == kEndOfImage)
            return Segments::kEnd;
        if (data.size() - p < 4)
            return Segments::kBad;
        const std::size_t length = be16(&data[p + 2]);
        if (length < 2 || length > data.size() - p - 2)
            return Segments::kBad;
        const std::uint8_t* s = &data[p + 4];
        const std::size_t n = length - 2;
        if (marker == 0xC2) {
            if (im.frame || !read_progressive_frame(s, n, im.f))
                return Segments::kBad;
            im.frame = true;
            std::array<std::int8_t, 64> none;
            none.fill(-1);
            im.precision.assign(im.f.components.size(), none);
        } else if (marker == 0xC4) {
            for (std::size_t at = 0; at < n;) {
                if (n - at < 17)
                    return Segments::kBad;
                const std::uint8_t kind = s[at] >> 4, index = s[at] & 15;
                if (kind > 1 || index > 3)
                    return Segments::kBad;
                std::size_t total = 0;
                for (std::size_t i = 0; i < 16; ++i)
                    total += s[at + 1 + i];
                if (total > 256 || n - at - 17 < total)
                    return Segments::kBad;
                (kind == 0 ? im.dc : im.ac)[index] = s + at + 1;
                at += 17 + total;
            }
        } else if (marker == 0xDB) {
            if (!im.scans.empty())
                return Segments::kBad;
            for (std::size_t at = 0; at < n;) {
                const std::uint8_t precision = s[at] >> 4, index = s[at] & 15;
                const std::size_t size = precision == 0 ? 64 : 128;
                if (precision > 1 || index > 3 || n - at - 1 < size)
                    return Segments::kBad;
                for (std::size_t k = 0; k < 64; ++k)
                    im.f.quant[index][k] = static_cast<std::uint16_t>(precision == 0 ? s[at + 1 + k] : be16(s + at + 1 + 2 * k));
                at += 1 + size;
            }
        } else if (marker == 0xDD) {
            if (n != 2)
                return Segments::kBad;
            im.restart = be16(s);
        } else if (marker == 0xDA) {
            p += 2 + length;
            return read_progressive_scan(s, n, im) ? Segments::kScan : Segments::kBad;
        } else if (!((marker >= 0xE0 && marker <= 0xEF) || marker == 0xFE)) {
            return Segments::kBad;
        }
        p += 2 + length;
    }
}

// The MCUs of a scan: blocks of the component alone, or the image's MCUs.
inline std::uint64_t scan_mcus(const Frame& f, const Scan& s)
{
    if (s.count > 1)
        return std::uint64_t{f.mcus_x} * f.mcus_y;
    const Component& c = f.components[s.components[0]];
    return std::uint64_t{c.scan_x} * c.scan_y;
}

// Calls block(slot in the scan, the block's coefficients, MCU) for every
// block of scan `s` in its order, and restart(interval) before each restart
// interval but the first; stops at the first false.
template <class T, class Block, class Restart>
bool for_each_scan_block(const Frame& f, const Scan& s, T* coefficients, Block&& block, Restart&& restart)
{
    const auto restarts = [&](std::uint64_t m) { return s.restart == 0 || m == 0 || m % s.restart != 0 || restart(m / s.restart - 1); };
    if (s.count == 1) {
        const Component& c = f.components[s.components[0]];
        std::uint64_t m = 0;
        for (std::uint32_t y = 0; y < c.scan_y; ++y)
            for (std::uint32_t x = 0; x < c.scan_x; ++x, ++m)
                if (!restarts(m) || !block(std::size_t{0}, coefficients + (c.first + std::size_t{y} * c.blocks_x + x) * 64, m))
                    return false;
        return true;
    }
    std::uint64_t m = 0;
    for (std::uint32_t my = 0; my < f.mcus_y; ++my)
        for (std::uint32_t mx = 0; mx < f.mcus_x; ++mx, ++m) {
            if (!restarts(m))
                return false;
            for (std::size_t i = 0; i < s.count; ++i) {
                const Component& c = f.components[s.components[i]];
                for (std::uint32_t y = 0; y < c.v; ++y)
                    for (std::uint32_t x = 0; x < c.h; ++x)
                        if (!block(i, coefficients + (c.first + (std::size_t{my} * c.v + y) * c.blocks_x + std::size_t{mx} * c.h + x) * 64,
                                   m))
                            return false;
            }
        }
    return true;
}

// Decodes the entropy-coded data of scan `s` at the start of `data` into
// `coefficients`, sets s.trailer and adds to `ends` the blocks after which
// its end-of-band runs end; the size of the data with its trailing restart
// marker, or 0 when it is not data this coder takes.
inline std::size_t decode_progressive_scan(std::span<const std::uint8_t> data, const ProgressiveImage& im, Scan& s,
                                           std::int16_t* coefficients, std::vector<std::uint32_t>& ends)
{
    EntropyReader r(data.data(), data.data() + data.size());
    std::array<int, kMaxComponents> predictors{};
    std::uint32_t run = 0;  // blocks of the end-of-band run still to come, this one included
    const int one = 1 << s.al;
    const auto restart = [&](std::uint64_t interval) {
        predictors = {};
        return run == 0 && r.marker(static_cast<std::uint8_t>(kRestart0 + (interval & 7)));
    };
    const auto start_run = [&](int bits, std::uint64_t m) {
        run = (std::uint32_t{1} << bits) + r.bits(bits);
        ends.push_back(static_cast<std::uint32_t>(m + run - 1));
    };
    const auto refine = [&](std::int16_t& c) {
        if (r.bits(1) != 0 && (std::abs(c) & one) == 0)
            c = static_cast<std::int16_t>(c + (c > 0 ? one : -one));
    };
    bool ok = false;
    if (s.ss == 0 && s.ah == 0) {
        ok = for_each_scan_block(im.f, s, coefficients, [&](std::size_t slot, std::int16_t* b, std::uint64_t) {
            const int size = decode_symbol(r, im.tables[s.tables[slot]]);
            if (size < 0 || size > 11)
                return false;
            const int value = predictors[slot] + extend(r.bits(size), size);
            if (value < -(kMaxDc >> s.al) || value > kMaxDc >> s.al)
                return false;
            predictors[slot] = value;
            b[0] = static_cast<std::int16_t>(value * one);
            return true;
        }, restart);
    } else if (s.ss == 0) {
        ok = for_each_scan_block(im.f, s, coefficients, [&](std::size_t, std::int16_t* b, std::uint64_t) {
            if (r.bits(1) != 0)
                b[0] = static_cast<std::int16_t>(b[0] | one);
            return true;
        }, restart);
    } else if (s.ah == 0) {
        const HuffmanTable& table = im.tables[s.tables[0]];
        ok = for_each_scan_block(im.f, s, coefficients, [&](std::size_t, std::int16_t* b, std::uint64_t m) {
            if (run > 0) {
                --run;
                return true;
            }
            for (int k = s.ss; k <= s.se; ++k) {
                const int rs = decode_symbol(r, table);
                if (rs < 0)
                    return false;
                const int zeros = rs >> 4, size = rs & 15;
                if (size == 0) {
                    if (zeros == 15) {
                        k += 15;
                        if (k > s.se)
                            return false;
                        continue;
                    }
                    start_run(zeros, m);
                    --run;
                    return true;
                }
                k += zeros;
                if (k > s.se || size + s.al > 10)
                    return false;
                b[k] = static_cast<std::int16_t>(extend(r.bits(size), size) * one);
            }
            return true;
        }, restart);
    } else {
        const HuffmanTable& table = im.tables[s.tables[0]];
        ok = for_each_scan_block(im.f, s, coefficients, [&](std::size_t, std::int16_t* b, std::uint64_t m) {
            int k = s.ss;
            if (run == 0) {
                for (; k <= s.se; ++k) {
                    const int rs = decode_symbol(r, table);
                    if (rs < 0)
                        return false;
                    int zeros = rs >> 4;
                    const int size = rs & 15;
                    int value = 0;
                    if (size != 0) {
                        if (size != 1 || one > kMaxAc)
                            return false;
                        value = r.bits(1) != 0 ? one : -one;
                    } else if (zeros != 15) {
                        start_run(zeros, m);
                        break;
                    }
                    // Past the coefficients already non-zero, refining them,
                    // and `zeros` zero ones, to the next zero one.
                    for (;; ++k) {
                        if (k > s.se)
                            return false;
                        if (b[k] != 0)
                            refine(b[k]);
                        else if (zeros-- == 0)
                            break;
                    }
                    if (value != 0)
                        b[k] = static_cast<std::int16_t>(value);
                }
            }
            if (run > 0) {
                for (; k <= s.se; ++k)
                    if (b[k] != 0)
                        refine(b[k]);
                --run;
            }
            return true;
        }, restart);
    }
    if (!ok || run != 0 || r.overrun())
        return 0;
    s.trailer = 0;
    for (std::uint8_t m = 0; m < 8 && s.trailer == 0; ++m)
        if (r.marker(static_cast<std::uint8_t>(kRestart0 + m)))
            s.trailer = static_cast<std::uint8_t>(m + 1);
    const std::uint8_t* next = nullptr;
    if (!r.end(next))
        return 0;
    return static_cast<std::size_t>(next - data.data());
}

// A block after which an end-of-band run of an image's scan could end: the
// correction bits waiting, whether the run ends there and whether it must
// (a block with codes of its own comes next, a restart or the end of the
// scan), and whether the run is as long as it may be.
struct RunPoint {
    std::uint32_t block, waiting;
    bool end, forced, full;
};

// Sets s.waiting to the limit of waiting correction bits with which the rule
// ends the runs of `points` where they end most often (937 unless another
// does better), and s.exceptions to the points where it does not.
inline void choose_rule(Scan& s, const std::vector<RunPoint>& points)
{
    std::vector<std::uint32_t> on, ended;  // bits waiting where runs go on, where they end with no need to
    for (const RunPoint& p : points)
        if (!p.full && !(p.end && p.forced))
            (p.end ? ended : on).push_back(p.waiting);
    std::sort(on.begin(), on.end());
    std::sort(ended.begin(), ended.end());
    const auto misses = [&](std::uint32_t limit) {
        return static_cast<std::size_t>(on.end() - std::upper_bound(on.begin(), on.end(), limit)) +
               static_cast<std::size_t>(std::upper_bound(ended.begin(), ended.end(), limit) - ended.begin());
    };
    std::uint32_t best = kMaxWaitingBits;
    std::size_t fewest = misses(best);
    const auto consider = [&](std::uint32_t limit) {
        const std::size_t m = misses(limit);
        if (m < fewest || (m == fewest && best != kMaxWaitingBits && limit < best)) {
            fewest = m;
            best = limit;
        }
    };
    for (const std::uint32_t w : on)
        consider(w);
    for (const std::uint32_t w : ended)
        if (w > 0)
            consider(w - 1);
    s.waiting = best;
    s.exceptions.clear();
    for (const RunPoint& p : points)
        if (!(p.end && p.forced) && p.end != (p.full || p.waiting > best))
            s.exceptions.push_back(p.block);
}

// Writes the entropy-coded data of scan `s` from the image's coefficients,
// with its restart markers and its trailing restart marker, after the bytes
// in `out`; false when the coefficients do not fit the scan or its tables.
// The end-of-band runs end as described above, by s.waiting and
// s.exceptions. With `ends` (the blocks after which the runs of the image's
// own scan end, in order), the runs end there instead, and s.waiting and
// s.exceptions are set to the limit that fits them best and where they
// differ from the rule with it.
inline bool write_progressive_scan(const ProgressiveImage& im, Scan& s, const std::int16_t* coefficients, std::vector<std::uint8_t>& out,
                                   const std::vector<std::uint32_t>* ends)
{
    EntropyWriter w(out);
    std::array<int, kMaxComponents> predictors{};
    std::uint32_t run = 0;
    std::vector<std::uint8_t> waiting, own;  // correction bits: of the blocks in the run, of the block
    std::size_t next_exception = 0, next_end = 0;
    // With `ends`: after each block the run takes in, the bits waiting,
    // whether the image's run ends there and whether it must (a block with
    // codes of its own comes next, a restart or the end of the scan), and
    // whether the run is as long as it may be.
    std::vector<RunPoint> points;
    const auto forced = [&] {
        if (!points.empty() && points.back().end)
            points.back().forced = true;
    };
    const HuffmanTable* table = s.ss > 0 ? &im.tables[s.tables[0]] : nullptr;
    const auto put_symbol = [&](const HuffmanTable& t, int symbol) {
        const auto u = static_cast<std::size_t>(symbol);
        if (t.length[u] == 0)
            return false;
        w.put(t.code[u], t.length[u]);
        return true;
    };
    const auto put_bits = [&](const std::vector<std::uint8_t>& bits) {
        for (const std::uint8_t bit : bits)
            w.put(bit, 1);
    };
    const auto end_run = [&] {
        if (run == 0)
            return true;
        const int bits = std::bit_width(run) - 1;
        if (bits > 14 || !put_symbol(*table, bits << 4))
            return false;
        if (bits > 0)
            w.put(run & ((std::uint32_t{1} << bits) - 1), bits);
        put_bits(waiting);
        waiting.clear();
        run = 0;
        return true;
    };
    // A block with codes of its own: the run before it ends here anyway.
    const auto codes = [&] {
        forced();
        return end_run();
    };
    // After block m, which the run takes in.
    const auto in_run = [&](std::uint64_t m) {
        ++run;
        const bool full = run == kMaxRun;
        bool end = full || waiting.size() > s.waiting;
        if (ends != nullptr) {
            while (next_end < ends->size() && (*ends)[next_end] < m)
                ++next_end;
            end = next_end < ends->size() && (*ends)[next_end] == m;
            points.push_back({static_cast<std::uint32_t>(m), static_cast<std::uint32_t>(std::min<std::size_t>(waiting.size(), UINT32_MAX)), end,
                              false, full});
        } else {
            while (next_exception < s.exceptions.size() && s.exceptions[next_exception] < m)
                ++next_exception;
            if (next_exception < s.exceptions.size() && s.exceptions[next_exception] == m) {
                end = !end;
                ++next_exception;
            }
        }
        return !end || end_run();
    };
    const auto restart = [&](std::uint64_t interval) {
        forced();
        if (!end_run())
            return false;
        predictors = {};
        w.mark(static_cast<std::uint8_t>(kRestart0 + (interval & 7)));
        return true;
    };
    bool ok = false;
    if (s.ss == 0 && s.ah == 0) {
        ok = for_each_scan_block(im.f, s, coefficients, [&](std::size_t slot, const std::int16_t* b, std::uint64_t) {
            const int value = b[0] >> s.al;
            const int diff = value - predictors[slot];
            predictors[slot] = value;
            const int size = std::bit_width(static_cast<unsigned>(std::abs(diff)));
            if (size > 11 || !put_symbol(im.tables[s.tables[slot]], size))
                return false;
            if (size > 0)
                w.put(static_cast<std::uint32_t>(diff >= 0 ? diff : diff + (1 << size) - 1), size);
            return true;
        }, restart);
    } else if (s.ss == 0) {
        ok = for_each_scan_block(im.f, s, coefficients, [&](std::size_t, const std::int16_t* b, std::uint64_t) {
            w.put(static_cast<std::uint32_t>(b[0] >> s.al) & 1, 1);
            return true;
        }, restart);
    } else if (s.ah == 0) {
        ok = for_each_scan_block(im.f, s, coefficients, [&](std::size_t, const std::int16_t* b, std::uint64_t m) {
            int zeros = 0;
            bool coded = false;
            for (int k = s.ss; k <= s.se; ++k) {
                const int magnitude = std::abs(b[k]) >> s.al;
                if (magnitude == 0) {
                    ++zeros;
                    continue;
                }
                if (!coded) {
                    coded = true;
                    if (!codes())
                        return false;
                }
                for (; zeros > 15; zeros -= 16)
                    if (!put_symbol(*table, 0xF0))
                        return false;
                const int size = std::bit_width(static_cast<unsigned>(magnitude));
                if (size > 10 || !put_symbol(*table, zeros << 4 | size))
                    return false;
                w.put(static_cast<std::uint32_t>(b[k] < 0 ? ~magnitude & ((1 << size) - 1) : magnitude), size);
                zeros = 0;
            }
            return zeros == 0 || in_run(m);
        }, restart);
    } else {
        ok = for_each_scan_block(im.f, s, coefficients, [&](std::size_t, const std::int16_t* b, std::uint64_t m) {
            int last = -1;  // the last coefficient that becomes non-zero
            for (int k = s.ss; k <= s.se; ++k)
                if (std::abs(b[k]) >> s.al == 1)
                    last = k;
            int zeros = 0;
            own.clear();
            for (int k = s.ss; k <= s.se; ++k) {
                const int magnitude = std::abs(b[k]) >> s.al;
                if (magnitude == 0) {
                    ++zeros;
                    continue;
                }
                for (; zeros > 15 && k <= last; zeros -= 16) {
                    if (!codes() || !put_symbol(*table, 0xF0))
                        return false;
                    put_bits(own);
                    own.clear();
                }
                if (magnitude > 1) {
                    own.push_back(static_cast<std::uint8_t>(magnitude & 1));
                    continue;
                }
                if (!codes() || !put_symbol(*table, zeros << 4 | 1))
                    return false;
                w.put(b[k] < 0 ? 0 : 1, 1);
                put_bits(own);
                own.clear();
                zeros = 0;
            }
            if (zeros == 0 && own.empty())
                return true;
            waiting.insert(waiting.end(), own.begin(), own.end());
            return in_run(m);
        }, restart);
    }
    if (!ok || !codes())
        return false;
    if (ends != nullptr)
        choose_rule(s, points);
    if (s.trailer != 0)
        w.mark(static_cast<std::uint8_t>(kRestart0 + s.trailer - 1));
    else
        w.flush();
    w.finish();
    return true;
}

// Whether every coefficient is one the model takes.
inline bool coefficients_fit(const std::vector<std::int16_t>& coefficients)
{
    for (std::size_t i = 0; i < coefficients.size(); i += 64) {
        if (coefficients[i] < -kMaxDc || coefficients[i] > kMaxDc)
            return false;
        for (std::size_t k = 1; k < 64; ++k)
            if (coefficients[i + k] < -kMaxAc || coefficients[i + k] > kMaxAc)
                return false;
    }
    return true;
}

// The code of a progressive image region `data`: a varint with the size of
// its marker segments, those segments (without the entropy-coded data
// between them), per scan a byte with its trailing restart marker (as for
// sequential images), for a refinement scan of AC coefficients a varint with
// its limit of waiting correction bits, a varint with the number of its
// exceptions and a varint per exception, the first its block and each other
// the blocks after the one before; then the bands as for sequential images. Nothing when it
// is not an image this coder takes or does not encode back into its bytes.
inline std::vector<std::uint8_t> encode_progressive(std::span<const std::uint8_t> data)
{
    ProgressiveImage im;
    std::vector<std::uint8_t> kept;
    std::vector<std::span<const std::uint8_t>> scans;  // the entropy-coded data of each, its trailer included
    std::vector<std::vector<std::uint32_t>> ends;
    std::vector<std::int16_t> coefficients;
    std::size_t p = 0;
    for (;;) {
        const std::size_t start = p;
        const Segments segments = parse_progressive(data, p, im);
        if (segments == Segments::kBad)
            return {};
        kept.insert(kept.end(), data.begin() + static_cast<std::ptrdiff_t>(start), data.begin() + static_cast<std::ptrdiff_t>(p));
        if (segments == Segments::kEnd)
            break;
        Scan& s = im.scans.back();
        s.header_end = kept.size();
        // A first DC scan takes at least a bit per block.
        if (im.scans.size() == 1) {
            if (im.f.blocks > 8 * static_cast<std::uint64_t>(data.size()))
                return {};
            coefficients.assign(static_cast<std::size_t>(im.f.blocks) * 64, 0);
        }
        ends.emplace_back();
        const std::size_t size = decode_progressive_scan(data.subspan(p), im, s, coefficients.data(), ends.back());
        if (size == 0)
            return {};
        scans.push_back(data.subspan(p, size));
        p += size;
    }
    if (im.scans.empty() || data.size() - p != 2 || data[p] != 0xFF || data[p + 1] != kEndOfImage || !coefficients_fit(coefficients))
        return {};
    for (const std::array<std::int8_t, 64>& precision : im.precision)
        if (precision[0] < 0)
            return {};
    // The scans written again, on threads of their own while the bands are
    // coded: by the rule first, and when that does not give the image's own
    // data, with the limit and the exceptions that its runs need.
    auto same = std::async(std::launch::async, [&] {
        std::atomic<bool> good{true};
        sensor_detail::for_each_band(im.scans.size(), [&](std::size_t i) {
            Scan& s = im.scans[i];
            std::vector<std::uint8_t> again;
            again.reserve(scans[i].size());
            const auto written = [&] {
                return again.size() == scans[i].size() && std::equal(again.begin(), again.end(), scans[i].begin());
            };
            if (!good || (write_progressive_scan(im, s, coefficients.data(), again, nullptr) && written()))
                return;
            again.clear();
            if (s.ss == 0 || !write_progressive_scan(im, s, coefficients.data(), again, &ends[i]))
                good = false;
            again.clear();
            if (!good || !write_progressive_scan(im, s, coefficients.data(), again, nullptr) || !written())
                good = false;
        });
        return good.load();
    });
    const std::vector<std::uint32_t> starts = band_starts(im.f);
    std::vector<std::vector<std::uint8_t>> bands(starts.size());
    sensor_detail::for_each_band(starts.size(), [&](std::size_t i) {
        const std::uint32_t end = i + 1 < starts.size() ? starts[i + 1] : im.f.mcus_y;
        RangeEncoder coder;
        (void)code_band(coder, im.f, whole_view(im.f, coefficients.data(), starts[i], end));
        bands[i] = coder.finish();
    });
    if (!same.get())
        return {};
    std::vector<std::uint8_t> out;
    write_varint(out, kept.size());
    out.insert(out.end(), kept.begin(), kept.end());
    for (const Scan& s : im.scans) {
        out.push_back(s.trailer);
        if (s.ss > 0 && s.ah > 0)
            write_varint(out, s.waiting);
        write_varint(out, s.exceptions.size());
        for (std::size_t i = 0; i < s.exceptions.size(); ++i)
            write_varint(out, i == 0 ? s.exceptions[0] : s.exceptions[i] - s.exceptions[i - 1] - 1);
    }
    write_varint(out, bands.size());
    for (const std::vector<std::uint8_t>& b : bands)
        write_varint(out, b.size());
    for (const std::vector<std::uint8_t>& b : bands)
        out.insert(out.end(), b.begin(), b.end());
    return out;
}

// Decodes a code of encode_progressive into `out`, the region it was made
// from; false when the code does not make exactly `out.size()` bytes.
inline bool decode_progressive(std::span<const std::uint8_t> code, std::span<std::uint8_t> out)
{
    std::size_t at = 0;
    std::uint64_t size = 0, count = 0;
    if (!read_varint(code, at, size) || size > code.size() - at || size > out.size())
        return false;
    const std::span<const std::uint8_t> kept = code.subspan(at, static_cast<std::size_t>(size));
    at += static_cast<std::size_t>(size);
    ProgressiveImage im;
    for (std::size_t p = 0;;) {
        const Segments segments = parse_progressive(kept, p, im);
        if (segments == Segments::kBad || (segments == Segments::kEnd && p != kept.size()))
            return false;
        if (segments == Segments::kEnd)
            break;
        im.scans.back().header_end = p;
    }
    // A first DC scan takes at least a bit per block.
    if (im.scans.empty() || im.f.blocks > 8 * static_cast<std::uint64_t>(out.size()))
        return false;
    for (const std::array<std::int8_t, 64>& precision : im.precision)
        if (precision[0] < 0)
            return false;
    for (Scan& s : im.scans) {
        if (at >= code.size() || code[at] > 8)
            return false;
        s.trailer = code[at++];
        std::uint64_t waiting = kMaxWaitingBits;
        if (s.ss > 0 && s.ah > 0 && (!read_varint(code, at, waiting) || waiting > UINT32_MAX))
            return false;
        s.waiting = static_cast<std::uint32_t>(waiting);
        const std::uint64_t blocks = scan_mcus(im.f, s);
        if (!read_varint(code, at, count) || count > (s.ss > 0 ? blocks : 0))
            return false;
        std::uint64_t block = 0;
        for (std::uint64_t i = 0; i < count; ++i) {
            std::uint64_t step = 0;
            if (!read_varint(code, at, step) || step >= blocks - block)
                return false;
            block += step;
            s.exceptions.push_back(static_cast<std::uint32_t>(block++));
        }
    }
    const std::vector<std::uint32_t> starts = band_starts(im.f);
    if (!read_varint(code, at, count) || count != starts.size())
        return false;
    std::vector<std::uint64_t> sizes(starts.size());
    for (std::uint64_t& s : sizes)
        if (!read_varint(code, at, s) || s > code.size())
            return false;
    std::vector<std::span<const std::uint8_t>> codes;
    for (const std::uint64_t s : sizes) {
        if (s > code.size() - at)
            return false;
        codes.push_back(code.subspan(at, static_cast<std::size_t>(s)));
        at += static_cast<std::size_t>(s);
    }
    if (at != code.size())
        return false;
    try {
        std::vector<std::int16_t> coefficients(static_cast<std::size_t>(im.f.blocks) * 64);
        std::atomic<bool> fits{true};
        sensor_detail::for_each_band(starts.size(), [&](std::size_t i) {
            const std::uint32_t end = i + 1 < starts.size() ? starts[i + 1] : im.f.mcus_y;
            RangeDecoder coder(codes[i]);
            if (!code_band(coder, im.f, whole_view(im.f, coefficients.data(), starts[i], end)) || coder.overrun() != 0)
                fits = false;
        });
        if (!fits)
            return false;
        std::vector<std::vector<std::uint8_t>> written(im.scans.size());
        std::atomic<bool> good{true};
        sensor_detail::for_each_band(im.scans.size(), [&](std::size_t i) {
            if (good && !write_progressive_scan(im, im.scans[i], coefficients.data(), written[i], nullptr))
                good = false;
        });
        std::uint64_t total = kept.size() + 2;
        for (const std::vector<std::uint8_t>& w : written)
            total += w.size();
        if (!good || total != out.size())
            return false;
        auto o = out.begin();
        std::size_t from = 0;
        for (std::size_t i = 0; i < im.scans.size(); ++i) {
            o = std::copy(kept.begin() + static_cast<std::ptrdiff_t>(from),
                          kept.begin() + static_cast<std::ptrdiff_t>(im.scans[i].header_end), o);
            o = std::copy(written[i].begin(), written[i].end(), o);
            from = im.scans[i].header_end;
        }
        o = std::copy(kept.begin() + static_cast<std::ptrdiff_t>(from), kept.end(), o);
        *o++ = 0xFF;
        *o = kEndOfImage;
        return true;
    } catch (const std::bad_alloc&) {
        return false;
    }
}

// The size of the progressive image region at the start of `data`, its
// segments and scans up to and including the end of image marker, or 0 when
// it does not look like one this coder takes.
inline std::size_t progressive_region_size(std::span<const std::uint8_t> data)
{
    ProgressiveImage im;
    for (std::size_t p = 0;;) {
        const Segments segments = parse_progressive(data, p, im);
        if (segments == Segments::kBad || p == data.size())
            return 0;
        if (segments == Segments::kEnd)
            return im.scans.empty() ? 0 : p + 2;
        // The scan ends at the first marker other than a restart.
        for (;;) {
            const auto* q = static_cast<const std::uint8_t*>(std::memchr(data.data() + p, 0xFF, data.size() - p));
            if (q == nullptr || data.data() + data.size() - q < 2)
                return 0;
            p = static_cast<std::size_t>(q - data.data());
            if (q[1] != 0 && (q[1] < kRestart0 || q[1] >= kRestart0 + 8))
                break;
            p += 2;
        }
    }
}

}  // namespace jpeg_detail

// Where the JPEG image region (see the top of this file) of a start of image
// marker at `soi` begins and how long it is, when the image looks like one
// this coder takes; the coder itself makes sure.
inline bool jpeg_region_at(std::span<const std::uint8_t> data, std::size_t soi, std::uint64_t& offset, std::uint64_t& size)
{
    using namespace jpeg_detail;
    std::size_t p = soi + 2;
    while (data.size() - p >= 4 && data[p] == 0xFF && ((data[p + 1] >= 0xE0 && data[p + 1] <= 0xEF) || data[p + 1] == 0xFE)) {
        const std::size_t length = be16(&data[p + 2]);
        if (length < 2 || length > data.size() - p - 2)
            return false;
        p += 2 + length;
    }
    if (p >= data.size())
        return false;
    if (frame_marker(data.subspan(p)) == 0xC2) {
        const std::size_t n = progressive_region_size(data.subspan(p));
        offset = p;
        size = n;
        return n != 0;
    }
    Frame f;
    if (!parse_frame(data.subspan(p), f))
        return false;
    // The scan ends at the first marker other than a restart.
    const std::uint8_t* q = data.data() + p + f.header_size;
    const std::uint8_t* end = data.data() + data.size();
    for (;;) {
        q = static_cast<const std::uint8_t*>(std::memchr(q, 0xFF, static_cast<std::size_t>(end - q)));
        if (q == nullptr || end - q < 2)
            return false;
        const std::uint8_t m = q[1];
        if (m == 0 || (m >= kRestart0 && m < kRestart0 + 8)) {
            q += 2;
            continue;
        }
        if (m != kEndOfImage)
            return false;
        offset = p;
        size = static_cast<std::uint64_t>(q + 2 - (data.data() + p));
        return true;
    }
}

struct JpegRegion {
    std::uint64_t offset = 0;
    std::uint64_t size = 0;
};

inline constexpr std::uint64_t kMinJpegBytes = 4096;

namespace jpeg_detail {

inline bool overlaps(const std::vector<JpegRegion>& taken, std::uint64_t offset, std::uint64_t size)
{
    return std::any_of(taken.begin(), taken.end(),
                       [&](const JpegRegion& t) { return offset < t.offset + t.size && t.offset < offset + size; });
}

// Adds the JPEG image regions in data[begin, end) to `found`, in order; with
// `nested`, also those in the application segments of each image (where
// thumbnails sit).
inline void find_regions(std::span<const std::uint8_t> data, std::size_t begin, std::size_t end, const std::vector<JpegRegion>& taken,
                         std::vector<JpegRegion>& found, bool nested)
{
    for (std::size_t p = begin; end - p >= 3;) {
        const auto* hit = static_cast<const std::uint8_t*>(std::memchr(data.data() + p, 0xFF, end - p));
        if (hit == nullptr)
            return;
        p = static_cast<std::size_t>(hit - data.data());
        if (end - p < 3)
            return;
        const auto inside =
            std::find_if(taken.begin(), taken.end(), [&](const JpegRegion& t) { return p >= t.offset && p - t.offset < t.size; });
        if (inside != taken.end()) {
            p = static_cast<std::size_t>(inside->offset + inside->size);
            continue;
        }
        std::uint64_t offset = 0, size = 0;
        if (hit[1] != 0xD8 || hit[2] != 0xFF || !jpeg_region_at(data.first(end), p, offset, size) || size < kMinJpegBytes ||
            overlaps(taken, offset, size)) {
            ++p;
            continue;
        }
        if (nested)
            find_regions(data, p + 2, static_cast<std::size_t>(offset), taken, found, false);
        found.push_back({offset, size});
        p = static_cast<std::size_t>(offset + size);
    }
}

}  // namespace jpeg_detail

// The regions (see the top of this file) of the JPEG images in `data` that
// look like ones this coder takes, of kMinJpegBytes bytes or more, in order,
// outside the regions `taken` (in order); the encoder makes sure of each.
inline std::vector<JpegRegion> find_jpeg_regions(std::span<const std::uint8_t> data, const std::vector<JpegRegion>& taken)
{
    std::vector<JpegRegion> found;
    jpeg_detail::find_regions(data, 0, data.size(), taken, found, true);
    return found;
}

// The code of a JPEG image region `data` (see the top of this file), or
// nothing when it is not one this coder takes or its coefficients do not
// encode back into exactly its bytes.
inline std::vector<std::uint8_t> encode_jpeg(std::span<const std::uint8_t> data)
{
    using namespace jpeg_detail;
    if (frame_marker(data) == 0xC2)
        return encode_progressive(data);
    Frame f;
    // Every block takes at least two bits of the scan.
    if (!parse_frame(data, f) || f.blocks > 4 * static_cast<std::uint64_t>(data.size()))
        return {};
    std::vector<std::int16_t> coefficients;
    const std::span<const std::uint8_t> scan = data.subspan(f.header_size);
    if (decode_scan(scan, f, coefficients) != scan.size())
        return {};
    // The data written again, on a thread of its own while the bands are coded.
    auto same = std::async(std::launch::async, [&] {
        std::vector<std::uint8_t> again;
        again.reserve(scan.size());
        ScanWriter writer(f, again);
        if (!writer.write(whole_view(f, coefficients.data(), 0, f.mcus_y)))
            return false;
        writer.finish();
        return again.size() == scan.size() && std::equal(again.begin(), again.end(), scan.begin());
    });
    const std::vector<std::uint32_t> starts = band_starts(f);
    std::vector<std::vector<std::uint8_t>> bands(starts.size());
    sensor_detail::for_each_band(starts.size(), [&](std::size_t i) {
        const std::uint32_t end = i + 1 < starts.size() ? starts[i + 1] : f.mcus_y;
        RangeEncoder coder;
        (void)code_band(coder, f, whole_view(f, coefficients.data(), starts[i], end));
        bands[i] = coder.finish();
    });
    if (!same.get())
        return {};
    std::vector<std::uint8_t> out;
    write_varint(out, f.header_size);
    out.insert(out.end(), data.begin(), data.begin() + static_cast<std::ptrdiff_t>(f.header_size));
    out.push_back(f.trailer);
    write_varint(out, bands.size());
    for (const std::vector<std::uint8_t>& b : bands)
        write_varint(out, b.size());
    for (const std::vector<std::uint8_t>& b : bands)
        out.insert(out.end(), b.begin(), b.end());
    return out;
}

// Decodes a code of encode_jpeg into `out`, the region it was made from;
// false when the code does not make exactly `out.size()` bytes.
inline bool decode_jpeg(std::span<const std::uint8_t> code, std::span<std::uint8_t> out)
{
    using namespace jpeg_detail;
    std::size_t at = 0;
    std::uint64_t header = 0, count = 0;
    if (!read_varint(code, at, header) || header > code.size() - at || header > out.size())
        return false;
    const std::span<const std::uint8_t> segments = code.subspan(at, static_cast<std::size_t>(header));
    at += static_cast<std::size_t>(header);
    if (frame_marker(segments) == 0xC2)
        return decode_progressive(code, out);
    Frame f;
    // Every block takes at least two bits of the scan.
    if (!parse_frame(segments, f) || f.header_size != header || f.blocks > 4 * static_cast<std::uint64_t>(out.size()) ||
        at >= code.size() || code[at] > 8)
        return false;
    f.trailer = code[at++];
    const std::vector<std::uint32_t> starts = band_starts(f);
    if (!read_varint(code, at, count) || count != starts.size())
        return false;
    std::vector<std::uint64_t> sizes(starts.size());
    for (std::uint64_t& s : sizes)
        if (!read_varint(code, at, s) || s > code.size())
            return false;
    std::vector<std::span<const std::uint8_t>> codes;
    for (const std::uint64_t s : sizes) {
        if (s > code.size() - at)
            return false;
        codes.push_back(code.subspan(at, static_cast<std::size_t>(s)));
        at += static_cast<std::size_t>(s);
    }
    if (at != code.size())
        return false;
    std::copy(segments.begin(), segments.end(), out.begin());
    const std::size_t scan_size = out.size() - segments.size();
    std::vector<std::uint8_t> scan;
    scan.reserve(scan_size);
    ScanWriter writer(f, scan);
    // Worker threads decode the bands, at most a window of them ahead of the
    // one written, while this thread writes them in order: memory holds the
    // window, and writing hides behind decoding.
    std::size_t per_mcu_row = 0;
    for (const Component& c : f.components)
        per_mcu_row += std::size_t{c.v} * c.blocks_x;
    const std::size_t bands = starts.size();
    const std::size_t threads = std::clamp<std::size_t>(std::thread::hardware_concurrency(), 1, bands);
    const std::size_t window = 2 * threads;
    std::vector<std::vector<std::int16_t>> blocks(bands);
    std::vector<BandView> views(bands);
    std::vector<char> state(bands, 0);  // 0 not yet decoded, 1 decoded, 2 does not fit
    std::mutex mutex;
    std::condition_variable changed;
    std::size_t written = 0;
    bool stop = false;
    std::atomic<std::size_t> next{0};
    const auto decode_band = [&](std::size_t band) {
        const std::uint32_t end = band + 1 < bands ? starts[band + 1] : f.mcus_y;
        const std::uint32_t rows = end - starts[band];
        blocks[band].assign(std::size_t{rows} * per_mcu_row * 64, 0);
        BandView& v = views[band];
        v.first_row = starts[band];
        v.rows = rows;
        std::size_t offset = 0;
        for (std::size_t k = 0; k < f.components.size(); ++k) {
            v.base[k] = blocks[band].data() + offset;
            offset += std::size_t{rows} * f.components[k].v * f.components[k].blocks_x * 64;
        }
        RangeDecoder coder(codes[band]);
        return code_band(coder, f, v) && coder.overrun() == 0;
    };
    const auto worker = [&] {
        for (std::size_t band = next++; band < bands; band = next++) {
            {
                std::unique_lock lock(mutex);
                changed.wait(lock, [&] { return stop || band < written + window; });
                if (stop)
                    return;
            }
            bool ok = false;
            try {
                ok = decode_band(band);
            } catch (...) {  // out of memory: the band does not decode
                ok = false;
            }
            {
                const std::lock_guard lock(mutex);
                state[band] = ok ? 1 : 2;
            }
            changed.notify_all();
        }
    };
    std::vector<std::thread> pool;
    for (std::size_t t = 0; t < threads; ++t)
        pool.emplace_back(worker);
    bool good = true;
    for (std::size_t band = 0; band < bands && good; ++band) {
        {
            std::unique_lock lock(mutex);
            changed.wait(lock, [&] { return state[band] != 0; });
        }
        good = state[band] == 1 && writer.write(views[band]) && writer.size() <= scan_size;
        blocks[band] = {};
        {
            const std::lock_guard lock(mutex);
            written = band + 1;
            stop = !good;
        }
        changed.notify_all();
    }
    {
        const std::lock_guard lock(mutex);
        stop = true;
    }
    changed.notify_all();
    for (std::thread& t : pool)
        t.join();
    if (!good)
        return false;
    writer.finish();
    if (scan.size() != scan_size)
        return false;
    std::copy(scan.begin(), scan.end(), out.begin() + static_cast<std::ptrdiff_t>(segments.size()));
    return true;
}

}  // namespace flz::detail
