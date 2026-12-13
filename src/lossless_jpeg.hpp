// Lossless JPEG (ITU T.81, the lossless process with Huffman codes), the
// compression that Canon CR2 files, most compressed DNG files, Sony's lossless
// ARW files and others use for their sensor data: each sample is predicted
// from the samples to its left and above, and the difference is coded with
// Huffman codes.
//
// Frames taken: marker C3, 2 to 16 bits per sample, 1 to 4 components each
// with sampling factors 1, every component in the one scan, predictors 1 to
// 7, any point transform, no restart interval. A Huffman table may give a
// size more than one code; which one is written, the first or the last, is
// the caller's choice. The samples of a frame are
// held row by row, the components of each column side by side, as the scan
// codes them.
//
// The difference of a sample from its prediction is taken modulo 2^16 into
// -32767..32768; its size (0 to 16) is coded with the component's Huffman
// table, then, for sizes 1 to 15, its low bits (negative differences less
// one); a size of 16 means 32768 and has no bits after it. The first sample of
// the frame is predicted from 2^(bits - transform - 1), the rest of the first
// row from the sample to the left, the first sample of each other row from
// the one above. The data is padded with 1 bits to a whole byte (with 0 bits
// by some encoders), and an FF byte in it is followed by a 00.
#pragma once

#include <array>
#include <bit>
#include <cstdint>
#include <span>
#include <vector>

#include "jpeg_coding.hpp"

namespace flz::detail {

struct LosslessFrame {
    std::uint32_t bits = 0;        // per sample
    std::uint32_t rows = 0;        // lines of the frame
    std::uint32_t columns = 0;     // samples per line of each component
    std::uint32_t components = 0;  // 1 to 4
    std::uint32_t predictor = 0;   // 1 to 7
    std::uint32_t transform = 0;   // point transform
    std::array<std::uint8_t, 4> table_of{};  // Huffman table of each component
    std::array<jpeg_detail::HuffmanTable, 4> tables{};
    std::size_t header_size = 0;  // bytes from the start of image marker to the end of the start of scan segment
    bool repeats = false;         // a Huffman table gives a size more than one code

    std::uint64_t samples() const { return std::uint64_t{rows} * columns * components; }
    std::uint64_t row_samples() const { return std::uint64_t{columns} * components; }
};

namespace lossless_jpeg_detail {

using jpeg_detail::be16;

// The prediction of sample `i` of a frame (column x, row y) from the samples
// before it; `row` samples per row, `n` components.
FLZ_ALWAYS_INLINE int predict(const std::uint16_t* s, std::size_t i, std::uint32_t x, std::uint32_t y, std::size_t n,
                              std::size_t row, std::uint32_t predictor, int initial)
{
    if (y == 0)
        return x == 0 ? initial : s[i - n];
    if (x == 0)
        return s[i - row];
    const int a = s[i - n], b = s[i - row], c = s[i - row - n];
    switch (predictor) {
        case 1: return a;
        case 2: return b;
        case 3: return c;
        case 4: return a + b - c;
        case 5: return a + ((b - c) >> 1);
        case 6: return b + ((a - c) >> 1);
        default: return (a + b) >> 1;
    }
}

}  // namespace lossless_jpeg_detail

// Reads the markers of a lossless JPEG frame at the start of `data`, up to and
// including its start of scan; false when it is not one taken (see the top of
// the file). Application and comment segments may come among them. A size
// with more than one code is written with its last code when `last_code`,
// else with its first.
inline bool parse_lossless_frame(std::span<const std::uint8_t> data, LosslessFrame& f, bool last_code = false)
{
    using namespace jpeg_detail;
    f = LosslessFrame{};
    if (data.size() < 4 || data[0] != 0xFF || data[1] != 0xD8)
        return false;
    std::array<std::uint8_t, 4> ids{};
    bool frame = false;
    std::size_t p = 2;
    for (;;) {
        if (data.size() - p < 4 || data[p] != 0xFF)
            return false;
        const std::uint8_t m = data[p + 1];
        const std::size_t length = be16(&data[p + 2]);
        if (length < 2 || length > data.size() - p - 2)
            return false;
        const std::uint8_t* s = &data[p + 4];
        const std::size_t n = length - 2;
        switch (m) {
            case 0xC3: {
                if (frame || n < 6)
                    return false;
                f.bits = s[0];
                f.rows = be16(s + 1);
                f.columns = be16(s + 3);
                f.components = s[5];
                if (f.bits < 2 || f.bits > 16 || f.rows == 0 || f.columns == 0 || f.components < 1 || f.components > 4 ||
                    n != 6 + 3 * std::size_t{f.components})
                    return false;
                for (std::uint32_t c = 0; c < f.components; ++c) {
                    ids[c] = s[6 + 3 * c];
                    if (s[7 + 3 * c] != 0x11)
                        return false;
                }
                frame = true;
                break;
            }
            case 0xC4: {
                for (std::size_t q = 0; q < n;) {
                    if (n - q < 17 || (s[q] >> 4) != 0 || (s[q] & 15) > 3)
                        return false;
                    std::size_t total = 0;
                    for (std::size_t k = 0; k < 16; ++k)
                        total += s[q + 1 + k];
                    if (total > 256 || n - q - 17 < total ||
                        !build_table(f.tables[s[q] & 15], s + q + 1, s + q + 17, last_code ? Repeats::kLastCode : Repeats::kFirstCode))
                        return false;
                    std::array<bool, 256> seen{};
                    for (std::size_t k = 0; k < total; ++k) {
                        f.repeats = f.repeats || seen[s[q + 17 + k]];
                        seen[s[q + 17 + k]] = true;
                    }
                    q += 17 + total;
                }
                break;
            }
            case 0xDD:
                if (n != 2 || be16(s) != 0)
                    return false;
                break;
            case 0xDA: {
                if (!frame || n < 1 || s[0] != f.components || n != 4 + 2 * std::size_t{f.components})
                    return false;
                for (std::uint32_t c = 0; c < f.components; ++c) {
                    if (s[1 + 2 * c] != ids[c] || (s[2 + 2 * c] >> 4) > 3 || !f.tables[s[2 + 2 * c] >> 4].present)
                        return false;
                    f.table_of[c] = static_cast<std::uint8_t>(s[2 + 2 * c] >> 4);
                }
                const std::size_t e = 1 + 2 * std::size_t{f.components};
                f.predictor = s[e];
                f.transform = s[e + 2] & 15;
                if (f.predictor < 1 || f.predictor > 7 || (s[e + 2] >> 4) != 0 || f.transform >= f.bits)
                    return false;
                f.header_size = p + 2 + length;
                return true;
            }
            default:
                if ((m < 0xE0 || m > 0xEF) && m != 0xFE)
                    return false;
                break;
        }
        p += 2 + length;
    }
}

// The size of the entropy-coded data at the start of `scan`: up to the first
// marker (an FF byte not followed by 00), or all of it.
inline std::size_t lossless_scan_size(std::span<const std::uint8_t> scan)
{
    for (std::size_t i = 0; i + 1 < scan.size(); ++i)
        if (scan[i] == 0xFF && scan[i + 1] != 0)
            return i;
    return scan.size();
}

// Decodes the scan at the start of `scan` into `out` (f.samples() samples);
// false when its codes do not make the frame's samples.
inline bool decode_lossless(std::span<const std::uint8_t> scan, const LosslessFrame& f, std::uint16_t* out)
{
    using namespace jpeg_detail;
    using lossless_jpeg_detail::predict;
    EntropyReader r(scan.data(), scan.data() + scan.size());
    const std::size_t n = f.components, row = f.row_samples();
    const int initial = 1 << (f.bits - f.transform - 1);
    std::size_t i = 0;
    for (std::uint32_t y = 0; y < f.rows; ++y)
        for (std::uint32_t x = 0; x < f.columns; ++x)
            for (std::size_t c = 0; c < n; ++c, ++i) {
                const int size = decode_symbol(r, f.tables[f.table_of[c]]);
                if (size < 0 || size > 16)
                    return false;
                const int difference = size == 16 ? 32768 : extend(r.bits(size), size);
                out[i] = static_cast<std::uint16_t>(predict(out, i, x, y, n, row, f.predictor, initial) + difference);
            }
    return !r.overrun();
}

// Appends the entropy-coded data of `samples` (f.samples() of them) to `out`,
// padded to a whole byte with 1 bits (0 bits when `zero_padded`, as some
// encoders do); false when a size has no code in its table.
inline bool encode_lossless(const LosslessFrame& f, const std::uint16_t* samples, std::vector<std::uint8_t>& out,
                            bool zero_padded = false)
{
    using namespace jpeg_detail;
    using lossless_jpeg_detail::predict;
    EntropyWriter w(out);
    const std::size_t n = f.components, row = f.row_samples();
    const int initial = 1 << (f.bits - f.transform - 1);
    std::size_t i = 0;
    for (std::uint32_t y = 0; y < f.rows; ++y)
        for (std::uint32_t x = 0; x < f.columns; ++x)
            for (std::size_t c = 0; c < n; ++c, ++i) {
                const HuffmanTable& t = f.tables[f.table_of[c]];
                int d = (samples[i] - predict(samples, i, x, y, n, row, f.predictor, initial)) & 0xFFFF;
                if (d > 32768)
                    d -= 65536;
                const int size = d == 0 ? 0 : std::bit_width(static_cast<std::uint32_t>(d < 0 ? -d : d));
                if (t.length[static_cast<std::size_t>(size)] == 0)
                    return false;
                w.put(t.code[static_cast<std::size_t>(size)], t.length[static_cast<std::size_t>(size)]);
                if (size > 0 && size < 16)
                    w.put(static_cast<std::uint32_t>(d < 0 ? d - 1 : d) & ((std::uint32_t{1} << size) - 1), size);
            }
    w.flush(zero_padded);
    w.finish();
    return true;
}

}  // namespace flz::detail
