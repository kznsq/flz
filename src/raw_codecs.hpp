// Sensor data stored otherwise than as two bytes per sample: packed in fewer
// bits, or compressed with lossless JPEG (lossless_jpeg.hpp). The data is
// turned into its samples, which sensor_coding.hpp codes, and on decoding the
// samples are turned into exactly the same bytes again; the encoder takes a
// region only when they are.
//
// The data comes in pieces, strips or tiles, each holding a rectangle of the
// image, one after the other in the file, perhaps with bytes between them. The
// pieces lie on a grid: `across` side by side, each `piece_width` samples
// wide and `piece_height` rows high, the last row of pieces cut at the image's
// height (strips) or the image padded to whole tiles (tiles). The samples
// coded are those of the grid, padding included, without the low bits that
// are 0 in every sample (`shift` of them).
//
// The pieces come in the file row by row of the grid, or, with
// `columns_first`, column by column, or in the order `piece_order` lists.
//
// Packed data: each piece holds its rows one after the other, each sample in
// `bits` bits, the most significant bit first in each byte, the least
// significant first, or the most significant first in little-endian words of
// 16 or 32 bits; with `row_bytes` every row takes that many bytes, its
// samples first. The bits after
// the last sample of a row or a piece are 0.
//
// Nikon's compressed data (nikon_coding.hpp): one piece; the samples are its
// values plus `offset`, which keeps the lossy kinds' values below 0 in range.
// The tail begins with the last byte the codes do not fill.
//
// Olympus's compressed data (olympus_coding.hpp): one piece, whose head is the
// 7 bytes before the codes; the tail begins as Nikon's does. `escape_bit` is
// the bit the coding drops.
//
// Sony's compressed data (sony_coding.hpp): one piece, one byte per sample;
// the blocks written with the places they name and those kept as they are
// are listed in the parameters; the tail is what the piece holds past
// width x height bytes.
//
// Panasonic's compressed data (panasonic_coding.hpp): one piece; the groups
// of three with another shift than the smallest and the samples kept with a
// step of 0 are listed in the parameters, with the count of blocks; the tail
// begins with the last block.
//
// Phase One's compressed data (phase_one_coding.hpp): one piece per row; the
// groups whose length the camera chose otherwise than the rule are listed;
// each tail begins with the row's last word.
//
// Lossless JPEG: each piece is a frame whose samples fill the piece row by
// row (the frame's rows need not be the piece's), or, for a frame of four
// components half the piece's width and height, two by two: the components
// of each column of the frame fill a square of two rows and two columns, row
// by row. Canon's CR2 files cut the image into vertical slices: the frame's
// samples fill the first slice row by row from the top, then the next; the
// slices but the last are `slices[1]` wide.
//
// What the stream holds besides the samples (CodecParams, write_codec_params):
// varints of the grid (width, height, piece width and height, pieces across,
// pieces), the order (packed: 0 most significant bit first, 1 least
// significant bit first, 2 and 3 most significant bit first in words of 16
// and 32 bits; lossless JPEG: 0 row by row, 1 two by two), the bits per
// sample, the flags (2: columns first, 4: a size with more
// than one code in a Huffman table is written with its last code, 8: the data
// is padded with 0 bits), the three
// numbers of the slices (0 0 0 for none), the shift, the bytes of a row (0
// when rows are not padded), for Nikon's data its
// table, split row, four starting predictions (as zigzag varints) and offset,
// for Olympus's the escape bit, for Sony's the count of blocks written with
// the places they name, then per block the difference of its number from the
// one before (from -1) and the places, and the same for the blocks kept with
// their 16 bytes, for Panasonic's the count of blocks, the count of groups of
// three listed, then per group the difference of its number from the one
// before (from -1) and its code, and the count of samples kept with a step
// of 0 and the differences of their indices, for Phase One's the count of
// groups listed and per group the difference of its number from the one
// before (from -1) and the decision, then the count of pieces in
// `piece_order` (0 for none) and per piece the difference of its place from
// the place two pieces before (from 0) as a zigzag varint, then per piece in the
// file's order its head (lossless JPEG: the bytes from its start of image
// marker to the end of its start of scan segment) and its tail (the bytes
// after the data written from its samples up to the next piece, or the end of
// the region), each as a varint of its size times two, or 1 when it is the
// same as the piece before's, then its bytes when it is not.
#pragma once

#include <algorithm>
#include <array>
#include <bit>
#include <cstdint>
#include <cstdlib>
#include <span>
#include <utility>
#include <vector>

#include "code_filter.hpp"
#include "lossless_jpeg.hpp"
#include "nikon_coding.hpp"
#include "olympus_coding.hpp"
#include "panasonic_coding.hpp"
#include "phase_one_coding.hpp"
#include "sensor_coding.hpp"
#include "sony_coding.hpp"

namespace flz::detail {

enum class SensorCodec : std::uint8_t {
    kPacked = 1,
    kLosslessJpeg = 2,
    kNikon = 3,
    kOlympus = 4,
    kSony = 5,
    kPanasonic = 6,
    kPhaseOne = 7,
};

struct PieceGrid {
    std::uint64_t width = 0, height = 0;  // samples per row and rows of the grid
    std::uint64_t piece_width = 0, piece_height = 0;
    std::uint64_t across = 1;  // pieces side by side
    std::uint64_t count = 0;   // pieces
};

struct CodecParams {
    SensorCodec codec = SensorCodec::kPacked;
    PieceGrid grid;
    std::uint32_t order = 0;
    std::uint32_t bits = 16;  // packed: bits per sample
    std::uint64_t row_bytes = 0;  // packed: bytes of each row; 0 when the rows follow each other bit by bit
    bool columns_first = false;  // the pieces come column by column of the grid
    bool last_code = false;      // lossless JPEG: a size with more than one code takes its last one
    bool zero_padded = false;    // lossless JPEG: the data is padded with 0 bits
    std::array<std::uint64_t, 3> slices{};  // Canon's slices: count, width, width of the last
    std::uint32_t shift = 0;                // low bits 0 in every sample, not coded
    NikonParams nikon;                      // Nikon: the table, split and starting predictions
    std::uint32_t offset = 0;               // Nikon: added to every value to make the samples
    std::uint32_t escape_bit = 0;           // Olympus: the bit below a high part after twelve 0 bits
    std::vector<std::pair<std::uint64_t, std::uint8_t>> named;  // Sony: blocks written with the places they name
    std::vector<std::uint64_t> kept;                             // Sony: blocks kept as they are
    std::vector<std::uint8_t> kept_bytes;                        // and their bytes
    PanasonicData panasonic;                                     // Panasonic: the codes the samples do not settle
    std::vector<std::pair<std::uint64_t, std::uint8_t>> decisions;  // Phase One: decisions the rule does not take
    std::vector<std::uint64_t> piece_order;                      // the grid's piece of each piece in the file
    std::vector<std::vector<std::uint8_t>> heads, tails;
};

// A region as found in a file: its parameters but the heads and tails, and
// each piece's offset from the start of the region and its size, in the
// file's order.
struct CodecSource {
    CodecParams params;
    std::vector<std::pair<std::uint64_t, std::uint64_t>> spans;
};

namespace codec_detail {

inline constexpr std::uint64_t kMaxPieces = std::uint64_t{1} << 16;
inline constexpr std::uint32_t kPackedOrders = 4, kJpegOrders = 2;
// Lossless JPEG frames of this many samples or more are written in bands of
// rows on all cores (encode_lossless_banded); smaller ones whole.
inline constexpr std::uint64_t kBandedFrameSamples = std::uint64_t{1} << 21;

inline constexpr std::uint64_t kMaxSide = std::uint64_t{1} << 32;

inline bool valid_grid(const PieceGrid& g)
{
    if (g.width > kMaxSide || g.height > kMaxSide || g.piece_width > kMaxSide || g.piece_height > kMaxSide)
        return false;
    if (g.width == 0 || g.height == 0 || g.piece_width == 0 || g.piece_height == 0 || g.across == 0 || g.count == 0 ||
        g.count > kMaxPieces || g.count % g.across != 0 || g.width / g.across != g.piece_width ||
        g.width % g.across != 0)
        return false;
    const std::uint64_t down = g.count / g.across;
    return g.piece_height <= g.height && (down - 1) * g.piece_height < g.height && g.height <= down * g.piece_height;
}

// Rows of piece `i`, and its first row and column in the grid.
inline std::uint64_t piece_rows(const PieceGrid& g, std::uint64_t i)
{
    return std::min(g.piece_height, g.height - i / g.across * g.piece_height);
}
inline std::uint64_t piece_x(const PieceGrid& g, std::uint64_t i) { return i % g.across * g.piece_width; }
inline std::uint64_t piece_y(const PieceGrid& g, std::uint64_t i) { return i / g.across * g.piece_height; }

// The piece of the grid that comes k-th in the file.
inline std::uint64_t grid_index(const CodecParams& p, std::uint64_t k)
{
    if (!p.piece_order.empty())
        return p.piece_order[static_cast<std::size_t>(k)];
    if (!p.columns_first)
        return k;
    const std::uint64_t down = p.grid.count / p.grid.across;
    return k % down * p.grid.across + k / down;
}

// The bytes of a word, for the packed orders in words; 1 for the others.
inline std::size_t word_bytes(const CodecParams& p) { return p.order == 2 ? 2 : p.order == 3 ? 4 : 1; }

// Reverses the bytes of each word of `bytes`, whose size is a whole number of words.
inline void swap_words(std::span<std::uint8_t> bytes, std::size_t word)
{
    for (std::size_t i = 0; i + word <= bytes.size(); i += word)
        std::reverse(bytes.begin() + static_cast<std::ptrdiff_t>(i), bytes.begin() + static_cast<std::ptrdiff_t>(i + word));
}

inline std::uint64_t packed_size(const CodecParams& p, std::uint64_t rows)
{
    const std::uint64_t w = p.grid.piece_width;
    return p.row_bytes != 0 ? rows * p.row_bytes : (w * rows * p.bits + 7) / 8;
}

// The samples of one packed piece (`rows` rows) into the grid at `out`, a
// row `stride` samples long; false when the bits after the samples are not 0.
inline bool unpack(std::span<const std::uint8_t> data, const CodecParams& p, std::uint64_t rows, std::uint16_t* out,
                   std::uint64_t stride)
{
    const std::size_t word = word_bytes(p);
    if (word > 1) {
        if (data.size() % word != 0)
            return false;
        std::vector<std::uint8_t> swapped(data.begin(), data.end());
        swap_words(swapped, word);
        CodecParams bytewise = p;
        bytewise.order = 0;
        return unpack(swapped, bytewise, rows, out, stride);
    }
    const std::uint64_t w = p.grid.piece_width;
    const std::uint32_t bits = p.bits, mask = (std::uint32_t{1} << bits) - 1;
    const bool lsb = p.order == 1;
    std::size_t at = 0;
    std::uint64_t buffer = 0;
    int count = 0;
    for (std::uint64_t y = 0; y < rows; ++y) {
        std::uint16_t* s = out + y * stride;
        for (std::uint64_t x = 0; x < w; ++x) {
            while (count < static_cast<int>(bits)) {
                const std::uint64_t b = at < data.size() ? data[at] : 0;
                ++at;
                buffer = lsb ? buffer | b << count : buffer << 8 | b;
                count += 8;
            }
            if (lsb) {
                s[x] = static_cast<std::uint16_t>(buffer & mask);
                buffer >>= bits;
            } else {
                s[x] = static_cast<std::uint16_t>((buffer >> (count - static_cast<int>(bits))) & mask);
            }
            count -= static_cast<int>(bits);
            if (!lsb)
                buffer &= (std::uint64_t{1} << count) - 1;
        }
        if (p.row_bytes != 0 || y + 1 == rows) {
            if ((lsb ? buffer : buffer & ((std::uint64_t{1} << count) - 1)) != 0)
                return false;
            buffer = 0;
            count = 0;
        }
        if (p.row_bytes != 0) {
            const std::size_t end = static_cast<std::size_t>((y + 1) * p.row_bytes);
            if (at > end || end > data.size() || std::any_of(data.begin() + static_cast<std::ptrdiff_t>(at),
                                                             data.begin() + static_cast<std::ptrdiff_t>(end), [](std::uint8_t b) { return b != 0; }))
                return false;
            at = end;
        }
    }
    return at <= data.size();
}

// Undoes unpack: appends the packed samples of one piece to `out`; false when
// a sample does not fit its bits.
inline bool pack(const std::uint16_t* in, std::uint64_t stride, const CodecParams& p, std::uint64_t rows, std::vector<std::uint8_t>& out)
{
    const std::size_t word = word_bytes(p);
    if (word > 1) {
        const std::size_t start = out.size();
        CodecParams bytewise = p;
        bytewise.order = 0;
        if (!pack(in, stride, bytewise, rows, out) || (out.size() - start) % word != 0)
            return false;
        swap_words(std::span(out).subspan(start), word);
        return true;
    }
    const std::uint64_t w = p.grid.piece_width;
    const std::uint32_t bits = p.bits;
    const bool lsb = p.order == 1;
    const std::size_t start = out.size();
    std::uint64_t buffer = 0;
    int count = 0;
    for (std::uint64_t y = 0; y < rows; ++y) {
        const std::uint16_t* s = in + y * stride;
        for (std::uint64_t x = 0; x < w; ++x) {
            if ((s[x] >> bits) != 0)
                return false;
            buffer = lsb ? buffer | std::uint64_t{s[x]} << count : buffer << bits | s[x];
            count += static_cast<int>(bits);
            while (count >= 8) {
                count -= 8;
                if (lsb) {
                    out.push_back(static_cast<std::uint8_t>(buffer));
                    buffer >>= 8;
                } else {
                    out.push_back(static_cast<std::uint8_t>(buffer >> count));
                }
            }
        }
        if ((p.row_bytes != 0 || y + 1 == rows) && count > 0) {
            out.push_back(static_cast<std::uint8_t>(lsb ? buffer : buffer << (8 - count)));
            buffer = 0;
            count = 0;
        }
        if (p.row_bytes != 0) {
            const std::size_t end = start + static_cast<std::size_t>((y + 1) * p.row_bytes);
            if (out.size() > end)
                return false;
            out.resize(end, 0);
        }
    }
    return true;
}

// Where sample `k` of a lossless JPEG frame lies in its piece (`width`
// samples wide), as row and column; for the two-by-two order the frame has
// four components.
inline std::pair<std::uint64_t, std::uint64_t> jpeg_place(const LosslessFrame& f, std::uint32_t order, std::uint64_t width,
                                                          std::uint64_t k)
{
    if (order == 0)
        return {k / width, k % width};
    const std::uint64_t pixel = k / 4, c = k % 4;
    return {pixel / f.columns * 2 + c / 2, pixel % f.columns * 2 + c % 2};
}

// Whether a lossless JPEG frame fills a piece of `rows` rows in `order`.
inline bool frame_fits(const LosslessFrame& f, std::uint32_t order, std::uint64_t width, std::uint64_t rows)
{
    if (order == 0)
        return f.samples() == width * rows;
    return f.components == 4 && std::uint64_t{f.columns} * 2 == width && std::uint64_t{f.rows} * 2 == rows;
}

// Calls fn(k, i) for each sample k of a lossless JPEG frame (in coding
// order) with its index i in the grid. Canon's slices take a frame that is
// the whole grid.
template <class F>
void place_frame(const CodecParams& p, const LosslessFrame& f, std::uint64_t piece, F&& fn)
{
    const PieceGrid& g = p.grid;
    const std::uint64_t n = f.samples();
    if (p.slices[0] != 0) {
        const std::uint64_t first = p.slices[1] * g.height;
        for (std::uint64_t k = 0; k < n; ++k) {
            const std::uint64_t slice = std::min(k / first, p.slices[0]);
            const std::uint64_t inner = k - slice * first, width = slice < p.slices[0] ? p.slices[1] : p.slices[2];
            fn(k, inner / width * g.width + slice * p.slices[1] + inner % width);
        }
        return;
    }
    const std::uint64_t base = piece_y(g, piece) * g.width + piece_x(g, piece);
    if (p.order == 0) {
        for (std::uint64_t k = 0; k < n; ++k)
            fn(k, base + k / g.piece_width * g.width + k % g.piece_width);
        return;
    }
    for (std::uint64_t k = 0; k < n; ++k) {
        const auto [y, x] = jpeg_place(f, p.order, g.piece_width, k);
        fn(k, base + y * g.width + x);
    }
}

// How unlike its neighbours two places away each sample of a piece is: the
// smaller, the likelier the samples lie as they do in the picture.
inline std::uint64_t roughness(const std::uint16_t* s, std::uint64_t width, std::uint64_t rows, std::uint64_t stride)
{
    std::uint64_t sum = 0;
    for (std::uint64_t y = 0; y + 2 < rows; y += 3)
        for (std::uint64_t x = 0; x + 2 < width; ++x) {
            const int v = s[y * stride + x];
            sum += static_cast<std::uint64_t>(std::abs(v - s[y * stride + x + 2]) + std::abs(v - s[(y + 2) * stride + x]));
        }
    return sum;
}

// Whether the slices cover a grid whose frame is all of it.
inline bool slices_fit(const CodecParams& p, const LosslessFrame& f)
{
    const PieceGrid& g = p.grid;
    if (p.slices[0] == 0)
        return true;
    return g.count == 1 && p.slices[1] != 0 && p.slices[2] != 0 && p.slices[0] <= g.width / p.slices[1] &&
           p.slices[0] * p.slices[1] + p.slices[2] == g.width && f.samples() == g.width * g.height && p.order == 0;
}

}  // namespace codec_detail

inline void write_codec_params(std::vector<std::uint8_t>& out, const CodecParams& p)
{
    const PieceGrid& g = p.grid;
    for (const std::uint64_t v : {g.width, g.height, g.piece_width, g.piece_height, g.across, g.count, std::uint64_t{p.order},
                                  std::uint64_t{p.bits}, std::uint64_t{(p.columns_first ? 2u : 0u) | (p.last_code ? 4u : 0u) |
                                                (p.zero_padded ? 8u : 0u)}, p.slices[0], p.slices[1],
                                  p.slices[2], std::uint64_t{p.shift}, p.row_bytes})
        write_varint(out, v);
    if (p.codec == SensorCodec::kNikon) {
        write_varint(out, p.nikon.table);
        write_varint(out, p.nikon.split);
        for (const std::int32_t v : p.nikon.start)
            write_varint(out, v < 0 ? (std::uint64_t(-std::int64_t{v}) << 1) - 1 : std::uint64_t(v) << 1);
        write_varint(out, p.offset);
    }
    if (p.codec == SensorCodec::kOlympus)
        write_varint(out, p.escape_bit);
    if (p.codec == SensorCodec::kPanasonic) {
        const PanasonicData& pd = p.panasonic;
        write_varint(out, pd.blocks);
        std::uint64_t before = 0;
        write_varint(out, pd.shifts.size());
        for (const auto& [n, code] : pd.shifts) {
            write_varint(out, n + 1 - before);
            out.push_back(code);
            before = n + 1;
        }
        before = 0;
        write_varint(out, pd.kept_by_zero.size());
        for (const std::uint64_t n : pd.kept_by_zero) {
            write_varint(out, n + 1 - before);
            before = n + 1;
        }
    }
    if (p.codec == SensorCodec::kPhaseOne) {
        std::uint64_t before = 0;
        write_varint(out, p.decisions.size());
        for (const auto& [n, decision] : p.decisions) {
            write_varint(out, n + 1 - before);
            out.push_back(decision);
            before = n + 1;
        }
    }
    write_varint(out, p.piece_order.size());
    for (std::size_t k = 0; k < p.piece_order.size(); ++k) {
        const std::int64_t d = static_cast<std::int64_t>(p.piece_order[k]) - (k >= 2 ? static_cast<std::int64_t>(p.piece_order[k - 2]) : 0);
        write_varint(out, d < 0 ? (static_cast<std::uint64_t>(-d) << 1) - 1 : static_cast<std::uint64_t>(d) << 1);
    }
    if (p.codec == SensorCodec::kSony) {
        std::uint64_t before = 0;
        write_varint(out, p.named.size());
        for (const auto& [n, places] : p.named) {
            write_varint(out, n + 1 - before);
            out.push_back(places);
            before = n + 1;
        }
        before = 0;
        write_varint(out, p.kept.size());
        for (std::size_t k = 0; k < p.kept.size(); ++k) {
            write_varint(out, p.kept[k] + 1 - before);
            out.insert(out.end(), p.kept_bytes.begin() + static_cast<std::ptrdiff_t>(16 * k),
                       p.kept_bytes.begin() + static_cast<std::ptrdiff_t>(16 * (k + 1)));
            before = p.kept[k] + 1;
        }
    }
    const auto bytes = [&](const std::vector<std::vector<std::uint8_t>>& list, std::size_t i) {
        if (i > 0 && list[i] == list[i - 1]) {
            write_varint(out, 1);
            return;
        }
        write_varint(out, std::uint64_t{list[i].size()} * 2);
        out.insert(out.end(), list[i].begin(), list[i].end());
    };
    for (std::size_t i = 0; i < g.count; ++i) {
        bytes(p.heads, i);
        bytes(p.tails, i);
    }
}

// Reads what write_codec_params wrote for a region of `size` bytes; false
// when it does not describe one.
inline bool read_codec_params(std::span<const std::uint8_t> in, SensorCodec codec, std::uint64_t size, CodecParams& p)
{
    using namespace codec_detail;
    p = CodecParams{};
    p.codec = codec;
    if (codec != SensorCodec::kPacked && codec != SensorCodec::kLosslessJpeg && codec != SensorCodec::kNikon &&
        codec != SensorCodec::kOlympus && codec != SensorCodec::kSony && codec != SensorCodec::kPanasonic &&
        codec != SensorCodec::kPhaseOne)
        return false;
    std::array<std::uint64_t, 14> v{};
    std::size_t at = 0;
    for (std::uint64_t& x : v)
        if (!read_varint(in, at, x))
            return false;
    PieceGrid& g = p.grid;
    g = {v[0], v[1], v[2], v[3], v[4], v[5]};
    if (!valid_grid(g) || v[6] >= (codec == SensorCodec::kPacked ? kPackedOrders : kJpegOrders) || v[7] < 1 || v[7] > 16 ||
        v[8] > 15 || (v[8] & 1) != 0)
        return false;
    p.order = static_cast<std::uint32_t>(v[6]);
    p.bits = static_cast<std::uint32_t>(v[7]);
    p.columns_first = (v[8] & 2) != 0;
    p.last_code = (v[8] & 4) != 0;
    p.zero_padded = (v[8] & 8) != 0;
    p.slices = {v[9], v[10], v[11]};
    if (v[12] > 15)
        return false;
    p.shift = static_cast<std::uint32_t>(v[12]);
    // A row of samples fits its bytes, which are no more than a sample's worth of bytes per sample more.
    p.row_bytes = v[13];
    if (p.row_bytes != 0 && (codec != SensorCodec::kPacked || p.row_bytes < (g.piece_width * p.bits + 7) / 8 ||
                             p.row_bytes > g.piece_width * 2 + 64))
        return false;
    if (codec == SensorCodec::kNikon) {
        std::array<std::uint64_t, 7> n{};
        for (std::uint64_t& x : n)
            if (!read_varint(in, at, x))
                return false;
        if (n[0] > 5 || (n[1] != 0 && (n[0] % 3 == 2 || n[1] >= g.height)) || n[6] > 0xFFFF || g.count != 1)
            return false;
        p.nikon.table = static_cast<std::uint32_t>(n[0]);
        p.nikon.split = n[1];
        for (std::size_t k = 0; k < 4; ++k) {
            if (n[2 + k] > 0xFFFF)
                return false;
            p.nikon.start[k] = static_cast<std::int32_t>((n[2 + k] & 1) != 0 ? -std::int64_t((n[2 + k] + 1) >> 1) : std::int64_t(n[2 + k] >> 1));
        }
        p.offset = static_cast<std::uint32_t>(n[6]);
    }
    if (codec == SensorCodec::kOlympus) {
        std::uint64_t bit = 0;
        if (!read_varint(in, at, bit) || bit > 1)
            return false;
        p.escape_bit = static_cast<std::uint32_t>(bit);
    }
    if (codec == SensorCodec::kPanasonic) {
        // Groups of three and samples rise, below those of the grid; every
        // block holds at least a group of 14 samples.
        PanasonicData& pd = p.panasonic;
        const std::uint64_t triples = (g.width + 13) / 14 * 4 * g.height, samples = g.width * g.height;
        std::uint64_t count = 0, before = 0;
        if (g.count != 1 || !read_varint(in, at, pd.blocks) || pd.blocks == 0 || pd.blocks > samples / 14 + 1 ||
            pd.blocks > size / 0x4000 + 1 || !read_varint(in, at, count) || count > triples)
            return false;
        for (std::uint64_t k = 0; k < count; ++k) {
            std::uint64_t step = 0;
            if (!read_varint(in, at, step) || step == 0 || step > triples - before || at >= in.size() || in[at] > 3)
                return false;
            before += step;
            pd.shifts.emplace_back(before - 1, in[at++]);
        }
        before = 0;
        if (!read_varint(in, at, count) || count > samples)
            return false;
        for (std::uint64_t k = 0; k < count; ++k) {
            std::uint64_t step = 0;
            if (!read_varint(in, at, step) || step == 0 || step > samples - before)
                return false;
            before += step;
            pd.kept_by_zero.push_back(before - 1);
        }
    }
    if (codec == SensorCodec::kPhaseOne) {
        // Group numbers rise, below the decisions of the grid; one piece per row.
        const std::uint64_t groups = g.width / 8 * 2 * g.height;
        std::uint64_t count = 0, before = 0;
        if (g.piece_height != 1 || g.across != 1 || !read_varint(in, at, count) || count > groups)
            return false;
        for (std::uint64_t k = 0; k < count; ++k) {
            std::uint64_t step = 0;
            if (!read_varint(in, at, step) || step == 0 || step > groups - before || at >= in.size() || in[at] > 10)
                return false;
            before += step;
            p.decisions.emplace_back(before - 1, in[at++]);
        }
    }
    {
        // The order of the pieces: none, or each of the grid's once.
        std::uint64_t count = 0;
        if (!read_varint(in, at, count) || (count != 0 && count != g.count))
            return false;
        std::vector<char> seen(static_cast<std::size_t>(count), 0);
        for (std::uint64_t k = 0; k < count; ++k) {
            std::uint64_t z = 0;
            if (!read_varint(in, at, z))
                return false;
            const std::int64_t step = (z & 1) != 0 ? -static_cast<std::int64_t>((z + 1) >> 1) : static_cast<std::int64_t>(z >> 1);
            const std::int64_t place = (k >= 2 ? static_cast<std::int64_t>(p.piece_order[static_cast<std::size_t>(k - 2)]) : 0) + step;
            if (place < 0 || static_cast<std::uint64_t>(place) >= count || seen[static_cast<std::size_t>(place)] != 0)
                return false;
            seen[static_cast<std::size_t>(place)] = 1;
            p.piece_order.push_back(static_cast<std::uint64_t>(place));
        }
        if (count != 0 && p.columns_first)
            return false;
    }
    if (codec == SensorCodec::kSony) {
        // Block numbers rise, below the blocks of the grid.
        const std::uint64_t blocks = g.width / 16 * g.height;
        std::uint64_t count = 0, before = 0;
        if (g.count != 1 || g.width % 32 != 0 || !read_varint(in, at, count) || count > blocks)
            return false;
        for (std::uint64_t k = 0; k < count; ++k) {
            std::uint64_t step = 0;
            if (!read_varint(in, at, step) || step == 0 || step > blocks - before || at >= in.size())
                return false;
            before += step;
            p.named.emplace_back(before - 1, in[at++]);
        }
        before = 0;
        if (!read_varint(in, at, count) || count > blocks)
            return false;
        for (std::uint64_t k = 0; k < count; ++k) {
            std::uint64_t step = 0;
            if (!read_varint(in, at, step) || step == 0 || step > blocks - before || in.size() - at < 16)
                return false;
            before += step;
            p.kept.push_back(before - 1);
            p.kept_bytes.insert(p.kept_bytes.end(), in.begin() + static_cast<std::ptrdiff_t>(at), in.begin() + static_cast<std::ptrdiff_t>(at + 16));
            at += 16;
        }
    }
    // Every sample takes at least a bit of the region, and every piece a byte.
    if (g.width > 8 * size / g.height || g.count > size)
        return false;
    if ((codec != SensorCodec::kLosslessJpeg && p.slices[0] != 0) ||
        ((codec == SensorCodec::kOlympus || codec == SensorCodec::kSony || codec == SensorCodec::kPanasonic) && g.count != 1))
        return false;
    const auto bytes = [&](std::vector<std::vector<std::uint8_t>>& list) {
        std::uint64_t n = 0;
        if (!read_varint(in, at, n))
            return false;
        if (n == 1 && !list.empty()) {
            list.push_back(list.back());
            return true;
        }
        if ((n & 1) != 0 || n / 2 > in.size() - at)
            return false;
        list.emplace_back(in.begin() + static_cast<std::ptrdiff_t>(at), in.begin() + static_cast<std::ptrdiff_t>(at + n / 2));
        at += static_cast<std::size_t>(n / 2);
        return true;
    };
    for (std::uint64_t i = 0; i < g.count; ++i)
        if (!bytes(p.heads) || !bytes(p.tails))
            return false;
    return at == in.size();
}

// The entropy-coded data encode_lossless appends for `samples`, coded in
// bands of rows on all cores: the bands' bits are joined, padded and stuffed
// as encode_lossless pads and stuffs them, so the bytes are the same.
inline bool encode_lossless_banded(const LosslessFrame& f, const std::uint16_t* samples, std::vector<std::uint8_t>& out, bool zero_padded)
{
    using namespace jpeg_detail;
    using lossless_jpeg_detail::predict;
    const std::size_t n = f.components, row = f.row_samples();
    if (f.samples() < codec_detail::kBandedFrameSamples || row == 0)
        return encode_lossless(f, samples, out, zero_padded);
    const int initial = 1 << (f.bits - f.transform - 1);
    const std::uint32_t rows = static_cast<std::uint32_t>(std::max<std::size_t>((std::size_t{1} << 18) / row, 1));
    const std::size_t bands = (f.rows + rows - 1) / rows;
    std::vector<BitRun> runs(bands);
    std::vector<char> coded(bands, 0);
    sensor_detail::for_each_band(bands, [&](std::size_t b) {
        const std::uint32_t y0 = static_cast<std::uint32_t>(b) * rows, y1 = std::min(f.rows, y0 + rows);
        BitRun& run = runs[b];
        run.bytes.reserve(static_cast<std::size_t>(y1 - y0) * row * 2);
        std::uint64_t buffer = 0;
        int count = 0;
        const auto put = [&](std::uint32_t bits, int k) {
            buffer = buffer << k | bits;
            count += k;
            while (count >= 8) {
                count -= 8;
                run.bytes.push_back(static_cast<std::uint8_t>(buffer >> count));
            }
        };
        std::size_t i = static_cast<std::size_t>(y0) * row;
        for (std::uint32_t y = y0; y < y1; ++y)
            for (std::uint32_t x = 0; x < f.columns; ++x)
                for (std::size_t c = 0; c < n; ++c, ++i) {
                    const HuffmanTable& t = f.tables[f.table_of[c]];
                    int d = (samples[i] - predict(samples, i, x, y, n, row, f.predictor, initial)) & 0xFFFF;
                    if (d > 32768)
                        d -= 65536;
                    const int size = d == 0 ? 0 : std::bit_width(static_cast<std::uint32_t>(d < 0 ? -d : d));
                    if (t.length[static_cast<std::size_t>(size)] == 0)
                        return;
                    put(t.code[static_cast<std::size_t>(size)], t.length[static_cast<std::size_t>(size)]);
                    if (size > 0 && size < 16)
                        put(static_cast<std::uint32_t>(d < 0 ? d - 1 : d) & ((std::uint32_t{1} << size) - 1), size);
                }
        run.last = static_cast<std::uint32_t>(buffer & ((std::uint64_t{1} << count) - 1));
        run.count = count;
        coded[b] = 1;
    });
    if (std::find(coded.begin(), coded.end(), 0) != coded.end())
        return false;
    BitRun all = joined(std::span<const BitRun>(runs), [](std::size_t count, auto&& fn) { sensor_detail::for_each_band(count, fn); });
    if (all.count != 0) {
        BitRun pad;
        pad.count = 8 - all.count;
        pad.last = zero_padded ? 0 : (std::uint32_t{1} << pad.count) - 1;
        all.append(pad);
    }
    out.reserve(out.size() + all.bytes.size() + all.bytes.size() / 64 + 16);
    for (const std::uint8_t b : all.bytes) {
        out.push_back(b);
        if (b == 0xFF)
            out.push_back(0);
    }
    return true;
}

// Undoes codec_samples into `out`: `samples` holds the grid row by row, and
// is shifted back in place. False when they do not make exactly out.size()
// bytes.
inline bool codec_restore(std::vector<std::uint16_t>& samples, const CodecParams& p, std::span<std::uint8_t> out)
{
    using namespace codec_detail;
    const PieceGrid& g = p.grid;
    if (samples.size() != g.width * g.height || p.heads.size() != g.count || p.tails.size() != g.count)
        return false;
    if (p.shift != 0) {
        if (std::any_of(samples.begin(), samples.end(), [&](std::uint16_t v) { return (v >> (16 - p.shift)) != 0; }))
            return false;
        for (std::uint16_t& v : samples)
            v = static_cast<std::uint16_t>(v << p.shift);
    }
    std::vector<std::vector<std::uint8_t>> pieces(static_cast<std::size_t>(g.count));
    std::vector<char> ok(pieces.size(), 0);
    sensor_detail::for_each_band(pieces.size(), [&](std::size_t i) {
        std::vector<std::uint8_t>& bytes = pieces[i];
        const std::uint64_t gi = grid_index(p, i), rows = piece_rows(g, gi);
        bytes = p.heads[i];
        if (p.codec == SensorCodec::kPacked) {
            if (!p.heads[i].empty() ||
                !pack(samples.data() + piece_y(g, gi) * g.width + piece_x(g, gi), g.width, p, rows, bytes))
                return;
        } else if (p.codec == SensorCodec::kPanasonic) {
            if (!p.heads[i].empty() || !encode_panasonic(samples.data(), g.width, g.height, p.panasonic, bytes))
                return;
        } else if (p.codec == SensorCodec::kPhaseOne) {
            const std::uint64_t first = gi * (g.width / 8 * 2);
            std::size_t next = static_cast<std::size_t>(
                std::lower_bound(p.decisions.begin(), p.decisions.end(), std::pair<std::uint64_t, std::uint8_t>{first, 0}) -
                p.decisions.begin());
            if (!p.heads[i].empty() || !encode_phase_one_row(samples.data() + gi * g.width, g.width, first, p.decisions, next, bytes))
                return;
        } else if (p.codec == SensorCodec::kSony) {
            bytes.resize(static_cast<std::size_t>(g.width * g.height));
            if (!p.heads[i].empty() || !encode_sony(samples, g.width, g.height, p.named, p.kept, p.kept_bytes, bytes))
                return;
        } else if (p.codec == SensorCodec::kOlympus) {
            // One stream of bits, its rows coded apart: in bands on all cores, joined.
            if (p.heads[i].size() != olympus_detail::kSkipped)
                return;
            const std::uint64_t band_rows = std::max<std::uint64_t>((std::uint64_t{1} << 18) / std::max<std::uint64_t>(g.width, 1), 1);
            const std::size_t bands = static_cast<std::size_t>((g.height + band_rows - 1) / band_rows);
            std::vector<BitRun> runs(bands);
            std::vector<char> coded(bands, 0);
            sensor_detail::for_each_band(bands, [&](std::size_t b) {
                const std::uint64_t y0 = b * band_rows, y1 = std::min(g.height, y0 + band_rows);
                coded[b] = encode_olympus_rows(samples.data(), g.width, y0, y1, p.escape_bit, runs[b]) ? 1 : 0;
            });
            if (std::find(coded.begin(), coded.end(), 0) != coded.end())
                return;
            const BitRun all = joined(std::span<const BitRun>(runs), [](std::size_t n, auto&& fn) { sensor_detail::for_each_band(n, fn); });
            bytes.insert(bytes.end(), all.bytes.begin(), all.bytes.end());
        } else if (p.codec == SensorCodec::kNikon) {
            // One stream of bits, coded in bands of rows on all cores and joined.
            if (!p.heads[i].empty())
                return;
            std::vector<std::int32_t> values(samples.size());
            const std::uint64_t band_rows = std::max<std::uint64_t>((std::uint64_t{1} << 18) / std::max<std::uint64_t>(g.width, 1), 2) / 2 * 2;
            const std::size_t bands = static_cast<std::size_t>((g.height + band_rows - 1) / band_rows);
            std::vector<BitRun> runs(bands);
            std::vector<char> coded(bands, 0);
            sensor_detail::for_each_band(bands, [&](std::size_t b) {
                const std::uint64_t y0 = b * band_rows, y1 = std::min(g.height, y0 + band_rows);
                for (std::uint64_t k = y0 * g.width; k < y1 * g.width; ++k)
                    values[static_cast<std::size_t>(k)] = std::int32_t{samples[static_cast<std::size_t>(k)]} - static_cast<std::int32_t>(p.offset);
            });
            sensor_detail::for_each_band(bands, [&](std::size_t b) {
                const std::uint64_t y0 = b * band_rows, y1 = std::min(g.height, y0 + band_rows);
                coded[b] = encode_nikon_rows(values.data(), g.width, y0, y1, p.nikon, runs[b]) ? 1 : 0;
            });
            if (std::find(coded.begin(), coded.end(), 0) != coded.end())
                return;
            const BitRun all = joined(std::span<const BitRun>(runs), [](std::size_t n, auto&& fn) { sensor_detail::for_each_band(n, fn); });
            bytes.insert(bytes.end(), all.bytes.begin(), all.bytes.end());
        } else {
            LosslessFrame f;
            if (!parse_lossless_frame(p.heads[i], f, p.last_code) || f.header_size != p.heads[i].size() ||
                (p.slices[0] == 0 && !frame_fits(f, p.order, g.piece_width, rows)) || !slices_fit(p, f))
                return;
            std::vector<std::uint16_t> frame(static_cast<std::size_t>(f.samples()));
            place_frame(p, f, gi, [&](std::uint64_t k, std::uint64_t at) { frame[k] = samples[at]; });
            if (!encode_lossless_banded(f, frame.data(), bytes, p.zero_padded))
                return;
        }
        bytes.insert(bytes.end(), p.tails[i].begin(), p.tails[i].end());
        ok[i] = 1;
    });
    if (std::find(ok.begin(), ok.end(), 0) != ok.end())
        return false;
    std::uint64_t total = 0;
    for (const std::vector<std::uint8_t>& b : pieces)
        total += b.size();
    if (total != out.size())
        return false;
    std::size_t at = 0;
    for (const std::vector<std::uint8_t>& b : pieces) {
        std::copy(b.begin(), b.end(), out.begin() + static_cast<std::ptrdiff_t>(at));
        at += b.size();
    }
    return true;
}

// The samples of a region `data` found as `source` (its grid row by row), with
// the heads and tails and the order put in source.params; false unless they
// make exactly `data` again.
inline bool codec_samples(std::span<const std::uint8_t> data, CodecSource& source, std::vector<std::uint16_t>& samples)
{
    using namespace codec_detail;
    CodecParams& p = source.params;
    const PieceGrid& g = p.grid;
    if (!valid_grid(g) || source.spans.size() != g.count || g.width > 8 * data.size() / g.height)
        return false;
    for (std::size_t i = 0; i < source.spans.size(); ++i) {
        const auto [offset, size] = source.spans[i];
        const std::uint64_t end = i + 1 < source.spans.size() ? source.spans[i + 1].first : data.size();
        if (offset > data.size() || size > end - offset || (i == 0 && offset != 0))
            return false;
    }
    p.heads.assign(static_cast<std::size_t>(g.count), {});
    p.tails.assign(static_cast<std::size_t>(g.count), {});
    const auto piece_bytes = [&](std::size_t i) {
        return data.subspan(static_cast<std::size_t>(source.spans[i].first), static_cast<std::size_t>(source.spans[i].second));
    };
    const auto next_start = [&](std::size_t i) { return i + 1 < source.spans.size() ? source.spans[i + 1].first : data.size(); };
    samples.assign(static_cast<std::size_t>(g.width * g.height), 0);
    std::vector<char> ok(static_cast<std::size_t>(g.count), 0);
    if (p.codec == SensorCodec::kPhaseOne) {
        // Each row written again must begin the row in the file; the rest
        // (its last word and what follows up to the next row) is its tail.
        if (g.piece_height != 1 || g.across != 1)
            return false;
        std::vector<std::vector<std::pair<std::uint64_t, std::uint8_t>>> found(ok.size());
        sensor_detail::for_each_band(ok.size(), [&](std::size_t i) {
            const std::uint64_t gi = grid_index(p, i), first = gi * (g.width / 8 * 2);
            const std::span<const std::uint8_t> bytes = piece_bytes(i);
            std::vector<std::uint8_t> again;
            std::size_t next = 0;
            if (!decode_phase_one_row(bytes, g.width, samples.data() + gi * g.width, first, found[i]) ||
                !encode_phase_one_row(samples.data() + gi * g.width, g.width, first, found[i], next, again) ||
                again.size() > bytes.size() || !std::equal(again.begin(), again.end(), bytes.begin()))
                return;
            p.tails[i].assign(data.begin() + static_cast<std::ptrdiff_t>(source.spans[i].first + again.size()),
                              data.begin() + static_cast<std::ptrdiff_t>(next_start(i)));
            ok[i] = 1;
        });
        p.decisions.clear();
        for (const auto& f : found)
            p.decisions.insert(p.decisions.end(), f.begin(), f.end());
        std::sort(p.decisions.begin(), p.decisions.end());
    } else if (p.codec == SensorCodec::kPanasonic) {
        // The data written again (all blocks but the last) must begin the
        // region; the rest is the tail.
        std::vector<std::uint8_t> again;
        if (g.count != 1 || !decode_panasonic(data, g.width, g.height, samples, p.panasonic) ||
            !encode_panasonic(samples.data(), g.width, g.height, p.panasonic, again) || again.size() > data.size() ||
            !std::equal(again.begin(), again.end(), data.begin()))
            return false;
        p.tails[0].assign(data.begin() + static_cast<std::ptrdiff_t>(again.size()), data.end());
        ok[0] = 1;
    } else if (p.codec == SensorCodec::kSony) {
        if (g.count != 1 || data.size() / g.width < g.height ||
            !decode_sony(data, g.width, g.height, samples, p.named, p.kept, p.kept_bytes))
            return false;
        p.tails[0].assign(data.begin() + static_cast<std::ptrdiff_t>(g.width * g.height), data.end());
        ok[0] = 1;
    } else if (p.codec == SensorCodec::kOlympus) {
        // The data written again, with the escape bit 1, else 0, must begin
        // the region; the rest is the tail.
        std::size_t used = 0;
        if (g.count != 1 || !decode_olympus(data, g.width, g.height, samples, used))
            return false;
        const auto head = data.first(olympus_detail::kSkipped);
        for (const std::uint32_t bit : {1u, 0u}) {
            std::vector<std::uint8_t> again(head.begin(), head.end());
            if (!encode_olympus(samples.data(), g.width, g.height, bit, again) || again.size() > data.size() ||
                !std::equal(again.begin(), again.end(), data.begin()))
                continue;
            p.escape_bit = bit;
            p.heads[0].assign(head.begin(), head.end());
            p.tails[0].assign(data.begin() + static_cast<std::ptrdiff_t>(again.size()), data.end());
            ok[0] = 1;
            break;
        }
    } else if (p.codec == SensorCodec::kNikon) {
        // The table the file's version names, then the other kind's. The
        // data written again must begin the region; the rest is the tail.
        if (g.count != 1 || g.piece_width != g.width)
            return false;
        const NikonParams found = p.nikon;
        std::vector<std::int32_t> values;
        for (const std::uint32_t table : {found.table, found.table % 3 == 2 ? found.table - 2 : found.table + 2}) {
            NikonParams trial = found;
            trial.table = table;
            if (table % 3 == 2)
                trial.split = 0;
            std::size_t used = 0;
            if (!decode_nikon(data, g.width, g.height, trial, values, used))
                continue;
            const auto [low, high] = std::minmax_element(values.begin(), values.end());
            const std::int32_t offset = *low < 0 ? -*low : 0;
            if (*high + offset > 0xFFFF)
                continue;
            std::vector<std::uint8_t> again;
            if (!encode_nikon(values.data(), g.width, g.height, trial, again) || again.size() > data.size() ||
                !std::equal(again.begin(), again.end(), data.begin()))
                continue;
            p.nikon = trial;
            p.offset = static_cast<std::uint32_t>(offset);
            p.tails[0].assign(data.begin() + static_cast<std::ptrdiff_t>(again.size()), data.end());
            for (std::size_t k = 0; k < values.size(); ++k)
                samples[k] = static_cast<std::uint16_t>(values[k] + offset);
            ok[0] = 1;
            break;
        }
    } else if (p.codec == SensorCodec::kPacked) {
        // The bit order: the one whose first piece looks smoother.
        if (source.spans[0].second < packed_size(p, piece_rows(g, grid_index(p, 0))))
            return false;
        std::uint64_t best = UINT64_MAX;
        for (std::uint32_t order = 0; order < kPackedOrders; ++order) {
            CodecParams trial = p;
            trial.order = order;
            const std::uint64_t rows = piece_rows(g, grid_index(p, 0));
            std::vector<std::uint16_t> piece(static_cast<std::size_t>(g.piece_width * rows));
            if (!unpack(piece_bytes(0).first(static_cast<std::size_t>(packed_size(p, rows))), trial, rows, piece.data(),
                        g.piece_width))
                continue;
            const std::uint64_t r = roughness(piece.data(), g.piece_width, rows, g.piece_width);
            if (r < best) {
                best = r;
                p.order = order;
            }
        }
        if (best == UINT64_MAX)
            return false;
        sensor_detail::for_each_band(ok.size(), [&](std::size_t i) {
            const std::uint64_t gi = grid_index(p, i), rows = piece_rows(g, gi), size = packed_size(p, rows);
            if (source.spans[i].second < size)
                return;
            const std::span<const std::uint8_t> bytes = data.subspan(static_cast<std::size_t>(source.spans[i].first));
            if (!unpack(bytes.first(static_cast<std::size_t>(size)), p, rows,
                        samples.data() + piece_y(g, gi) * g.width + piece_x(g, gi), g.width))
                return;
            p.tails[i].assign(bytes.begin() + static_cast<std::ptrdiff_t>(size),
                              data.begin() + static_cast<std::ptrdiff_t>(next_start(i)));
            ok[i] = 1;
        });
    } else {
        std::vector<LosslessFrame> frames(static_cast<std::size_t>(g.count));
        for (std::size_t i = 0; i < frames.size(); ++i)
            if (!parse_lossless_frame(piece_bytes(i), frames[i]) || frames[i].samples() > 8 * source.spans[i].second)
                return false;
        // The order: of those that fit every piece, the one whose first piece looks smoother.
        std::vector<std::uint32_t> orders;
        for (std::uint32_t order = 0; order < kJpegOrders; ++order) {
            CodecParams trial = p;
            trial.order = order;
            bool fits = slices_fit(trial, frames[0]);
            for (std::size_t i = 0; fits && p.slices[0] == 0 && i < frames.size(); ++i)
                fits = frame_fits(frames[i], order, g.piece_width, piece_rows(g, grid_index(p, i)));
            if (fits)
                orders.push_back(order);
        }
        if (orders.empty())
            return false;
        p.order = orders[0];
        if (orders.size() > 1) {
            std::vector<std::uint16_t> first(static_cast<std::size_t>(frames[0].samples()));
            if (!decode_lossless(piece_bytes(0).subspan(frames[0].header_size), frames[0], first.data()))
                return false;
            const std::uint64_t rows = piece_rows(g, grid_index(p, 0));
            std::uint64_t best = UINT64_MAX;
            for (const std::uint32_t order : orders) {
                std::vector<std::uint16_t> piece(static_cast<std::size_t>(g.piece_width * rows));
                for (std::uint64_t k = 0; k < first.size(); ++k) {
                    const auto [y, x] = jpeg_place(frames[0], order, g.piece_width, k);
                    piece[y * g.piece_width + x] = first[k];
                }
                const std::uint64_t r = roughness(piece.data(), g.piece_width, rows, g.piece_width);
                if (r < best) {
                    best = r;
                    p.order = order;
                }
            }
        }
        // Each piece's data written again must begin its data in the file;
        // what follows (an end of image marker, padding) goes to its tail. The
        // data is tried padded with 1 bits, then 0 bits, and a size with more
        // than one code with its first code, then its last, until every piece
        // is the same.
        const bool repeats = std::any_of(frames.begin(), frames.end(), [](const LosslessFrame& f) { return f.repeats; });
        for (int attempt = 0; attempt < 4 && std::find(ok.begin(), ok.end(), 0) != ok.end(); ++attempt) {
            const bool last = attempt >= 2, zeros = attempt % 2 != 0;
            if (last && !repeats)
                break;
            p.last_code = last;
            p.zero_padded = zeros;
            sensor_detail::for_each_band(ok.size(), [&](std::size_t i) {
                LosslessFrame f;
                const std::span<const std::uint8_t> bytes = data.subspan(static_cast<std::size_t>(source.spans[i].first));
                if (!parse_lossless_frame(bytes.first(static_cast<std::size_t>(source.spans[i].second)), f, last))
                    return;
                const std::span<const std::uint8_t> scan =
                    bytes.first(static_cast<std::size_t>(source.spans[i].second)).subspan(f.header_size);
                std::vector<std::uint16_t> frame(static_cast<std::size_t>(f.samples()));
                std::vector<std::uint8_t> again;
                ok[i] = 0;
                if (!decode_lossless(scan.first(lossless_scan_size(scan)), f, frame.data()) ||
                    !encode_lossless(f, frame.data(), again, zeros) || again.size() > scan.size() ||
                    !std::equal(again.begin(), again.end(), scan.begin()))
                    return;
                place_frame(p, f, grid_index(p, i), [&](std::uint64_t k, std::uint64_t at) { samples[at] = frame[k]; });
                p.heads[i].assign(bytes.begin(), bytes.begin() + static_cast<std::ptrdiff_t>(f.header_size));
                p.tails[i].assign(bytes.begin() + static_cast<std::ptrdiff_t>(f.header_size + again.size()),
                                  data.begin() + static_cast<std::ptrdiff_t>(next_start(i)));
                ok[i] = 1;
            });
        }
    }
    if (std::find(ok.begin(), ok.end(), 0) != ok.end())
        return false;
    p.shift = 0;
    std::vector<std::uint8_t> again(data.size());
    if (!codec_restore(samples, p, again) || !std::equal(again.begin(), again.end(), data.begin()))
        return false;
    // The low bits 0 in every sample are left out.
    std::uint32_t all = 0;
    for (const std::uint16_t v : samples)
        all |= v;
    p.shift = all == 0 ? 0 : static_cast<std::uint32_t>(std::countr_zero(all));
    if (p.shift != 0)
        for (std::uint16_t& v : samples)
            v = static_cast<std::uint16_t>(v >> p.shift);
    return true;
}

}  // namespace flz::detail
