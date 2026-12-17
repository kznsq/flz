// Lossless coding of PNG images: the image data is decompressed and coded as
// pixels by the model of image_coding.hpp, and the compressed data is written
// again byte for byte from the pixels by the deflate coder of
// deflate_coding.hpp.
//
// Images taken: 8- or 16-bit grey, grey and alpha, RGB and RGBA, not
// interlaced, with one zlib stream over consecutive IDAT chunks. A region of
// this coder is a PNG file's IDAT chunks, from the length field of the first
// to the end of the CRC of the last; the rest of the file (its signature, its
// header and the other chunks) stays in the main stream. It is found by the
// signature in any input.
//
// Code: the image header's width and height (varints), bit depth and colour
// type (a byte each); a flags byte (1: the IDAT chunks' CRCs follow, 4 bytes
// each, as they are not those of their contents; 2: the zlib stream's
// Adler-32 follows, 4 bytes, for the same reason; 4: the chunks' lengths are
// listed one by one; 8: the pixels are coded with the pixel networks, set for
// every 8-bit image; 16: the pixels are coded in small bands, set for the
// images that get more bands so; 32: the pixels are coded by the quick
// picture coder, with neither of the two before); a varint with
// the number of IDAT chunks, then their
// lengths: all of them (flag 4), or the length every chunk but the last has
// (when there are two or more) and the last one's, as varints; the CRCs and
// the Adler-32 the flags call for; the zlib header's two bytes; a varint with
// the number of bytes after the zlib stream in the IDAT data and those bytes;
// a varint with the size of the deflate code (deflate_coding.hpp) and that
// code; a varint with the size of the rows' filter types code and that code;
// then the pixels' code (image_coding.hpp); or the quick picture coder's: the
// rows in as many bands as small bands would be, for each band but the last
// a varint with the size of its code, then the codes (quick_picture.hpp).
#pragma once

#include <algorithm>
#include <array>
#include <cstdint>
#include <cstring>
#include <span>
#include <vector>

#include "code_filter.hpp"
#include "deflate_coding.hpp"
#include "image_coding.hpp"
#include "model.hpp"
#include "quick_picture.hpp"

namespace flz::detail {

namespace png_detail {

inline constexpr std::array<std::uint8_t, 8> kSignature = {0x89, 'P', 'N', 'G', '\r', '\n', 0x1A, '\n'};

inline constexpr std::array<std::uint32_t, 256> kCrcTable = [] {
    std::array<std::uint32_t, 256> t{};
    for (std::uint32_t n = 0; n < 256; ++n) {
        std::uint32_t c = n;
        for (int k = 0; k < 8; ++k)
            c = (c & 1) ? 0xEDB88320u ^ (c >> 1) : c >> 1;
        t[n] = c;
    }
    return t;
}();

constexpr std::uint32_t crc32(std::uint32_t crc, std::span<const std::uint8_t> data)
{
    crc = ~crc;
    for (const std::uint8_t b : data)
        crc = kCrcTable[(crc ^ b) & 0xFF] ^ (crc >> 8);
    return ~crc;
}

inline std::uint32_t adler32(std::span<const std::uint8_t> data)
{
    std::uint32_t a = 1, b = 0;
    std::size_t i = 0;
    while (i < data.size()) {
        const std::size_t n = std::min<std::size_t>(data.size() - i, 5552);
        for (std::size_t k = 0; k < n; ++k) {
            a += data[i + k];
            b += a;
        }
        a %= 65521;
        b %= 65521;
        i += n;
    }
    return b << 16 | a;
}

inline std::uint32_t be32(const std::uint8_t* p) { return std::uint32_t{p[0]} << 24 | std::uint32_t{p[1]} << 16 | std::uint32_t{p[2]} << 8 | p[3]; }

inline void put_be32(std::vector<std::uint8_t>& out, std::uint32_t v)
{
    out.insert(out.end(), {static_cast<std::uint8_t>(v >> 24), static_cast<std::uint8_t>(v >> 16), static_cast<std::uint8_t>(v >> 8),
                           static_cast<std::uint8_t>(v)});
}

struct Png {
    std::uint32_t width = 0, height = 0;
    std::uint8_t depth = 0, colour = 0;
    std::uint8_t channels = 0;
    std::size_t row_bytes = 0, pixel_bytes = 0;
    std::size_t first_idat = 0, last_idat = 0;  // chunk indices
    std::vector<std::size_t> chunks;            // offset of each chunk's length field
    std::size_t size = 0;                       // bytes through the end of IEND
};

inline constexpr std::size_t kMaxPixels = std::size_t{1} << 31;

// Fills the image facts of `png` from its width, height, depth and colour
// type; false for an image this coder does not take.
inline bool set_layout(Png& png)
{
    png.channels = png.colour == 0 ? 1 : png.colour == 2 ? 3 : png.colour == 4 ? 2 : png.colour == 6 ? 4 : 0;
    if (png.width == 0 || png.height == 0 || png.channels == 0 || (png.depth != 8 && png.depth != 16) ||
        std::uint64_t{png.width} * png.height > kMaxPixels)
        return false;
    png.pixel_bytes = std::size_t{png.channels} * png.depth / 8;
    png.row_bytes = png.pixel_bytes * png.width;
    return true;
}

// Parses the chunks of a PNG file at the start of `data` (after its
// signature); false for anything but an image this coder takes.
inline bool parse(std::span<const std::uint8_t> data, Png& png)
{
    png = Png{};
    if (data.size() < 25 + 12)
        return false;
    bool idat_seen = false, idat_done = false;
    for (std::size_t p = 0;;) {
        if (data.size() - p < 12)
            return false;
        const std::uint32_t length = be32(&data[p]);
        if (length > data.size() - p - 12)
            return false;
        const std::uint8_t* type = &data[p + 4];
        png.chunks.push_back(p);
        const std::size_t index = png.chunks.size() - 1;
        if (index == 0) {
            if (std::memcmp(type, "IHDR", 4) != 0 || length != 13)
                return false;
            const std::uint8_t* h = &data[p + 8];
            png.width = be32(h);
            png.height = be32(h + 4);
            png.depth = h[8];
            png.colour = h[9];
            if (h[10] != 0 || h[11] != 0 || h[12] != 0 || !set_layout(png))
                return false;
        } else if (std::memcmp(type, "IDAT", 4) == 0) {
            if (idat_done)
                return false;
            if (!idat_seen)
                png.first_idat = index;
            idat_seen = true;
            png.last_idat = index;
        } else {
            if (idat_seen)
                idat_done = true;
            if (std::memcmp(type, "IEND", 4) == 0) {
                png.size = p + 12 + length;
                return idat_seen;
            }
        }
        p += 12 + length;
    }
}

inline constexpr std::array<std::uint8_t, 4> kIdat = {'I', 'D', 'A', 'T'};

// The CRC of an IDAT chunk's type, where each chunk's CRC starts.
inline constexpr std::uint32_t kIdatCrc = crc32(0, kIdat);

inline int paeth(int a, int b, int c)
{
    const int p = a + b - c, pa = std::abs(p - a), pb = std::abs(p - b), pc = std::abs(p - c);
    return pa <= pb && pa <= pc ? a : pb <= pc ? b : c;
}

// Undoes the rows' filters of `raw` (a filter type byte, then the row) into
// `pixels` and `filters`; false for a filter type above 4.
inline bool unfilter(std::span<const std::uint8_t> raw, const Png& png, std::vector<std::uint8_t>& pixels, std::vector<std::uint8_t>& filters)
{
    const std::size_t rb = png.row_bytes, bpp = png.pixel_bytes;
    pixels.assign(rb * png.height, 0);
    filters.assign(png.height, 0);
    for (std::size_t y = 0; y < png.height; ++y) {
        const std::uint8_t* in = raw.data() + y * (rb + 1);
        const std::uint8_t f = in[0];
        if (f > 4)
            return false;
        filters[y] = f;
        ++in;
        std::uint8_t* out = pixels.data() + y * rb;
        const std::uint8_t* up = y > 0 ? out - rb : nullptr;
        for (std::size_t i = 0; i < rb; ++i) {
            const int a = i >= bpp ? out[i - bpp] : 0, b = up ? up[i] : 0, c = up && i >= bpp ? up[i - bpp] : 0;
            int v = in[i];
            switch (f) {
                case 1: v += a; break;
                case 2: v += b; break;
                case 3: v += (a + b) >> 1; break;
                case 4: v += paeth(a, b, c); break;
                default: break;
            }
            out[i] = static_cast<std::uint8_t>(v);
        }
    }
    return true;
}

// The rows of `pixels` filtered with `filters`, each after its type byte.
inline void filter(std::span<const std::uint8_t> pixels, const Png& png, std::span<const std::uint8_t> filters, std::vector<std::uint8_t>& raw)
{
    const std::size_t rb = png.row_bytes, bpp = png.pixel_bytes;
    raw.resize(png.height * (rb + 1));
    for (std::size_t y = 0; y < png.height; ++y) {
        std::uint8_t* out = raw.data() + y * (rb + 1);
        const std::uint8_t f = filters[y];
        *out++ = f;
        const std::uint8_t* in = pixels.data() + y * rb;
        const std::uint8_t* up = y > 0 ? in - rb : nullptr;
        for (std::size_t i = 0; i < rb; ++i) {
            const int a = i >= bpp ? in[i - bpp] : 0, b = up ? up[i] : 0, c = up && i >= bpp ? up[i - bpp] : 0;
            int v = in[i];
            switch (f) {
                case 1: v -= a; break;
                case 2: v -= b; break;
                case 3: v -= (a + b) >> 1; break;
                case 4: v -= paeth(a, b, c); break;
                default: break;
            }
            out[i] = static_cast<std::uint8_t>(v);
        }
    }
}

// The rows' filter types through the range coder, each keyed by the one before.
template <class Coder>
void code_filters(Coder& coder, Counters& model, std::vector<std::uint8_t>& filters)
{
    std::size_t before = 5;
    for (std::uint8_t& f : filters) {
        std::size_t node = 1;
        for (int i = 2; i >= 0; --i) {
            const std::size_t slot = before * 8 + node;
            const int b = coder.bit((f >> i) & 1, std::clamp(model.p(slot), 1, kProbabilityOne - 1));
            model.update(slot, b);
            node = node << 1 | static_cast<std::size_t>(b);
        }
        f = static_cast<std::uint8_t>(node - 8);
        before = std::min<std::size_t>(f, 5);
    }
}

}  // namespace png_detail

// The fields of a PNG file's image header that its region's code needs.
struct PngHeader {
    std::uint32_t width = 0, height = 0;
    std::uint8_t depth = 0, colour = 0;
};

struct PngRegion {
    std::uint64_t offset = 0;
    std::uint64_t size = 0;
    PngHeader header{};
};

inline constexpr std::uint64_t kMinPngBytes = 512;

// The regions (see the top of this file) of the PNG files in `data` that
// this coder takes, of kMinPngBytes or more, in order, with their files
// outside the regions `taken` (in order); the encoder makes sure of each.
inline std::vector<PngRegion> find_png_regions(std::span<const std::uint8_t> data, const std::vector<PngRegion>& taken)
{
    std::vector<PngRegion> found;
    std::size_t next_taken = 0;
    png_detail::Png png;
    for (std::size_t p = 0; data.size() - p >= 8;) {
        const auto* hit = static_cast<const std::uint8_t*>(std::memchr(data.data() + p, 0x89, data.size() - p));
        if (hit == nullptr)
            break;
        p = static_cast<std::size_t>(hit - data.data());
        while (next_taken < taken.size() && taken[next_taken].offset + taken[next_taken].size <= p)
            ++next_taken;
        if (next_taken < taken.size() && taken[next_taken].offset <= p) {
            p = static_cast<std::size_t>(taken[next_taken].offset + taken[next_taken].size);
            continue;
        }
        if (data.size() - p < 8 || !std::equal(png_detail::kSignature.begin(), png_detail::kSignature.end(), hit) ||
            !png_detail::parse(data.subspan(p + 8), png)) {
            ++p;
            continue;
        }
        const std::size_t size = 8 + png.size;
        const std::size_t first = 8 + png.chunks[png.first_idat];
        const std::size_t end = 8 + png.chunks[png.last_idat] + 12 + png_detail::be32(&data[p + 8 + png.chunks[png.last_idat]]);
        const bool clear = next_taken >= taken.size() || p + size <= taken[next_taken].offset;
        if (end - first < kMinPngBytes || !clear) {
            ++p;
            continue;
        }
        found.push_back({p + first, end - first, {png.width, png.height, png.depth, png.colour}});
        p += size;
    }
    return found;
}

namespace png_detail {

// The pixels' code by the quick picture coder.
inline std::vector<std::uint8_t> encode_quick_bands(std::span<const std::uint16_t> samples, const ImageLayout& layout)
{
    const std::vector<std::uint32_t> starts = image_detail::band_starts(layout, true);
    const std::size_t line = std::size_t{layout.width} * layout.channels;
    const std::int32_t half = std::int32_t{1} << (layout.depth - 1);
    std::vector<std::vector<std::uint8_t>> codes(starts.size());
    sensor_detail::for_each_band(starts.size(), [&](std::size_t i) {
        const std::uint32_t end = i + 1 < starts.size() ? starts[i + 1] : layout.height;
        codes[i] = encode_quick({layout.width, end - starts[i], layout.channels, layout.depth}, [&](std::size_t y, std::int16_t* row) {
            const std::uint16_t* from = samples.data() + (starts[i] + y) * line;
            for (std::size_t k = 0; k < line; ++k)
                row[k] = static_cast<std::int16_t>(from[k] - half);
        });
    });
    std::vector<std::uint8_t> out;
    for (std::size_t i = 0; i + 1 < codes.size(); ++i)
        write_varint(out, codes[i].size());
    for (const std::vector<std::uint8_t>& code : codes)
        out.insert(out.end(), code.begin(), code.end());
    return out;
}

// Decodes a code of encode_quick_bands into `samples`; false when it does not fit.
inline bool decode_quick_bands(std::span<const std::uint8_t> code, const ImageLayout& layout, std::span<std::uint16_t> samples)
{
    const std::vector<std::uint32_t> starts = image_detail::band_starts(layout, true);
    const std::size_t line = std::size_t{layout.width} * layout.channels;
    const std::int32_t half = std::int32_t{1} << (layout.depth - 1);
    std::size_t at = 0;
    std::vector<std::uint64_t> sizes(starts.size() - 1);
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
    codes.push_back(code.subspan(at));
    std::atomic<bool> good{true};
    sensor_detail::for_each_band(starts.size(), [&](std::size_t i) {
        const std::uint32_t end = i + 1 < starts.size() ? starts[i + 1] : layout.height;
        if (!decode_quick(codes[i], {layout.width, end - starts[i], layout.channels, layout.depth}, [&](std::size_t y, const std::int16_t* row) {
                std::uint16_t* to = samples.data() + (starts[i] + y) * line;
                for (std::size_t k = 0; k < line; ++k)
                    to[k] = static_cast<std::uint16_t>(row[k] + half);
            }))
            good = false;
    });
    return good;
}

}  // namespace png_detail

// The code of a PNG region `data` (see the top of this file) of an image with
// the header `header`, or nothing when it is not one this coder takes or
// writes back exactly. With `quick`, by the quick picture coder.
inline std::vector<std::uint8_t> encode_png(std::span<const std::uint8_t> data, const PngHeader& header, bool quick = false)
{
    using namespace png_detail;
    Png png;
    png.width = header.width;
    png.height = header.height;
    png.depth = header.depth;
    png.colour = header.colour;
    if (!set_layout(png))
        return {};
    // The IDAT chunks: their data, lengths and CRCs, and whether the CRCs are
    // those of the contents.
    std::vector<std::uint8_t> idat;
    std::vector<std::uint32_t> lengths, crcs;
    bool crcs_kept = false;
    for (std::size_t p = 0; p < data.size();) {
        if (data.size() - p < 12 || std::memcmp(&data[p + 4], kIdat.data(), 4) != 0)
            return {};
        const std::uint32_t length = be32(&data[p]);
        if (length > data.size() - p - 12)
            return {};
        const std::span<const std::uint8_t> contents = data.subspan(p + 8, length);
        idat.insert(idat.end(), contents.begin(), contents.end());
        const std::uint32_t crc = be32(&data[p + 8 + length]);
        lengths.push_back(length);
        crcs.push_back(crc);
        crcs_kept |= crc != crc32(kIdatCrc, contents);
        p += 12 + std::size_t{length};
    }
    if (lengths.empty())
        return {};
    const bool listed = std::any_of(lengths.begin(), lengths.end() - 1, [&](std::uint32_t l) { return l != lengths[0]; });
    // The zlib stream.
    if (idat.size() < 2 + 4 || (idat[0] & 15) != 8 || (idat[0] >> 4) > 7 || (idat[1] & 0x20) != 0 || (idat[0] * 256u + idat[1]) % 31 != 0)
        return {};
    const std::size_t expected = png.height * (png.row_bytes + 1);
    std::vector<std::uint8_t> raw;
    std::size_t deflate_size = 0;
    const std::vector<std::uint8_t> deflate_code = encode_deflate(std::span(idat).subspan(2), static_cast<std::uint8_t>((idat[0] >> 4) + 8),
                                                                  idat[1] >> 6, raw, deflate_size, expected);
    if (deflate_code.empty() || raw.size() != expected || idat.size() - 2 - deflate_size < 4)
        return {};
    const std::size_t adler_at = 2 + deflate_size;
    const std::uint32_t adler = be32(&idat[adler_at]);
    const bool adler_kept = adler != adler32(raw);
    std::vector<std::uint8_t> pixels, filters;
    if (!unfilter(raw, png, pixels, filters))
        return {};
    // The pixels as samples.
    const ImageLayout layout{png.width, png.height, png.channels, png.depth};
    std::vector<std::uint16_t> samples(pixels.size() / (png.depth / 8));
    if (png.depth == 8)
        std::copy(pixels.begin(), pixels.end(), samples.begin());
    else
        for (std::size_t i = 0; i < samples.size(); ++i)
            samples[i] = static_cast<std::uint16_t>(pixels[2 * i] << 8 | pixels[2 * i + 1]);
    std::vector<std::uint8_t> filter_code;
    {
        RangeEncoder coder;
        Counters model(6 * 8, 255);
        std::vector<std::uint8_t> f = filters;
        code_filters(coder, model, f);
        filter_code = coder.finish();
    }
    const bool network = png.depth == 8 && !quick;
    const bool small_bands = takes_small_bands(layout) && !quick;
    const std::vector<std::uint8_t> image_code = quick ? encode_quick_bands(samples, layout) : encode_image(samples, layout, network, small_bands);
    std::vector<std::uint8_t> out;
    write_varint(out, png.width);
    write_varint(out, png.height);
    out.push_back(png.depth);
    out.push_back(png.colour);
    out.push_back(static_cast<std::uint8_t>((crcs_kept ? 1 : 0) | (adler_kept ? 2 : 0) | (listed ? 4 : 0) | (network ? 8 : 0) | (small_bands ? 16 : 0) | (quick ? 32 : 0)));
    write_varint(out, lengths.size());
    if (listed)
        for (const std::uint32_t l : lengths)
            write_varint(out, l);
    else {
        if (lengths.size() > 1)
            write_varint(out, lengths[0]);
        write_varint(out, lengths.back());
    }
    if (crcs_kept)
        for (const std::uint32_t c : crcs)
            put_be32(out, c);
    if (adler_kept)
        put_be32(out, adler);
    out.insert(out.end(), idat.begin(), idat.begin() + 2);
    write_varint(out, idat.size() - adler_at - 4);
    out.insert(out.end(), idat.begin() + static_cast<std::ptrdiff_t>(adler_at + 4), idat.end());
    write_varint(out, deflate_code.size());
    out.insert(out.end(), deflate_code.begin(), deflate_code.end());
    write_varint(out, filter_code.size());
    out.insert(out.end(), filter_code.begin(), filter_code.end());
    out.insert(out.end(), image_code.begin(), image_code.end());
    return out;
}

// Decodes a code of encode_png into `out`, the region it was made from;
// false when the code does not make exactly `out.size()` bytes.
inline bool decode_png(std::span<const std::uint8_t> code, std::span<std::uint8_t> out)
{
    using namespace png_detail;
    std::size_t at = 0;
    std::uint64_t width = 0, height = 0;
    if (!read_varint(code, at, width) || !read_varint(code, at, height) || width > UINT32_MAX || height > UINT32_MAX ||
        code.size() - at < 3)
        return false;
    Png png;
    png.width = static_cast<std::uint32_t>(width);
    png.height = static_cast<std::uint32_t>(height);
    png.depth = code[at];
    png.colour = code[at + 1];
    const std::uint8_t flags = code[at + 2];
    at += 3;
    const bool quick = (flags & 32) != 0;
    if (flags > 63 || !set_layout(png) || ((flags & 8) && png.depth != 8) || (quick && (flags & 24) != 0))
        return false;
    // The IDAT chunks' lengths: 12 bytes of each chunk are its length, type
    // and CRC.
    std::uint64_t count = 0;
    if (!read_varint(code, at, count) || count == 0 || count > out.size() / 12)
        return false;
    std::vector<std::uint32_t> lengths(static_cast<std::size_t>(count));
    const std::uint64_t room = out.size() - 12 * count;
    std::uint64_t idat_size = 0;
    if (flags & 4) {
        for (std::uint32_t& l : lengths) {
            std::uint64_t v = 0;
            if (!read_varint(code, at, v) || v > UINT32_MAX || v > room - idat_size)
                return false;
            l = static_cast<std::uint32_t>(v);
            idat_size += v;
        }
    } else {
        std::uint64_t each = 0, last = 0;
        if ((count > 1 && !read_varint(code, at, each)) || !read_varint(code, at, last) || each > UINT32_MAX || last > UINT32_MAX ||
            last > room || (count > 1 && each > (room - last) / (count - 1)))
            return false;
        std::fill(lengths.begin(), lengths.end() - 1, static_cast<std::uint32_t>(each));
        lengths.back() = static_cast<std::uint32_t>(last);
        idat_size = each * (count - 1) + last;
    }
    if (idat_size != room)
        return false;
    std::vector<std::uint32_t> crcs;
    if (flags & 1) {
        if ((code.size() - at) / 4 < count)
            return false;
        for (std::size_t i = 0; i < count; ++i, at += 4)
            crcs.push_back(be32(&code[at]));
    }
    std::uint32_t adler = 0;
    if (flags & 2) {
        if (code.size() - at < 4)
            return false;
        adler = be32(&code[at]);
        at += 4;
    }
    if (code.size() - at < 2)
        return false;
    const std::uint8_t header[2] = {code[at], code[at + 1]};
    at += 2;
    std::uint64_t trailing = 0, deflate_size = 0, filter_size = 0;
    if (!read_varint(code, at, trailing) || trailing > code.size() - at)
        return false;
    const std::span<const std::uint8_t> trailer = code.subspan(at, static_cast<std::size_t>(trailing));
    at += static_cast<std::size_t>(trailing);
    if (!read_varint(code, at, deflate_size) || deflate_size > code.size() - at)
        return false;
    const std::span<const std::uint8_t> deflate_code = code.subspan(at, static_cast<std::size_t>(deflate_size));
    at += static_cast<std::size_t>(deflate_size);
    if (!read_varint(code, at, filter_size) || filter_size > code.size() - at)
        return false;
    const std::span<const std::uint8_t> filter_code = code.subspan(at, static_cast<std::size_t>(filter_size));
    at += static_cast<std::size_t>(filter_size);
    // Deflate makes at most 258 bytes of 2 bits of code.
    const std::uint64_t pixel_count = std::uint64_t{png.width} * png.height;
    if (std::uint64_t{png.height} * (png.row_bytes + 1) > 1040 * idat_size + 4096)
        return false;
    const ImageLayout layout{png.width, png.height, png.channels, png.depth};
    std::vector<std::uint16_t> samples(static_cast<std::size_t>(pixel_count) * png.channels);
    if (!(quick ? decode_quick_bands(code.subspan(at), layout, samples) : decode_image(code.subspan(at), layout, samples, (flags & 8) != 0, (flags & 16) != 0)))
        return false;
    std::vector<std::uint8_t> filters(png.height, 0);
    {
        RangeDecoder coder(filter_code);
        Counters model(6 * 8, 255);
        code_filters(coder, model, filters);
        for (const std::uint8_t f : filters)
            if (f > 4)
                return false;
    }
    std::vector<std::uint8_t> pixels(png.row_bytes * png.height);
    if (png.depth == 8)
        std::copy(samples.begin(), samples.end(), pixels.begin());
    else
        for (std::size_t i = 0; i < samples.size(); ++i) {
            pixels[2 * i] = static_cast<std::uint8_t>(samples[i] >> 8);
            pixels[2 * i + 1] = static_cast<std::uint8_t>(samples[i]);
        }
    std::vector<std::uint8_t> raw;
    filter(pixels, png, filters, raw);
    std::vector<std::uint8_t> idat(header, header + 2);
    if (!decode_deflate(deflate_code, raw, idat))
        return false;
    put_be32(idat, (flags & 2) ? adler : adler32(raw));
    idat.insert(idat.end(), trailer.begin(), trailer.end());
    if (idat.size() != idat_size)
        return false;
    // The chunks: each one's length, type, data and CRC.
    std::size_t o = 0, d = 0;
    for (std::size_t i = 0; i < lengths.size(); ++i) {
        const std::uint32_t length = lengths[i];
        const std::span<const std::uint8_t> contents = std::span(idat).subspan(d, length);
        const std::uint32_t crc = (flags & 1) ? crcs[i] : crc32(kIdatCrc, contents);
        for (const std::uint32_t v : {length, be32(kIdat.data())})
            for (int s = 24; s >= 0; s -= 8)
                out[o++] = static_cast<std::uint8_t>(v >> s);
        std::copy(contents.begin(), contents.end(), out.begin() + static_cast<std::ptrdiff_t>(o));
        o += length;
        d += length;
        for (int s = 24; s >= 0; s -= 8)
            out[o++] = static_cast<std::uint8_t>(crc >> s);
    }
    return true;
}

}  // namespace flz::detail
