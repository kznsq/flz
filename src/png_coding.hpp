// Lossless coding of PNG images: the image data is decompressed and coded as
// pixels by the model of image_coding.hpp, and the compressed data is written
// again byte for byte from the pixels by the deflate coder of
// deflate_coding.hpp.
//
// Images taken: 8- or 16-bit grey, grey and alpha, RGB and RGBA, not
// interlaced, with one zlib stream over consecutive IDAT chunks. A region of
// this coder is a PNG file's chunks, from its IHDR chunk to the end of its
// IEND chunk; the signature before them stays in the main stream. It is found
// by the signature in any input.
//
// Code: a varint with the size of the kept bytes and those bytes (the file
// without the data and the CRC of its IDAT chunks, from the IHDR chunk on); a
// flags byte (1: the
// IDAT chunks' CRCs follow, 4 bytes each, as they are not those of their
// contents; 2: the zlib stream's Adler-32 follows, 4 bytes, for the same
// reason); the zlib header's two bytes; a varint with the number of bytes
// after the zlib stream in the IDAT data and those bytes; a varint with the
// size of the deflate code (deflate_coding.hpp) and that code; a varint with
// the size of the rows' filter types code and that code; then the pixels'
// code (image_coding.hpp).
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

inline std::uint32_t crc32(std::uint32_t crc, std::span<const std::uint8_t> data)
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
            if (png.width == 0 || png.height == 0 || h[10] != 0 || h[11] != 0 || h[12] != 0 || (png.depth != 8 && png.depth != 16))
                return false;
            png.channels = png.colour == 0 ? 1 : png.colour == 2 ? 3 : png.colour == 4 ? 2 : png.colour == 6 ? 4 : 0;
            if (png.channels == 0 || std::uint64_t{png.width} * png.height > kMaxPixels)
                return false;
            png.pixel_bytes = std::size_t{png.channels} * png.depth / 8;
            png.row_bytes = png.pixel_bytes * png.width;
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

// The size of the PNG file at the start of `data` (signature included) when
// it is one this coder takes, else 0.
inline std::size_t png_size(std::span<const std::uint8_t> data)
{
    png_detail::Png png;
    if (data.size() < 8 || !std::equal(png_detail::kSignature.begin(), png_detail::kSignature.end(), data.begin()))
        return 0;
    return png_detail::parse(data.subspan(8), png) ? 8 + png.size : 0;
}

struct PngRegion {
    std::uint64_t offset = 0;
    std::uint64_t size = 0;
};

inline constexpr std::uint64_t kMinPngBytes = 512;

// The regions (see the top of this file) of the PNG files in `data` that
// this coder takes, of kMinPngBytes or more, in order, outside the regions
// `taken` (in order); the encoder makes sure of each.
inline std::vector<PngRegion> find_png_regions(std::span<const std::uint8_t> data, const std::vector<PngRegion>& taken)
{
    std::vector<PngRegion> found;
    std::size_t next_taken = 0;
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
        if (data.size() - p < 8 || !std::equal(png_detail::kSignature.begin(), png_detail::kSignature.end(), hit)) {
            ++p;
            continue;
        }
        const std::size_t size = png_size(data.subspan(p));
        const bool clear = next_taken >= taken.size() || p + size <= taken[next_taken].offset;
        if (size < kMinPngBytes || !clear) {
            ++p;
            continue;
        }
        found.push_back({p + 8, size - 8});
        p += size;
    }
    return found;
}

// The code of a PNG region `data` (see the top of this file), or nothing
// when it is not one this coder takes or writes back exactly.
inline std::vector<std::uint8_t> encode_png(std::span<const std::uint8_t> data)
{
    using namespace png_detail;
    Png png;
    if (!parse(data, png) || png.size != data.size())
        return {};
    // The kept bytes, the IDAT data, and whether the CRCs are those of the contents.
    std::vector<std::uint8_t> kept, idat;
    std::vector<std::uint32_t> crcs;
    bool crcs_kept = false;
    std::size_t from = 0;
    for (std::size_t i = png.first_idat; i <= png.last_idat; ++i) {
        const std::size_t p = png.chunks[i];
        const std::uint32_t length = be32(&data[p]);
        kept.insert(kept.end(), data.begin() + static_cast<std::ptrdiff_t>(from), data.begin() + static_cast<std::ptrdiff_t>(p + 8));
        idat.insert(idat.end(), data.begin() + static_cast<std::ptrdiff_t>(p + 8), data.begin() + static_cast<std::ptrdiff_t>(p + 8 + length));
        const std::uint32_t crc = be32(&data[p + 8 + length]);
        crcs.push_back(crc);
        crcs_kept |= crc != crc32(0, data.subspan(p + 4, std::size_t{length} + 4));
        from = p + 12 + length;
    }
    kept.insert(kept.end(), data.begin() + static_cast<std::ptrdiff_t>(from), data.end());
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
    const std::vector<std::uint8_t> image_code = encode_image(samples, layout);
    if (image_code.size() + deflate_code.size() + kept.size() >= data.size() / 32 * 31)
        return {};
    std::vector<std::uint8_t> out;
    write_varint(out, kept.size());
    out.insert(out.end(), kept.begin(), kept.end());
    out.push_back(static_cast<std::uint8_t>((crcs_kept ? 1 : 0) | (adler_kept ? 2 : 0)));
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
    std::uint64_t size = 0;
    if (!read_varint(code, at, size) || size > code.size() - at || size > out.size())
        return false;
    const std::span<const std::uint8_t> kept = code.subspan(at, static_cast<std::size_t>(size));
    at += static_cast<std::size_t>(size);
    // The kept bytes are a PNG file whose IDAT chunks hold neither data nor
    // CRC: their chunk lengths still say how much each held.
    Png png;
    std::vector<std::size_t> idat_at;  // in `kept`, after each IDAT chunk's type
    std::uint64_t idat_size = 0;
    {
        std::size_t p = 0;
        bool ended = false;
        while (!ended) {
            if (kept.size() - p < 8)
                return false;
            const std::uint32_t length = be32(&kept[p]);
            const std::uint8_t* type = &kept[p + 4];
            if (std::memcmp(type, "IDAT", 4) == 0) {
                idat_at.push_back(p + 8);
                idat_size += length;
                p += 8;
                continue;
            }
            if (length > kept.size() - p - 12)
                return false;
            if (p == 0) {
                if (std::memcmp(type, "IHDR", 4) != 0 || length != 13)
                    return false;
                const std::uint8_t* h = &kept[p + 8];
                png.width = be32(h);
                png.height = be32(h + 4);
                png.depth = h[8];
                png.colour = h[9];
                png.channels = png.colour == 0 ? 1 : png.colour == 2 ? 3 : png.colour == 4 ? 2 : png.colour == 6 ? 4 : 0;
                if (png.width == 0 || png.height == 0 || png.channels == 0 || (png.depth != 8 && png.depth != 16) ||
                    std::uint64_t{png.width} * png.height > kMaxPixels)
                    return false;
                png.pixel_bytes = std::size_t{png.channels} * png.depth / 8;
                png.row_bytes = png.pixel_bytes * png.width;
            }
            ended = std::memcmp(type, "IEND", 4) == 0;
            p += 12 + length;
        }
        if (p != kept.size() || idat_at.empty() || png.channels == 0)
            return false;
    }
    if (at >= code.size())
        return false;
    const std::uint8_t flags = code[at++];
    std::vector<std::uint32_t> crcs;
    if (flags & 1) {
        if ((code.size() - at) / 4 < idat_at.size())
            return false;
        for (std::size_t i = 0; i < idat_at.size(); ++i, at += 4)
            crcs.push_back(be32(&code[at]));
    }
    std::uint32_t adler = 0;
    if (flags & 2) {
        if (code.size() - at < 4)
            return false;
        adler = be32(&code[at]);
        at += 4;
    }
    if (flags > 3 || code.size() - at < 2)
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
    if (!decode_image(code.subspan(at), layout, samples))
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
    if (idat.size() != idat_size || kept.size() + idat.size() + 4 * idat_at.size() != out.size())
        return false;
    // The file: the kept bytes with each IDAT chunk's data and CRC put back.
    std::size_t o = 0, k = 0, d = 0;
    for (std::size_t i = 0; i < idat_at.size(); ++i) {
        const std::size_t p = idat_at[i];
        std::copy(kept.begin() + static_cast<std::ptrdiff_t>(k), kept.begin() + static_cast<std::ptrdiff_t>(p), out.begin() + static_cast<std::ptrdiff_t>(o));
        o += p - k;
        k = p;
        const std::uint32_t length = be32(&kept[p - 8]);
        std::copy(idat.begin() + static_cast<std::ptrdiff_t>(d), idat.begin() + static_cast<std::ptrdiff_t>(d + length), out.begin() + static_cast<std::ptrdiff_t>(o));
        const std::uint32_t crc = (flags & 1) ? crcs[i] : crc32(crc32(0, kept.subspan(p - 4, 4)), std::span(idat).subspan(d, length));
        o += length;
        d += length;
        out[o++] = static_cast<std::uint8_t>(crc >> 24);
        out[o++] = static_cast<std::uint8_t>(crc >> 16);
        out[o++] = static_cast<std::uint8_t>(crc >> 8);
        out[o++] = static_cast<std::uint8_t>(crc);
    }
    std::copy(kept.begin() + static_cast<std::ptrdiff_t>(k), kept.end(), out.begin() + static_cast<std::ptrdiff_t>(o));
    return true;
}

}  // namespace flz::detail
