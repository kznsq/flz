// GIF images decompressed in place: the LZW data of each picture is replaced
// by its pixels (palette indices, in the order the file stores them), and
// the input so transformed is packed as any other, where context models find
// what the pictures repeat; when unpacking, the LZW data is written again
// byte for byte from the pixels. The pixels may also be left out of the
// transformed input and coded by a model of pictures (palette_coding.hpp).
//
// A picture is found by the signature (GIF87a or GIF89a) in any input, and
// is the picture data of one image of the file: from its byte of the LZW
// minimum code size to the zero-length block that ends its sub-blocks. Every
// image of an animated file is one of its own. Its LZW data is taken when the
// encoder below writes it again exactly: a clear code first; codes as long as
// the table needs (one bit longer when the next free code reaches a power of
// two, up to 12 bits); when the table is full (the next free code 4096, or
// with flag 1 already 4095), a clear code and a fresh table; the end code
// last; the bits packed least significant first, the last byte filled with
// zeros; the bytes in sub-blocks of one length but for the last, which is
// shorter or as long. Encoders that optimise take a shorter string than the
// longest the table holds in places: those places are kept (flag 2), and a
// string that so gets a second code is coded by the first, or with flag 4 by
// the second.
//
// Table, after a code region table whose one region, of kind kGif, covers the
// whole input: a varint with the size of the transformed input; a varint with
// the number of pictures (one or more); per picture, in order: a varint with
// the bytes kept as they are since the end of the picture before (or the
// start), counted in the transformed input; a varint with its number of
// pixels (one or more); its minimum code size (2 to 8); a flags byte (1: the
// table is cleared one code earlier; 2: shorter strings follow; 4, only with
// 2: a string with two codes is coded by the newer; 8: the pixels are coded
// apart); the length of its sub-blocks (1 to 255); with flag 8, a varint with
// the pixels in a row (one or more); with flag 2, a varint with the number of
// shorter strings (one or more), then per string a varint with its step
// (counted from 0, clear codes not counted) less that of the one before (for
// the first, its step) and a varint with its length in pixels. Where pictures
// have flag 8: a byte with the binary logarithm of the number of the model's
// buckets per context, plus 64 (kGifColours) where they are coded as colours
// and plus 128 (kGifCertain) where what is as good as certain takes no model,
// a varint with the size of the code of their pixels, and that code
// (palette_coding.hpp). The palettes are found in the rest (GifPalettes).
// Then the packed stream, with its own byte 0, of the transformed input but
// for the pixels of pictures with flag 8; it never holds a region of kind
// kGif, kDatabases, kObjects, kMachineCode, kPrograms, kVideo or kZip itself.
#pragma once

#include <algorithm>
#include <array>
#include <cstdint>
#include <cstring>
#include <span>
#include <vector>

#include "code_filter.hpp"
#include "palette_coding.hpp"

namespace flz::detail {

struct GifHeader {
    std::uint32_t width = 0, height = 0;
    bool interlaced = false;
};

struct GifRegion {
    std::uint64_t offset = 0;
    std::uint64_t size = 0;
    GifHeader header{};
};

namespace gif_detail {

inline constexpr std::uint64_t kMinGifBytes = 512;
inline constexpr std::size_t kMaxPixels = std::size_t{1} << 28;

// Reads the sub-blocks at `at` (a length byte, then that many bytes, until a
// zero length); their data is appended to `data`, their lengths to
// `lengths`. The position after the terminator, or 0 when they run past
// `d`.
inline std::size_t read_blocks(std::span<const std::uint8_t> d, std::size_t at, std::vector<std::uint8_t>* data, std::vector<std::uint8_t>* lengths)
{
    while (at < d.size()) {
        const std::uint8_t n = d[at++];
        if (n == 0)
            return at;
        if (n > d.size() - at)
            return 0;
        if (data != nullptr)
            data->insert(data->end(), d.begin() + static_cast<std::ptrdiff_t>(at), d.begin() + static_cast<std::ptrdiff_t>(at + n));
        if (lengths != nullptr)
            lengths->push_back(n);
        at += n;
    }
    return 0;
}

// The row of the file that holds row `y` of an interlaced picture of
// `height` rows: rows 0, 8, 16, ... first, then 4, 12, ..., then 2, 6, ...,
// then 1, 3, ....
inline std::vector<std::uint32_t> interlaced_rows(std::uint32_t height)
{
    std::vector<std::uint32_t> order;
    for (const auto& [start, step] : std::array<std::pair<std::uint32_t, std::uint32_t>, 4>{{{0, 8}, {4, 8}, {2, 4}, {1, 2}}})
        for (std::uint32_t y = start; y < height; y += step)
            order.push_back(y);
    return order;  // order[k]: the picture row stored k-th
}

// Decodes LZW data of minimum code size `min` into exactly `count` pixels;
// false when it is not such data or does not end with the end code.
inline bool decode_lzw(std::span<const std::uint8_t> data, int min, std::size_t count, std::vector<std::uint8_t>& pixels,
                       std::vector<std::uint32_t>* lengths = nullptr)
{
    const std::uint32_t clear = 1u << min, end = clear + 1;
    std::vector<std::uint16_t> prefix(4096);
    std::vector<std::uint8_t> suffix(4096), first(4096);
    std::vector<std::uint8_t> stack(4096);
    for (std::uint32_t k = 0; k < clear; ++k) {
        suffix[k] = static_cast<std::uint8_t>(k);
        first[k] = static_cast<std::uint8_t>(k);
    }
    pixels.clear();
    pixels.reserve(count);
    std::uint64_t pos = 0;
    const std::uint64_t bits = std::uint64_t{data.size()} * 8;
    int size = min + 1;
    std::uint32_t next = end + 1, previous = 0xFFFF;
    bool started = false;
    while (true) {
        if (pos + static_cast<std::uint64_t>(size) > bits)
            return false;
        std::uint32_t code = 0;
        for (int k = 0; k < size; ++k, ++pos)
            code |= static_cast<std::uint32_t>((data[static_cast<std::size_t>(pos >> 3)] >> (pos & 7)) & 1) << k;
        if (code == clear) {
            size = min + 1;
            next = end + 1;
            previous = 0xFFFF;
            started = true;
            continue;
        }
        if (!started)
            return false;
        if (code == end)
            return pixels.size() == count;
        if (previous == 0xFFFF) {
            if (code >= clear)
                return false;
        } else {
            // A code may name the entry being made: the previous string and
            // its own first byte.
            if (code > next || code >= 4096 || (code == next && next >= 4096))
                return false;
            if (next < 4096) {
                prefix[next] = static_cast<std::uint16_t>(previous);
                suffix[next] = code < next ? first[code] : first[previous];
                first[next] = first[previous];
                ++next;
            }
        }
        std::uint32_t entry = code;
        std::size_t depth = 0;
        while (entry >= clear) {
            stack[depth++] = suffix[entry];
            entry = prefix[entry];
        }
        stack[depth++] = suffix[entry];
        if (depth > count - pixels.size())
            return false;
        if (lengths != nullptr)
            lengths->push_back(static_cast<std::uint32_t>(depth));
        while (depth > 0)
            pixels.push_back(stack[--depth]);
        previous = code;
        if (next == (1u << size) && size < 12)
            ++size;
    }
}

// A place where the encoder takes a shorter string than the longest the
// table holds: at its `step`-th string (counted from 0, clear codes not
// counted), one of `length` pixels.
struct LzwShort {
    std::uint32_t step = 0, length = 0;
};

// The LZW data of `pixels` as the encoder at the top of this file writes it,
// taking the shorter strings `shorts` (in order of their steps). With
// `lengths`, the lengths its strings must have instead: `shorts` is filled in
// with the places where they are shorter than the longest; false when one is
// longer.
inline bool lzw_strings(std::span<const std::uint8_t> pixels, int min, bool early_clear, bool newest, std::vector<LzwShort>& shorts,
                        const std::vector<std::uint32_t>* lengths, std::vector<std::uint8_t>* out_bytes)
{
    const std::uint32_t clear = 1u << min, end = clear + 1;
    const std::uint32_t full = early_clear ? 4095 : 4096;
    // Open addressing: key (prefix << 8 | byte) + 1, value code; a string
    // that gets a second code keeps the first, or with `newest` the second.
    constexpr std::size_t kSlots = 1 << 14;
    std::vector<std::uint32_t> keys(kSlots), values(kSlots);
    const auto find = [&](std::uint32_t key, std::size_t& slot) {
        slot = (key * 2654435761u) >> 18;
        while (keys[slot] != 0) {
            if (keys[slot] == key)
                return true;
            slot = (slot + 1) & (kSlots - 1);
        }
        return false;
    };
    std::uint64_t acc = 0;
    int filled = 0;
    int size = min + 1;
    const auto emit = [&](std::uint32_t code) {
        if (out_bytes == nullptr)
            return;
        acc |= std::uint64_t{code} << filled;
        filled += size;
        while (filled >= 8) {
            out_bytes->push_back(static_cast<std::uint8_t>(acc));
            acc >>= 8;
            filled -= 8;
        }
    };
    if (lengths != nullptr)
        shorts.clear();
    emit(clear);
    std::uint32_t next = end + 1;
    std::size_t next_short = 0;
    std::uint32_t step = 0;
    for (std::size_t pos = 0; pos < pixels.size(); ++step) {
        // The longest string the table holds at `pos`, or as long as told.
        std::uint32_t limit = UINT32_MAX;
        if (lengths != nullptr) {
            if (step >= lengths->size())
                return false;
            limit = (*lengths)[step];
        } else if (next_short < shorts.size() && shorts[next_short].step == step) {
            limit = shorts[next_short++].length;
        }
        std::uint32_t current = pixels[pos], length = 1;
        std::size_t slot = 0;
        bool cut = false;  // stopped by `limit` where the table holds a longer string
        while (pos + length < pixels.size() && find((current << 8 | pixels[pos + length]) + 1, slot)) {
            if (length == limit) {
                cut = true;
                break;
            }
            current = values[slot];
            ++length;
        }
        if (lengths != nullptr) {
            if (limit > length)
                return false;
            if (cut)
                shorts.push_back({step, limit});
        }
        emit(current);
        pos += length;
        if (pos < pixels.size()) {
            if (next < full) {
                const std::uint32_t key = (current << 8 | pixels[pos]) + 1;
                if (!find(key, slot) || newest) {
                    keys[slot] = key;
                    values[slot] = next;
                }
                ++next;
                if (next > (1u << size) && size < 12)
                    ++size;
            } else {
                emit(clear);
                std::fill(keys.begin(), keys.end(), 0u);
                next = end + 1;
                size = min + 1;
            }
        }
    }
    emit(end);
    if (out_bytes != nullptr && filled > 0)
        out_bytes->push_back(static_cast<std::uint8_t>(acc));
    return lengths == nullptr || step == lengths->size();
}

// The LZW data of `pixels` as the encoder at the top of this file writes it,
// with the shorter strings `shorts`.
inline std::vector<std::uint8_t> encode_lzw(std::span<const std::uint8_t> pixels, int min, bool early_clear, const std::vector<LzwShort>& shorts = {},
                                            bool newest = false)
{
    std::vector<std::uint8_t> out;
    std::vector<LzwShort> given = shorts;
    lzw_strings(pixels, min, early_clear, newest, given, nullptr, &out);
    return out;
}

// The sub-blocks of `data` of `length` bytes each but the last, then the terminator.
inline void write_blocks(std::vector<std::uint8_t>& out, std::span<const std::uint8_t> data, std::size_t length)
{
    for (std::size_t k = 0; k < data.size(); k += length) {
        const std::size_t n = std::min(length, data.size() - k);
        out.push_back(static_cast<std::uint8_t>(n));
        out.insert(out.end(), data.begin() + static_cast<std::ptrdiff_t>(k), data.begin() + static_cast<std::ptrdiff_t>(k + n));
    }
    out.push_back(0);
}

}  // namespace gif_detail

// The regions (see the top of this file) of the GIF images in `data` of
// kMinGifBytes or more, in order, outside the regions `taken` (in order); the
// encoder makes sure of each.
inline std::vector<GifRegion> find_gif_regions(std::span<const std::uint8_t> data, const std::vector<GifRegion>& taken)
{
    using namespace gif_detail;
    std::vector<GifRegion> found;
    std::size_t next_taken = 0;
    for (std::size_t p = 0; data.size() - p >= 13;) {
        const auto* hit = static_cast<const std::uint8_t*>(std::memchr(data.data() + p, 'G', data.size() - p - 12));
        if (hit == nullptr)
            break;
        p = static_cast<std::size_t>(hit - data.data());
        if (std::memcmp(hit, "GIF87a", 6) != 0 && std::memcmp(hit, "GIF89a", 6) != 0) {
            ++p;
            continue;
        }
        std::size_t at = p + 13;
        if (hit[10] & 0x80)
            at += 3 * (std::size_t{2} << (hit[10] & 7));
        std::vector<GifRegion> images;
        bool good = true;
        while (at < data.size() && good) {
            const std::uint8_t b = data[at];
            if (b == 0x3B) {
                ++at;
                break;
            }
            if (b == 0x21) {
                at = at + 2 <= data.size() ? read_blocks(data, at + 2, nullptr, nullptr) : 0;
                good = at != 0;
                continue;
            }
            if (b != 0x2C || data.size() - at < 11) {
                good = false;
                break;
            }
            const std::uint32_t w = data[at + 5] | std::uint32_t{data[at + 6]} << 8, h = data[at + 7] | std::uint32_t{data[at + 8]} << 8;
            const std::uint8_t flags = data[at + 9];
            at += 10;
            if (flags & 0x80)
                at += 3 * (std::size_t{2} << (flags & 7));
            if (at >= data.size() || data[at] < 2 || data[at] > 8) {
                good = false;
                break;
            }
            const std::size_t start = at;
            at = read_blocks(data, at + 1, nullptr, nullptr);
            good = at != 0;
            if (good && w != 0 && h != 0 && at - start >= kMinGifBytes)
                images.push_back({start, at - start, {w, h, (flags & 0x40) != 0}});
        }
        if (!good) {
            ++p;
            continue;
        }
        for (const GifRegion& r : images) {
            while (next_taken < taken.size() && taken[next_taken].offset + taken[next_taken].size <= r.offset)
                ++next_taken;
            if (next_taken < taken.size() && taken[next_taken].offset < r.offset + r.size)
                continue;
            found.push_back(r);
        }
        p = std::max(at, p + 1);
    }
    return found;
}

struct GifPicture {
    std::size_t offset = 0, stored = 0;  // in the input: where its region starts, and its bytes
    std::size_t pixels = 0;
    std::uint8_t min = 0, flags = 0, length = 0;
    std::vector<gif_detail::LzwShort> shorts;
    std::size_t width = 0;
};

// An input with the LZW data of its GIF pictures decompressed in place.
struct GifTransform {
    std::vector<GifPicture> pictures;
    std::vector<std::uint8_t> transformed;
    std::vector<std::uint64_t> member_starts;  // those of the input, moved into the transformed input
    int palette_bits = 0;                      // where pictures have flag kGifApart
    bool colours = false;                      // and whether their pixels are coded as colours
    std::vector<std::uint8_t> palette_code;
};

inline constexpr std::uint8_t kGifEarlyClear = 1;
inline constexpr std::uint8_t kGifShorts = 2;  // the places of shorter strings follow
inline constexpr std::uint8_t kGifNewest = 4;  // a string with two codes is coded by the newer (only with kGifShorts)
inline constexpr std::uint8_t kGifApart = 8;   // the pixels are coded by the model of pictures
inline constexpr std::uint8_t kGifColours = 64;   // beside the size of that model's tables: as colours
inline constexpr std::uint8_t kGifCertain = 128;  // and: what is as good as certain takes no model (palette_detail::Certain)
inline constexpr std::size_t kMaxShorts = 1 << 16;

// The most the transformed input may hold for an input of `size` bytes.
inline std::uint64_t max_gif_transformed(std::uint64_t size) { return std::min<std::uint64_t>(size * 16 + 4096, std::uint64_t{1} << 30); }

// The pictures of `data` (see the top of this file) that the encoder writes
// again exactly, and the input with them decompressed in place; none when no
// picture is taken. A picture is not taken across one of `member_starts`.
inline GifTransform transform_gifs(std::span<const std::uint8_t> data, const std::vector<std::uint64_t>& member_starts)
{
    using namespace gif_detail;
    GifTransform out;
    std::vector<GifRegion> found = find_gif_regions(data, {});
    std::vector<std::vector<std::uint8_t>> pixels;
    std::uint64_t grown = data.size();
    for (const GifRegion& r : found) {
        const auto across = std::find_if(member_starts.begin(), member_starts.end(),
                                         [&](std::uint64_t s) { return s > r.offset && s < r.offset + r.size; });
        if (across != member_starts.end())
            continue;
        const std::span<const std::uint8_t> region = data.subspan(static_cast<std::size_t>(r.offset), static_cast<std::size_t>(r.size));
        const std::size_t count = std::size_t{r.header.width} * r.header.height;
        if (count > kMaxPixels || grown + count > max_gif_transformed(data.size()))
            continue;
        const int min = region[0];
        std::vector<std::uint8_t> lzw, lengths, px;
        if (read_blocks(region, 1, &lzw, &lengths) != region.size() || lengths.empty())
            continue;
        const std::uint8_t length = lengths[0];
        std::vector<std::uint32_t> strings;
        if (std::any_of(lengths.begin(), lengths.end() - 1, [&](std::uint8_t l) { return l != length; }) || lengths.back() > length ||
            !decode_lzw(lzw, min, count, px, &strings))
            continue;
        // The encoder's strings: the longest the table holds but at the
        // places it took shorter ones, which are kept.
        int early = -1, newest = 0;
        std::vector<LzwShort> shorts;
        for (const int v : {0, 1, 2, 3}) {
            const bool e = (v & 1) != 0, n = (v & 2) != 0;
            std::vector<LzwShort> found_shorts;
            if (lzw_strings(px, min, e, n, found_shorts, &strings, nullptr) && found_shorts.size() <= kMaxShorts &&
                (n == 0 ? true : !found_shorts.empty()) && encode_lzw(px, min, e, found_shorts, n) == lzw) {
                early = e ? 1 : 0;
                newest = n ? 1 : 0;
                shorts = std::move(found_shorts);
                break;
            }
        }
        if (early < 0)
            continue;
        out.pictures.push_back({static_cast<std::size_t>(r.offset), static_cast<std::size_t>(r.size), count, static_cast<std::uint8_t>(min),
                                static_cast<std::uint8_t>((early ? kGifEarlyClear : 0) | (shorts.empty() ? 0 : kGifShorts) | (newest ? kGifNewest : 0)), length,
                                std::move(shorts), r.header.width});
        pixels.push_back(std::move(px));
        grown = grown - r.size + count;
    }
    if (out.pictures.empty())
        return out;
    std::size_t from = 0, next_start = 0;
    const auto starts_up_to = [&](std::size_t input_at) {
        while (next_start < member_starts.size() && member_starts[next_start] <= input_at) {
            out.member_starts.push_back(out.transformed.size() - (input_at - member_starts[next_start]));
            ++next_start;
        }
    };
    for (std::size_t k = 0; k < out.pictures.size(); ++k) {
        const GifPicture& g = out.pictures[k];
        out.transformed.insert(out.transformed.end(), data.begin() + static_cast<std::ptrdiff_t>(from), data.begin() + static_cast<std::ptrdiff_t>(g.offset));
        starts_up_to(g.offset);
        out.transformed.insert(out.transformed.end(), pixels[k].begin(), pixels[k].end());
        from = g.offset + g.stored;
    }
    out.transformed.insert(out.transformed.end(), data.begin() + static_cast<std::ptrdiff_t>(from), data.end());
    starts_up_to(data.size());
    while (out.member_starts.size() < member_starts.size())
        out.member_starts.push_back(out.transformed.size());
    return out;
}

// The transformed input of `t` without the pixels of its pictures;
// `member_starts`, those of `t`, are moved into it.
inline std::vector<std::uint8_t> without_pictures(const GifTransform& t, std::vector<std::uint64_t>& member_starts)
{
    std::vector<std::uint8_t> out;
    std::size_t end = 0, at = 0, next = 0;
    const auto keep = [&](std::size_t from, std::size_t to) {
        for (; next < member_starts.size() && member_starts[next] <= to; ++next)
            member_starts[next] = out.size() + (member_starts[next] > from ? static_cast<std::size_t>(member_starts[next]) - from : 0);
        out.insert(out.end(), t.transformed.begin() + static_cast<std::ptrdiff_t>(from), t.transformed.begin() + static_cast<std::ptrdiff_t>(to));
    };
    for (const GifPicture& g : t.pictures) {
        keep(at, at + (g.offset - end));
        at += g.offset - end + g.pixels;
        end = g.offset + g.stored;
    }
    keep(at, t.transformed.size());
    return out;
}

// Finds the palettes of the pictures of GIF files in bytes that hold the files
// without their pixels.
class GifPalettes {
public:
    explicit GifPalettes(std::span<const std::uint8_t> rest) : rest_(rest) {}

    // That of the picture whose LZW data stood at `at`, which is not before the
    // one asked for last: its own, which ends there, else the one of the last
    // file that starts before, else none.
    std::span<const std::uint8_t> find(std::size_t at)
    {
        constexpr std::size_t kDescriptor = 10, kFileHeader = 13;
        at = std::min(at, rest_.size());  // a damaged table may say more than there is
        for (std::size_t size = 6; size <= 768 && size + kDescriptor <= at; size *= 2) {
            const std::uint8_t* const d = rest_.data() + (at - size - kDescriptor);
            if (d[0] == 0x2C && (d[9] & 0x80) != 0 && std::size_t{6} << (d[9] & 7) == size)
                return rest_.subspan(at - size, size);
        }
        for (; next_ + kFileHeader <= at; ++next_) {
            const std::uint8_t* const h = rest_.data() + next_;
            if (std::memcmp(h, "GIF8", 4) != 0)
                continue;
            const std::size_t size = (h[10] & 0x80) != 0 ? std::size_t{6} << (h[10] & 7) : 0;
            palette_ = rest_.subspan(next_ + kFileHeader, std::min(size, rest_.size() - next_ - kFileHeader));
        }
        return palette_;
    }

private:
    std::span<const std::uint8_t> rest_, palette_;
    std::size_t next_ = 0;
};

// The pictures of `t`, whose pixels lie in its transformed input; `rest` is
// that without them.
inline std::vector<PalettePicture> pictures_of(GifTransform& t, std::span<const std::uint8_t> rest)
{
    std::vector<PalettePicture> pictures;
    GifPalettes palettes(rest);
    std::size_t end = 0, kept = 0, pixels = 0;  // the end of the picture before in the input, and what the transformed one holds before
    for (const GifPicture& g : t.pictures) {
        kept += g.offset - end;
        pictures.push_back({std::span(t.transformed).subspan(kept + pixels, g.pixels), g.width, palettes.find(kept), std::size_t{1} << g.min});
        pixels += g.pixels;
        end = g.offset + g.stored;
    }
    return pictures;
}

// Appends the table of `t` to `out`.
inline void write_gif_table(std::vector<std::uint8_t>& out, const GifTransform& t)
{
    write_varint(out, t.transformed.size());
    write_varint(out, t.pictures.size());
    std::size_t end = 0;  // the end of the picture before, in the input
    for (const GifPicture& g : t.pictures) {
        write_varint(out, g.offset - end);
        write_varint(out, g.pixels);
        out.push_back(g.min);
        out.push_back(g.flags);
        out.push_back(g.length);
        if (g.flags & kGifApart)
            write_varint(out, g.width);
        if (g.flags & kGifShorts) {
            write_varint(out, g.shorts.size());
            std::uint32_t step = 0;
            for (const gif_detail::LzwShort& s : g.shorts) {
                write_varint(out, s.step - step);
                write_varint(out, s.length);
                step = s.step;
            }
        }
        end = g.offset + g.stored;
    }
    if (std::any_of(t.pictures.begin(), t.pictures.end(), [](const GifPicture& g) { return (g.flags & kGifApart) != 0; })) {
        out.push_back(static_cast<std::uint8_t>(t.palette_bits | (t.colours ? kGifColours : 0) | kGifCertain));
        write_varint(out, t.palette_code.size());
        out.insert(out.end(), t.palette_code.begin(), t.palette_code.end());
    }
}

struct GifEntry {
    std::size_t at = 0, pixels = 0;  // in the transformed input
    std::uint8_t min = 0, flags = 0, length = 0;
    std::vector<gif_detail::LzwShort> shorts;
    std::size_t width = 0;
};
struct GifTable {
    std::uint64_t transformed = 0;  // the size of the transformed input
    std::uint64_t apart = 0;        // the pixels in it that are coded apart
    std::vector<GifEntry> entries;
    int palette_bits = 0;
    bool colours = false, certain = false;
    std::span<const std::uint8_t> palette_code;
};

// Reads a table at `at` for an input of `output_size` bytes and moves `at`
// past it; false for one that is truncated or impossible.
inline bool read_gif_table(std::span<const std::uint8_t> in, std::size_t& at, std::uint64_t output_size, GifTable& table)
{
    std::uint64_t& transformed = table.transformed;
    std::vector<GifEntry>& entries = table.entries;
    std::uint64_t count = 0;
    if (!read_varint(in, at, transformed) || transformed == 0 || transformed > max_gif_transformed(output_size) || !read_varint(in, at, count) ||
        count == 0 || count > in.size() - at)
        return false;
    entries.clear();
    std::uint64_t t = 0;
    for (std::uint64_t k = 0; k < count; ++k) {
        std::uint64_t gap = 0, pixels = 0;
        if (!read_varint(in, at, gap) || gap > transformed - t || !read_varint(in, at, pixels) || pixels == 0 ||
            pixels > transformed - t - gap || in.size() - at < 3)
            return false;
        GifEntry e;
        e.at = static_cast<std::size_t>(t + gap);
        e.pixels = static_cast<std::size_t>(pixels);
        e.min = in[at];
        e.flags = in[at + 1];
        e.length = in[at + 2];
        at += 3;
        if (e.min < 2 || e.min > 8 || (e.flags & ~(kGifEarlyClear | kGifShorts | kGifNewest | kGifApart)) != 0 || e.length == 0 ||
            ((e.flags & kGifNewest) != 0 && (e.flags & kGifShorts) == 0))
            return false;
        if (e.flags & kGifApart) {
            std::uint64_t width = 0;
            if (!read_varint(in, at, width) || width == 0 || width > pixels || width > 0xFFFF)
                return false;
            e.width = static_cast<std::size_t>(width);
            table.apart += pixels;
        }
        if (e.flags & kGifShorts) {
            std::uint64_t n = 0, step = 0;
            if (!read_varint(in, at, n) || n == 0 || n > kMaxShorts || n > pixels)
                return false;
            for (std::uint64_t s = 0; s < n; ++s) {
                std::uint64_t steps = 0, length = 0;
                if (!read_varint(in, at, steps) || (s > 0 && steps == 0) || steps > pixels || !read_varint(in, at, length) || length == 0 ||
                    length >= 4096)
                    return false;
                step += steps;
                if (step > pixels)
                    return false;
                e.shorts.push_back({static_cast<std::uint32_t>(step), static_cast<std::uint32_t>(length)});
            }
        }
        entries.push_back(e);
        t += gap + pixels;
    }
    if (table.apart != 0) {
        std::uint64_t size = 0;
        if (at >= in.size())
            return false;
        table.colours = (in[at] & kGifColours) != 0;
        table.certain = (in[at] & kGifCertain) != 0;
        table.palette_bits = in[at++] & ~(kGifColours | kGifCertain);
        if (table.palette_bits < palette_detail::kMinTableBits || table.palette_bits > palette_detail::table_bits(table.apart) || !read_varint(in, at, size) ||
            size > in.size() - at)
            return false;
        table.palette_code = in.subspan(at, static_cast<std::size_t>(size));
        at += static_cast<std::size_t>(size);
    }
    return true;
}

// The pixels of the pictures of `table` that are coded apart, one after the
// other. Where they are coded as colours, `rest` is the transformed input
// without them, which has their palettes.
inline std::vector<std::uint8_t> decode_apart(const GifTable& table, std::span<const std::uint8_t> rest)
{
    std::vector<std::uint8_t> pixels(static_cast<std::size_t>(table.apart));
    std::vector<PalettePicture> pictures;
    GifPalettes palettes(rest);
    std::size_t at = 0;
    for (const GifEntry& e : table.entries)
        if (e.flags & kGifApart) {
            PalettePicture p{std::span(pixels).subspan(at, e.pixels), e.width};
            if (table.colours) {
                p.palette = palettes.find(e.at - at);
                p.indices = std::size_t{1} << e.min;
            }
            pictures.push_back(p);
            at += e.pixels;
        }
    decode_palette_pictures(table.palette_code, pictures, table.palette_bits, table.colours, table.certain);
    return pixels;
}

// Puts those pixels in their places in the transformed input `t`, whose other
// bytes stand at its end.
inline void put_apart(const GifTable& table, std::span<const std::uint8_t> pixels, std::span<std::uint8_t> t)
{
    std::size_t from = pixels.size(), to = 0, taken = 0;  // of the bytes that move, and of the pixels
    const auto keep = [&](std::size_t bytes) {
        if (bytes != 0)
            std::memmove(t.data() + to, t.data() + from, bytes);
        to += bytes;
        from += bytes;
    };
    for (const GifEntry& e : table.entries) {
        if ((e.flags & kGifApart) == 0)
            continue;
        keep(e.at - to);
        std::copy_n(pixels.begin() + static_cast<std::ptrdiff_t>(taken), e.pixels, t.begin() + static_cast<std::ptrdiff_t>(to));
        to += e.pixels;
        taken += e.pixels;
    }
}

// Writes into `out` the input whose transformed input `t` and pictures are
// given: the bytes kept, and for each picture its LZW data again; false when
// they do not fit it exactly.
inline bool restore_gifs(const std::vector<GifEntry>& entries, std::span<const std::uint8_t> t, std::span<std::uint8_t> out)
{
    using namespace gif_detail;
    std::size_t from = 0, o = 0;
    std::vector<std::uint8_t> region;
    for (const GifEntry& e : entries) {
        if (e.at < from || e.at > t.size() || e.pixels > t.size() - e.at)
            return false;
        const std::size_t kept = e.at - from;
        if (kept > out.size() - o)
            return false;
        std::copy_n(t.begin() + static_cast<std::ptrdiff_t>(from), kept, out.begin() + static_cast<std::ptrdiff_t>(o));
        o += kept;
        const std::span<const std::uint8_t> px = t.subspan(e.at, e.pixels);
        const std::uint32_t limit = 1u << e.min;
        if (std::any_of(px.begin(), px.end(), [&](std::uint8_t v) { return v >= limit; }))
            return false;
        region.assign(1, e.min);
        write_blocks(region, encode_lzw(px, e.min, (e.flags & kGifEarlyClear) != 0, e.shorts, (e.flags & kGifNewest) != 0), e.length);
        if (region.size() > out.size() - o)
            return false;
        std::copy(region.begin(), region.end(), out.begin() + static_cast<std::ptrdiff_t>(o));
        o += region.size();
        from = e.at + e.pixels;
    }
    if (t.size() - from != out.size() - o)
        return false;
    std::copy(t.begin() + static_cast<std::ptrdiff_t>(from), t.end(), out.begin() + static_cast<std::ptrdiff_t>(o));
    return true;
}

}  // namespace flz::detail
