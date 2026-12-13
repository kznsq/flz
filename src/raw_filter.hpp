// Raw photographs: the sensor data of raw files taken out of the file, so
// that it can be coded by sensor_coding.hpp while the rest of the file (its
// directories, maker notes and preview images) is coded as usual.
//
// TIFF-based raw files (Sony ARW, Nikon NEF, Pentax PEF, DNG and others): a
// region is sensor data when an image file directory (the first one and those
// chained after it, and the SubIFDs of any of them) describes an uncompressed
// colour filter array image (photometric interpretation 32803, compression 1,
// one sample per pixel, 9 to 16 bits per sample) stored in strips that follow
// each other, two bytes per sample, in the byte order of the file, with a
// pattern of red, green and blue repeating every 2 to 8 samples (or no pattern
// given: Bayer).
//
// Fujifilm RAF files: the header (it starts "FUJIFILMCCD-RAW ") points to a
// directory of Fuji tags and to a container of the sensor data, which starts
// with a TIFF header of its own; its directory holds, in a SubIFD-like entry
// 0xF000, the width (0xF001), height (0xF002), bits per sample (0xF003) and
// the strip offset (0xF007, from the start of the container) and size (0xF008).
// The data is taken when it is two bytes per sample in the container's byte
// order; the X-Trans pattern comes from the Fuji tag 0x0131 (36 colours), and
// a file without it is taken as Bayer. Data that starts with the header of
// Fujifilm's lossless compression (fuji_coding.hpp) is taken too, as far as its
// block sizes reach: its samples are placed by the X-Trans pattern of the tag
// read backwards (from the last colour to the first), or for Bayer by red,
// green, green, blue; the encoder takes the region only when the samples
// encode back into exactly its bytes.
//
// The pattern a file gives is a starting point: align_layout chooses how it
// lies on the data, and the samples are coded exactly whatever the choice.
#pragma once

#include <algorithm>
#include <array>
#include <cstdint>
#include <optional>
#include <span>
#include <vector>

#include "code_filter.hpp"
#include "fuji_coding.hpp"
#include "sensor_coding.hpp"

namespace flz::detail {

struct SensorRegion {
    std::uint64_t offset = 0;
    std::uint64_t size = 0;
    SensorLayout layout;
    std::optional<FujiData> fuji;  // set when the bytes are Fujifilm's compressed data
};

namespace raw_detail {

inline constexpr std::uint64_t kMinSensorBytes = std::uint64_t{1} << 16;
inline constexpr int kMaxDirectories = 64;
inline constexpr std::uint64_t kMaxEntries = 4096;

// The TIFF tags read.
inline constexpr std::uint16_t kImageWidth = 256, kImageLength = 257, kBitsPerSample = 258, kCompression = 259,
                               kPhotometric = 262, kStripOffsets = 273, kSamplesPerPixel = 277, kStripByteCounts = 279,
                               kSubIfds = 330, kCfaRepeatPatternDim = 33421, kCfaPattern = 33422;
inline constexpr std::uint32_t kColourFilterArray = 32803;

class Tiff {
public:
    explicit Tiff(std::span<const std::uint8_t> data) : data_(data)
    {
        if (data.size() >= 8 && ((data[0] == 'I' && data[1] == 'I') || (data[0] == 'M' && data[1] == 'M'))) {
            big_ = data[0] == 'M';
            valid_ = u16(2) == 42;
        }
    }

    bool valid() const { return valid_; }
    bool big_endian() const { return big_; }
    std::uint64_t size() const { return data_.size(); }

    bool has(std::uint64_t at, std::uint64_t count) const { return at <= data_.size() && count <= data_.size() - at; }

    std::uint32_t u16(std::uint64_t at) const
    {
        if (!has(at, 2))
            return 0;
        const std::uint32_t a = data_[at], b = data_[at + 1];
        return big_ ? a << 8 | b : b << 8 | a;
    }

    std::uint32_t u32(std::uint64_t at) const
    {
        if (!has(at, 4))
            return 0;
        return big_ ? u16(at) << 16 | u16(at + 2) : u16(at + 2) << 16 | u16(at);
    }

    std::uint8_t u8(std::uint64_t at) const { return has(at, 1) ? data_[at] : 0; }

private:
    std::span<const std::uint8_t> data_;
    bool big_ = false, valid_ = false;
};

// One entry of a directory: its type, count and where its values sit.
struct Entry {
    std::uint32_t type = 0;
    std::uint64_t count = 0;
    std::uint64_t at = 0;  // offset of the first value
    bool present = false;
};

inline std::uint64_t type_size(std::uint32_t type)
{
    switch (type) {
        case 1: case 2: case 6: case 7: return 1;  // byte, ascii, signed byte, undefined
        case 3: case 8: return 2;                  // short, signed short
        case 4: case 9: case 13: return 4;         // long, signed long, IFD
        default: return 0;
    }
}

// Value `i` of an entry of type byte, short or long; 0 when it is none of those.
inline std::uint64_t value(const Tiff& t, const Entry& e, std::uint64_t i)
{
    if (!e.present || i >= e.count)
        return 0;
    switch (type_size(e.type)) {
        case 1: return t.u8(e.at + i);
        case 2: return t.u16(e.at + 2 * i);
        case 4: return t.u32(e.at + 4 * i);
        default: return 0;
    }
}

struct Directory {
    Entry width, length, bits, compression, photometric, offsets, samples, counts, sub_ifds, cfa_dim, cfa;
    std::uint64_t next = 0;
};

inline bool read_directory(const Tiff& t, std::uint64_t at, Directory& d)
{
    const std::uint64_t n = t.u16(at);
    if (n == 0 || n > kMaxEntries || !t.has(at + 2, n * 12 + 4))
        return false;
    for (std::uint64_t i = 0; i < n; ++i) {
        const std::uint64_t e = at + 2 + 12 * i;
        Entry entry{t.u16(e + 2), t.u32(e + 4), 0, true};
        const std::uint64_t size = type_size(entry.type);
        if (size == 0)
            continue;
        if (entry.count > t.size() / size)
            continue;
        entry.at = size * entry.count <= 4 ? e + 8 : t.u32(e + 8);
        if (!t.has(entry.at, size * entry.count))
            continue;
        switch (t.u16(e)) {
            case kImageWidth: d.width = entry; break;
            case kImageLength: d.length = entry; break;
            case kBitsPerSample: d.bits = entry; break;
            case kCompression: d.compression = entry; break;
            case kPhotometric: d.photometric = entry; break;
            case kStripOffsets: d.offsets = entry; break;
            case kSamplesPerPixel: d.samples = entry; break;
            case kStripByteCounts: d.counts = entry; break;
            case kSubIfds: d.sub_ifds = entry; break;
            case kCfaRepeatPatternDim: d.cfa_dim = entry; break;
            case kCfaPattern: d.cfa = entry; break;
            default: break;
        }
    }
    d.next = t.u32(at + 2 + n * 12);
    return true;
}

// The layout of a colour filter pattern of n x n colours (2 <= n <= 8, each
// red 0, green 1 or blue 2): Bayer for 2 x 2 with greens on a diagonal, else a
// pattern. False for any other pattern.
inline bool layout_from_colours(std::uint32_t n, const std::uint8_t* colours, SensorLayout& layout)
{
    if (n < kMinPeriod || n > kMaxPeriod)
        return false;
    for (std::uint32_t i = 0; i < n * n; ++i)
        if (colours[i] > 2)
            return false;
    if (n == 2 && colours[1] == 1 && colours[2] == 1 && colours[0] != 1 && colours[3] != 1) {
        layout.green_diagonal = false;
        return true;
    }
    if (n == 2 && colours[0] == 1 && colours[3] == 1 && colours[1] != 1 && colours[2] != 1) {
        layout.green_diagonal = true;
        return true;
    }
    layout.pattern = true;
    layout.period = n;
    std::copy(colours, colours + n * n, layout.colours.begin());
    return true;
}

// The layout of a directory's CFARepeatPatternDim and CFAPattern.
inline bool pattern_layout(const Tiff& t, const Directory& d, SensorLayout& layout)
{
    const std::uint64_t rows = d.cfa_dim.present ? value(t, d.cfa_dim, 0) : 2, columns = d.cfa_dim.present ? value(t, d.cfa_dim, 1) : 2;
    if (rows != columns || rows < kMinPeriod || rows > kMaxPeriod || d.cfa.count != rows * columns)
        return false;
    std::array<std::uint8_t, kMaxPeriod * kMaxPeriod> colours{};
    for (std::uint64_t i = 0; i < rows * columns; ++i)
        colours[i] = static_cast<std::uint8_t>(std::min<std::uint64_t>(value(t, d.cfa, i), 255));
    return layout_from_colours(static_cast<std::uint32_t>(rows), colours.data(), layout);
}

// The entry `tag` of the directory at `at`.
inline Entry entry_of(const Tiff& t, std::uint64_t at, std::uint32_t tag)
{
    const std::uint64_t n = t.u16(at);
    if (n == 0 || n > kMaxEntries || !t.has(at + 2, n * 12))
        return {};
    for (std::uint64_t i = 0; i < n; ++i) {
        const std::uint64_t e = at + 2 + 12 * i;
        if (t.u16(e) != tag)
            continue;
        Entry entry{t.u16(e + 2), t.u32(e + 4), 0, true};
        const std::uint64_t size = type_size(entry.type);
        if (size == 0 || entry.count > t.size() / size)
            return {};
        entry.at = size * entry.count <= 4 ? e + 8 : t.u32(e + 8);
        return t.has(entry.at, size * entry.count) ? entry : Entry{};
    }
    return {};
}

inline std::uint32_t be32(std::span<const std::uint8_t> d, std::uint64_t at)
{
    return at + 4 <= d.size() ? static_cast<std::uint32_t>(d[at]) << 24 | static_cast<std::uint32_t>(d[at + 1]) << 16 |
                                    static_cast<std::uint32_t>(d[at + 2]) << 8 | d[at + 3]
                              : 0;
}

// The sensor region of a Fujifilm RAF file, if it holds uncompressed data or
// Fujifilm's lossless compressed data (see the top of the file).
inline bool raf_region(std::span<const std::uint8_t> input, SensorRegion& r)
{
    static constexpr char kMagic[] = "FUJIFILMCCD-RAW ";
    if (input.size() < 108 || !std::equal(kMagic, kMagic + 16, input.begin()))
        return false;
    const std::uint64_t tags_at = be32(input, 92), tags_size = be32(input, 96);
    const std::uint64_t container_at = be32(input, 100), container_size = be32(input, 104);
    if (container_at > input.size() || container_size > input.size() - container_at)
        return false;
    const std::span<const std::uint8_t> container =
        input.subspan(static_cast<std::size_t>(container_at), static_cast<std::size_t>(container_size));
    const Tiff t(container);
    if (!t.valid())
        return false;
    const Entry sub = entry_of(t, t.u32(4), 0xF000);
    if (!sub.present || sub.count != 1)
        return false;
    const std::uint64_t at = value(t, sub, 0);
    const std::uint64_t width = value(t, entry_of(t, at, 0xF001), 0), height = value(t, entry_of(t, at, 0xF002), 0);
    const std::uint64_t bits = value(t, entry_of(t, at, 0xF003), 0);
    const std::uint64_t start = value(t, entry_of(t, at, 0xF007), 0), size = value(t, entry_of(t, at, 0xF008), 0);
    if (!t.has(start, size))
        return false;
    // The Fuji tags: a big-endian count, then entries of a tag, a size and the data.
    const std::uint8_t* xtrans = nullptr;
    if (tags_at <= input.size() && tags_size <= input.size() - tags_at && tags_size >= 4) {
        const std::span<const std::uint8_t> tags = input.subspan(static_cast<std::size_t>(tags_at), static_cast<std::size_t>(tags_size));
        const std::uint64_t count = be32(tags, 0);
        std::uint64_t e = 4;
        for (std::uint64_t i = 0; i < count && e + 4 <= tags.size(); ++i) {
            const std::uint32_t tag = static_cast<std::uint32_t>(tags[e]) << 8 | tags[e + 1];
            const std::uint64_t length = static_cast<std::uint64_t>(tags[e + 2]) << 8 | tags[e + 3];
            if (length > tags.size() - e - 4)
                break;
            if (tag == 0x0131 && length == 36)
                xtrans = tags.data() + e + 4;
            e += 4 + length;
        }
    }
    const std::span<const std::uint8_t> strip = container.subspan(static_cast<std::size_t>(start), static_cast<std::size_t>(size));
    if (FujiData fuji; read_fuji_header(strip, fuji.header)) {
        const FujiHeader& h = fuji.header;
        const std::uint64_t data_size = fuji_data_size(strip, h);
        if (data_size < kMinSensorBytes || (h.xtrans && xtrans == nullptr))
            return false;
        SensorLayout layout{h.width, h.height, false, false};
        if (h.xtrans) {
            std::reverse_copy(xtrans, xtrans + 36, fuji.colours.begin());
            if (!layout_from_colours(6, fuji.colours.data(), layout))
                return false;
        } else {
            fuji.colours = {0, 1, 1, 2};
        }
        r = SensorRegion{container_at + start, data_size, layout, fuji};
        return true;
    }
    if (width == 0 || height == 0 || bits < 9 || bits > 16 || width > t.size() / 2 / height || size != width * height * 2 ||
        size < kMinSensorBytes)
        return false;
    SensorLayout layout{width, height, t.big_endian(), false};
    if (xtrans != nullptr && !layout_from_colours(6, xtrans, layout))
        return false;
    r = SensorRegion{container_at + start, size, layout, std::nullopt};
    return true;
}

// The sensor region a directory describes, if it is one (see the top of the file).
inline bool sensor_region(const Tiff& t, const Directory& d, SensorRegion& r)
{
    const std::uint64_t width = value(t, d.width, 0), height = value(t, d.length, 0), bits = value(t, d.bits, 0);
    if (value(t, d.photometric, 0) != kColourFilterArray || value(t, d.compression, 0) != 1 || width == 0 || height == 0 ||
        bits < 9 || bits > 16 || (d.samples.present && value(t, d.samples, 0) != 1) || !d.offsets.present ||
        d.offsets.count == 0 || d.counts.count != d.offsets.count)
        return false;
    SensorLayout layout{width, height, t.big_endian(), false};
    if (d.cfa.present && !pattern_layout(t, d, layout))
        return false;
    const std::uint64_t start = value(t, d.offsets, 0);
    std::uint64_t end = start;
    for (std::uint64_t i = 0; i < d.offsets.count; ++i) {
        if (value(t, d.offsets, i) != end)
            return false;
        end += value(t, d.counts, i);
    }
    if (width > t.size() / 2 / height || end - start != width * height * 2 || !t.has(start, end - start) ||
        end - start < kMinSensorBytes)
        return false;
    r = SensorRegion{start, end - start, layout, std::nullopt};
    return true;
}

}  // namespace raw_detail

// The sensor regions of a raw file, in order and without overlaps; none for
// input that is not one.
inline std::vector<SensorRegion> find_sensor_regions(std::span<const std::uint8_t> input)
{
    using namespace raw_detail;
    std::vector<SensorRegion> regions;
    if (SensorRegion r; raf_region(input, r)) {
        regions.push_back(r);
        return regions;
    }
    const Tiff t(input);
    if (!t.valid())
        return regions;
    std::vector<std::uint64_t> pending{t.u32(4)}, seen;
    while (!pending.empty() && seen.size() < static_cast<std::size_t>(kMaxDirectories)) {
        const std::uint64_t at = pending.back();
        pending.pop_back();
        if (at < 8 || std::find(seen.begin(), seen.end(), at) != seen.end())
            continue;
        seen.push_back(at);
        Directory d;
        if (!read_directory(t, at, d))
            continue;
        SensorRegion r;
        if (sensor_region(t, d, r))
            regions.push_back(r);
        if (d.next != 0)
            pending.push_back(d.next);
        for (std::uint64_t i = 0; i < std::min<std::uint64_t>(d.sub_ifds.count, kMaxDirectories); ++i)
            pending.push_back(value(t, d.sub_ifds, i));
    }
    std::sort(regions.begin(), regions.end(), [](const SensorRegion& a, const SensorRegion& b) { return a.offset < b.offset; });
    std::vector<SensorRegion> kept;
    for (const SensorRegion& r : regions)
        if (kept.empty() || r.offset >= kept.back().offset + kept.back().size)
            kept.push_back(r);
    return kept;
}

// The bytes of `data` outside the regions (in order), sensor data and JPEG
// images coded on their own.
inline std::vector<std::uint8_t> split_regions(std::span<const std::uint8_t> data, const std::vector<CodeRegion>& regions)
{
    std::vector<std::uint8_t> rest;
    std::uint64_t done = 0;
    for (const CodeRegion& r : regions) {
        rest.insert(rest.end(), data.begin() + static_cast<std::ptrdiff_t>(done), data.begin() + static_cast<std::ptrdiff_t>(r.offset));
        done = r.offset + r.size;
    }
    rest.insert(rest.end(), data.begin() + static_cast<std::ptrdiff_t>(done), data.end());
    return rest;
}

// Undoes split_regions: `data` holds the bytes outside the regions in its
// last `rest_size` bytes; each region's bytes are in `sensor`. Moves the bytes
// before each region forward and puts the region in place. The bytes after
// the last region are where they belong already.
inline bool join_regions(std::span<std::uint8_t> data, std::size_t rest_size, const std::vector<CodeRegion>& regions,
                         const std::vector<std::vector<std::uint8_t>>& sensor)
{
    std::uint64_t total = 0;
    for (std::size_t i = 0; i < regions.size(); ++i) {
        if (sensor[i].size() != regions[i].size)
            return false;
        total += regions[i].size;
    }
    if (rest_size > data.size() || total != data.size() - rest_size)
        return false;
    std::uint64_t from = data.size() - rest_size, to = 0;
    for (std::size_t i = 0; i < regions.size(); ++i) {
        const std::uint64_t before = regions[i].offset - to;
        std::copy(data.begin() + static_cast<std::ptrdiff_t>(from), data.begin() + static_cast<std::ptrdiff_t>(from + before),
                  data.begin() + static_cast<std::ptrdiff_t>(to));
        from += before;
        to = regions[i].offset;
        std::copy(sensor[i].begin(), sensor[i].end(), data.begin() + static_cast<std::ptrdiff_t>(to));
        to += regions[i].size;
    }
    return from == to;
}

}  // namespace flz::detail
