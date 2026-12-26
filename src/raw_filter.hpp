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
// order, or packed in the bits per sample given, the rows following each other
// bit by bit (12 or 14 bits in cameras up to about 2018: raw_codecs.hpp); the
// X-Trans pattern comes from the Fuji tag 0x0131 (36 colours), and a file
// without it is taken as Bayer. In files of the oldest cameras the container
// has no TIFF header: it is the sensor data itself, two bytes per sample, as
// many as the Fuji tag 0x0100 gives (height and width), in the byte order
// whose rows look smoother (it differs from camera to camera). Data that
// starts with the header of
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
#include "raw_codecs.hpp"
#include "sensor_coding.hpp"

namespace flz::detail {

struct SensorRegion {
    std::uint64_t offset = 0;
    std::uint64_t size = 0;
    SensorLayout layout;
    std::optional<FujiData> fuji;      // set when the bytes are Fujifilm's compressed data
    std::optional<CodecSource> codec;  // set when they are packed or compressed otherwise (raw_codecs.hpp)
    // Camera data no coder here takes: 1, kept as it is when it hardly
    // shrinks; 2, kept as it is (Canon's CR3 data, which shrinks little
    // whatever the model). 3: bytes of any input that look random, kept as
    // they are however few (for the encoder that keeps to a time).
    std::uint8_t stored = 0;
};

namespace raw_detail {

inline constexpr std::uint64_t kMinSensorBytes = std::uint64_t{1} << 16;
inline constexpr std::uint64_t kMinStoredBytes = std::uint64_t{1} << 20;  // camera data kept as it is, at least
inline constexpr int kMaxDirectories = 64;
inline constexpr std::uint64_t kMaxEntries = 4096;

// The TIFF tags read.
inline constexpr std::uint16_t kImageWidth = 256, kImageLength = 257, kBitsPerSample = 258, kCompression = 259,
                               kPhotometric = 262, kStripOffsets = 273, kSamplesPerPixel = 277, kRowsPerStrip = 278,
                               kStripByteCounts = 279, kTileWidth = 322, kTileLength = 323, kTileOffsets = 324,
                               kTileByteCounts = 325, kSubIfds = 330, kCfaRepeatPatternDim = 33421, kCfaPattern = 33422,
                               kCanonSlices = 0xC640, kExif = 0x8769, kMakerNote = 0x927C, kNikonTable = 0x0096;
inline constexpr std::uint32_t kNikonCompressed = 34713, kSonyCompressed = 32767;
inline constexpr std::uint32_t kColourFilterArray = 32803;

class Tiff {
public:
    explicit Tiff(std::span<const std::uint8_t> data) : data_(data)
    {
        if (data.size() >= 8 && ((data[0] == 'I' && data[1] == 'I') || (data[0] == 'M' && data[1] == 'M'))) {
            big_ = data[0] == 'M';
            magic_ = u16(2);
            valid_ = magic_ == 42 || olympus() || panasonic();
        }
    }

    bool valid() const { return valid_; }
    // Olympus's ORF files put "RO" or "RS" where TIFF has 42, Panasonic's RW2 files 0x55.
    bool olympus() const { return magic_ == 0x4F52 || magic_ == 0x5352; }
    bool panasonic() const { return magic_ == 0x55; }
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
    std::uint32_t magic_ = 0;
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
    Entry width, length, bits, compression, photometric, offsets, samples, rows_per_strip, counts, tile_width, tile_length,
        tile_offsets, tile_counts, sub_ifds, cfa_dim, cfa, slices;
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
            case kRowsPerStrip: d.rows_per_strip = entry; break;
            case kStripByteCounts: d.counts = entry; break;
            case kTileWidth: d.tile_width = entry; break;
            case kTileLength: d.tile_length = entry; break;
            case kTileOffsets: d.tile_offsets = entry; break;
            case kTileByteCounts: d.tile_counts = entry; break;
            case kCanonSlices: d.slices = entry; break;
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

// Whether two-byte samples, `width` to a row, look smoother read big-endian
// than little-endian: judged on up to 64 rows from the middle of `data`.
inline bool smoother_big_endian(std::span<const std::uint8_t> data, std::uint64_t width, std::uint64_t height)
{
    const std::uint64_t rows = std::min<std::uint64_t>(height, 64), first = (height - rows) / 2;
    std::vector<std::uint16_t> big(static_cast<std::size_t>(width * rows)), little(big.size());
    const std::uint8_t* p = data.data() + first * width * 2;
    for (std::size_t i = 0; i < big.size(); ++i) {
        big[i] = static_cast<std::uint16_t>(p[2 * i] << 8 | p[2 * i + 1]);
        little[i] = static_cast<std::uint16_t>(p[2 * i + 1] << 8 | p[2 * i]);
    }
    return codec_detail::roughness(big.data(), width, rows, width) < codec_detail::roughness(little.data(), width, rows, width);
}

// The sensor region of a Fujifilm RAF file, if it holds uncompressed, packed
// or Fujifilm's lossless compressed data (see the top of the file).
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
    // The Fuji tags: a big-endian count, then entries of a tag, a size and the
    // data. Tag 0x0100 holds the height and width of the sensor data as two
    // big-endian 16-bit numbers.
    const std::uint8_t* xtrans = nullptr;
    std::uint64_t tag_width = 0, tag_height = 0;
    if (tags_at <= input.size() && tags_size <= input.size() - tags_at && tags_size >= 4) {
        const std::span<const std::uint8_t> tags = input.subspan(static_cast<std::size_t>(tags_at), static_cast<std::size_t>(tags_size));
        const std::uint64_t count = be32(tags, 0);
        std::uint64_t e = 4;
        for (std::uint64_t i = 0; i < count && e + 4 <= tags.size(); ++i) {
            const std::uint32_t tag = static_cast<std::uint32_t>(tags[e]) << 8 | tags[e + 1];
            const std::uint64_t length = static_cast<std::uint64_t>(tags[e + 2]) << 8 | tags[e + 3];
            if (length > tags.size() - e - 4)
                break;
            const std::uint8_t* v = tags.data() + e + 4;
            if (tag == 0x0131 && length == 36)
                xtrans = v;
            if (tag == 0x0100 && length >= 4) {
                tag_height = static_cast<std::uint64_t>(v[0]) << 8 | v[1];
                tag_width = static_cast<std::uint64_t>(v[2]) << 8 | v[3];
            }
            e += 4 + length;
        }
    }
    const Tiff t(container);
    if (!t.valid()) {
        // Older cameras: the container is the sensor data itself, two bytes per
        // sample in either byte order, as many as tag 0x0100 gives.
        if (tag_width == 0 || tag_height == 0 || container_size != tag_width * tag_height * 2 ||
            container_size < kMinSensorBytes)
            return false;
        SensorLayout layout{tag_width, tag_height, smoother_big_endian(container, tag_width, tag_height), false};
        if (xtrans != nullptr && !layout_from_colours(6, xtrans, layout))
            return false;
        r = SensorRegion{container_at, container_size, layout, std::nullopt, std::nullopt, 0};
        return true;
    }
    const Entry sub = entry_of(t, t.u32(4), 0xF000);
    if (!sub.present || sub.count != 1)
        return false;
    const std::uint64_t at = value(t, sub, 0);
    const std::uint64_t width = value(t, entry_of(t, at, 0xF001), 0), height = value(t, entry_of(t, at, 0xF002), 0);
    const std::uint64_t bits = value(t, entry_of(t, at, 0xF003), 0);
    const std::uint64_t start = value(t, entry_of(t, at, 0xF007), 0), size = value(t, entry_of(t, at, 0xF008), 0);
    if (!t.has(start, size))
        return false;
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
        r = SensorRegion{container_at + start, data_size, layout, fuji, std::nullopt, 0};
        return true;
    }
    if (width == 0 || height == 0 || bits < 9 || bits > 16 || width > codec_detail::kMaxSide ||
        height > codec_detail::kMaxSide || width > t.size() / height || size < kMinSensorBytes)
        return false;
    SensorLayout layout{width, height, t.big_endian(), false};
    if (xtrans != nullptr && !layout_from_colours(6, xtrans, layout))
        return false;
    if (size == width * height * 2) {
        r = SensorRegion{container_at + start, size, layout, std::nullopt, std::nullopt, 0};
        return true;
    }
    // Packed data: the rows follow each other bit by bit, `bits` to a sample
    // (12 or 14 in older cameras); raw_codecs.hpp finds the order of the bits.
    CodecSource source;
    CodecParams& p = source.params;
    p.codec = SensorCodec::kPacked;
    p.grid = {width, height, width, height, 1, 1};
    p.bits = static_cast<std::uint32_t>(bits);
    if (bits == 16 || size != codec_detail::packed_size(p, height))
        return false;
    source.spans.emplace_back(0, size);
    layout.big_endian = false;
    r = SensorRegion{container_at + start, size, layout, std::nullopt, std::move(source), 0};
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
    r = SensorRegion{start, end - start, layout, std::nullopt, std::nullopt, 0};
    return true;
}

// The grid of a directory's strips or tiles for an image of `width` x
// `height` samples; false when the pieces do not match it.
inline bool piece_grid(const Tiff& t, const Directory& d, std::uint64_t width, std::uint64_t height, std::uint64_t pieces,
                       PieceGrid& g)
{
    if (width == 0 || height == 0 || width > codec_detail::kMaxSide || height > codec_detail::kMaxSide)
        return false;
    if (d.tile_offsets.present) {
        const std::uint64_t tw = value(t, d.tile_width, 0), th = value(t, d.tile_length, 0);
        if (tw == 0 || th == 0 || tw > codec_detail::kMaxSide || th > codec_detail::kMaxSide)
            return false;
        const std::uint64_t across = (width + tw - 1) / tw, down = (height + th - 1) / th;
        g = {across * tw, down * th, tw, th, across, across * down};
    } else {
        const std::uint64_t rows = d.rows_per_strip.present ? std::min(value(t, d.rows_per_strip, 0), height) : height;
        if (rows == 0)
            return false;
        g = {width, height, width, rows, 1, (height + rows - 1) / rows};
    }
    return g.count == pieces && codec_detail::valid_grid(g);
}

// The table, split row and starting predictions of Nikon's compressed data
// with `bits` bits per sample, from the linearisation table (tag 0x0096) in
// the Nikon maker notes: two version bytes (49 or a second byte of 58: 2110
// more bytes follow them), the four starting predictions, and for version
// 44 20 the split row at byte 562. Version 46 is lossless, the others lossy.
// False when the file has no such table.
inline bool nikon_table(std::span<const std::uint8_t> input, const Tiff& t, std::uint64_t bits, NikonParams& p)
{
    const Entry exif = entry_of(t, t.u32(4), kExif);
    if (!exif.present)
        return false;
    const Entry note = entry_of(t, value(t, exif, 0), kMakerNote);
    static constexpr std::array<std::uint8_t, 6> kNikon = {'N', 'i', 'k', 'o', 'n', 0};
    if (!note.present || note.count < 18 || !std::equal(kNikon.begin(), kNikon.end(), input.begin() + static_cast<std::ptrdiff_t>(note.at)))
        return false;
    const Tiff m(input.subspan(static_cast<std::size_t>(note.at + 10), static_cast<std::size_t>(note.count - 10)));
    const Entry table = m.valid() ? entry_of(m, m.u32(4), kNikonTable) : Entry{};
    if (!table.present || table.count < 12)
        return false;
    const std::uint32_t v0 = m.u8(table.at), v1 = m.u8(table.at + 1);
    const std::uint64_t skip = v0 == 0x49 || v1 == 0x58 ? 2110 : 0;
    if (table.count < 12 + skip)
        return false;
    for (std::size_t k = 0; k < 4; ++k)
        p.start[k] = static_cast<std::int16_t>(m.u16(table.at + 2 + skip + 2 * k));
    p.table = (v0 == 0x46 ? 2u : 0u) + (bits == 14 ? 3u : 0u);
    p.split = 0;
    if (v0 == 0x44 && v1 == 0x20 && m.u16(table.at + 10) > 1 && table.count >= 564)
        p.split = m.u16(table.at + 562);
    return true;
}

// The sensor region of a directory whose colour filter array data is packed
// in other than two bytes per sample in strips that follow each other, or is
// in tiles, or is lossless JPEG (compression 7, or 6 in Canon's CR2 files,
// whose directory gives neither the photometric interpretation nor the size,
// which then come from the slices and the frame), or is Nikon's compressed
// data (34713, one strip), or Olympus's (compression 1 in an ORF file, one
// strip of less than 12 bits per sample), or Sony's (32767, one strip of
// exactly a byte per sample, or packed data that fills its strip exactly);
// false when it is none of those.
inline bool codec_region(std::span<const std::uint8_t> input, const Tiff& t, const Directory& d, SensorRegion& r)
{
    const std::uint64_t compression = value(t, d.compression, 0);
    const Entry& offsets = d.tile_offsets.present ? d.tile_offsets : d.offsets;
    const Entry& counts = d.tile_offsets.present ? d.tile_counts : d.counts;
    // Olympus gives its colour filter array data a photometric interpretation of 1.
    const std::uint64_t photometric = value(t, d.photometric, 0);
    if ((compression != 1 && compression != 6 && compression != 7 && compression != kNikonCompressed &&
         compression != kSonyCompressed) ||
        !offsets.present ||
        offsets.count == 0 || counts.count != offsets.count || offsets.count > codec_detail::kMaxPieces ||
        (d.photometric.present && photometric != kColourFilterArray && !(t.olympus() && photometric == 1)) ||
        (d.samples.present && value(t, d.samples, 0) != 1))
        return false;
    // The pieces in the file's order, each with its place in the directory's list.
    struct Piece {
        std::uint64_t at, size, index;
    };
    std::vector<Piece> pieces;
    for (std::uint64_t i = 0; i < offsets.count; ++i) {
        const std::uint64_t at = value(t, offsets, i), size = value(t, counts, i);
        if (size == 0 || !t.has(at, size))
            return false;
        pieces.push_back({at, size, i});
    }
    std::sort(pieces.begin(), pieces.end(), [](const Piece& a, const Piece& b) { return a.at < b.at; });
    CodecSource source;
    const std::uint64_t start = pieces[0].at;
    std::uint64_t end = start;
    for (const Piece& piece : pieces) {
        if (piece.at < end)
            return false;
        source.spans.emplace_back(piece.at - start, piece.size);
        end = piece.at + piece.size;
    }
    if (end - start < kMinSensorBytes)
        return false;
    SensorLayout layout{0, 0, false, false};
    if (d.cfa.present && !pattern_layout(t, d, layout))
        return false;
    CodecParams& p = source.params;
    std::uint64_t width = value(t, d.width, 0), height = value(t, d.length, 0);
    // Packed data of `bits` bits per sample. The rows follow each other bit
    // by bit when that makes the first piece exactly as long as it is; else
    // each takes its share of the piece's bytes when they divide evenly and
    // that is at most 64 bytes more than its samples need, or else the bytes
    // its samples need. Whether every piece is exactly as long as its samples
    // make it is put in `exact`.
    const auto packed = [&](std::uint64_t bits, bool& exact) {
        if (!d.photometric.present || bits < 8 || bits > 16 || !piece_grid(t, d, width, height, offsets.count, p.grid))
            return false;
        p.codec = SensorCodec::kPacked;
        p.bits = static_cast<std::uint32_t>(bits);
        p.row_bytes = 0;
        const std::uint64_t rows = codec_detail::piece_rows(p.grid, pieces[0].index), need = (p.grid.piece_width * bits + 7) / 8;
        if (pieces[0].size != codec_detail::packed_size(p, rows))
            p.row_bytes = pieces[0].size % rows == 0 && pieces[0].size / rows >= need && pieces[0].size / rows <= need + 64
                              ? pieces[0].size / rows
                              : need;
        exact = true;
        for (const Piece& piece : pieces) {
            const std::uint64_t size = codec_detail::packed_size(p, codec_detail::piece_rows(p.grid, piece.index));
            if (piece.size < size)
                return false;
            exact = exact && piece.size == size;
        }
        return true;
    };
    bool exact = false;
    if (compression == kSonyCompressed) {
        // Sony's compressed data: one strip of exactly a byte per sample, the
        // width a multiple of 32. Sony marks packed data so too, which is
        // taken when its strip fits exactly.
        if (!d.photometric.present || pieces.size() != 1 || width == 0 || height == 0 || width > codec_detail::kMaxSide ||
            height > codec_detail::kMaxSide)
            return false;
        if (width % 32 == 0 && pieces[0].size == width * height) {
            p.codec = SensorCodec::kSony;
            p.grid = {width, height, width, height, 1, 1};
        } else if (!(packed(value(t, d.bits, 0), exact) && exact)) {
            return false;
        }
    } else if (compression == kNikonCompressed) {
        // Nikon marks packed data of some cameras as compressed too: data
        // without the maker notes' table is taken as packed, in the bits the
        // directory gives or in 16, whichever its strips fit exactly.
        const std::uint64_t bits = value(t, d.bits, 0);
        if (!d.photometric.present || pieces.size() != 1 || width == 0 || height == 0 || width > codec_detail::kMaxSide ||
            height > codec_detail::kMaxSide)
            return false;
        if ((bits == 12 || bits == 14) && nikon_table(input, t, bits, p.nikon)) {
            if (p.nikon.split >= height)
                return false;
            p.codec = SensorCodec::kNikon;
            p.grid = {width, height, width, height, 1, 1};
        } else if (!(packed(bits, exact) && exact) && !(packed(16, exact) && exact)) {
            return false;
        }
    } else if (compression == 1 && t.olympus() && pieces.size() == 1 && width != 0 && height != 0 &&
               width <= codec_detail::kMaxSide && height <= codec_detail::kMaxSide &&
               pieces[0].size < width * height * 12 / 8) {
        // Olympus's compressed data: less than 12 bits per sample.
        p.codec = SensorCodec::kOlympus;
        p.grid = {width, height, width, height, 1, 1};
    } else if (compression == 1) {
        // The bits the directory gives, or 16 (samples kept in two bytes
        // whatever their bits), whichever the pieces fit exactly; else the
        // bits given.
        const std::uint64_t bits = value(t, d.bits, 0);
        if (!(packed(bits, exact) && exact) && !(packed(16, exact) && exact) && !packed(bits, exact))
            return false;
    } else {
        LosslessFrame f;
        if (!parse_lossless_frame(input.subspan(static_cast<std::size_t>(start), static_cast<std::size_t>(source.spans[0].second)), f))
            return false;
        p.codec = SensorCodec::kLosslessJpeg;
        if (d.slices.present) {
            if (d.slices.count != 3)
                return false;
            p.slices = {value(t, d.slices, 0), value(t, d.slices, 1), value(t, d.slices, 2)};
        }
        if (!d.photometric.present) {
            if (offsets.count != 1)
                return false;
            width = p.slices[0] != 0 ? p.slices[0] * p.slices[1] + p.slices[2] : f.row_samples();
            if (width == 0 || f.samples() % width != 0)
                return false;
            height = f.samples() / width;
        }
        if (!piece_grid(t, d, width, height, offsets.count, p.grid))
            return false;
    }
    // The list runs row by row of the grid; the file's order may run column by column.
    for (const bool columns : {false, true}) {
        p.columns_first = columns;
        bool same = true;
        for (std::size_t k = 0; same && k < pieces.size(); ++k)
            same = codec_detail::grid_index(p, k) == pieces[k].index;
        if (same)
            break;
        if (columns)
            return false;
    }
    layout.width = p.grid.width;
    layout.height = p.grid.height;
    r = SensorRegion{start, end - start, layout, std::nullopt, std::move(source), 0};
    return true;
}

// The sensor region of a Panasonic RW2 file of raw format 4 (tag 0x2D): the
// samples (tags 2 and 3 give the width and height) from the offset of tag
// 0x118 to the end of the file, the codes and what follows them. Data of
// another format is a region to keep as it is.
inline bool panasonic_region(std::span<const std::uint8_t> input, const Tiff& t, SensorRegion& r)
{
    const std::uint64_t at = t.u32(4);
    const std::uint64_t width = value(t, entry_of(t, at, 2), 0), height = value(t, entry_of(t, at, 3), 0);
    const std::uint64_t offset = value(t, entry_of(t, at, 0x118), 0), format = value(t, entry_of(t, at, 0x2D), 0);
    if (offset >= input.size() || input.size() - offset < kMinSensorBytes)
        return false;
    // Another raw format: the data, to the end of the file, kept as it is when it hardly shrinks.
    if (format != 4) {
        if (input.size() - offset < kMinStoredBytes)
            return false;
        r = SensorRegion{offset, input.size() - offset, SensorLayout{}, std::nullopt, std::nullopt, 1};
        return true;
    }
    if (width == 0 || height == 0 || width > codec_detail::kMaxSide || height > codec_detail::kMaxSide ||
        width > 8 * (input.size() - offset) / height)
        return false;
    CodecSource source;
    source.params.codec = SensorCodec::kPanasonic;
    source.params.grid = {width, height, width, height, 1, 1};
    source.spans.emplace_back(0, input.size() - offset);
    r = SensorRegion{offset, input.size() - offset, SensorLayout{width, height, false, 0}, std::nullopt, std::move(source), false};
    return true;
}

// The sensor region of a Phase One IIQ file with data of format 3: after the
// TIFF header comes "IIII", then a word whose top 3 bytes are "Raw", then the
// offset of a directory (from byte 8, as all its offsets): a count, a word,
// and entries of a tag, type, length and value (4 bytes each). Tags 0x108 and
// 0x109 give the width and height, 0x10E the format, 0x10F the offset and
// (its length) the size of the data, 0x21C a table of each row's offset from
// the data's start. Data of another format is a region to keep as it is.
inline bool phase_one_region(std::span<const std::uint8_t> input, SensorRegion& r)
{
    const auto u32 = [&](std::uint64_t at) -> std::uint64_t {
        return at + 4 <= input.size() ? std::uint64_t{input[at]} | std::uint64_t{input[at + 1]} << 8 |
                                            std::uint64_t{input[at + 2]} << 16 | std::uint64_t{input[at + 3]} << 24
                                      : 0;
    };
    constexpr std::uint64_t kBase = 8;
    if (input.size() < 24 || u32(kBase) != 0x49494949 || (u32(kBase + 4) >> 8) != 0x526177)
        return false;
    const std::uint64_t dir = kBase + u32(kBase + 8), count = u32(dir);
    if (dir + 8 > input.size() || count > (input.size() - dir - 8) / 16)
        return false;
    std::uint64_t width = 0, height = 0, format = 0, start = 0, size = 0, rows = 0;
    for (std::uint64_t i = 0; i < count; ++i) {
        const std::uint64_t e = dir + 8 + 16 * i, tag = u32(e), value = u32(e + 12);
        if (tag == 0x108) width = value;
        if (tag == 0x109) height = value;
        if (tag == 0x10E) format = value;
        if (tag == 0x10F) {
            start = kBase + value;
            size = u32(e + 8);
        }
        if (tag == 0x21C) rows = kBase + value;
    }
    if (start > input.size() || size > input.size() - start || size < kMinSensorBytes)
        return false;
    // Another format: the data kept as it is when it hardly shrinks.
    if (format != 3) {
        if (size < kMinStoredBytes)
            return false;
        r = SensorRegion{start, size, SensorLayout{}, std::nullopt, std::nullopt, 1};
        return true;
    }
    if (width == 0 || height == 0 || width > 0xFFFF || height > codec_detail::kMaxPieces || rows > input.size() ||
        height > (input.size() - rows) / 4)
        return false;
    // The rows in the file's order: each ends where the next begins.
    std::vector<std::pair<std::uint64_t, std::uint64_t>> order;
    for (std::uint64_t y = 0; y < height; ++y) {
        const std::uint64_t at = u32(rows + 4 * y);
        if (at >= size)
            return false;
        order.emplace_back(at, y);
    }
    std::sort(order.begin(), order.end());
    CodecSource source;
    CodecParams& p = source.params;
    p.codec = SensorCodec::kPhaseOne;
    p.grid = {width, height, width, 1, 1, height};
    bool in_order = order[0].first == 0;
    for (std::size_t k = 0; k < order.size(); ++k) {
        const std::uint64_t end = k + 1 < order.size() ? order[k + 1].first : size;
        if (end == order[k].first)
            return false;
        source.spans.emplace_back(order[k].first, end - order[k].first);
        p.piece_order.push_back(order[k].second);
        in_order = in_order && order[k].second == k;
    }
    if (order[0].first != 0)
        return false;
    if (in_order)
        p.piece_order.clear();
    r = SensorRegion{start, size, SensorLayout{width, height, false, 0}, std::nullopt, std::move(source), false};
    return true;
}

// A region to keep as it is: the image data of a directory with a colour
// filter array or linear raw data that no coder here takes, from its first
// strip or tile to the end of its last (or of the file).
inline bool opaque_region(const Tiff& t, const Directory& d, SensorRegion& r)
{
    const std::uint64_t photometric = value(t, d.photometric, 0);
    const Entry& offsets = d.tile_offsets.present ? d.tile_offsets : d.offsets;
    const Entry& counts = d.tile_offsets.present ? d.tile_counts : d.counts;
    if ((photometric != kColourFilterArray && photometric != 34892) || !offsets.present || offsets.count == 0 ||
        counts.count != offsets.count || offsets.count > codec_detail::kMaxPieces)
        return false;
    // A truncated file's pieces stop at its end.
    std::uint64_t start = UINT64_MAX, end = 0;
    for (std::uint64_t i = 0; i < offsets.count; ++i) {
        const std::uint64_t at = value(t, offsets, i), size = value(t, counts, i);
        if (at >= t.size())
            continue;
        start = std::min(start, at);
        end = std::max(end, at + std::min(size, t.size() - at));
    }
    if (end <= start || end - start < kMinStoredBytes)
        return false;
    r = SensorRegion{start, end - start, SensorLayout{}, std::nullopt, std::nullopt, 1};
    return true;
}

// The raw tracks of a Canon CR3 file (ISO base media, brand "crx "): each
// track whose sample description holds a CMP1 box, by its first chunk's offset
// (stco or co64) and its first sample's size (stsz), as regions to keep as
// they are whether they shrink or not.
inline void cr3_regions(std::span<const std::uint8_t> input, std::vector<SensorRegion>& out)
{
    static constexpr std::array<std::uint8_t, 8> kBrand = {'f', 't', 'y', 'p', 'c', 'r', 'x', ' '};
    if (input.size() < 16 || !std::equal(kBrand.begin(), kBrand.end(), input.begin() + 4))
        return;
    const auto be64 = [&](std::uint64_t at) { return std::uint64_t{be32(input, at)} << 32 | be32(input, at + 4); };
    const auto is = [&](std::uint64_t at, const char* type) {
        return at + 4 <= input.size() && std::equal(type, type + 4, input.begin() + static_cast<std::ptrdiff_t>(at));
    };
    // Calls fn(type at, body, end) for each box from `at` to `end`.
    const auto boxes = [&](std::uint64_t at, std::uint64_t end, auto&& fn) {
        while (at + 8 <= end) {
            std::uint64_t size = be32(input, at), header = 8;
            if (size == 1) {
                if (at + 16 > end)
                    return;
                size = be64(at + 8);
                header = 16;
            } else if (size == 0) {
                size = end - at;
            }
            if (size < header || size > end - at)
                return;
            fn(at + 4, at + header, at + size);
            at += size;
        }
    };
    boxes(0, input.size(), [&](std::uint64_t type, std::uint64_t body, std::uint64_t end) {
        if (!is(type, "moov"))
            return;
        boxes(body, end, [&](std::uint64_t trak, std::uint64_t trak_body, std::uint64_t trak_end) {
            if (!is(trak, "trak"))
                return;
            bool raw = false;
            std::uint64_t offset = 0, size = 0;
            const auto walk = [&](std::uint64_t from, std::uint64_t to, int depth, auto&& self) -> void {
                boxes(from, to, [&](std::uint64_t t, std::uint64_t b, std::uint64_t e) {
                    if (depth < 4 && (is(t, "mdia") || is(t, "minf") || is(t, "stbl")))
                        self(b, e, depth + 1, self);
                    else if (is(t, "stsd"))
                        for (std::uint64_t k = b; k + 4 <= e && !raw; ++k)
                            raw = is(k, "CMP1");
                    else if (is(t, "stsz") && b + 12 <= e)
                        size = be32(input, b + 4) != 0 ? be32(input, b + 4) : b + 16 <= e ? be32(input, b + 12) : 0;
                    else if (is(t, "stco") && b + 12 <= e)
                        offset = be32(input, b + 8);
                    else if (is(t, "co64") && b + 16 <= e)
                        offset = be64(b + 8);
                });
            };
            walk(trak_body, trak_end, 0, walk);
            if (raw && size >= kMinStoredBytes && offset <= input.size() && size <= input.size() - offset)
                out.push_back(SensorRegion{offset, size, SensorLayout{}, std::nullopt, std::nullopt, 2});
        });
    });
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
    cr3_regions(input, regions);
    const Tiff t(input);
    if (!t.valid()) {
        std::stable_sort(regions.begin(), regions.end(), [](const SensorRegion& a, const SensorRegion& b) { return a.offset < b.offset; });
        return regions;
    }
    if (SensorRegion r; t.panasonic() && panasonic_region(input, t, r))
        regions.push_back(std::move(r));
    if (SensorRegion r; phase_one_region(input, r))
        regions.push_back(std::move(r));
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
        if (sensor_region(t, d, r) || codec_region(input, t, d, r) || opaque_region(t, d, r))
            regions.push_back(std::move(r));
        if (d.next != 0)
            pending.push_back(d.next);
        for (std::uint64_t i = 0; i < std::min<std::uint64_t>(d.sub_ifds.count, kMaxDirectories); ++i)
            pending.push_back(value(t, d.sub_ifds, i));
    }
    std::stable_sort(regions.begin(), regions.end(), [](const SensorRegion& a, const SensorRegion& b) { return a.offset < b.offset; });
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

// Undoes split_regions once each region's bytes are in place in `data`: puts
// the bytes of `rest` into the gaps around the regions, in order.
inline bool place_rest(std::span<std::uint8_t> data, std::span<const std::uint8_t> rest, const std::vector<CodeRegion>& regions)
{
    std::uint64_t total = 0, to = 0;
    for (const CodeRegion& r : regions) {
        if (r.offset < to || r.size > data.size() - r.offset)
            return false;
        total += r.offset - to;
        to = r.offset + r.size;
    }
    if (total + (data.size() - to) != rest.size())
        return false;
    std::size_t from = 0;
    to = 0;
    const auto copy = [&](std::uint64_t end) {
        const std::size_t count = static_cast<std::size_t>(end - to);
        std::copy(rest.begin() + static_cast<std::ptrdiff_t>(from), rest.begin() + static_cast<std::ptrdiff_t>(from + count),
                  data.begin() + static_cast<std::ptrdiff_t>(to));
        from += count;
    };
    for (const CodeRegion& r : regions) {
        copy(r.offset);
        to = r.offset + r.size;
    }
    copy(data.size());
    return true;
}

}  // namespace flz::detail
