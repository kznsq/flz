// The relocation tables of Windows programs and libraries (PE), found again
// from the program itself.
//
// The table (.reloc) lists every place that holds an address of the program,
// for the system to correct when it loads the program somewhere else. All of
// them hold a number between the start and the end of the program in memory,
// and few other places do. So the sections of the program are gone through
// once more after they are unpacked; wherever such a number stands, one
// decision says whether the place is in the table, and hardly any of them is
// in doubt. The table is written from the places: for every 4 KiB page that
// holds some, its address, the bytes of its entry, and 2 bytes per place,
// with 2 more bytes where their number is odd.
//
// The code of all tables of an input is one stream of decisions, coded by a
// FieldModel (field_model.hpp). The model computes in whole numbers only.
#pragma once

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <span>
#include <vector>

#include "code_filter.hpp"
#include "field_model.hpp"
#include "program_files.hpp"

namespace flz::detail {
namespace relocation_detail {

using field_detail::FieldModel;
using field_detail::FieldSettings;
using word_detail::hash;

inline constexpr int kTableBits = 12;
inline constexpr FieldSettings kRelocationSettings{.contexts = 8, .last_pace = 24, .node_fields = 0, .refiner_bits = 12};
template <bool kDecode> using RelocationModel = FieldModel<kDecode, kRelocationSettings>;
// About the bytes that writing tables again takes, the largest one of `table` bytes.
constexpr std::uint64_t memory(std::uint64_t table) { return RelocationModel<true>::bytes(kTableBits) + table * 8; }
// Tables of fewer bytes than this are left as they are.
inline constexpr std::uint64_t kMinTable = 256;

struct Section {
    std::uint64_t offset = 0, size = 0;  // in the file
    std::uint64_t address = 0;           // in memory, from the start of the program
    bool code = false;
};
// What the headers of a PE file say.
struct Image {
    std::uint64_t base = 0, size = 0;  // in memory
    std::uint64_t bytes = 4;           // of an address
    std::uint32_t type = 3;            // of the entries of such addresses
    std::uint64_t table = 0, table_size = 0;  // the relocation table, in the file
    std::vector<Section> sections;     // without the one that holds the table
};

// The image of the PE file `file`; nothing where it has no relocation table
// or its headers are not as they should be.
inline std::optional<Image> read_image(std::span<const std::uint8_t> file)
{
    const code_detail::Bytes b(file);
    const std::uint64_t header = b.le(0x3C, 4), optional = header + 24, magic = b.le(optional, 2);
    const bool wide = magic == 0x20B;
    if ((!wide && magic != 0x10B) || b.be(header, 4) != 0x50450000u)
        return std::nullopt;
    const std::uint64_t directory = optional + (wide ? 112 : 96) + 5 * 8, count = b.le(header + 6, 2), sections = optional + b.le(header + 20, 2);
    constexpr std::uint64_t kMostSections = 96;
    if (!b.has(directory, 8) || directory + 8 > sections || count > kMostSections || !b.has(sections, count * 40))
        return std::nullopt;
    Image image;
    image.base = wide ? b.le(optional + 24, 8) : b.le(optional + 28, 4);
    image.size = b.le(optional + 56, 4);
    image.bytes = wide ? 8 : 4;
    image.type = wide ? 10 : 3;
    const std::uint64_t place = b.le(directory, 4);
    image.table_size = b.le(directory + 4, 4);
    bool found = false;
    std::uint64_t covered = 0;
    for (std::uint64_t i = 0; i < count; ++i) {
        const std::uint64_t s = sections + i * 40;
        const std::uint64_t in_memory = b.le(s + 8, 4), address = b.le(s + 12, 4), in_file = b.le(s + 16, 4), offset = b.le(s + 20, 4);
        constexpr std::uint64_t kCode = 0x20;
        const std::uint64_t size = in_memory != 0 ? std::min(in_memory, in_file) : in_file;
        if (offset == 0 || size == 0)
            continue;
        if (!b.has(offset, size) || (!image.sections.empty() && address < image.sections.back().address + image.sections.back().size))
            return std::nullopt;
        if (place >= address && image.table_size <= size && place - address <= size - image.table_size) {
            image.table = offset + (place - address);
            found = true;
            continue;
        }
        image.sections.push_back({offset, size, address, (b.le(s + 36, 4) & kCode) != 0});
        covered += size;
    }
    // Sections that share bytes of the file with each other or the table are no usual program.
    if (!found || image.table_size < kMinTable || image.table_size % 4 != 0 || covered > file.size() - image.table_size)
        return std::nullopt;
    for (const Section& s : image.sections)
        if (s.offset < image.table + image.table_size && image.table < s.offset + s.size)
            return std::nullopt;
    return image;
}

// The table of `places`, in order.
inline std::vector<std::uint8_t> write_table(const std::vector<std::uint64_t>& places, std::uint32_t type)
{
    std::vector<std::uint8_t> out;
    const auto put = [&](std::uint64_t v, int bytes) {
        for (int k = 0; k < bytes; ++k)
            out.push_back(static_cast<std::uint8_t>(v >> (8 * k)));
    };
    for (std::size_t i = 0; i < places.size();) {
        const std::uint64_t page = places[i] >> 12;
        std::size_t end = i;
        while (end < places.size() && places[end] >> 12 == page)
            ++end;
        const std::uint64_t entries = end - i + ((end - i) & 1);
        put(page << 12, 4);
        put(8 + entries * 2, 4);
        for (; i < end; ++i)
            put(type << 12 | (places[i] & 0xFFF), 2);
        if (out.size() % 4 != 0)
            put(0, 2);
    }
    return out;
}

// The places in that table, in order; nothing where it is not exactly as write_table makes it.
inline std::vector<std::uint64_t> read_table(std::span<const std::uint8_t> table, std::uint32_t type)
{
    const code_detail::Bytes b(table);
    std::vector<std::uint64_t> places;
    for (std::uint64_t at = 0; b.has(at, 8);) {
        const std::uint64_t page = b.le(at, 4), size = b.le(at + 4, 4);
        if (size < 8 || !b.has(at, size))
            return {};
        for (std::uint64_t e = at + 8; e + 2 <= at + size; e += 2)
            if (const std::uint64_t v = b.le(e, 2); v != 0)
                places.push_back(page + (v & 0xFFF));
        at += size;
    }
    if (write_table(places, type) != std::vector<std::uint8_t>(table.begin(), table.end()))
        return {};
    return places;
}

// Goes through the sections of `image` in `file`. When packing, `places` are
// those of the table, and whether all of them were come by is returned; when
// unpacking they are found.
template <bool kDecode>
bool code_places(RelocationModel<kDecode>& model, std::span<const std::uint8_t> file, const Image& image, std::vector<std::uint64_t>& places)
{
    std::size_t next = 0;
    for (const Section& s : image.sections) {
        const std::uint8_t* const p = file.data() + s.offset;
        std::uint64_t last = 0;      // the end of the last place in the table
        std::uint64_t before = 0;    // the last decisions, the latest lowest
        for (std::uint64_t i = 0; i + image.bytes <= s.size;) {
            std::uint64_t v = code_detail::load_le(p + i);
            if (image.bytes == 8)
                v |= std::uint64_t{code_detail::load_le(p + i + 4)} << 32;
            if (v - image.base >= image.size) {
                ++i;
                continue;
            }
            const std::uint64_t place = s.address + i, inside = v - image.base;
            const std::uint64_t c1 = i >= 1 ? p[i - 1] : 0u, c2 = i >= 2 ? p[i - 2] : 0u, c3 = i >= 3 ? p[i - 3] : 0u, code = s.code ? 1 : 0;
            const std::uint64_t gap = std::min<std::uint64_t>(i - last, 63), aligned = i & 7;
            const std::uint64_t kind = code != 0 ? hash(c1, c2) : hash(aligned, 0);
            model.context[0] = hash(1, kind, code);
            model.context[1] = hash(2, hash(kind, c3), code);
            model.context[2] = hash(3, hash(kind, before & 7), code);
            model.context[3] = hash(4, hash(kind, gap), code);
            model.context[4] = hash(5, v);
            model.context[5] = hash(6, inside >> 12, code);
            model.context[6] = hash(7, hash(aligned, before & 255), code);
            model.context[7] = hash(8, c1, code);
            model.kind = static_cast<std::size_t>(code * 8 + (before & 7));
            const bool in_table = !kDecode && next < places.size() && places[next] == place;
            const bool is = model.code(static_cast<std::size_t>(code), 1, in_table ? 1 : 0) != 0;
            before = before << 1 | (is ? 1 : 0);
            if (is) {
                if constexpr (kDecode)
                    places.push_back(place);
                else
                    ++next;
                i += image.bytes;
                last = i;
            } else {
                ++i;
            }
        }
    }
    return kDecode || next == places.size();
}

}  // namespace relocation_detail

// The PE files among `programs` whose relocation tables can be found again.
inline std::vector<FileRange> find_relocations(std::span<const std::uint8_t> input, const std::vector<ProgramFile>& programs)
{
    using namespace relocation_detail;
    std::vector<FileRange> found;
    for (const ProgramFile& f : programs) {
        if (f.format != ProgramFormat::kPe)
            continue;
        const std::span<const std::uint8_t> file = input.subspan(static_cast<std::size_t>(f.range.begin), static_cast<std::size_t>(f.range.end - f.range.begin));
        const std::optional<Image> image = read_image(file);
        if (image && !read_table(file.subspan(static_cast<std::size_t>(image->table), static_cast<std::size_t>(image->table_size)), image->type).empty())
            found.push_back(f.range);
    }
    return found;
}

// The place of the relocation table of the PE file `f` of `input`, which find_relocations found.
inline FileRange relocation_table(std::span<const std::uint8_t> input, const FileRange& f)
{
    const auto image = relocation_detail::read_image(input.subspan(static_cast<std::size_t>(f.begin), static_cast<std::size_t>(f.end - f.begin)));
    return image ? FileRange{f.begin + image->table, f.begin + image->table + image->table_size} : FileRange{f.begin, f.begin};
}

// The code of the relocation tables of `files`; those with a place that does
// not hold an address are taken out of `files`.
inline std::vector<std::uint8_t> encode_relocations(std::span<const std::uint8_t> input, std::vector<FileRange>& files)
{
    using namespace relocation_detail;
    std::vector<std::uint8_t> out;
    for (bool again = true; again && !files.empty();) {
        again = false;
        out.clear();
        const auto model = std::make_unique<RelocationModel<false>>(kTableBits, &out, std::span<const std::uint8_t>{});
        for (std::size_t k = 0; k < files.size() && !again; ++k) {
            const std::span<const std::uint8_t> file = input.subspan(static_cast<std::size_t>(files[k].begin), static_cast<std::size_t>(files[k].end - files[k].begin));
            const std::optional<Image> image = read_image(file);
            std::vector<std::uint64_t> places = read_table(file.subspan(static_cast<std::size_t>(image->table), static_cast<std::size_t>(image->table_size)), image->type);
            if (!code_places<false>(*model, file, *image, places)) {
                files.erase(files.begin() + static_cast<std::ptrdiff_t>(k));
                again = true;
            }
        }
        model->finish();
    }
    if (files.empty())
        out.clear();
    return out;
}

// Writes the relocation tables of `files` into `output`, which is unpacked
// but for them; false where they do not fit.
inline bool decode_relocations(std::span<const std::uint8_t> code, const std::vector<FileRange>& files, std::span<std::uint8_t> output)
{
    using namespace relocation_detail;
    const auto model = std::make_unique<RelocationModel<true>>(kTableBits, nullptr, code);
    for (const FileRange& f : files) {
        const std::span<std::uint8_t> file = output.subspan(static_cast<std::size_t>(f.begin), static_cast<std::size_t>(f.end - f.begin));
        const std::optional<Image> image = read_image(file);
        if (!image)
            return false;
        std::vector<std::uint64_t> places;
        code_places<true>(*model, file, *image, places);
        const std::vector<std::uint8_t> table = write_table(places, image->type);
        if (table.size() != image->table_size)
            return false;
        std::copy(table.begin(), table.end(), file.begin() + static_cast<std::ptrdiff_t>(image->table));
    }
    return true;
}

}  // namespace flz::detail
