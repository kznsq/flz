// The sections of ECOFF files for Alpha processors (the programs and shared
// libraries of Tru64 UNIX) sorted by kind, each kind coded as a stream of its
// own, and what follows from other sections left out.
//
// One such file holds a dozen sections of wholly different data: names,
// tables of symbols, relocations, tables of addresses, constants, code. A
// stream that mixes them learns each anew in every file; sorted by kind, the
// tables of all files of an archive stand side by side. Sections of these
// kinds are written in another form first, when that form gives back the
// same bytes:
//   - .hash, the table through which names are found, follows from the names
//     (.dynsym and .dynstr) and its number of buckets: that number alone is
//     kept.
//   - .msym holds a hash of every name and a number: the numbers alone are
//     kept.
//   - .dynsym, records of 24 bytes: the place of a name as the distance from
//     the end of the name before, a value as the distance from the last one
//     that was not zero, both as zigzag numbers (a zero value as all ones);
//     then the first bytes of all records, the second bytes, and so on.
//   - .rel.dyn, records of 16 bytes: the address and the symbol as distances
//     from those before, the type as a byte of its own: 17 bytes, by columns.
//   - .pdata, records of 8 bytes: both addresses as distances from those
//     before (the second plus one, a zero as it is), by columns.
// A section of nothing but zeros, as code is that is coded as instructions
// (program_coding.hpp), is not kept at all.
//
// The files are found by their headers, wherever they lie (program_files.hpp).
//
// Table, after a code region table whose one region, of kind kObjects, covers
// the whole input: a byte with the number of streams that unpacking may
// decode at once (1 to 4); for each of the kObjectStreams streams, in the
// order of ObjectStream, a varint with its size and, unless that is zero, one
// with the size of its packed stream; then the packed streams, each with its
// own byte 0. None holds a region of kind kPrograms, kObjects, kVideo or kZip.
//
// The stream kLayout says which section comes when: eleven columns of a
// byte per section, in the order of the input: the kind (SectionKind); how it
// is kept (SectionForm); 1 for the first section of a file, else 0; the bytes
// between the section before (or the start) and this one, which are in the
// stream kAround, four columns, the lowest byte first; its size, four columns.
#pragma once

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <optional>
#include <span>
#include <string_view>
#include <unordered_map>
#include <utility>
#include <vector>

#include "code_filter.hpp"
#include "instruction_coding.hpp"
#include "program_files.hpp"

namespace flz::detail {

enum class SectionKind : std::uint8_t {
    kStrings, kSymbols, kRelocations, kSecondSymbols, kHash, kProcedures, kUnwind, kAddresses, kReadOnly, kConstants, kData, kCode, kDynamic, kLibraries, kSmallData,
    kStart, kEnd, kConflicts
};
inline constexpr std::array<std::string_view, 18> kSectionNames{".dynstr", ".dynsym", ".rel.dyn", ".msym",    ".hash",    ".pdata", ".xdata", ".got",  ".rdata",
                                                                ".rconst", ".data",   ".text",    ".dynamic", ".liblist", ".sdata", ".init",  ".fini", ".conflic"};
enum class SectionForm : std::uint8_t { kAsItIs, kChanged, kZeros };

// A section of an ECOFF file whose bytes are in the file.
struct ObjectSection {
    SectionKind kind = SectionKind::kData;
    std::uint64_t offset = 0, size = 0;  // in the input
    std::uint64_t address = 0;
};

// The sections of the ECOFF file `f` of `input`, in the order of their bytes,
// none over another or over the headers, and its global pointer; empty when it
// is no such file.
inline std::vector<ObjectSection> object_sections(std::span<const std::uint8_t> input, const FileRange& f, std::uint64_t& global_pointer)
{
    const code_detail::Bytes b(input.subspan(static_cast<std::size_t>(f.begin), static_cast<std::size_t>(f.end - f.begin)));
    constexpr std::uint64_t kAlpha = 0x183, kHeader = 24, kSection = 64;
    std::vector<ObjectSection> sections;
    if (b.le(0, 2) != kAlpha || !b.has(0, kHeader))
        return sections;
    const std::uint64_t count = b.le(2, 2), optional = b.le(20, 2);
    global_pointer = optional >= 80 ? b.le(kHeader + 72, 8) : 0;
    for (std::uint64_t i = 0; i < count; ++i) {
        const std::uint64_t s = kHeader + optional + i * kSection;
        if (!b.has(s, kSection))
            break;
        std::array<char, 8> name{};
        for (std::size_t k = 0; k < name.size(); ++k)
            name[k] = static_cast<char>(b.le(s + k, 1));
        const std::string_view full(name.data(), name.size()), called = full.substr(0, full.find('\0'));
        const auto known = std::find(kSectionNames.begin(), kSectionNames.end(), called);
        const std::uint64_t size = b.le(s + 24, 8), offset = b.le(s + 32, 8);
        if (known != kSectionNames.end() && size != 0 && offset >= kHeader + optional + count * kSection && b.has(offset, size) && size <= 0xFFFFFFFFu)
            sections.push_back({static_cast<SectionKind>(known - kSectionNames.begin()), f.begin + offset, size, b.le(s + 16, 8)});
    }
    std::stable_sort(sections.begin(), sections.end(), [](const ObjectSection& x, const ObjectSection& y) { return x.offset < y.offset; });
    std::uint64_t end = 0;
    std::erase_if(sections, [&](const ObjectSection& s) {
        if (s.offset < end)
            return true;
        end = s.offset + s.size;
        return false;
    });
    return sections;
}

namespace object_detail {

constexpr std::size_t kLongestName = 4096;  // longer names are read as if they ended here
constexpr std::size_t kSymbolBytes = 24, kRelocationBytes = 16, kProcedureBytes = 8;

inline std::uint32_t load32(const std::uint8_t* p) { return code_detail::load_le(p); }
inline std::uint64_t load64(const std::uint8_t* p) { return std::uint64_t{load32(p + 4)} << 32 | load32(p); }
inline void store32(std::uint8_t* p, std::uint32_t v) { code_detail::store_le(p, v); }
inline void store64(std::uint8_t* p, std::uint64_t v)
{
    store32(p, static_cast<std::uint32_t>(v));
    store32(p + 4, static_cast<std::uint32_t>(v >> 32));
}

// The name at `at` of the names `strings`, without the zero that ends it.
inline std::string_view name_at(std::span<const std::uint8_t> strings, std::uint32_t at)
{
    if (at >= strings.size())
        return {};
    const std::size_t most = std::min(strings.size() - at, kLongestName);
    const std::string_view rest(reinterpret_cast<const char*>(strings.data()) + at, most);
    return rest.substr(0, rest.find('\0'));
}

// The hash of a name in the .hash and .msym tables of System V.
inline std::uint32_t name_hash(std::string_view name)
{
    std::uint32_t h = 0;
    for (const char c : name) {
        h = (h << 4) + static_cast<std::uint8_t>(c);
        const std::uint32_t high = h & 0xf0000000u;
        h = (h ^ high >> 24) & ~high;
    }
    return h;
}
inline std::vector<std::uint32_t> name_hashes(std::span<const std::uint8_t> symbols, std::span<const std::uint8_t> strings)
{
    std::vector<std::uint32_t> h(symbols.size() / kSymbolBytes);
    for (std::size_t i = 0; i < h.size(); ++i)
        h[i] = name_hash(name_at(strings, load32(&symbols[i * kSymbolBytes])));
    return h;
}

// Writes the .hash table of names with the hashes `names` in `buckets`
// buckets, and zeros to its end; false when it does not fit `out`.
inline bool write_hash(std::uint32_t buckets, const std::vector<std::uint32_t>& names, std::span<std::uint8_t> out)
{
    if (buckets == 0 || (std::uint64_t{2} + buckets + names.size()) * 4 > out.size())
        return false;
    std::fill(out.begin(), out.end(), std::uint8_t{0});
    store32(&out[0], buckets);
    store32(&out[4], static_cast<std::uint32_t>(names.size()));
    // A bucket names its first symbol, every symbol the next in its bucket.
    std::vector<std::uint32_t> last(buckets);
    for (std::uint32_t i = 1; i < names.size(); ++i) {
        const std::uint32_t k = names[i] % buckets;
        store32(&out[(last[k] == 0 ? std::size_t{2} + k : std::size_t{2} + buckets + last[k]) * 4], i);
        last[k] = i;
    }
    return true;
}

template <class T> constexpr T zigzag(T d) { return static_cast<T>(d << 1) ^ static_cast<T>(T{0} - (d >> (sizeof(T) * 8 - 1))); }
template <class T> constexpr T unzigzag(T z) { return static_cast<T>(z >> 1) ^ static_cast<T>(T{0} - (z & 1)); }

// Records of `width` bytes, column by column, and back; what is left after
// the last whole record stays at the end.
inline std::vector<std::uint8_t> columns(std::span<const std::uint8_t> data, std::size_t width, bool apart)
{
    std::vector<std::uint8_t> out(data.begin(), data.end());
    const std::size_t n = data.size() / width;
    for (std::size_t i = 0; i < n; ++i)
        for (std::size_t k = 0; k < width; ++k) {
            if (apart)
                out[k * n + i] = data[i * width + k];
            else
                out[i * width + k] = data[k * n + i];
        }
    return out;
}

inline std::vector<std::uint8_t> change_symbols(std::span<const std::uint8_t> in, std::span<const std::uint8_t> strings, bool encode)
{
    std::vector<std::uint8_t> out = encode ? std::vector<std::uint8_t>(in.begin(), in.end()) : columns(in, kSymbolBytes, false);
    std::uint32_t end = 0;
    std::uint64_t before = 0;
    constexpr std::uint64_t kZero = ~std::uint64_t{0};
    for (std::size_t at = 0; at + kSymbolBytes <= out.size(); at += kSymbolBytes) {
        std::uint32_t name = load32(&out[at]);
        std::uint64_t value = load64(&out[at + 8]);
        if (encode) {
            store32(&out[at], zigzag(name - end));
            store64(&out[at + 8], value != 0 ? zigzag(value - before) : kZero);
        } else {
            name = end + unzigzag(name);
            value = value == kZero ? 0 : before + unzigzag(value);
            store32(&out[at], name);
            store64(&out[at + 8], value);
        }
        end = name + static_cast<std::uint32_t>(name_at(strings, name).size()) + 1;
        before = value != 0 ? value : before;
    }
    return encode ? columns(out, kSymbolBytes, true) : out;
}

inline std::vector<std::uint8_t> change_relocations(std::span<const std::uint8_t> in, bool encode)
{
    constexpr std::size_t kChanged = kRelocationBytes + 1;
    const std::size_t n = in.size() / (encode ? kRelocationBytes : kChanged);
    const std::vector<std::uint8_t> from = encode ? std::vector<std::uint8_t>(in.begin(), in.end()) : columns(in, kChanged, false);
    std::vector<std::uint8_t> out(n * (encode ? kChanged : kRelocationBytes));
    std::uint64_t address = 0;
    std::uint32_t symbol = 0;
    for (std::size_t i = 0; i < n; ++i) {
        const std::uint8_t* const p = &from[i * (encode ? kRelocationBytes : kChanged)];
        std::uint8_t* const q = &out[i * (encode ? kChanged : kRelocationBytes)];
        if (encode) {
            const std::uint64_t a = load64(p);
            const std::uint32_t info = load32(p + 8);
            store64(q, zigzag(a - address));
            store32(q + 8, zigzag((info >> 8) - symbol));
            store32(q + 12, load32(p + 12));
            q[16] = static_cast<std::uint8_t>(info);
            address = a;
            symbol = info >> 8;
        } else {
            address += unzigzag(load64(p));
            symbol += unzigzag(load32(p + 8));
            store64(q, address);
            store32(q + 8, symbol << 8 | p[16]);
            store32(q + 12, load32(p + 12));
        }
    }
    return encode ? columns(out, kChanged, true) : out;
}

inline std::vector<std::uint8_t> change_procedures(std::span<const std::uint8_t> in, bool encode)
{
    std::vector<std::uint8_t> out = encode ? std::vector<std::uint8_t>(in.begin(), in.end()) : columns(in, kProcedureBytes, false);
    std::uint32_t start = 0, unwind = 0;
    for (std::size_t at = 0; at + kProcedureBytes <= out.size(); at += kProcedureBytes) {
        std::uint32_t a = load32(&out[at]), u = load32(&out[at + 4]);
        if (encode) {
            store32(&out[at], zigzag(a - start));
            store32(&out[at + 4], u != 0 ? zigzag(u - unwind) + 1 : 0);
        } else {
            a = start + unzigzag(a);
            u = u != 0 ? unwind + unzigzag(u - 1) : 0;
            store32(&out[at], a);
            store32(&out[at + 4], u);
        }
        start = a;
        unwind = u != 0 ? u : unwind;
    }
    return encode ? columns(out, kProcedureBytes, true) : out;
}

}  // namespace object_detail

// A section of Alpha code and where it lies in the input.
struct AlphaCode {
    std::uint64_t offset = 0, size = 0;
    instruction_detail::AlphaSection section;
};

// The code sections of the ECOFF files `files` of `input`, with what their
// tables say of them; the code itself is not read.
inline std::vector<AlphaCode> find_alpha_code(std::span<const std::uint8_t> input, const std::vector<FileRange>& files)
{
    using namespace object_detail;
    std::vector<AlphaCode> found;
    for (const FileRange& f : files) {
        std::uint64_t pointer = 0;
        const std::vector<ObjectSection> sections = object_sections(input, f, pointer);
        const auto bytes = [&](const ObjectSection* s) {
            return s != nullptr ? input.subspan(static_cast<std::size_t>(s->offset), static_cast<std::size_t>(s->size)) : std::span<const std::uint8_t>{};
        };
        const auto section = [&](SectionKind k) -> const ObjectSection* {
            const auto s = std::find_if(sections.begin(), sections.end(), [&](const ObjectSection& x) { return x.kind == k; });
            return s != sections.end() ? &*s : nullptr;
        };
        const ObjectSection* const code = section(SectionKind::kCode);
        if (code == nullptr || code->size < 4)
            continue;
        AlphaCode c;
        c.offset = code->offset;
        c.size = code->size;
        c.section.address = code->address;
        c.section.global_pointer = pointer;
        // The entries of the table of addresses from the number of local ones
        // on belong to the symbols from the first global one on, in order; a
        // local one to the first symbol with its value.
        const ObjectSection* const table = section(SectionKind::kAddresses);
        const std::span<const std::uint8_t> entries = bytes(table), symbols = bytes(section(SectionKind::kSymbols)), strings = bytes(section(SectionKind::kStrings)),
                                            dynamic = bytes(section(SectionKind::kDynamic));
        if (table != nullptr && !symbols.empty()) {
            constexpr std::uint64_t kLocalEntries = 0x7000000a, kFirstGlobal = 0x70000013;
            const std::size_t count = symbols.size() / kSymbolBytes;
            std::uint64_t locals = 0, first = 0;
            for (std::size_t at = 0; at + 16 <= dynamic.size(); at += 16) {
                const std::uint64_t tag = load64(&dynamic[at]);
                if (tag == kLocalEntries)
                    locals = load64(&dynamic[at + 8]);
                else if (tag == kFirstGlobal)
                    first = load64(&dynamic[at + 8]) & 0xFFFFFFFFu;
            }
            std::unordered_map<std::uint64_t, std::uint32_t> by_value;
            for (std::size_t i = 0; i < count; ++i)
                if (const std::uint64_t v = load64(&symbols[i * kSymbolBytes + 8]))
                    by_value.emplace(v, load32(&symbols[i * kSymbolBytes]));
            for (std::uint64_t i = 0; i < entries.size() / 8; ++i) {
                const std::uint64_t distance = table->address + 8 * i - pointer;
                if (distance + 0x8000 > 0xffff)
                    continue;
                std::string_view name;
                if (i >= locals && first + (i - locals) < count)
                    name = name_at(strings, load32(&symbols[static_cast<std::size_t>(first + (i - locals)) * kSymbolBytes]));
                else if (const auto s = by_value.find(load64(&entries[static_cast<std::size_t>(i) * 8])); s != by_value.end())
                    name = name_at(strings, s->second);
                if (name.empty())
                    continue;
                std::uint64_t h = name.size();
                for (const char ch : name)
                    h = (h ^ static_cast<std::uint8_t>(ch)) * 0x100000001B3u;
                c.section.names.emplace_back(static_cast<std::uint32_t>(distance & 0xffff), static_cast<std::uint32_t>(word_detail::mix(h)) | 1);
            }
        }
        // The procedures' starts, as distances from their table.
        const ObjectSection* const procedures = section(SectionKind::kProcedures);
        const std::span<const std::uint8_t> records = bytes(procedures);
        for (std::size_t at = 0; at + kProcedureBytes <= records.size(); at += kProcedureBytes) {
            const auto away = static_cast<std::uint64_t>(static_cast<std::int64_t>(static_cast<std::int32_t>(load32(&records[at]))));
            const std::uint64_t start = away + procedures->address - code->address;
            if (start < code->size)
                c.section.starts.push_back(static_cast<std::uint32_t>(start / 4));
        }
        std::sort(c.section.starts.begin(), c.section.starts.end());
        c.section.starts.erase(std::unique(c.section.starts.begin(), c.section.starts.end()), c.section.starts.end());
        found.push_back(std::move(c));
    }
    return found;
}

// The streams, by what is in them; several small kinds share one.
enum class ObjectStream : std::uint8_t {
    kAround, kLayout, kStrings, kSymbols, kRelocations, kSecondSymbols, kHash, kProcedures, kUnwind, kAddresses, kReadOnly, kConstants, kData, kCode, kSmall
};
inline constexpr std::size_t kObjectStreams = 15;
using ObjectStreams = std::array<std::vector<std::uint8_t>, kObjectStreams>;
inline constexpr std::uint8_t kMaxObjectThreads = 4;

// The most bytes that one stream, and all of them, may hold for an input of
// `size` bytes: a relocation takes a byte more in its stream than its 16, and
// a section 11 in the layout for the 64 of its header in the input.
constexpr std::uint64_t max_object_streams(std::uint64_t size) { return size + size / 4 + 16; }
constexpr std::uint64_t max_object_stream(std::size_t stream, std::uint64_t size)
{
    return stream == static_cast<std::size_t>(ObjectStream::kLayout) ? size / 64 * 11 : size + size / 16;
}

inline constexpr std::size_t stream_of(SectionKind k)
{
    return static_cast<std::size_t>(k <= SectionKind::kCode ? static_cast<std::uint8_t>(k) + static_cast<std::uint8_t>(ObjectStream::kStrings)
                                                             : static_cast<std::uint8_t>(ObjectStream::kSmall));
}
static_assert(stream_of(SectionKind::kCode) == static_cast<std::size_t>(ObjectStream::kCode) && stream_of(SectionKind::kHash) == static_cast<std::size_t>(ObjectStream::kHash));

namespace object_detail {

inline constexpr std::size_t kLayoutBytes = 11;

// The streams in the order they are coded in: those that take longest first.
inline constexpr std::array<std::size_t, kObjectStreams> kStreamOrder{0, 2, 4, 10, 11, 12, 13, 3, 7, 9, 8, 5, 14, 1, 6};

struct LayoutEntry {
    SectionKind kind = SectionKind::kData;
    SectionForm form = SectionForm::kAsItIs;
    bool first = false;  // of its file
    std::uint32_t gap = 0, size = 0;

    // The bytes it takes in its stream.
    std::uint64_t kept() const
    {
        if (form == SectionForm::kZeros)
            return 0;
        if (form == SectionForm::kChanged) {
            if (kind == SectionKind::kHash)
                return 4;
            if (kind == SectionKind::kSecondSymbols)
                return size / 2;
            if (kind == SectionKind::kRelocations)
                return std::uint64_t{size} / kRelocationBytes * (kRelocationBytes + 1);
        }
        return size;
    }
};

// The bytes of a section from its other form; false when they do not fit.
inline bool unchange(const LayoutEntry& e, std::span<const std::uint8_t> kept, std::span<const std::uint8_t> symbols, std::span<const std::uint8_t> strings,
                     std::span<std::uint8_t> out)
{
    std::vector<std::uint8_t> bytes;
    switch (e.kind) {
    case SectionKind::kHash:
        return out.size() >= 4 && write_hash(load32(kept.data()), name_hashes(symbols, strings), out);
    case SectionKind::kSecondSymbols: {
        if (out.size() % 8 != 0)
            return false;
        const std::vector<std::uint32_t> names = name_hashes(symbols, strings);
        for (std::size_t i = 0; i < out.size() / 8; ++i) {
            store32(&out[i * 8], i < names.size() ? names[i] : 0);
            store32(&out[i * 8 + 4], load32(&kept[i * 4]));
        }
        return true;
    }
    case SectionKind::kSymbols: bytes = change_symbols(kept, strings, false); break;
    case SectionKind::kRelocations: bytes = change_relocations(kept, false); break;
    case SectionKind::kProcedures: bytes = change_procedures(kept, false); break;
    default: return false;
    }
    if (bytes.size() != out.size())
        return false;
    std::copy(bytes.begin(), bytes.end(), out.begin());
    return true;
}

}  // namespace object_detail

// The streams of `input`; nothing when it holds no ECOFF file.
inline std::optional<ObjectStreams> split_objects(std::span<const std::uint8_t> input, const std::vector<ProgramFile>& programs)
{
    using namespace object_detail;
    ObjectStreams streams;
    std::vector<std::uint8_t> layout;
    std::uint64_t end = 0;
    const auto add = [&](std::size_t stream, std::span<const std::uint8_t> bytes) { streams[stream].insert(streams[stream].end(), bytes.begin(), bytes.end()); };
    for (const ProgramFile& f : programs) {
        std::uint64_t pointer = 0;
        const std::vector<ObjectSection> sections = f.format == ProgramFormat::kEcoff ? object_sections(input, f.range, pointer) : std::vector<ObjectSection>{};
        const auto bytes = [&](const ObjectSection& s) { return input.subspan(static_cast<std::size_t>(s.offset), static_cast<std::size_t>(s.size)); };
        const auto first_of = [&](SectionKind k) {
            const auto s = std::find_if(sections.begin(), sections.end(), [&](const ObjectSection& x) { return x.kind == k; });
            return s != sections.end() ? bytes(*s) : std::span<const std::uint8_t>{};
        };
        const std::span<const std::uint8_t> strings = first_of(SectionKind::kStrings), symbols = first_of(SectionKind::kSymbols);
        bool first = true;
        for (const ObjectSection& s : sections) {
            if (s.offset - end > 0xFFFFFFFFu)
                return std::nullopt;
            const std::span<const std::uint8_t> b = bytes(s);
            LayoutEntry e{s.kind, SectionForm::kAsItIs, first, static_cast<std::uint32_t>(s.offset - end), static_cast<std::uint32_t>(s.size)};
            std::vector<std::uint8_t> other;
            if (std::all_of(b.begin(), b.end(), [](std::uint8_t v) { return v == 0; })) {
                e.form = SectionForm::kZeros;
            } else {
                switch (s.kind) {
                case SectionKind::kHash:
                    if (b.size() >= 4)
                        other.assign(b.begin(), b.begin() + 4);
                    break;
                case SectionKind::kSecondSymbols:
                    if (b.size() % 8 == 0)
                        for (std::size_t at = 4; at < b.size(); at += 8)
                            other.insert(other.end(), &b[at], &b[at] + 4);
                    break;
                case SectionKind::kSymbols: other = change_symbols(b, strings, true); break;
                case SectionKind::kRelocations:
                    if (b.size() % kRelocationBytes == 0)
                        other = change_relocations(b, true);
                    break;
                case SectionKind::kProcedures: other = change_procedures(b, true); break;
                default: break;
                }
                if (!other.empty()) {
                    e.form = SectionForm::kChanged;
                    std::vector<std::uint8_t> back(b.size());
                    if (!unchange(e, other, symbols, strings, back) || !std::equal(back.begin(), back.end(), b.begin()))
                        e.form = SectionForm::kAsItIs;
                }
            }
            add(static_cast<std::size_t>(ObjectStream::kAround), input.subspan(static_cast<std::size_t>(end), e.gap));
            if (e.form != SectionForm::kZeros)
                add(stream_of(s.kind), e.form == SectionForm::kChanged ? std::span<const std::uint8_t>(other) : b);
            layout.push_back(static_cast<std::uint8_t>(e.kind));
            layout.push_back(static_cast<std::uint8_t>(e.form));
            layout.push_back(first ? 1 : 0);
            for (const std::uint32_t v : {e.gap, e.size})
                for (int i = 0; i < 4; ++i)
                    layout.push_back(static_cast<std::uint8_t>(v >> (8 * i)));
            first = false;
            end = s.offset + s.size;
        }
    }
    if (layout.empty())
        return std::nullopt;
    add(static_cast<std::size_t>(ObjectStream::kAround), input.subspan(static_cast<std::size_t>(end)));
    streams[static_cast<std::size_t>(ObjectStream::kLayout)] = columns(layout, kLayoutBytes, true);
    return streams;
}

// Puts the streams together again into `output`; false when they do not fit.
inline bool join_objects(const ObjectStreams& streams, std::span<std::uint8_t> output)
{
    using namespace object_detail;
    const std::vector<std::uint8_t>& packed_layout = streams[static_cast<std::size_t>(ObjectStream::kLayout)];
    if (packed_layout.size() % kLayoutBytes != 0)
        return false;
    const std::vector<std::uint8_t> layout = columns(packed_layout, kLayoutBytes, false);
    std::array<std::size_t, kObjectStreams> used{};
    // The next `n` bytes of a stream; nothing when it has fewer.
    const auto take = [&](std::size_t stream, std::uint64_t n, std::span<const std::uint8_t>& bytes) {
        if (n > streams[stream].size() - used[stream])
            return false;
        bytes = std::span(streams[stream]).subspan(used[stream], static_cast<std::size_t>(n));
        used[stream] += static_cast<std::size_t>(n);
        return true;
    };
    struct Section {
        LayoutEntry entry;
        std::span<const std::uint8_t> kept;
        std::span<std::uint8_t> to;
    };
    std::size_t at = 0;
    std::vector<Section> file;
    // The sections that follow from others are written once those are: the
    // names, then the symbols, then the rest.
    const auto write_file = [&] {
        std::span<const std::uint8_t> strings, symbols;
        for (int turn = 0; turn < 3; ++turn)
            for (const Section& s : file) {
                if (turn != (s.entry.kind == SectionKind::kStrings ? 0 : s.entry.kind == SectionKind::kSymbols ? 1 : 2))
                    continue;
                if (s.entry.form == SectionForm::kZeros)
                    std::fill(s.to.begin(), s.to.end(), std::uint8_t{0});
                else if (s.entry.form == SectionForm::kAsItIs)
                    std::copy(s.kept.begin(), s.kept.end(), s.to.begin());
                else if (!unchange(s.entry, s.kept, symbols, strings, s.to))
                    return false;
                if (turn == 0 && strings.data() == nullptr)
                    strings = s.to;
                else if (turn == 1 && symbols.data() == nullptr)
                    symbols = s.to;
            }
        file.clear();
        return true;
    };
    std::span<const std::uint8_t> around;
    for (std::size_t i = 0; i < layout.size(); i += kLayoutBytes) {
        const std::uint8_t* const p = &layout[i];
        if (p[0] >= kSectionNames.size() || p[1] > static_cast<std::uint8_t>(SectionForm::kZeros) || p[2] > 1)
            return false;
        const LayoutEntry e{static_cast<SectionKind>(p[0]), static_cast<SectionForm>(p[1]), p[2] != 0, load32(p + 3), load32(p + 7)};
        if (e.first && !write_file())
            return false;
        Section s{e, {}, {}};
        if (e.gap > output.size() - at || e.size > output.size() - at - e.gap || e.size == 0 || !take(static_cast<std::size_t>(ObjectStream::kAround), e.gap, around) ||
            !take(stream_of(e.kind), e.kept(), s.kept))
            return false;
        std::copy(around.begin(), around.end(), output.begin() + static_cast<std::ptrdiff_t>(at));
        s.to = output.subspan(at + e.gap, e.size);
        at += std::size_t{e.gap} + e.size;
        file.push_back(s);
    }
    if (!write_file() || !take(static_cast<std::size_t>(ObjectStream::kAround), output.size() - at, around))
        return false;
    std::copy(around.begin(), around.end(), output.begin() + static_cast<std::ptrdiff_t>(at));
    for (std::size_t k = 0; k < kObjectStreams; ++k)
        if (k != static_cast<std::size_t>(ObjectStream::kLayout) && used[k] != streams[k].size())
            return false;
    return true;
}

}  // namespace flz::detail
