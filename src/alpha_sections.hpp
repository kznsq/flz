// The sections of ECOFF files for Alpha processors, the programs and shared
// libraries of Tru64 UNIX: where they lie in a file, and what the coders of
// their tables (object_coding.hpp) know of a program.
#pragma once

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <string_view>
#include <vector>

#include "code_filter.hpp"
#include "program_files.hpp"

namespace flz::detail {

enum class SectionKind : std::uint8_t {
    kStrings,
    kSymbols,
    kRelocations,
    kSecondSymbols,
    kHash,
    kProcedures,
    kUnwind,
    kAddresses,
    kReadOnly,
    kConstants,
    kData,
    kCode,
    kDynamic,
    kLibraries,
    kSmallData,
    kStart,
    kEnd,
    kConflicts
};
inline constexpr std::array<std::string_view, 18> kSectionNames{".dynstr", ".dynsym", ".rel.dyn", ".msym",    ".hash",    ".pdata", ".xdata", ".got",  ".rdata",
                                                                ".rconst", ".data",   ".text",    ".dynamic", ".liblist", ".sdata", ".init",  ".fini", ".conflic"};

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
    constexpr std::uint64_t kMostSections = 256;  // as ecoff_size allows
    std::vector<ObjectSection> sections;
    const std::uint64_t count = b.le(2, 2), optional = b.le(20, 2);
    if (b.le(0, 2) != kAlpha || !b.has(0, kHeader) || count > kMostSections)
        return sections;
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

// A program as far as it is known: where its headers place all its sections,
// also those without bytes in the file, and the bytes of those that unpacking
// has by now. Every coder of a table gets one, and reads no other bytes of the
// program; so packing and unpacking foresee the same.
struct AlphaProgram {
    struct Section {
        std::string_view name;  // in the headers
        std::uint64_t address = 0, size = 0;

        bool has(std::uint64_t a) const { return address != 0 && a - address < size; }
    };
    static constexpr std::size_t kMostSections = 30;  // coders tell a section in 5 bits

    std::vector<Section> sections;  // in the order of their headers
    std::uint64_t global_pointer = 0;
    std::array<std::span<const std::uint8_t>, kSectionNames.size()> bytes;  // by SectionKind

    std::span<const std::uint8_t> operator[](SectionKind k) const { return bytes[static_cast<std::size_t>(k)]; }
    // The first section called so; one of size 0 where there is none.
    Section find(std::string_view name) const
    {
        const auto s = std::find_if(sections.begin(), sections.end(), [&](const Section& x) { return x.name == name; });
        return s != sections.end() ? *s : Section{};
    }
    Section find(SectionKind k) const { return find(kSectionNames[static_cast<std::size_t>(k)]); }
};

// The program whose headers `headers` starts with; it has none of its bytes
// yet. Nothing when they are not all there, or have too many sections.
inline std::optional<AlphaProgram> read_alpha_headers(std::span<const std::uint8_t> headers)
{
    constexpr std::uint64_t kHeader = 24, kSection = 64, kName = 8;
    const code_detail::Bytes b(headers);
    const std::uint64_t count = b.le(2, 2), first = kHeader + b.le(20, 2);
    if (count > AlphaProgram::kMostSections || first < kHeader + 80 || !b.has(first, count * kSection))
        return std::nullopt;
    AlphaProgram p;
    p.global_pointer = b.le(kHeader + 72, 8);
    for (std::uint64_t s = first; s < first + count * kSection; s += kSection) {
        const std::string_view name(reinterpret_cast<const char*>(headers.data()) + s, kName);
        p.sections.push_back({name.substr(0, name.find('\0')), b.le(s + 16, 8), b.le(s + 24, 8)});
    }
    return p;
}

}  // namespace flz::detail
