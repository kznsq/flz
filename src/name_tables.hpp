// The tables by which a program finds a symbol by its name.
//
// A library hands out functions and variables by name. The names lie one
// after the other in a table of strings, and a table of symbols says for each
// one where its name begins and what it stands for. So that a loader need not
// compare a name with all of them, the linker adds a table made for the
// search. All that is in it follows from the names and from the order of the
// symbols, so it is left out and made again when the program is unpacked:
//   - in ELF files .gnu.hash: a filter that tells most names that are not
//     there, buckets, and the hash of every name but for its lowest bit,
//     which marks the last symbol of a bucket. Its first 16 bytes, the
//     numbers of these, stay;
//   - in ELF files .hash, the older one: buckets and chains of symbols, new
//     ones put at the front of their chain or at its end. Its first 8 bytes
//     stay;
//   - in Mach-O files the tree of the exported names, whose branches are
//     parts of names and whose leaves are addresses, which the table of
//     symbols has as well. Linkers lay its nodes out in one of the ways of
//     TreeLayout.
//
// The tree of a library whose table of symbols was stripped is the only place
// that has its names, so it stays. But where the nodes stand follows from
// their order, and the place of each child is written as the difference from
// the expected one. The same is done for what is left of a larger tree behind
// a small one that was written over its start, as in stripped programs.
//
// And where a name begins follows mostly from the symbols before. Linkers
// write the names in the order of the symbols, so the place is that behind
// the name before. The symbols of an ELF file that .gnu.hash finds are sorted
// by their buckets instead: there the next one is among the names of the
// lowest bucket that has any left, and mostly the first of them in the table
// of strings. So the place is written as the difference from what is
// expected, over the field that held it; nearly all of these are 0. Windows
// libraries have such a list too, of the names they export.
//
// Nothing here is coded: the places are changed and the tables are zeros in
// the input that is packed (program_coding.hpp). All is found by the headers
// of the program, and the encoder leaves out only what it has made again from
// what the decoder will have.
#pragma once

#include <algorithm>
#include <array>
#include <bit>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <numeric>
#include <optional>
#include <span>
#include <utility>
#include <vector>

#include "code_filter.hpp"
#include "program_files.hpp"

namespace flz::detail {

// How the nodes of a tree of exported names follow each other in the file.
enum class TreeLayout : std::uint8_t {
    kNone,
    kChildrenFirst,  // the names sorted; the root, with room for the largest places, then every node after its children
    kByAddress,      // the names added by their addresses; the nodes on the way to the first name, to the second, and so on
    kAsMade,         // the names added in the order of the symbols; the nodes as they were made
    kBySorting,      // the names sorted letter by letter; the nodes as they were made on the way
    kKept,           // the tree stays, with the places of the children as differences; the nodes as in kChildrenFirst
};
inline constexpr std::uint8_t kTreeLayouts = 6;

// What of one program follows from its names.
struct NameTables {
    std::uint64_t begin = 0;  // of the program in the input
    bool places = false;      // the places of the names are written as differences
    bool gnu_hash = false;    // ELF: .gnu.hash is left out
    std::uint8_t hash = 0;    // ELF: .hash is left out, 1 with new symbols at the front of their chain, 2 at its end
    TreeLayout tree = TreeLayout::kNone;  // Mach-O: the tree of the exported names is left out, or changed
    bool spelled = false;                 // and it says again what a name of another library is called there, though it is the same
    std::uint64_t symbols = 0;            // of the program, when packing

    std::uint8_t bits() const { return static_cast<std::uint8_t>((places ? 1 : 0) | (gnu_hash ? 2 : 0) | hash << 2 | static_cast<int>(tree) << 4 | (spelled ? 0x80 : 0)); }
    // False for bits that stand for nothing.
    bool read(std::uint8_t bits)
    {
        places = (bits & 1) != 0;
        gnu_hash = (bits & 2) != 0;
        hash = bits >> 2 & 3;
        tree = static_cast<TreeLayout>(bits >> 4 & 7);
        spelled = (bits & 0x80) != 0;
        return bits != 0 && hash < 3 && static_cast<std::uint8_t>(tree) < kTreeLayouts && (!spelled || (tree != TreeLayout::kNone && tree != TreeLayout::kKept));
    }
    bool made() const { return gnu_hash || hash != 0 || tree != TreeLayout::kNone; }
};

namespace name_detail {

using code_detail::Bytes;

// The bytes that may be read for the names of an input, which bounds the time
// that a damaged table takes: names may lie inside others.
class Work {
public:
    explicit Work(std::uint64_t input) : left_(16 * input + (std::uint64_t{1} << 16)) {}
    bool take(std::uint64_t bytes)
    {
        const bool enough = bytes <= left_;
        left_ = enough ? left_ - bytes : 0;
        return enough;
    }

private:
    std::uint64_t left_;
};

// The name at `place` of the table `strings`: to its zero, or to the end.
inline std::span<const std::uint8_t> name_at(std::span<const std::uint8_t> strings, std::uint64_t place)
{
    if (place >= strings.size())
        return {};
    const std::span<const std::uint8_t> rest = strings.subspan(static_cast<std::size_t>(place));
    const void* const zero = std::memchr(rest.data(), 0, rest.size());
    return rest.first(zero != nullptr ? static_cast<std::size_t>(static_cast<const std::uint8_t*>(zero) - rest.data()) : rest.size());
}
inline std::uint32_t gnu_hash(std::span<const std::uint8_t> name)
{
    std::uint32_t h = 5381;
    for (const std::uint8_t c : name)
        h = h * 33 + c;
    return h;
}
inline std::uint32_t old_hash(std::span<const std::uint8_t> name)
{
    std::uint32_t h = 0;
    for (const std::uint8_t c : name) {
        h = (h << 4) + c;
        const std::uint32_t top = h & 0xF0000000u;
        h = (h ^ top >> 24) & ~top;
    }
    return h;
}

// A table whose entries each begin with the place of a name.
struct SymbolList {
    std::uint64_t at = 0, count = 0, step = 0;    // of the entries
    std::uint64_t strings = 0, strings_size = 0;  // of the names
    int shift = 0;                                // the place is the 32-bit number at the entry from this bit on,
    std::uint32_t base = 0;                       // less this
    std::uint64_t sorted = ~std::uint64_t{0};     // the first of the symbols that are sorted by the buckets of .gnu.hash
    std::uint32_t buckets = 0;

    std::uint32_t mask() const { return ~std::uint32_t{0} >> shift; }
    std::uint8_t* field(std::span<std::uint8_t> file, std::uint64_t i) const { return file.data() + at + i * step; }
    std::uint32_t place(std::span<const std::uint8_t> file, std::uint64_t i) const { return (code_detail::load_le(file.data() + at + i * step) >> shift) - base; }
    std::span<const std::uint8_t> names(std::span<const std::uint8_t> file) const
    {
        return file.subspan(static_cast<std::size_t>(strings), static_cast<std::size_t>(strings_size));
    }
};
struct Table {
    std::uint64_t at = 0, size = 0;
    std::size_t list = 0;  // of its symbols
};
// What the headers of a program say of its names.
struct Layout {
    std::vector<SymbolList> lists;
    std::optional<Table> gnu_hash, hash, tree;
    bool wide = false;
    std::uint64_t base = 0;  // the address that those in the tree count from
    std::vector<bool> thread_local_sections;  // Mach-O: by the number of the section, from 0
};

inline constexpr std::uint64_t kGnuHead = 16, kHashHead = 8;

inline Layout elf_layout(std::span<const std::uint8_t> file, Work& work)
{
    const Bytes b(file);
    Layout out;
    out.wide = b.le(4, 1) == 2;
    const bool wide = out.wide;
    const std::uint64_t table = wide ? b.le(0x28, 8) : b.le(0x20, 4), entry = wide ? b.le(0x3A, 2) : b.le(0x2E, 2), count = wide ? b.le(0x3C, 2) : b.le(0x30, 2);
    if (!work.take(count * 64))
        return {};
    struct Section {
        std::uint64_t type = 0, at = 0, size = 0, link = 0;
    };
    std::vector<Section> sections;
    for (std::uint64_t i = 0; i < count && b.has(table + i * entry, wide ? 64 : 40); ++i) {
        const std::uint64_t s = table + i * entry;
        sections.push_back({b.le(s + 4, 4), wide ? b.le(s + 0x18, 8) : b.le(s + 0x10, 4), wide ? b.le(s + 0x20, 8) : b.le(s + 0x14, 4), b.le(s + (wide ? 0x28 : 0x18), 4)});
    }
    constexpr std::uint64_t kSymbols = 2, kStrings = 3, kHash = 5, kDynamicSymbols = 11, kGnuHash = 0x6ffffff6;
    std::vector<std::size_t> list_of(sections.size(), ~std::size_t{0});
    for (std::size_t i = 0; i < sections.size(); ++i) {
        const Section& s = sections[i];
        if ((s.type != kSymbols && s.type != kDynamicSymbols) || !b.has(s.at, s.size) || s.link >= sections.size())
            continue;
        const Section& names = sections[static_cast<std::size_t>(s.link)];
        const std::uint64_t step = wide ? 24 : 16;
        if (names.type != kStrings || !b.has(names.at, names.size) || s.size < step)
            continue;
        list_of[i] = out.lists.size();
        out.lists.push_back({.at = s.at, .count = s.size / step, .step = step, .strings = names.at, .strings_size = names.size});
    }
    for (const Section& s : sections) {
        const std::uint64_t head = s.type == kGnuHash ? kGnuHead : kHashHead;
        std::optional<Table>& found = s.type == kGnuHash ? out.gnu_hash : out.hash;
        if ((s.type != kGnuHash && s.type != kHash) || found || !b.has(s.at, s.size) || s.size < head || s.link >= sections.size() ||
            list_of[static_cast<std::size_t>(s.link)] >= out.lists.size())
            continue;
        found = Table{s.at, s.size, list_of[static_cast<std::size_t>(s.link)]};
        if (s.type == kGnuHash) {
            SymbolList& list = out.lists[found->list];
            list.buckets = static_cast<std::uint32_t>(b.le(s.at, 4));
            list.sorted = list.buckets != 0 ? b.le(s.at + 4, 4) : ~std::uint64_t{0};
        }
    }
    return out;
}
inline Layout mach_o_layout(std::span<const std::uint8_t> file, Work& work)
{
    const Bytes b(file);
    Layout out;
    out.wide = b.le(0, 4) == 0xFEEDFACFu;
    const std::uint64_t commands = std::min(b.le(16, 4), code_detail::kMaxCommands);
    std::uint64_t at = out.wide ? 32 : 28;
    for (std::uint64_t i = 0; i < commands && b.has(at, 8); ++i) {
        constexpr std::uint64_t kSegment = 0x1, kSymbols = 0x2, kSegment64 = 0x19, kInfo = 0x22, kExports = 0x33, kFixups = 0x34, kNeeded = std::uint64_t{1} << 31;
        const std::uint64_t command = b.le(at, 4) & ~kNeeded, size = b.le(at + 4, 4);
        if (size < 8 || !b.has(at, size) || !work.take(size))
            break;
        if ((command == kSegment64 || command == kSegment) && b.names(at + 8, "__TEXT"))
            out.base = b.le(at + 24, out.wide ? 8 : 4);
        if (command == kSegment64 || command == kSegment) {
            constexpr std::uint64_t kKind = 0xFF, kThreadLocalVariables = 0x13;
            const std::uint64_t first = at + (out.wide ? 72 : 56), step = out.wide ? 80 : 68, count = b.le(first - 8, 4);
            for (std::uint64_t k = 0; k < count && first + (k + 1) * step <= at + size; ++k)
                out.thread_local_sections.push_back((b.le(first + k * step + (out.wide ? 64 : 56), 4) & kKind) == kThreadLocalVariables);
        }
        if (command == kSymbols && size >= 24) {
            const SymbolList list{.at = b.le(at + 8, 4), .count = b.le(at + 12, 4), .step = out.wide ? 16u : 12u, .strings = b.le(at + 16, 4), .strings_size = b.le(at + 20, 4)};
            // The tree has the names of the first list.
            if (list.count != 0 && b.has(list.at, list.count * list.step) && b.has(list.strings, list.strings_size))
                out.lists.insert(out.lists.begin(), list);
        }
        if ((command == kInfo && size >= 48) || (command == kExports && size >= 16)) {
            const std::uint64_t field = at + (command == kInfo ? 40 : 8), tree = b.le(field, 4), bytes = b.le(field + 4, 4);
            if (!out.tree && bytes != 0 && b.has(tree, bytes))
                out.tree = Table{tree, bytes, 0};
        }
        // The functions of other libraries, by number of 8 bits, a flag and the place of the name.
        if (constexpr std::uint64_t kHead = 28; command == kFixups && size >= 16 && b.has(b.le(at + 8, 4), b.le(at + 12, 4)) && b.le(at + 12, 4) >= kHead) {
            const std::uint64_t fixups = b.le(at + 8, 4), bytes = b.le(at + 12, 4), imports = b.le(fixups + 8, 4), strings = b.le(fixups + 12, 4), count = b.le(fixups + 16, 4);
            if (b.le(fixups + 20, 4) == 1 && count != 0 && imports <= bytes && count <= (bytes - imports) / 4 && strings <= bytes)
                out.lists.push_back({.at = fixups + imports, .count = count, .step = 4, .strings = fixups + strings, .strings_size = bytes - strings, .shift = 9});
        }
        at += size;
    }
    if (out.tree && (out.lists.empty() || out.lists.front().shift != 0))
        out.tree.reset();
    return out;
}
// The names that a Windows library exports, which lie in the section of the
// table that names them.
inline Layout pe_layout(std::span<const std::uint8_t> file, Work& work)
{
    const Bytes b(file);
    Layout out;
    const std::uint64_t header = b.le(0x3C, 4), options = header + 24, count = b.le(header + 6, 2), sections = options + b.le(header + 20, 2);
    const bool wide = b.le(options, 2) == 0x20B;
    const std::uint64_t exports = b.le(options + (wide ? 112 : 96), 4);
    if (b.be(header, 4) != 0x50450000u || exports == 0 || !work.take(count * 40))
        return out;
    for (std::uint64_t s = sections; s < sections + count * 40 && b.has(s, 40); s += 40) {
        const std::uint64_t address = b.le(s + 12, 4), size = b.le(s + 16, 4), at = b.le(s + 20, 4);
        constexpr std::uint64_t kDirectory = 40;
        if (exports < address || size < kDirectory || exports - address > size - kDirectory || !b.has(at, size))
            continue;
        const std::uint64_t directory = at + (exports - address), names = b.le(directory + 24, 4), places = b.le(directory + 32, 4);
        if (names != 0 && places >= address && places - address <= size && names <= (size - (places - address)) / 4)
            out.lists.push_back({.at = at + (places - address), .count = names, .step = 4, .strings = at, .strings_size = size, .base = static_cast<std::uint32_t>(address)});
        break;
    }
    return out;
}
inline Layout layout_of(std::span<const std::uint8_t> file, Work& work)
{
    const std::uint64_t magic = Bytes(file).le(0, 4);
    if (magic == 0x464C457Fu)
        return elf_layout(file, work);
    if (magic == 0xFEEDFACFu || magic == 0xFEEDFACEu)
        return mach_o_layout(file, work);
    if ((magic & 0xFFFF) == 0x5A4D)
        return pe_layout(file, work);
    return {};
}

// The places of the names of a list, as differences from the expected ones.
// After every symbol, `next` moves on.
class ExpectedPlaces {
public:
    ExpectedPlaces(const SymbolList& list, std::span<const std::uint8_t> strings) : list_(list), strings_(strings) {}

    // What is written for the symbol `i`, whose name is at `place`; and the
    // place for what is written, or none where it stands for nothing.
    std::uint32_t written(std::uint64_t i, std::uint32_t place)
    {
        if (i < list_.sorted)
            return unnamed(place) ? unnamed_mark() + place : (place - next_) & list_.mask();
        sort_names();
        const auto found = std::lower_bound(names_.begin() + static_cast<std::ptrdiff_t>(first_), names_.end(), key(place));
        if (place < strings_.size() && found != names_.end() && *found == key(place) && static_cast<std::size_t>(found - names_.begin()) - first_ < kFarthest) {
            std::uint32_t rank = 0;
            for (std::size_t k = first_; names_[k] != *found; ++k)
                rank += used_[k] ? 0 : 1;
            if (!used_[static_cast<std::size_t>(found - names_.begin())])
                return rank;
        }
        return kApart | place;
    }
    std::optional<std::uint32_t> place(std::uint64_t i, std::uint32_t written)
    {
        if (i < list_.sorted) {
            const std::uint32_t place = written - unnamed_mark();
            return place < kFirstName ? place : (written + next_) & list_.mask();
        }
        if ((written & kApart) != 0)
            return written & ~kApart;
        sort_names();
        for (std::size_t k = first_; k < names_.size() && k - first_ < kFarthest; ++k)
            if (!used_[k] && written-- == 0)
                return static_cast<std::uint32_t>(names_[k]);
        return std::nullopt;
    }
    // The symbol `i` has its name at `place`. False when there is too much work.
    bool move_on(std::uint64_t i, std::uint32_t place, Work& work)
    {
        if (i < list_.sorted) {
            if (unnamed(place))
                return true;
            const std::size_t length = name_at(strings_, place).size();
            next_ = (place + static_cast<std::uint32_t>(length) + 1) & list_.mask();
            if (list_.sorted < list_.count)
                before_.push_back(place);
            return work.take(length + 1);
        }
        const std::uint64_t now = place < strings_.size() ? key(place) : 0;
        if (const auto found = std::lower_bound(names_.begin(), names_.end(), now); found != names_.end() && *found == now)
            used_[static_cast<std::size_t>(found - names_.begin())] = true;
        // The names of the buckets before are not asked for again.
        while (first_ < names_.size() && (used_[first_] || names_[first_] >> 32 < now >> 32))
            ++first_;
        return work.take(1 + (place < strings_.size() ? name_at(strings_, place).size() : 0));
    }
    // Sorting the names reads all of them once.
    std::uint64_t reading() const { return list_.sorted < list_.count ? strings_.size() : 0; }

private:
    // Symbols of these places have no name, in one linker's tables or the other's.
    static constexpr std::uint32_t kFirstName = 2;
    static constexpr std::uint32_t kApart = std::uint32_t{1} << 31;  // the place itself follows
    static constexpr std::size_t kFarthest = 4096;

    std::uint32_t unnamed_mark() const { return list_.mask() / 2 + 1; }
    bool unnamed(std::uint32_t place) const { return place < kFirstName && place != next_; }
    std::uint64_t key(std::uint32_t place) const { return std::uint64_t{gnu_hash(name_at(strings_, place)) % list_.buckets} << 32 | place; }
    // All names that no symbol had before the sorted ones, by bucket and place.
    void sort_names()
    {
        if (sorted_)
            return;
        sorted_ = true;
        std::sort(before_.begin(), before_.end());
        for (std::size_t at = 1; at < strings_.size(); ++at)
            if (strings_[at - 1] == 0 && !std::binary_search(before_.begin(), before_.end(), static_cast<std::uint32_t>(at)))
                names_.push_back(key(static_cast<std::uint32_t>(at)));
        std::sort(names_.begin(), names_.end());
        used_.assign(names_.size(), false);
    }

    const SymbolList& list_;
    std::span<const std::uint8_t> strings_;
    std::uint32_t next_ = 0;
    std::vector<std::uint32_t> before_;
    std::vector<std::uint64_t> names_;
    std::vector<bool> used_;
    std::size_t first_ = 0;  // of the names that may still come
    bool sorted_ = false;
};

// Writes the places of the names of `list` as differences (kTake) or back;
// adds to `good` how many are small. False where that cannot be done.
template <bool kTake> bool turn_places(std::span<std::uint8_t> file, const SymbolList& list, Work& work, std::uint64_t& good)
{
    ExpectedPlaces expected(list, list.names(file));
    if (!work.take(list.count + expected.reading()))
        return false;
    constexpr std::uint32_t kSmall = 16;
    const std::uint32_t kept = ~(list.mask() << list.shift);
    for (std::uint64_t i = 0; i < list.count; ++i) {
        std::uint8_t* const field = list.field(file, i);
        const std::uint32_t before = code_detail::load_le(field), value = before >> list.shift;
        std::uint32_t place = value - list.base, after = 0;
        if constexpr (kTake) {
            after = expected.written(i, place);
            good += after < kSmall ? 1 : 0;
        } else {
            const std::optional<std::uint32_t> found = expected.place(i, value);
            if (!found)
                return false;
            place = *found;
            after = place + list.base;
        }
        code_detail::store_le(field, (before & kept) | after << list.shift);
        if (!expected.move_on(i, place, work))
            return false;
    }
    return true;
}

// Makes .gnu.hash again behind its first bytes; false where these do not fit
// the table and the symbols.
inline bool make_gnu_hash(std::span<std::uint8_t> file, const Layout& layout, Work& work)
{
    const Table& t = *layout.gnu_hash;
    const SymbolList& list = layout.lists[t.list];
    const Bytes b(file);
    const std::uint64_t buckets = b.le(t.at, 4), first = b.le(t.at + 4, 4), words = b.le(t.at + 8, 4), shift = b.le(t.at + 12, 4), word = layout.wide ? 8 : 4;
    if (buckets == 0 || first > list.count || !std::has_single_bit(words) || shift > 31 || kGnuHead + words * word + 4 * (buckets + list.count - first) > t.size)
        return false;
    std::vector<std::uint64_t> filter(static_cast<std::size_t>(words));
    std::uint8_t* const table = file.data() + t.at;
    std::uint8_t* const heads = table + kGnuHead + words * word;
    std::uint8_t* const hashes = heads + 4 * buckets;
    std::fill(table + kGnuHead, table + t.size, std::uint8_t{0});
    const std::span<const std::uint8_t> names = list.names(file);
    std::uint32_t before = 0;
    for (std::uint64_t i = first; i < list.count; ++i) {
        const std::span<const std::uint8_t> name = name_at(names, list.place(file, i));
        if (!work.take(name.size() + 1))
            return false;
        const std::uint32_t h = gnu_hash(name);
        const auto bits = static_cast<std::uint32_t>(8 * word);
        filter[static_cast<std::size_t>(h / bits & (words - 1))] |= std::uint64_t{1} << h % bits | std::uint64_t{1} << (h >> shift) % bits;
        std::uint8_t* const head = heads + 4 * (h % buckets);
        if (code_detail::load_le(head) == 0)
            code_detail::store_le(head, static_cast<std::uint32_t>(i));
        // The lowest bit is set for the last one of a bucket.
        if (i != first && h % buckets != before % buckets)
            hashes[4 * (i - 1 - first)] |= 1;
        code_detail::store_le(hashes + 4 * (i - first), h & ~std::uint32_t{1});
        before = h;
    }
    if (first < list.count)
        hashes[4 * (list.count - 1 - first)] |= 1;
    for (std::size_t k = 0; k < filter.size(); ++k)
        for (std::uint64_t i = 0; i < word; ++i)
            table[kGnuHead + k * word + i] = static_cast<std::uint8_t>(filter[k] >> (8 * i));
    return true;
}
// The same of .hash; new symbols are put at the front of their chain, or at its end.
inline bool make_hash(std::span<std::uint8_t> file, const Layout& layout, bool front, Work& work)
{
    const Table& t = *layout.hash;
    const SymbolList& list = layout.lists[t.list];
    const Bytes b(file);
    const std::uint64_t buckets = b.le(t.at, 4), count = b.le(t.at + 4, 4);
    if (buckets == 0 || count > list.count || kHashHead + 4 * (buckets + count) > t.size)
        return false;
    std::uint8_t* const table = file.data() + t.at;
    std::uint8_t* const heads = table + kHashHead;
    std::uint8_t* const chains = heads + 4 * buckets;
    std::fill(heads, table + t.size, std::uint8_t{0});
    std::vector<std::uint32_t> last(front ? 0 : static_cast<std::size_t>(buckets));
    const std::span<const std::uint8_t> names = list.names(file);
    for (std::uint64_t i = 1; i < count; ++i) {
        const std::span<const std::uint8_t> name = name_at(names, list.place(file, i));
        if (!work.take(name.size() + 1))
            return false;
        const std::uint64_t k = old_hash(name) % buckets;
        const auto symbol = static_cast<std::uint32_t>(i);
        if (front) {
            code_detail::store_le(chains + 4 * i, code_detail::load_le(heads + 4 * k));
            code_detail::store_le(heads + 4 * k, symbol);
        } else {
            std::uint32_t& end = last[static_cast<std::size_t>(k)];
            code_detail::store_le(end == 0 ? heads + 4 * k : chains + 4 * std::uint64_t{end}, symbol);
            end = symbol;
        }
    }
    return true;
}

// A place in the tree of exported names takes this many bytes at most.
inline constexpr std::size_t kLongestPlace = 5;

// The tree of exported names. A node holds what the name that ends there
// stands for, if one does, and per child a string and the place of the child.
class NameTree {
public:
    // What the tree says of a name, beside its address.
    static constexpr std::uint8_t kThreadLocal = 1, kNumber = 2, kWeak = 4, kOther = 8;
    struct Name {
        std::span<const std::uint8_t> name;
        std::uint64_t address = 0;  // 0 for one of another library
        std::uint8_t flags = 0;
        std::uint8_t library = 0;  // its number, where kOther is set
    };

    // Of `names`, which stay where they are; `spelled` as in NameTables.
    NameTree(std::span<const Name> names, bool spelled) : names_(names), spelled_(spelled) {}

    // Adds the names in order. False when a name comes twice, or with too much work.
    bool add(Work& work)
    {
        nodes_.assign(1, {});
        for (std::size_t i = 0; i < names_.size(); ++i)
            if (!work.take(names_[i].name.size() + 1) || !add(i))
                return false;
        return true;
    }
    // Adds the names while sorting them: those with a smaller letter than the
    // name in the middle go first, then those with a larger one, then the rest,
    // which goes on with the next letter. A node is made where names part or
    // where one ends. False as above.
    bool add_by_sorting(Work& work)
    {
        nodes_.assign(1, {});
        std::vector<std::uint32_t> order(names_.size());
        std::iota(order.begin(), order.end(), std::uint32_t{0});
        struct Part {
            std::size_t begin, end;  // in `order`
            std::uint32_t node;      // the lowest one above them, which has
            std::size_t above, at;   // this many letters of them; and the next letter
        };
        constexpr int kEnd = -256;
        const auto letter = [&](std::size_t k, std::size_t at) {
            const std::span<const std::uint8_t> name = names_[order[k]].name;
            return at < name.size() ? int{static_cast<std::int8_t>(name[at])} : kEnd;
        };
        std::vector<Part> parts{{0, names_.size(), 0, 0, 0}};
        while (!parts.empty()) {
            Part p = parts.back();
            parts.pop_back();
            while (p.begin < p.end) {
                if (!work.take(p.end - p.begin))
                    return false;
                const std::uint32_t middle = order[p.begin + (p.end - p.begin) / 2];
                const int pivot = letter(p.begin + (p.end - p.begin) / 2, p.at);
                std::size_t low = p.begin, high = p.end;
                for (std::size_t k = p.begin; k < high;) {
                    const int c = letter(k, p.at);
                    if (c < pivot)
                        std::swap(order[low++], order[k++]);
                    else if (c > pivot)
                        std::swap(order[--high], order[k]);
                    else
                        ++k;
                }
                const bool parted = low != p.begin || high != p.end;
                if (p.above != p.at && (pivot == kEnd || parted)) {
                    p.node = append(p.node, {.part = names_[middle].name.subspan(p.above, p.at - p.above)});
                    p.above = p.at;
                }
                if (pivot == kEnd) {
                    if (high - low != 1)
                        return false;
                    nodes_[p.node].name = middle;
                }
                if (parted) {
                    if (pivot != kEnd)
                        parts.push_back({low, high, p.node, p.above, p.at + 1});
                    parts.push_back({high, p.end, p.node, p.above, p.at});
                    parts.push_back({p.begin, low, p.node, p.above, p.at});
                }
                if (parted || pivot == kEnd)
                    break;
                ++p.at;
            }
        }
        return true;
    }

    // The bytes of the tree with its nodes in the order of `layout`; at most `most`.
    std::optional<std::vector<std::uint8_t>> bytes(TreeLayout layout, std::uint64_t most)
    {
        std::vector<std::uint32_t> order;
        order.reserve(nodes_.size());
        if (layout == TreeLayout::kChildrenFirst)
            children_first(order);
        else if (layout == TreeLayout::kByAddress)
            on_the_way(order);
        else
            for (std::uint32_t n = 0; n < nodes_.size(); ++n)
                order.push_back(n);
        std::vector<std::uint8_t> out;
        if (layout == TreeLayout::kChildrenFirst) {
            // Every place is known when it is asked for, but in the root.
            std::uint64_t at = size(nodes_[0], kLongestPlace);
            for (const std::uint32_t n : order) {
                nodes_[n].at = at;
                at += size(nodes_[n]);
            }
            if (at > most)
                return std::nullopt;
            write(nodes_[0], out);
            out.resize(static_cast<std::size_t>(size(nodes_[0], kLongestPlace)));
        } else {
            // The places grow until they fit.
            constexpr int kMostRounds = 64;
            std::uint64_t end = 0;
            bool moved = true;
            for (int round = 0; moved; ++round) {
                if (round == kMostRounds)
                    return std::nullopt;
                moved = false;
                end = 0;
                for (const std::uint32_t n : order) {
                    moved = moved || nodes_[n].at != end;
                    nodes_[n].at = end;
                    end += size(nodes_[n]);
                }
            }
            if (end > most)
                return std::nullopt;
        }
        for (const std::uint32_t n : order)
            write(nodes_[n], out);
        return out;
    }

private:
    static constexpr std::uint32_t kNone = 0;  // the root is no child
    static constexpr std::uint32_t kNoName = ~std::uint32_t{0};
    struct Node {
        std::span<const std::uint8_t> part;  // of the names, on the branch to this node
        std::uint64_t at = 0;
        std::uint32_t child = kNone, last = kNone, next = kNone;  // the first and the last child, the next one of the same node
        std::uint32_t name = kNoName;  // the one that ends here
        bool seen = false;
    };

    static std::uint64_t varint_size(std::uint64_t v) { return v == 0 ? 1 : (static_cast<std::uint64_t>(std::bit_width(v)) + 6) / 7; }
    static bool goes_on(std::span<const std::uint8_t> name, std::span<const std::uint8_t> part)
    {
        return part.size() <= name.size() && std::equal(part.begin(), part.end(), name.begin());
    }
    std::uint32_t append(std::uint32_t parent, const Node& node)
    {
        const auto made = static_cast<std::uint32_t>(nodes_.size());
        nodes_.push_back(node);
        Node& above = nodes_[parent];
        (above.last == kNone ? above.child : nodes_[above.last].next) = made;
        above.last = made;
        return made;
    }
    // A name goes down the first branch that it goes on with, splits the
    // first that begins like it, or gets a branch of its own; the last also,
    // behind an empty string, when it ends where a branch was split before.
    bool add(std::size_t name)
    {
        std::span<const std::uint8_t> rest = names_[name].name;
        for (std::uint32_t node = 0;;) {
            if (rest.empty() && nodes_[node].name != kNoName)
                return false;
            std::uint32_t before = kNone, child = nodes_[node].child;
            std::size_t same = 0;
            for (; child != kNone; before = child, child = nodes_[child].next) {
                const std::span<const std::uint8_t> part = nodes_[child].part;
                if (!part.empty() && (rest.empty() || part[0] != rest[0]))
                    continue;
                same = static_cast<std::size_t>(std::mismatch(part.begin(), part.end(), rest.begin(), rest.end()).first - part.begin());
                break;
            }
            if (child == kNone) {
                append(node, {.part = rest, .name = static_cast<std::uint32_t>(name)});
                return true;
            }
            if (same < nodes_[child].part.size()) {
                const auto made = static_cast<std::uint32_t>(nodes_.size());
                nodes_.push_back({.part = nodes_[child].part.first(same), .child = child, .last = child, .next = nodes_[child].next});
                nodes_[child].part = nodes_[child].part.subspan(same);
                nodes_[child].next = kNone;
                (before == kNone ? nodes_[node].child : nodes_[before].next) = made;
                if (nodes_[node].last == child)
                    nodes_[node].last = made;
                child = made;
            }
            node = child;
            rest = rest.subspan(same);
        }
    }
    void children_first(std::vector<std::uint32_t>& order) const
    {
        std::vector<std::uint32_t> above;  // whose children are being written
        for (std::uint32_t node = nodes_[0].child; node != kNone;) {
            if (nodes_[node].child != kNone) {
                above.push_back(node);
                node = nodes_[node].child;
                continue;
            }
            order.push_back(node);
            while (nodes_[node].next == kNone && !above.empty()) {
                node = above.back();
                above.pop_back();
                order.push_back(node);
            }
            node = nodes_[node].next;
        }
    }
    void on_the_way(std::vector<std::uint32_t>& order)
    {
        for (const Name& n : names_) {
            std::span<const std::uint8_t> rest = n.name;
            for (std::uint32_t node = 0;;) {
                if (!std::exchange(nodes_[node].seen, true))
                    order.push_back(node);
                std::uint32_t child = nodes_[node].child;
                while (child != kNone && !goes_on(rest, nodes_[child].part))
                    child = nodes_[child].next;
                if (child == kNone)
                    break;
                rest = rest.subspan(nodes_[child].part.size());
                node = child;
            }
        }
    }
    // What stands in a node for the name that ends there: the flags and the
    // address, or the number of the other library and the name there, which is
    // empty where it is the same.
    std::uint64_t meaning(const Node& n) const
    {
        if (n.name == kNoName)
            return 0;
        const Name& name = names_[n.name];
        return (name.flags & kOther) == 0 ? 1 + varint_size(name.address) : 2 + varint_size(name.library) + (spelled_ ? name.name.size() : 0);
    }
    // The bytes of a node, each place taking `place` of them if that is not 0.
    std::uint64_t size(const Node& n, std::uint64_t place = 0) const
    {
        const std::uint64_t name = meaning(n);
        std::uint64_t bytes = varint_size(name) + name + 1;
        for (std::uint32_t c = n.child; c != kNone; c = nodes_[c].next)
            bytes += nodes_[c].part.size() + 1 + (place != 0 ? place : varint_size(nodes_[c].at));
        return bytes;
    }
    void write(const Node& n, std::vector<std::uint8_t>& out) const
    {
        write_varint(out, meaning(n));
        if (n.name != kNoName) {
            const Name& name = names_[n.name];
            const bool other = (name.flags & kOther) != 0;
            out.push_back(name.flags);
            write_varint(out, other ? name.library : name.address);
            if (other && spelled_)
                out.insert(out.end(), name.name.begin(), name.name.end());
            if (other)
                out.push_back(0);
        }
        const std::size_t count = out.size();
        out.push_back(0);
        for (std::uint32_t c = n.child; c != kNone; c = nodes_[c].next) {
            ++out[count];
            out.insert(out.end(), nodes_[c].part.begin(), nodes_[c].part.end());
            out.push_back(0);
            write_varint(out, nodes_[c].at);
        }
    }

    std::span<const Name> names_;
    bool spelled_;
    std::vector<Node> nodes_;
};

// The names that the tree has, from the table of symbols; none with too much work.
inline std::optional<std::vector<NameTree::Name>> exported_names(std::span<const std::uint8_t> file, const Layout& layout, Work& work)
{
    const SymbolList& list = layout.lists[layout.tree->list];
    const Bytes b(file);
    // Of a section, a number of its own or a name of another library, seen
    // from outside; no note for a debugger.
    constexpr std::uint64_t kNotes = 0xE0, kHidden = 0x10, kKind = 0x0E, kOutside = 0x01, kOfSection = 0x0E, kNumber = 0x02, kOfOther = 0x0A, kUndefined = 0x00, kWeak = 0x80;
    std::vector<NameTree::Name> names, undefined;
    bool others = false;
    for (std::uint64_t i = 0; i < list.count; ++i) {
        const std::uint64_t at = list.at + i * list.step, type = b.le(at + 4, 1), kind = type & kKind, note = b.le(at + 6, 2);
        if ((type & (kNotes | kHidden | kOutside)) != kOutside || (kind != kOfSection && kind != kNumber && kind != kOfOther && kind != kUndefined))
            continue;
        NameTree::Name n{.name = name_at(list.names(file), list.place(file, i)), .flags = (note & kWeak) != 0 ? NameTree::kWeak : std::uint8_t{0}};
        if (!work.take(n.name.size() + 1))
            return std::nullopt;
        if (kind == kUndefined || kind == kOfOther) {
            // The symbol of the same name that is not defined says from which library.
            n.library = static_cast<std::uint8_t>(note >> 8);
            n.flags |= NameTree::kOther;
            others = others || kind == kOfOther;
            (kind == kUndefined ? undefined : names).push_back(n);
            continue;
        }
        const std::uint64_t address = b.le(at + 8, layout.wide ? 8 : 4) - layout.base, section = b.le(at + 5, 1);
        n.address = layout.wide ? address : address & 0xFFFFFFFFu;
        if (kind == kOfSection && section != 0 && section <= layout.thread_local_sections.size() && layout.thread_local_sections[static_cast<std::size_t>(section) - 1])
            n.flags |= NameTree::kThreadLocal;
        // The name of the program's own header is a number too, but goes without the flag.
        constexpr std::array<std::uint8_t, 5> kHeader{'_', '_', 'm', 'h', '_'};
        if (kind == kNumber && !(n.name.size() > kHeader.size() && std::equal(kHeader.begin(), kHeader.end(), n.name.begin())))
            n.flags |= NameTree::kNumber;
        names.push_back(n);
    }
    if (others) {
        const auto before = [](const NameTree::Name& x, const NameTree::Name& y) { return std::lexicographical_compare(x.name.begin(), x.name.end(), y.name.begin(), y.name.end()); };
        std::stable_sort(undefined.begin(), undefined.end(), before);
        for (NameTree::Name& n : names)
            if ((n.flags & NameTree::kOther) != 0)
                if (const auto found = std::lower_bound(undefined.begin(), undefined.end(), n, before); found != undefined.end() && !before(n, *found)) {
                    n.flags |= found->flags;
                    n.library = found->library;
                }
    }
    return names;
}

// Names of one address were sorted by a method that leaves them in an order
// that nothing foretells. For every such group the tree's place holds how many of the names
// that are left stand before the right one: a varint for each but the last.
// Calls `rank(names, i, end)` for it; false where that says so.
template <class Rank>
bool order_equals(std::vector<NameTree::Name>& names, Work& work, const Rank& rank)
{
    for (std::size_t i = 0; i < names.size();) {
        std::size_t end = i + 1;
        while (end < names.size() && names[end].address == names[i].address)
            ++end;
        for (; i + 1 < end; ++i) {
            const std::optional<std::uint64_t> r = rank(std::span<const NameTree::Name>(names), i, end);
            if (!r || *r >= end - i || !work.take(*r + 1))
                return false;
            const auto first = names.begin() + static_cast<std::ptrdiff_t>(i), chosen = first + static_cast<std::ptrdiff_t>(*r);
            std::rotate(first, chosen, chosen + 1);
        }
        i = end;
    }
    return true;
}

// Reads the varint at `at` of `t` and moves on.
inline std::optional<std::uint64_t> tree_number(std::span<const std::uint8_t> t, std::size_t& at)
{
    std::uint64_t v = 0;
    return read_varint(t, at, v) ? std::optional<std::uint64_t>{v} : std::nullopt;
}
// The end of the node at `at` of a tree, or none where there is no node.
// Calls `place(from, to)` for the bytes of the place of every child.
template <class Place>
std::optional<std::size_t> tree_node(std::span<const std::uint8_t> t, std::size_t at, Work& work, const Place& place)
{
    const std::optional<std::uint64_t> meaning = tree_number(t, at);
    if (!meaning || *meaning >= t.size() - at)
        return std::nullopt;
    at += static_cast<std::size_t>(*meaning);
    for (int children = t[at++]; children > 0; --children) {
        const std::size_t part = name_at(t, at).size();
        const std::size_t from = at + part + 1;
        if (!work.take(part + 1))
            return std::nullopt;
        at = from;
        if (at >= t.size() || !tree_number(t, at) || at - from > kLongestPlace)
            return std::nullopt;
        place(from, at);
    }
    return at;
}
// Where the node of `name` stands in a tree.
inline std::optional<std::uint64_t> node_of(std::span<const std::uint8_t> t, std::span<const std::uint8_t> name, Work& work)
{
    std::size_t node = 0;
    for (;;) {
        std::size_t at = node;
        const std::optional<std::uint64_t> meaning = tree_number(t, at);
        if (!meaning || *meaning >= t.size() - at || (name.empty() && *meaning != 0))
            return meaning && name.empty() && *meaning != 0 ? std::optional<std::uint64_t>{node} : std::nullopt;
        std::optional<std::size_t> next;
        std::size_t part = at + static_cast<std::size_t>(*meaning) + 1, letters = 0;
        if (!tree_node(t, node, work, [&](std::size_t from, std::size_t to) {
                const std::span<const std::uint8_t> letters_here = t.subspan(part, from - 1 - part);
                part = to;
                std::size_t place = from;
                if (!next && letters_here.size() <= name.size() && std::equal(letters_here.begin(), letters_here.end(), name.begin())) {
                    next = static_cast<std::size_t>(tree_number(t, place).value_or(0));
                    letters = letters_here.size();
                }
            }) ||
            !next || *next >= t.size() || !work.take(1))
            return std::nullopt;
        name = name.subspan(letters);
        node = *next;
    }
}

// The places of the children in a tree that stays, as differences from the
// expected ones, over the bytes that they take; and back. Every node stands
// behind its children, so these are the last ones before it that are nobody's
// yet; but the root stands first. Where a small tree was written over the
// start of this one, the nodes are read from the first place on from which
// they go on to the end. False where they never do. `good` counts the
// differences that are 0, `all` the places.
template <bool kTake>
bool turn_tree(std::span<std::uint8_t> t, Work& work, std::uint64_t& good, std::uint64_t& all)
{
    std::vector<std::size_t> open, nodes;  // the nodes that are nobody's yet; those of one reading
    const auto turn = [&](std::size_t from, std::size_t to, std::size_t expected) {
        const std::uint64_t mask = (std::uint64_t{1} << 7 * (to - from)) - 1;
        std::size_t at = from;
        const std::uint64_t now = tree_number(t, at).value_or(0), next = (kTake ? now - expected : now + expected) & mask;
        for (std::size_t k = from; k < to; ++k)
            t[k] = static_cast<std::uint8_t>((t[k] & 0x80) | (next >> 7 * (k - from) & 0x7F));
        good += (kTake ? next : now) == 0 ? 1 : 0;
    };
    const auto turn_node = [&](std::size_t node) {
        std::vector<std::pair<std::size_t, std::size_t>> places;
        if (!tree_node(t, node, work, [&](std::size_t from, std::size_t to) { places.emplace_back(from, to); }))
            return false;
        all += places.size();
        const std::size_t known = std::min(places.size(), open.size());
        for (std::size_t k = 0; k < known; ++k)
            turn(places[places.size() - known + k].first, places[places.size() - known + k].second, open[open.size() - known + k]);
        open.resize(open.size() - known);
        open.push_back(node);
        return true;
    };
    constexpr std::size_t kPadding = 8;
    std::size_t behind = 0;  // the root, with room for the longest places
    const std::optional<std::size_t> root = tree_node(t, 0, work, [&](std::size_t from, std::size_t to) { behind += kLongestPlace - (to - from); });
    if (!root)
        return false;
    behind += *root;
    const auto padding = [&](std::size_t at) { return t.size() - at < kPadding && std::all_of(t.begin() + static_cast<std::ptrdiff_t>(at), t.end(), [](std::uint8_t c) { return c == 0; }); };
    std::vector<bool> read(t.size());
    const auto to_the_end = [&](std::size_t at) {
        nodes.clear();
        while (at < t.size() && !padding(at)) {
            if (read[at])
                return false;
            read[at] = true;
            nodes.push_back(at);
            const std::optional<std::size_t> next = tree_node(t, at, work, [](std::size_t, std::size_t) {});
            if (!next)
                return false;
            at = *next;
        }
        return at <= t.size() && !nodes.empty();
    };
    const bool whole = to_the_end(behind);
    for (std::size_t from = *root; !whole && !to_the_end(from); ++from)
        if (from + 1 >= t.size() || !work.take(1))
            return false;
    for (const std::size_t node : nodes)
        if (!turn_node(node))
            return false;
    return !whole || turn_node(0);
}

// Makes the tree of the exported names again; false where it cannot be.
inline bool make_tree(std::span<std::uint8_t> file, const Layout& layout, TreeLayout way, bool spelled, Work& work)
{
    const Table& t = *layout.tree;
    const std::span<std::uint8_t> here = file.subspan(static_cast<std::size_t>(t.at), static_cast<std::size_t>(t.size));
    if (way == TreeLayout::kKept) {
        std::uint64_t good = 0, all = 0;
        return turn_tree<false>(here, work, good, all);
    }
    std::optional<std::vector<NameTree::Name>> names = exported_names(file, layout, work);
    // The end of every name takes 4 bytes or more.
    if (!names || names->size() > t.size / 4)
        return false;
    if (way == TreeLayout::kChildrenFirst)
        std::sort(names->begin(), names->end(), [](const auto& x, const auto& y) { return std::lexicographical_compare(x.name.begin(), x.name.end(), y.name.begin(), y.name.end()); });
    if (way == TreeLayout::kByAddress) {
        std::stable_sort(names->begin(), names->end(), [](const auto& x, const auto& y) { return x.address < y.address; });
        std::size_t at = 0;
        if (!order_equals(*names, work, [&](std::span<const NameTree::Name>, std::size_t, std::size_t) { return tree_number(here, at); }))
            return false;
    }
    NameTree tree(*names, spelled);
    if (way == TreeLayout::kBySorting ? !tree.add_by_sorting(work) : !tree.add(work))
        return false;
    const std::optional<std::vector<std::uint8_t>> bytes = tree.bytes(way, t.size);
    if (!bytes)
        return false;
    std::fill(std::copy(bytes->begin(), bytes->end(), here.begin()), here.end(), std::uint8_t{0});
    return true;
}
// Leaves the tree out where it follows from the symbols, or changes the
// places in it where these follow from its nodes, and says how in `t`.
inline void take_tree(std::span<std::uint8_t> file, const Layout& layout, NameTables& t)
{
    const std::span<std::uint8_t> here = file.subspan(static_cast<std::size_t>(layout.tree->at), static_cast<std::size_t>(layout.tree->size));
    const std::vector<std::uint8_t> original(here.begin(), here.end());
    std::vector<std::uint8_t> left(original.size());
    // Whether `left` comes back as the original.
    const auto good = [&](TreeLayout way, bool spelled) {
        std::copy(left.begin(), left.end(), here.begin());
        Work work(file.size());
        const bool same = make_tree(file, layout, way, spelled, work) && std::equal(original.begin(), original.end(), here.begin());
        const std::vector<std::uint8_t>& now = same ? left : original;
        std::copy(now.begin(), now.end(), here.begin());
        if (same) {
            t.tree = way;
            t.spelled = spelled;
        }
        return same;
    };
    Work work(file.size());
    const std::optional<std::vector<NameTree::Name>> in_order = exported_names(file, layout, work);
    const bool others = in_order && std::any_of(in_order->begin(), in_order->end(), [](const NameTree::Name& n) { return (n.flags & NameTree::kOther) != 0; });
    for (const TreeLayout way : {TreeLayout::kChildrenFirst, TreeLayout::kAsMade, TreeLayout::kBySorting, TreeLayout::kByAddress}) {
        if (!in_order)
            break;
        if (way == TreeLayout::kByAddress) {
            Work order(file.size());
            std::optional<std::vector<NameTree::Name>> names = in_order;
            std::stable_sort(names->begin(), names->end(), [](const auto& x, const auto& y) { return x.address < y.address; });
            // The nodes of the names of one address stand in the order that is looked for.
            std::vector<std::uint8_t> ranks;
            std::vector<std::uint64_t> nodes;
            std::size_t group = 0;
            const bool ordered = order_equals(*names, order, [&](std::span<const NameTree::Name> all, std::size_t i, std::size_t end) -> std::optional<std::uint64_t> {
                if (group != end) {
                    group = end;
                    nodes.clear();
                    for (std::size_t k = i; k < end; ++k) {
                        const std::optional<std::uint64_t> node = node_of(original, all[k].name, order);
                        if (!node)
                            return std::nullopt;
                        nodes.push_back(*node);
                    }
                }
                const auto rest = nodes.end() - static_cast<std::ptrdiff_t>(end - i), first = std::min_element(rest, nodes.end());
                if (!order.take(end - i))
                    return std::nullopt;
                const auto rank = static_cast<std::uint64_t>(first - rest);
                std::rotate(rest, first, first + 1);
                write_varint(ranks, rank);
                return rank;
            });
            if (!ordered || ranks.size() > left.size())
                continue;
            std::copy(ranks.begin(), ranks.end(), left.begin());
        }
        if (good(way, false) || (others && good(way, true)))
            return;
    }
    left = original;
    std::uint64_t right = 0, all = 0;
    constexpr std::uint64_t kLeast = 8;
    if (Work reading(file.size()); turn_tree<true>(left, reading, right, all) && right >= kLeast && right * 2 >= all)
        good(TreeLayout::kKept, false);
}

inline std::span<std::uint8_t> file_of(const NameTables& t, std::span<std::uint8_t> input) { return input.subspan(static_cast<std::size_t>(t.begin)); }

}  // namespace name_detail

// About the memory that putting the names of a program with that many symbols in order takes.
constexpr std::uint64_t name_memory(std::uint64_t symbols) { return symbols * 192; }

// Writes the places of the names in the programs of `tables`, which are
// differences from the expected ones, back; false where they do not fit the input.
inline bool restore_name_places(std::span<std::uint8_t> input, const std::vector<NameTables>& tables)
{
    using namespace name_detail;
    Work work(input.size());
    std::uint64_t good = 0;
    for (const NameTables& t : tables) {
        if (!t.places)
            continue;
        const std::span<std::uint8_t> file = file_of(t, input);
        for (const SymbolList& list : layout_of(file, work).lists)
            if (!turn_places<false>(file, list, work, good))
                return false;
    }
    return true;
}
// Writes them as differences where that makes most of them small, and keeps
// NameTables::places only there.
inline void take_name_places(std::span<std::uint8_t> input, std::vector<NameTables>& tables)
{
    using namespace name_detail;
    if (tables.empty())
        return;
    const std::vector<std::uint8_t> before(input.begin(), input.end());
    Work work(input.size());
    for (NameTables& t : tables) {
        const std::span<std::uint8_t> file = file_of(t, input);
        const std::vector<SymbolList> lists = layout_of(file, work).lists;
        std::uint64_t good = 0, all = 0;
        t.places = true;
        for (const SymbolList& list : lists) {
            t.places = t.places && turn_places<true>(file, list, work, good);
            all += list.count;
        }
        constexpr std::uint64_t kLeast = 8;
        t.places = t.places && good >= kLeast && good * 2 >= all;
        if (!t.places)
            for (const SymbolList& list : lists)
                std::copy_n(before.begin() + static_cast<std::ptrdiff_t>(t.begin + list.at), static_cast<std::ptrdiff_t>(list.count * list.step), list.field(file, 0));
    }
    std::vector<std::uint8_t> again(input.begin(), input.end());
    if (!restore_name_places(again, tables) || again != before) {
        std::copy(before.begin(), before.end(), input.begin());
        for (NameTables& t : tables)
            t.places = false;
    }
}

// Makes the tables that were left out of the programs of `tables` again; false
// where they do not fit the input.
inline bool restore_name_tables(std::span<std::uint8_t> input, const std::vector<NameTables>& tables)
{
    using namespace name_detail;
    Work work(input.size());
    for (const NameTables& t : tables) {
        if (!t.made())
            continue;
        const std::span<std::uint8_t> file = file_of(t, input);
        const Layout layout = layout_of(file, work);
        if ((t.gnu_hash && !(layout.gnu_hash && make_gnu_hash(file, layout, work))) || (t.hash != 0 && !(layout.hash && make_hash(file, layout, t.hash == 1, work))) ||
            (t.tree != TreeLayout::kNone && !(layout.tree && make_tree(file, layout, t.tree, t.spelled, work))))
            return false;
    }
    return true;
}
// Leaves the tables that follow from the names out of `programs`, which lie
// in `input`: zeros are in their place. One entry for each of the programs
// that have names, also where nothing is left out.
inline std::vector<NameTables> take_name_tables(std::span<std::uint8_t> input, const std::vector<ProgramFile>& programs)
{
    using namespace name_detail;
    std::vector<NameTables> found;
    if (std::none_of(programs.begin(), programs.end(), [](const ProgramFile& p) { return p.format != ProgramFormat::kEcoff; }))
        return found;
    const std::vector<std::uint8_t> before(input.begin(), input.end());
    for (const ProgramFile& p : programs) {
        NameTables t{.begin = p.range.begin};
        const std::span<std::uint8_t> file = file_of(t, input);
        Work reading(input.size());
        const Layout layout = layout_of(file, reading);
        if (layout.lists.empty())
            continue;
        for (const SymbolList& list : layout.lists)
            t.symbols += list.count;
        // Makes the table again, and leaves it out where that gives the same.
        const auto follows = [&](const Table& table, std::uint64_t head, const auto& make) {
            constexpr std::uint64_t kLeast = 16;
            if (table.size < head + kLeast)
                return false;
            const std::span<std::uint8_t> bytes = file.subspan(static_cast<std::size_t>(table.at), static_cast<std::size_t>(table.size));
            const std::vector<std::uint8_t> original(bytes.begin(), bytes.end());
            Work work(input.size());
            const bool same = make(work) && std::equal(original.begin(), original.end(), bytes.begin());
            std::copy(original.begin(), original.end(), bytes.begin());
            if (same)
                for (std::uint8_t& b : bytes.subspan(static_cast<std::size_t>(head)))
                    b = 0;
            return same;
        };
        if (layout.gnu_hash)
            t.gnu_hash = follows(*layout.gnu_hash, kGnuHead, [&](Work& work) { return make_gnu_hash(file, layout, work); });
        for (std::uint8_t way = 1; layout.hash && way <= 2 && t.hash == 0; ++way)
            if (follows(*layout.hash, kHashHead, [&](Work& work) { return make_hash(file, layout, way == 1, work); }))
                t.hash = way;
        if (layout.tree)
            take_tree(file, layout, t);
        found.push_back(t);
    }
    // One program's tables may lie among the names of another.
    std::vector<std::uint8_t> again(input.begin(), input.end());
    if (!restore_name_tables(again, found) || again != before) {
        std::copy(before.begin(), before.end(), input.begin());
        for (NameTables& t : found)
            t = {.begin = t.begin, .symbols = t.symbols};
    }
    return found;
}

}  // namespace flz::detail
