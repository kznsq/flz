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
// Where unpacking may take long, the sections of most kinds that hold tables
// (.dynstr, .dynsym, .got, .pdata, .xdata, .rdata, .data, .sdata, .rel.dyn and
// .msym) are coded instead by coders that know what each means and foresee it
// from the others (object_tables.hpp). They take a file's sections when its
// headers name each kind once, and give back the same bytes.
//
// The files are found by their headers, wherever they lie (program_files.hpp).
//
// Table, after a code region table whose one region, of kind kObjects, covers
// the whole input: a byte with the number of streams that unpacking may
// decode at once (1 to 4), plus 128 where there are streams of the coders of
// tables; for each stream, in the order of ObjectStream, a varint with its
// size and, unless that is zero or the stream is a coder's own code, one with
// the size of its packed stream; then the streams, packed, each with its own
// byte 0, but a coder's code as it is. Without the 128 only the first
// kPlainObjectStreams streams are there. None holds a region of kind
// kPrograms, kObjects, kVideo or kZip.
//
// The stream kLayout says which section comes when: eleven columns of a
// byte per section, in the order of the input: the kind (SectionKind); how it
// is kept (SectionForm); 1 for the first section of a file, else 0; the bytes
// between the section before (or the start) and this one, which are in the
// stream kAround, four columns, the lowest byte first; its size, four columns.
// The constants (.rconst) come first in the stream kNumbers where that is
// there. The stream kBegins has 4 bytes for every file with sections of the form
// kForeseen: how far its first section is from its start, the headers.
#pragma once

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <functional>
#include <future>
#include <optional>
#include <span>
#include <string_view>
#include <utility>
#include <vector>

#include "alpha_coding.hpp"
#include "alpha_sections.hpp"
#include "code_filter.hpp"
#include "instruction_coding.hpp"
#include "object_tables.hpp"
#include "program_files.hpp"

namespace flz::detail {

enum class SectionForm : std::uint8_t { kAsItIs, kChanged, kZeros, kForeseen };

namespace object_detail {

// The record at `address` of what a function does with the stack: a byte with
// its kind, whose lowest bit says that the function makes room there; where the
// return address lies, a bit for each floating-point register saved and one for
// each other, the room in 2 bytes, the number of the instruction that makes it,
// and how many the function starts with. No room where there is none such.
inline instruction_detail::AlphaFrame frame_at(std::span<const std::uint8_t> input, const std::vector<ObjectSection>& sections, std::uint64_t address)
{
    constexpr std::uint64_t kRecordBytes = 8;
    for (const ObjectSection& s : sections)
        if (const std::uint64_t at = address - s.address; address != 0 && s.kind != SectionKind::kCode && at < s.size && s.size - at >= kRecordBytes)
            if (const std::uint8_t* const r = input.data() + s.offset + at; (r[0] & 1) != 0)
                return {static_cast<std::uint16_t>(r[4] | r[5] << 8), r[1], r[3], r[2], r[6], r[7]};
    return {};
}

}  // namespace object_detail

// A section of Alpha code and where it lies in the input.
struct AlphaCode {
    std::uint64_t offset = 0, size = 0;
    instruction_detail::AlphaSection section;

    // The bytes that what the tables say of it takes, also while it is sorted.
    std::uint64_t memory() const
    {
        return section.entries.size() * sizeof(section.entries[0]) + section.signatures.size() * sizeof(section.signatures[0]) +
               section.starts.size() * (sizeof(section.starts[0]) + sizeof(section.frames[0]) + sizeof(section.functions[0]) + sizeof(std::pair<std::uint32_t, std::uint32_t>));
    }
};

// The code sections of the ECOFF files `files` of `input`, with what their
// tables say of them; the code itself is not read. `light`: for the light
// version of the model, which takes the table of addresses for one part, the
// last that the dynamic section names.
inline std::vector<AlphaCode> find_alpha_code(std::span<const std::uint8_t> input, const std::vector<FileRange>& files, bool light)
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
        c.section.signatures.emplace_back();
        for (const ObjectSection& s : sections)
            if (s.kind == SectionKind::kReadOnly || s.kind == SectionKind::kConstants || s.kind == SectionKind::kData || s.kind == SectionKind::kSmallData)
                c.section.data.push_back({s.address, bytes(&s)});
        // The table of addresses may have several parts. For each, the dynamic
        // section says at which entry the symbols begin and which symbol is
        // the first; the entries after it belong to the next ones, in order.
        // An entry before all of them belongs to the first symbol with its value.
        const ObjectSection* const table = section(SectionKind::kAddresses);
        const std::span<const std::uint8_t> entries = bytes(table), symbols = bytes(section(SectionKind::kSymbols)), strings = bytes(section(SectionKind::kStrings)),
                                            dynamic = bytes(section(SectionKind::kDynamic));
        const std::size_t count = symbols.size() / kSymbolBytes;
        const auto name_of = [&](std::size_t symbol) { return name_at(strings, load32(&symbols[symbol * kSymbolBytes])); };
        const auto value_of = [&](std::size_t symbol) { return load64(&symbols[symbol * kSymbolBytes + 8]); };
        if (table != nullptr) {
            c.section.table = entries;
            c.section.table_displacement = table->address - pointer;
            constexpr std::uint64_t kLocalEntries = 0x7000000a, kFirstGlobal = 0x70000013;
            std::vector<std::pair<std::uint64_t, std::uint64_t>> parts;  // the entry where symbols begin, and the first symbol
            std::uint64_t locals = 0;
            for (std::size_t at = 0; at + 16 <= dynamic.size() && !light; at += 16) {
                const std::uint64_t tag = load64(&dynamic[at]) & 0xFFFFFFFFu, value = load64(&dynamic[at + 8]) & 0xFFFFFFFFu;
                if (tag == kLocalEntries)
                    locals = value;
                else if (tag == kFirstGlobal)
                    parts.emplace_back(locals, value);
            }
            if (light) {
                std::uint64_t first = 0;
                for (std::size_t at = 0; at + 16 <= dynamic.size(); at += 16)
                    if (const std::uint64_t tag = load64(&dynamic[at]); tag == kLocalEntries)
                        locals = load64(&dynamic[at + 8]);
                    else if (tag == kFirstGlobal)
                        first = load64(&dynamic[at + 8]) & 0xFFFFFFFFu;
                parts.emplace_back(locals, first);
            }
            std::sort(parts.begin(), parts.end());
            std::size_t next_part = 0;
            std::vector<std::pair<std::uint64_t, std::uint32_t>> by_value;  // the symbols
            for (std::size_t i = 0; i < count; ++i)
                if (const std::uint64_t v = value_of(i))
                    by_value.emplace_back(v, static_cast<std::uint32_t>(i));
            std::sort(by_value.begin(), by_value.end());
            for (std::uint64_t i = 0; i < entries.size() / 8; ++i) {
                while (next_part < parts.size() && parts[next_part].first <= i)
                    ++next_part;
                const std::uint64_t distance = table->address + 8 * i - pointer;
                if (distance + 0x8000 > 0xffff)
                    continue;
                const std::uint64_t address = load64(&entries[static_cast<std::size_t>(i) * 8]);
                std::string_view name;
                const std::uint64_t symbol = next_part != 0 ? parts[next_part - 1].second + (i - parts[next_part - 1].first) : count;
                if (symbol < count)
                    name = name_of(static_cast<std::size_t>(symbol));
                else if (const auto s = std::lower_bound(by_value.begin(), by_value.end(), std::pair{address, std::uint32_t{0}}); s != by_value.end() && s->first == address)
                    name = name_of(s->second);
                const auto leads_to = static_cast<std::uint32_t>(
                    std::find_if(sections.begin(), sections.end(), [&](const ObjectSection& x) { return address - x.address < x.size; }) - sections.begin());
                c.section.add_entry(static_cast<std::uint32_t>(distance & 0xffff), name, leads_to);
            }
        }
        // The procedures' starts, as distances from their table, and what they
        // do with the stack, in records as far from where the table names them.
        const ObjectSection* const procedures = section(SectionKind::kProcedures);
        const std::span<const std::uint8_t> records = bytes(procedures);
        const auto away = [&](std::size_t at) { return static_cast<std::uint64_t>(std::int64_t{static_cast<std::int32_t>(load32(&records[at]))}); };
        std::vector<std::pair<std::uint32_t, std::uint32_t>> found_starts;  // and the number of the procedure
        for (std::size_t at = 0; at + kProcedureBytes <= records.size(); at += kProcedureBytes)
            if (const std::uint64_t start = away(at) + procedures->address - code->address; start < code->size)
                found_starts.emplace_back(static_cast<std::uint32_t>(start / 4), static_cast<std::uint32_t>(at / kProcedureBytes));
        std::sort(found_starts.begin(), found_starts.end());
        for (const auto& [start, number] : found_starts) {
            if (!c.section.starts.empty() && c.section.starts.back() == start)
                continue;
            const std::size_t at = std::size_t{number} * kProcedureBytes + 4;
            const std::uint64_t record = away(at) & ~std::uint64_t{3};
            c.section.starts.push_back(start);
            c.section.frames.push_back(record != 0 ? frame_at(input, sections, procedures->address + at + record) : instruction_detail::AlphaFrame{});
        }
        // The first symbol at the start of a function names it.
        const std::vector<std::uint32_t>& starts = c.section.starts;
        c.section.functions.assign(starts.size(), 0);
        for (std::size_t i = 0; i < count; ++i)
            if (const std::uint64_t at = value_of(i) - code->address; at < code->size && at % 4 == 0)
                if (const auto start = std::lower_bound(starts.begin(), starts.end(), static_cast<std::uint32_t>(at / 4)); start != starts.end() && *start == at / 4)
                    if (std::uint32_t& signature = c.section.functions[static_cast<std::size_t>(start - starts.begin())]; signature == 0)
                        signature = c.section.add_signature(name_of(i));
        found.push_back(std::move(c));
    }
    return found;
}

inline constexpr std::uint8_t kMaxObjectThreads = 4, kTableStreams = 128;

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
static_assert(stream_of(SectionKind::kCode) == static_cast<std::size_t>(ObjectStream::kCode) &&
              stream_of(SectionKind::kHash) == static_cast<std::size_t>(ObjectStream::kHash));

namespace object_detail {

inline constexpr std::size_t kLayoutBytes = 11;

// The streams in the order they are coded in: those that take longest first.
inline constexpr std::array<std::size_t, kPackedObjectStreams> kStreamOrder{0, 17, 2, 4, 10, 11, 12, 13, 3, 7, 9, 8, 5, 14, 16, 1, 6, 18, 15};

struct LayoutEntry {
    SectionKind kind = SectionKind::kData;
    SectionForm form = SectionForm::kAsItIs;
    bool first = false;  // of its file
    std::uint32_t gap = 0, size = 0;

    // The bytes it takes in its stream.
    std::uint64_t kept() const
    {
        if (form == SectionForm::kZeros || form == SectionForm::kForeseen)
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
        // No more of them than there is room for: many tables may follow the same symbols.
        const std::vector<std::uint32_t> names = name_hashes(symbols.first(std::min(symbols.size(), out.size() / 8 * kSymbolBytes)), strings);
        for (std::size_t i = 0; i < out.size() / 8; ++i) {
            store32(&out[i * 8], i < names.size() ? names[i] : 0);
            store32(&out[i * 8 + 4], load32(&kept[i * 4]));
        }
        return true;
    }
    case SectionKind::kSymbols:
        bytes = change_symbols(kept, strings, false);
        break;
    case SectionKind::kRelocations:
        bytes = change_relocations(kept, false);
        break;
    case SectionKind::kProcedures:
        bytes = change_procedures(kept, false);
        break;
    default:
        return false;
    }
    if (bytes.size() != out.size())
        return false;
    std::copy(bytes.begin(), bytes.end(), out.begin());
    return true;
}

}  // namespace object_detail

// What the tables of all files hold, for what their coders take.
struct TableSizes {
    std::uint64_t names = 0;        // bytes of .dynstr
    std::uint64_t functions = 0;    // entries of .pdata
    std::uint64_t symbols = 0;      // bytes of .dynsym and .got
    std::uint64_t words = 0;        // bytes of .rdata, .data and .sdata
    std::uint64_t relocations = 0;  // entries of .rel.dyn
};
// The bytes that the coder of the names takes while it unpacks them, and the
// largest of the others: its model, and what it keeps of all programs.
constexpr std::uint64_t table_name_memory(const TableSizes& s) { return alpha_name_detail::NameCoder<true>::memory(s.names); }
constexpr std::uint64_t table_memory(const TableSizes& s)
{
    return std::max({alpha_unwind_detail::UnwindCoder<true>::bytes(s.functions), alpha_symbol_detail::SymbolCoder<true>::memory() + s.symbols * 8,
                     alpha_word_detail::Words::memory() + s.words * 8, alpha_relocation_detail::RelocationCoder::memory() + s.relocations * 64});
}
// Which of them are to be coded by the coders of tables: the names, and all others.
struct TableChoice {
    bool names = false, others = false;
};

namespace object_detail {

using object_table_detail::TableCoders;
using object_table_detail::TableFile;

// The kinds of sections that the coders of tables take.
inline constexpr std::array<SectionKind, 10> kTableKinds{SectionKind::kStrings,    SectionKind::kSymbols,  SectionKind::kRelocations, SectionKind::kSecondSymbols,
                                                         SectionKind::kProcedures, SectionKind::kUnwind,   SectionKind::kAddresses,   SectionKind::kReadOnly,
                                                         SectionKind::kData,       SectionKind::kSmallData};
constexpr bool has_coder(SectionKind k) { return std::find(kTableKinds.begin(), kTableKinds.end(), k) != kTableKinds.end(); }

// The program whose headers `headers` starts with, when they name the
// `sections` of the file, each kind once and with its size.
template <class Section> std::optional<AlphaProgram> program_of(std::span<const std::uint8_t> headers, const std::vector<Section>& sections)
{
    std::optional<AlphaProgram> p = read_alpha_headers(headers);
    std::array<bool, kSectionNames.size()> seen{};
    for (const Section& s : sections)
        if (p && (std::exchange(seen[static_cast<std::size_t>(s.kind)], true) || p->find(s.kind).size != s.size))
            p.reset();
    return p;
}
// Whether the sections of a file that are to be coded are enough for their coders.
template <bool kDecode> bool can_be_coded(const TableFile<kDecode>& f)
{
    return (f.has(SectionKind::kSymbols) || !f.has(SectionKind::kAddresses)) && (f.has(SectionKind::kProcedures) || !f.has(SectionKind::kUnwind)) &&
           alpha_symbol_detail::SymbolCoder<kDecode>::fits(f.program, f[SectionKind::kSymbols].size(), f[SectionKind::kAddresses].size());
}

// An ECOFF file of an input that is to be packed.
struct SplitFile {
    FileRange range;
    std::vector<ObjectSection> sections;
    TableFile<false> tables;  // its sections that the coders of tables take
    bool coded = false;       // whether there are any
};

// Has the coders of tables code what they can take of `files` as far as
// `choose` allows; leaves `tables` of the files as it was coded.
inline void code_tables(std::span<const std::uint8_t> input, std::vector<SplitFile>& files, const std::function<TableChoice(const TableSizes&)>& choose,
                        ObjectStreams& streams)
{
    std::vector<std::size_t> taken;  // the files that a coder may take, and what their headers and all their sections say
    std::vector<AlphaProgram> programs;
    TableSizes sizes;
    for (std::size_t i = 0; i < files.size(); ++i) {
        SplitFile& f = files[i];
        if (f.sections.empty())
            continue;
        std::optional<AlphaProgram> p =
            program_of(input.subspan(static_cast<std::size_t>(f.range.begin), static_cast<std::size_t>(f.sections[0].offset - f.range.begin)), f.sections);
        if (!p)
            continue;
        f.tables.program = *p;
        for (const ObjectSection& s : f.sections) {
            const std::size_t k = static_cast<std::size_t>(s.kind);
            const auto b = input.subspan(static_cast<std::size_t>(s.offset), static_cast<std::size_t>(s.size));
            p->bytes[k] = b;
            if (has_coder(s.kind) && std::any_of(b.begin(), b.end(), [](std::uint8_t v) { return v != 0; }))
                f.tables.coded[k] = b;
            else
                f.tables.program.bytes[k] = b;
        }
        const auto size = [&](SectionKind k) { return std::uint64_t{f.tables[k].size()}; };
        sizes.names += size(SectionKind::kStrings);
        sizes.functions += size(SectionKind::kProcedures) / kProcedureBytes;
        sizes.symbols += size(SectionKind::kSymbols) + size(SectionKind::kAddresses);
        sizes.words += size(SectionKind::kReadOnly) + size(SectionKind::kData) + size(SectionKind::kSmallData);
        sizes.relocations += size(SectionKind::kRelocations) / kRelocationBytes;
        taken.push_back(i);
        programs.push_back(std::move(*p));
    }
    const TableChoice choice = taken.empty() ? TableChoice{} : choose(sizes);
    // A section that is kept in another way is known from the start.
    const auto leave = [&](std::size_t n, SectionKind k) {
        TableFile<false>& f = files[taken[n]].tables;
        if (f.has(k))
            f.program.bytes[static_cast<std::size_t>(k)] = f[k];
        f.coded[static_cast<std::size_t>(k)] = {};
    };
    for (std::size_t n = 0; n < taken.size(); ++n) {
        const TableFile<false>& f = files[taken[n]].tables;
        for (const SectionKind k : kTableKinds)
            if (!(k == SectionKind::kStrings ? choice.names : choice.others))
                leave(n, k);
        if (!f.has(SectionKind::kProcedures))
            leave(n, SectionKind::kUnwind);
        if (!f.has(SectionKind::kSymbols) || !can_be_coded(f)) {
            leave(n, SectionKind::kSymbols);
            leave(n, SectionKind::kAddresses);
        }
        if (f.has(SectionKind::kSecondSymbols)) {
            std::vector<std::uint8_t> made(f[SectionKind::kSecondSymbols].size());
            const AlphaProgram& p = programs[n];
            if (!alpha_symbol_detail::write_name_table(p[SectionKind::kSymbols], p[SectionKind::kStrings], p[SectionKind::kRelocations], made) ||
                !std::equal(made.begin(), made.end(), f[SectionKind::kSecondSymbols].begin()))
                leave(n, SectionKind::kSecondSymbols);
        }
    }
    // The orders of the relocations take long to find, each table by itself.
    std::vector<object_table_detail::TableOrder> orders(taken.size());
    std::vector<std::uint8_t> found(taken.size(), 0);
    std::atomic<std::size_t> next{0};
    const auto find_orders = [&] {
        for (std::size_t n; (n = next++) < taken.size();)
            if (const auto table = files[taken[n]].tables[SectionKind::kRelocations]; !table.empty())
                found[n] = orders[n].find(programs[n], table);
    };
    {
        std::vector<std::future<void>> others;
        for (std::size_t t = 1; t < kMaxObjectThreads && choice.others; ++t)
            others.push_back(std::async(std::launch::async, find_orders));
        find_orders();
        for (std::future<void>& f : others)
            f.get();
    }
    std::vector<std::uint8_t>& order = streams[static_cast<std::size_t>(ObjectStream::kOrder)];
    relocation_order_detail::Bytes places, fixes;
    std::vector<std::uint8_t> runs;
    for (std::size_t n = 0; n < taken.size(); ++n)
        if (found[n] == 0) {
            leave(n, SectionKind::kRelocations);
        } else {
            runs.insert(runs.end(), orders[n].runs.begin(), orders[n].runs.end());
            places.insert(places.end(), orders[n].places.begin(), orders[n].places.end());
            fixes.insert(fixes.end(), orders[n].fixes.begin(), orders[n].fixes.end());
        }
    if (std::any_of(found.begin(), found.end(), [](std::uint8_t v) { return v != 0; })) {
        write_varint(order, runs.size());
        write_varint(order, places.size());
        for (const auto* const part : {&runs, &places, &fixes})
            order.insert(order.end(), part->begin(), part->end());
    }

    std::vector<TableFile<false>> tables;
    std::vector<std::size_t> of_file;
    for (const std::size_t i : taken)
        if (const TableFile<false>& f = files[i].tables; std::any_of(f.coded.begin(), f.coded.end(), [](const auto& b) { return !b.empty(); })) {
            tables.push_back(f);
            of_file.push_back(i);
        }
    // What unpacking starts from: the names, which their coder codes byte by byte, need no check.
    std::vector<TableFile<true>> back;
    std::vector<std::vector<std::uint8_t>> made;
    for (const TableFile<false>& f : tables) {
        TableFile<true>& b = back.emplace_back();
        b.program = f.program;
        if (f.has(SectionKind::kStrings))
            b.program.bytes[static_cast<std::size_t>(SectionKind::kStrings)] = f[SectionKind::kStrings];
        for (const SectionKind k : kTableKinds)
            if (f.has(k) && k != SectionKind::kStrings)
                b.coded[static_cast<std::size_t>(k)] = made.emplace_back(f[k].size());
    }
    TableCoders<false> coders(tables, streams);
    std::future<void> names = std::async(std::launch::async, [&] { coders.names(); });
    bool good = coders.unwind();
    names.get();
    good = good && coders.others();
    if (good) {
        TableCoders<true> check(back, streams);
        good = check.unwind() && check.others();
        for (std::size_t n = 0; n < tables.size() && good; ++n)
            for (const SectionKind k : kTableKinds)
                good = good && (!back[n].has(k) || std::equal(back[n][k].begin(), back[n][k].end(), tables[n][k].begin()));
    }
    // Never more than the sections themselves, which the bounds of the format rely on.
    std::uint64_t all = 0, before = 0;
    for (const std::vector<std::uint8_t>& s : streams)
        all += s.size();
    for (const TableFile<false>& f : tables)
        for (const auto& b : f.coded)
            before += b.size();
    good = good && all <= before;
    if (!good) {
        streams = {};
        return;
    }
    for (const std::size_t i : of_file) {
        files[i].coded = true;
        for (int b = 0; b < 4; ++b)
            streams[static_cast<std::size_t>(ObjectStream::kBegins)].push_back(
                static_cast<std::uint8_t>((files[i].sections[0].offset - files[i].range.begin) >> (8 * b)));
    }
}

}  // namespace object_detail

// The streams of `input`; nothing when it holds no ECOFF file. `choose` says
// which tables their own coders may code; without it, none.
inline std::optional<ObjectStreams> split_objects(std::span<const std::uint8_t> input, const std::vector<ProgramFile>& programs,
                                                  const std::function<TableChoice(const TableSizes&)>& choose = {})
{
    using namespace object_detail;
    ObjectStreams streams;
    std::vector<SplitFile> files;
    for (const ProgramFile& f : programs)
        if (f.format == ProgramFormat::kEcoff) {
            std::uint64_t pointer = 0;
            files.push_back({f.range, object_sections(input, f.range, pointer), {}, false});
        }
    if (choose)
        code_tables(input, files, choose, streams);
    std::vector<std::uint8_t> layout;
    std::uint64_t end = 0;
    const auto add = [&](std::size_t stream, std::span<const std::uint8_t> bytes) { streams[stream].insert(streams[stream].end(), bytes.begin(), bytes.end()); };
    for (const SplitFile& f : files) {
        const auto bytes = [&](const ObjectSection& s) { return input.subspan(static_cast<std::size_t>(s.offset), static_cast<std::size_t>(s.size)); };
        const auto first_of = [&](SectionKind k) {
            const auto s = std::find_if(f.sections.begin(), f.sections.end(), [&](const ObjectSection& x) { return x.kind == k; });
            return s != f.sections.end() ? bytes(*s) : std::span<const std::uint8_t>{};
        };
        const std::span<const std::uint8_t> strings = first_of(SectionKind::kStrings), symbols = first_of(SectionKind::kSymbols);
        bool first = true;
        for (const ObjectSection& s : f.sections) {
            if (s.offset - end > 0xFFFFFFFFu)
                return std::nullopt;
            const std::span<const std::uint8_t> b = bytes(s);
            LayoutEntry e{s.kind, SectionForm::kAsItIs, first, static_cast<std::uint32_t>(s.offset - end), static_cast<std::uint32_t>(s.size)};
            std::vector<std::uint8_t> other;
            if (std::all_of(b.begin(), b.end(), [](std::uint8_t v) { return v == 0; })) {
                e.form = SectionForm::kZeros;
            } else if (f.coded && f.tables.has(s.kind)) {
                e.form = SectionForm::kForeseen;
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
                case SectionKind::kSymbols:
                    other = change_symbols(b, strings, true);
                    break;
                case SectionKind::kRelocations:
                    if (b.size() % kRelocationBytes == 0)
                        other = change_relocations(b, true);
                    break;
                case SectionKind::kProcedures:
                    other = change_procedures(b, true);
                    break;
                default:
                    break;
                }
                if (!other.empty()) {
                    e.form = SectionForm::kChanged;
                    std::vector<std::uint8_t> back(b.size());
                    if (!unchange(e, other, symbols, strings, back) || !std::equal(back.begin(), back.end(), b.begin()))
                        e.form = SectionForm::kAsItIs;
                }
            }
            add(static_cast<std::size_t>(ObjectStream::kAround), input.subspan(static_cast<std::size_t>(end), e.gap));
            if (e.form == SectionForm::kChanged)
                add(stream_of(s.kind), other);
            else if (e.form == SectionForm::kAsItIs)
                add(stream_of(s.kind), b);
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
    if (auto& numbers = streams[static_cast<std::size_t>(ObjectStream::kNumbers)]; !numbers.empty()) {
        auto& constants = streams[static_cast<std::size_t>(ObjectStream::kConstants)];
        numbers.insert(numbers.begin(), constants.begin(), constants.end());
        constants.clear();
    }
    streams[static_cast<std::size_t>(ObjectStream::kLayout)] = columns(layout, kLayoutBytes, true);
    return streams;
}

// Puts the streams together again into `output`, on up to two threads where
// `threads` says more than one; false when they do not fit.
inline bool join_objects(const ObjectStreams& streams, std::span<std::uint8_t> output, std::size_t threads = 1)
{
    using namespace object_detail;
    const std::vector<std::uint8_t>& packed_layout = streams[static_cast<std::size_t>(ObjectStream::kLayout)];
    if (packed_layout.size() % kLayoutBytes != 0)
        return false;
    const std::vector<std::uint8_t> layout = columns(packed_layout, kLayoutBytes, false);
    std::array<std::size_t, kObjectStreams> used{};
    // Beside numbers, the constants are at the start of their stream.
    const std::size_t constants_in =
        static_cast<std::size_t>(streams[static_cast<std::size_t>(ObjectStream::kNumbers)].empty() ? ObjectStream::kConstants : ObjectStream::kNumbers);
    // The next `n` bytes of a stream; nothing when it has fewer.
    const auto take = [&](std::size_t stream, std::uint64_t n, std::span<const std::uint8_t>& bytes) {
        if (stream == static_cast<std::size_t>(ObjectStream::kConstants))
            stream = constants_in;
        if (n > streams[stream].size() - used[stream])
            return false;
        bytes = std::span(streams[stream]).subspan(used[stream], static_cast<std::size_t>(n));
        used[stream] += static_cast<std::size_t>(n);
        return true;
    };
    struct Section {
        SectionKind kind = SectionKind::kData;
        std::uint64_t size = 0;
        LayoutEntry entry;
        std::span<const std::uint8_t> kept;
        std::span<std::uint8_t> to;
    };
    struct File {
        std::size_t first = 0;  // where its first section is
        std::vector<Section> sections;
    };
    std::vector<File> files;
    std::vector<TableFile<true>> tables;
    std::size_t at = 0;
    std::span<const std::uint8_t> around;
    for (std::size_t i = 0; i < layout.size(); i += kLayoutBytes) {
        const std::uint8_t* const p = &layout[i];
        if (p[0] >= kSectionNames.size() || p[1] > static_cast<std::uint8_t>(SectionForm::kForeseen) || p[2] > 1)
            return false;
        const LayoutEntry e{static_cast<SectionKind>(p[0]), static_cast<SectionForm>(p[1]), p[2] != 0, load32(p + 3), load32(p + 7)};
        Section s{e.kind, e.size, e, {}, {}};
        if (e.gap > output.size() - at || e.size > output.size() - at - e.gap || e.size == 0 || !take(static_cast<std::size_t>(ObjectStream::kAround), e.gap, around) ||
            !take(stream_of(e.kind), e.kept(), s.kept))
            return false;
        std::copy(around.begin(), around.end(), output.begin() + static_cast<std::ptrdiff_t>(at));
        s.to = output.subspan(at + e.gap, e.size);
        at += std::size_t{e.gap} + e.size;
        if (e.form == SectionForm::kZeros)
            std::fill(s.to.begin(), s.to.end(), std::uint8_t{0});
        else if (e.form == SectionForm::kAsItIs)
            std::copy(s.kept.begin(), s.kept.end(), s.to.begin());
        if (e.first || files.empty())
            files.push_back({at - e.size, {}});
        files.back().sections.push_back(s);
    }
    if (!take(static_cast<std::size_t>(ObjectStream::kAround), output.size() - at, around))
        return false;
    std::copy(around.begin(), around.end(), output.begin() + static_cast<std::ptrdiff_t>(at));
    for (const File& f : files) {
        const auto foreseen = [](const Section& s) { return s.entry.form == SectionForm::kForeseen; };
        if (std::none_of(f.sections.begin(), f.sections.end(), foreseen))
            continue;
        std::span<const std::uint8_t> begin;
        if (!take(static_cast<std::size_t>(ObjectStream::kBegins), 4, begin) || load32(begin.data()) > f.sections[0].entry.gap)
            return false;
        std::optional<AlphaProgram> p = program_of(output.subspan(f.first - load32(begin.data()), load32(begin.data())), f.sections);
        if (!p)
            return false;
        TableFile<true>& t = tables.emplace_back();
        t.program = std::move(*p);
        for (const Section& s : f.sections)
            if (!foreseen(s))
                t.program.bytes[static_cast<std::size_t>(s.kind)] = s.to;
            else if (has_coder(s.kind))
                t.coded[static_cast<std::size_t>(s.kind)] = s.to;
            else
                return false;
        if (!can_be_coded(t))
            return false;
    }
    TableCoders<true> coders(tables, streams, used[static_cast<std::size_t>(ObjectStream::kNumbers)]);
    std::future<void> names = std::async(threads > 1 ? std::launch::async : std::launch::deferred, [&] { coders.names(); });
    const bool good = coders.unwind();
    names.get();
    // The sections in another form that follow from others are written once
    // those are: the symbols after the names, and at last the tables that
    // follow from both.
    const auto write_changed = [&](bool last) {
        for (const File& f : files) {
            const auto first_of = [&](SectionKind k) {
                const auto s = std::find_if(f.sections.begin(), f.sections.end(), [&](const Section& x) { return x.kind == k; });
                return s != f.sections.end() ? std::span<const std::uint8_t>(s->to) : std::span<const std::uint8_t>{};
            };
            for (const Section& s : f.sections)
                if (s.entry.form == SectionForm::kChanged && last == (s.kind == SectionKind::kHash || s.kind == SectionKind::kSecondSymbols) &&
                    !unchange(s.entry, s.kept, first_of(SectionKind::kSymbols), first_of(SectionKind::kStrings), s.to))
                    return false;
        }
        return true;
    };
    if (!good || !write_changed(false) || !coders.others() || !write_changed(true))
        return false;
    for (std::size_t k = 0; k < kPlainObjectStreams; ++k)
        if (k != static_cast<std::size_t>(ObjectStream::kLayout) && used[k] != streams[k].size())
            return false;
    return used[static_cast<std::size_t>(ObjectStream::kBegins)] == streams[static_cast<std::size_t>(ObjectStream::kBegins)].size();
}

}  // namespace flz::detail
