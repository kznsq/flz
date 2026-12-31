// The tables of ECOFF programs for Alpha processors, coded by what the
// programs' other tables say of them. object_coding.hpp says which sections of
// a file are coded so; the streams here hold them for all files of an input.
//
// Every coder learns from all programs and reads no more of a program than
// what is unpacked by then. So the tables come in this order, each for all
// programs before the next one:
//   1. the names of the symbols, .dynstr (alpha_names.hpp), which need nothing;
//   2. the functions and what they do with the stack, .pdata and .xdata
//      (alpha_unwind.hpp), which need the headers only;
//   3. the symbols and the table of addresses, .dynsym and .got
//      (alpha_symbols.hpp), a library before the programs that need it;
//   4. the words of .rdata, .data and .sdata (alpha_words.hpp);
//   5. the relocations, .rel.dyn: which words they name (alpha_relocations.hpp)
//      and in which order (alpha_relocation_order.hpp);
//   6. .msym, which follows from the names, the symbols and the relocations.
//
// The stream of the order: varints with the sizes of its first two parts, then
// the three parts of OrderStreams. The stream of the numbers begins with the
// constants of the files (.rconst), as the tables of either follow from those
// of the other.
#pragma once

#include <algorithm>
#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <future>
#include <memory>
#include <optional>
#include <span>
#include <type_traits>
#include <utility>
#include <vector>

#include "alpha_names.hpp"
#include "alpha_relocation_order.hpp"
#include "alpha_relocations.hpp"
#include "alpha_sections.hpp"
#include "alpha_symbols.hpp"
#include "alpha_unwind.hpp"
#include "alpha_words.hpp"
#include "code_filter.hpp"

namespace flz::detail {

// The streams that sections are sorted into (object_coding.hpp), by what is in
// them; several small kinds share one. Those from kBegins on belong to the
// tables that are coded here, and an input may do without them; those from
// kNameCode on are the code of a coder and are not packed again.
enum class ObjectStream : std::uint8_t {
    kAround,
    kLayout,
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
    kSmall,
    kBegins,
    kPlainWords,
    kNumbers,
    kOrder,
    kNameCode,
    kUnwindCode,
    kSymbolCode,
    kWordCode,
    kRelocationCode
};
inline constexpr std::size_t kPlainObjectStreams = static_cast<std::size_t>(ObjectStream::kBegins),
                             kPackedObjectStreams = static_cast<std::size_t>(ObjectStream::kNameCode),
                             kObjectStreams = static_cast<std::size_t>(ObjectStream::kRelocationCode) + 1;
using ObjectStreams = std::array<std::vector<std::uint8_t>, kObjectStreams>;

namespace object_table_detail {

// A program whose tables are coded: what is known of it, and its sections that
// are coded here; those kept in another way are known from the start.
template <bool kDecode> struct TableFile {
    using Byte = std::conditional_t<kDecode, std::uint8_t, const std::uint8_t>;

    AlphaProgram program;
    std::array<std::span<Byte>, kSectionNames.size()> coded;  // by SectionKind; empty: not here

    std::span<Byte> operator[](SectionKind k) const { return coded[static_cast<std::size_t>(k)]; }
    bool has(SectionKind k) const { return !(*this)[k].empty(); }
    // Every section of these kinds is unpacked by now.
    void tell(std::initializer_list<SectionKind> kinds)
    {
        for (const SectionKind k : kinds)
            if (has(k))
                program.bytes[static_cast<std::size_t>(k)] = (*this)[k];
    }
};

using Relocated = alpha_relocation_detail::Table;

// The words of a relocation table for the coder of its order.
inline std::vector<relocation_order_detail::Word> order_words(const AlphaProgram& p, std::span<const alpha_relocation_detail::Word> words)
{
    using namespace relocation_order_detail;
    std::vector<Word> out;
    out.reserve(words.size());
    for (const alpha_relocation_detail::Word& r : words) {
        Word w;
        w.place = r.address;
        w.symbol = r.symbol;
        for (std::size_t k = 0; k < p.sections.size(); ++k) {
            const AlphaProgram::Section& s = p.sections[k];
            const std::uint64_t at = w.place - s.address;
            if (at >= s.size || s.size < 8 || at > s.size - 8)
                continue;
            w.section = static_cast<std::uint8_t>(k + 1);
            const auto kind = static_cast<SectionKind>(std::find(kSectionNames.begin(), kSectionNames.end(), s.name) - kSectionNames.begin());
            w.part = kind == SectionKind::kReadOnly ? kConstants : kind == SectionKind::kUnwind ? kUnwind : kind == SectionKind::kData ? kData : kSmall;
            if (static_cast<std::size_t>(kind) < kSectionNames.size() && p[kind].size() >= 8 && at <= p[kind].size() - 8)
                w.content = object_detail::load64(&p[kind][static_cast<std::size_t>(at)]);
        }
        for (std::size_t k = 0; k < p.sections.size(); ++k)
            if (w.content - p.sections[k].address < p.sections[k].size) {
                w.target = static_cast<std::uint8_t>(k + 1);
                w.strings = p.sections[k].name == kSectionNames[static_cast<std::size_t>(SectionKind::kConstants)];
            }
        out.push_back(w);
    }
    return out;
}

// The order of one relocation table, coded apart from the others.
struct TableOrder {
    std::vector<std::uint8_t> runs, places, fixes;

    // False where the table is not of the kind that the coders take. `program`
    // knows all its sections.
    bool find(const AlphaProgram& program, std::span<const std::uint8_t> table)
    {
        Relocated t;
        if (!alpha_relocation_detail::RelocationCoder::parse(table, program, t))
            return false;
        std::vector<alpha_relocation_detail::Word> in_order;
        in_order.reserve(t.words.size());
        for (std::size_t i = t.head; i < t.head + t.words.size(); ++i) {
            const std::uint8_t* const r = &table[i * object_detail::kRelocationBytes];
            in_order.push_back({object_detail::load64(r), object_detail::load32(r + 8) >> 8, 0, 0});
        }
        constexpr std::uint32_t kEffort = 100;
        return relocation_order_detail::split_order(order_words(program, in_order), {runs, places, fixes}, kEffort);
    }
};

// Codes the tables of all files, or writes them with kDecode. A table that a
// coder cannot take leaves its stream without sense: a function says false then.
template <bool kDecode> class TableCoders {
public:
    using File = TableFile<kDecode>;
    using Streams = std::conditional_t<kDecode, const ObjectStreams, ObjectStreams>;
    using enum SectionKind;

    // `constants`: the bytes of constants that the stream of the numbers begins with.
    TableCoders(std::vector<File>& files, Streams& streams, std::size_t constants = 0) : files_(files), streams_(streams), constants_(constants) {}

    void names()
    {
        const std::uint64_t size = bytes_of(files_, kStrings);
        if (size == 0)
            return;
        const auto coder = std::make_unique<alpha_name_detail::NameCoder<kDecode>>(size, to(ObjectStream::kNameCode), from(ObjectStream::kNameCode));
        for (const File& f : files_)
            coder->code(f[kStrings]);
        coder->finish();
    }
    bool unwind()
    {
        const std::uint64_t entries = entries_of(files_);
        if (entries == 0)
            return true;
        using Coder = alpha_unwind_detail::UnwindCoder<kDecode>;
        const auto coder = std::make_unique<Coder>(Coder::table_bits(entries), to(ObjectStream::kUnwindCode), from(ObjectStream::kUnwindCode));
        for (const File& f : files_)
            if (f.has(kProcedures) && !coder->code(f.program, f[kProcedures], f[kUnwind]))
                return false;
        coder->finish();
        return true;
    }
    // The tables that need these two, once their sections are there (File::tell).
    bool others()
    {
        for (File& f : files_)
            f.tell({kStrings, kProcedures, kUnwind});
        if (!symbols())
            return false;
        for (File& f : files_)
            f.tell({SectionKind::kSymbols, kAddresses});
        if (!words())
            return false;
        for (File& f : files_)
            f.tell({kReadOnly, kData, kSmallData});
        return relocations() && second_symbols();
    }

private:
    static std::uint64_t bytes_of(const std::vector<File>& files, SectionKind k)
    {
        std::uint64_t all = 0;
        for (const File& f : files)
            all += f[k].size();
        return all;
    }
    static std::uint64_t entries_of(const std::vector<File>& files) { return bytes_of(files, kProcedures) / object_detail::kProcedureBytes; }

    std::vector<std::uint8_t>* to(ObjectStream k)
    {
        if constexpr (kDecode)
            return nullptr;
        else
            return &streams_[static_cast<std::size_t>(k)];
    }
    std::span<const std::uint8_t> from(ObjectStream k) const
    {
        return kDecode ? std::span<const std::uint8_t>(streams_[static_cast<std::size_t>(k)]) : std::span<const std::uint8_t>{};
    }
    // A coder that is made with the stream that it writes, or with the one that
    // it reads.
    template <class Coder> std::unique_ptr<Coder> open(ObjectStream k)
    {
        if constexpr (kDecode)
            return std::make_unique<Coder>(from(k));
        else
            return std::make_unique<Coder>(*to(k));
    }
    template <class Has> bool none(const Has& has) const { return std::none_of(files_.begin(), files_.end(), has); }

    bool symbols()
    {
        if (none([](const File& f) { return f.has(SectionKind::kSymbols); }))
            return true;
        std::vector<const AlphaProgram*> programs;
        for (const File& f : files_)
            programs.push_back(&f.program);
        const std::vector<std::size_t> order = alpha_symbol_detail::libraries_first(programs);
        using Coder = alpha_symbol_detail::SymbolCoder<kDecode>;
        const auto coder = std::make_unique<Coder>(to(ObjectStream::kSymbolCode), from(ObjectStream::kSymbolCode));
        for (const std::size_t i : order)
            if (const File& f = files_[i]; f.has(SectionKind::kSymbols) && !coder->code(f.program, f[SectionKind::kSymbols], f[kAddresses]))
                return false;
        coder->finish();
        return true;
    }
    bool words()
    {
        const auto has = [](const File& f) { return f.has(kReadOnly) || f.has(kData) || f.has(kSmallData); };
        auto& plain = streams_[static_cast<std::size_t>(ObjectStream::kPlainWords)];
        auto& numbers = streams_[static_cast<std::size_t>(ObjectStream::kNumbers)];
        if (none(has))
            return plain.empty() && numbers.size() == constants_;
        using namespace alpha_word_detail;
        const auto coder = open<Words>(ObjectStream::kWordCode);
        std::size_t of_plain = 0, of_numbers = constants_;
        std::vector<std::uint8_t> seen;
        for (const File& f : files_) {
            if (!has(f))
                continue;
            coder->begin(f.program);
            const auto one = [&](Role role, SectionKind k, auto& literals, std::size_t& taken) {
                const Place at = f.program.find(k);
                if constexpr (kDecode) {
                    return coder->read(role, at, f[k], literals, taken);
                } else {
                    seen.assign(f[k].size(), 0);
                    return coder->write(role, at, f[k], seen, literals);
                }
            };
            if (!one(kPlain, kReadOnly, plain, of_plain) || !one(Role::kNumbers, kData, numbers, of_numbers) || !one(Role::kNumbers, kSmallData, plain, of_plain))
                return false;
        }
        coder->finish();
        return !kDecode || (of_plain == plain.size() && of_numbers == numbers.size());
    }
    bool relocations()
    {
        if (none([](const File& f) { return f.has(kRelocations); }))
            return true;
        const auto coder = open<alpha_relocation_detail::RelocationCoder>(ObjectStream::kRelocationCode);
        // The order is there when packing, too: the list that the paddings
        // follow is read from it.
        const std::span<const std::uint8_t> all = streams_[static_cast<std::size_t>(ObjectStream::kOrder)];
        std::size_t at = 0;
        std::uint64_t runs = 0, places = 0;
        if (!read_varint(all, at, runs) || !read_varint(all, at, places) || runs > all.size() - at || places > all.size() - at - runs)
            return false;
        const auto part = all.subspan(at);
        relocation_order_detail::OrderJoiner joiner(part.first(static_cast<std::size_t>(runs)),
                                                    part.subspan(static_cast<std::size_t>(runs), static_cast<std::size_t>(places)),
                                                    part.subspan(static_cast<std::size_t>(runs + places)));
        std::vector<std::uint32_t> order, list;
        for (const File& f : files_) {
            if (!f.has(kRelocations))
                continue;
            const std::span<typename File::Byte> table = f[kRelocations];
            Relocated t;
            if constexpr (!kDecode)
                if (!alpha_relocation_detail::RelocationCoder::parse(table, f.program, t))
                    return false;
            if (!coder->words(f.program, table.size() / object_detail::kRelocationBytes, t) || !joiner.join(order_words(f.program, t.words), order, list) ||
                !coder->paddings(f.program, list, t))
                return false;
            if constexpr (kDecode)
                if (!write(t, order, table))
                    return false;
        }
        coder->finish();
        return joiner.at_end();
    }
    // The table: the empty entries at its start, the words, and empty entries
    // to its end.
    static bool write(const Relocated& t, std::span<const std::uint32_t> order, std::span<std::uint8_t> table)
    {
        using namespace object_detail;
        if (table.size() % kRelocationBytes != 0 || order.size() != t.words.size() || t.empty.size() + t.words.size() != table.size() / kRelocationBytes)
            return false;
        std::size_t empty = 0;
        for (std::size_t i = 0; i < table.size() / kRelocationBytes; ++i) {
            const bool word = i - t.head < order.size();  // i below t.head wraps around
            const alpha_relocation_detail::Word w = word ? t.words[order[i - t.head]] : alpha_relocation_detail::Word{0, 0, 0, t.empty[empty++]};
            std::uint8_t* const r = &table[i * kRelocationBytes];
            store64(r, w.address);
            store32(r + 8, w.symbol << 8 | w.type);
            store32(r + 12, w.padding);
        }
        return true;
    }
    bool second_symbols()
    {
        if constexpr (kDecode)
            for (const File& f : files_)
                if (f.has(kSecondSymbols)) {
                    const std::span<const std::uint8_t> relocations = f.has(kRelocations) ? std::span<const std::uint8_t>(f[kRelocations]) : f.program[kRelocations];
                    if (!alpha_symbol_detail::write_name_table(f.program[SectionKind::kSymbols], f.program[kStrings], relocations, f[kSecondSymbols]))
                        return false;
                }
        return true;
    }

    std::vector<File>& files_;
    Streams& streams_;
    std::size_t constants_;
};

}  // namespace object_table_detail
}  // namespace flz::detail
