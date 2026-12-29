// What the rest of a program says of its code: where the functions start,
// which strings and other constants the code will name, and where it goes on
// when a call throws.
//
// Most programs hold a table of their functions, for the tools that look into
// a crash or for the unwinding of the stack. What a program calls are these
// functions, and the stubs through which it reaches those of other libraries.
//
// A compiler lays the strings of a source file out as it meets them, and the
// code that uses them follows in the same order. So the address that code
// names for the first time is often that of the constant after the one that
// was named for the first time before it.
//
// The tables for exceptions of C++ name the calls that a function catches
// something from, or cleans up after, and where it goes on when they throw:
// at its landing pads, which no branch of the code leads to. Those of Windows
// name the places where what is to be done then changes, mostly right before
// a call or after it.
//
// All is found by the headers of the program, where the code itself is not
// yet known: the code of all sections counts as zeros (program_coding.hpp).
// Where a compressed file inside the program was unpacked in its place
// (zip_coding.hpp), what follows it has moved from where the headers say.
#pragma once

#include <algorithm>
#include <bit>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <span>
#include <utility>
#include <vector>

#include "code_filter.hpp"
#include "program_files.hpp"
#include "unwind_filter.hpp"

namespace flz::detail {

// A section of constants: `step` bytes each, or strings that end in zeros (0).
struct LiteralSection {
    std::uint64_t address = 0;
    std::span<const std::uint8_t> bytes;
    std::uint32_t step = 0;
};

class LiteralOrder {
public:
    // Addresses are compared by this many of their lowest bits, which are
    // those that an instruction can tell of a page near it.
    static constexpr int kAddressBits = 33;

    LiteralOrder() = default;
    explicit LiteralOrder(const std::vector<LiteralSection>& sections)
    {
        for (const LiteralSection& s : sections)
            parts_.push_back({s, std::vector<std::uint64_t>(s.bytes.size() / 64 + 1), kNone});
    }

    // The first constant in the page `page` that is the next one of its
    // section, and the number of that section; no section when there is none.
    struct Next {
        std::uint32_t low = 0;  // the place in the page
        int section = -1;
    };
    Next in_page(std::uint32_t page) const
    {
        Next found;
        for (std::size_t k = 0; k < parts_.size(); ++k) {
            const Part& p = parts_[k];
            if (p.next == kNone)
                continue;
            const std::uint64_t address = low_bits(p.section.address + p.next);
            const auto low = static_cast<std::uint32_t>(address & 0xfff);
            if (address >> 12 == page && (found.section < 0 || low < found.low))
                found = {low, static_cast<int>(k)};
        }
        return found;
    }
    // The page of the next constant of the section that named one last, or none.
    std::pair<std::uint32_t, bool> page() const
    {
        if (last_ >= parts_.size() || parts_[last_].next == kNone)
            return {0, false};
        return {static_cast<std::uint32_t>(low_bits(parts_[last_].section.address + parts_[last_].next) >> 12), true};
    }
    // The lowest 32 bits of the address of the next constant of the section that named one last, or none.
    std::pair<std::uint32_t, bool> next() const
    {
        if (last_ >= parts_.size() || parts_[last_].next == kNone)
            return {0, false};
        return {static_cast<std::uint32_t>(parts_[last_].section.address + parts_[last_].next), true};
    }
    void named(std::uint64_t address) { named(static_cast<std::uint32_t>(low_bits(address) >> 12), static_cast<std::uint32_t>(address & 0xfff)); }
    // The code names the place `low` in the page `page`.
    void named(std::uint32_t page, std::uint32_t low)
    {
        const std::uint64_t address = std::uint64_t{page} << 12 | low;
        for (std::size_t k = 0; k < parts_.size(); ++k) {
            Part& p = parts_[k];
            const std::uint64_t at = low_bits(address - p.section.address);
            if (at >= p.section.bytes.size())
                continue;
            std::uint64_t& bits = p.named[static_cast<std::size_t>(at / 64)];
            const std::uint64_t bit = std::uint64_t{1} << at % 64;
            if ((bits & bit) == 0) {
                bits |= bit;
                p.next = after(p, static_cast<std::size_t>(at));
                last_ = k;
            }
            return;
        }
    }

private:
    static constexpr std::size_t kNone = ~std::size_t{0};
    // How far ahead of a constant the next one is looked for.
    static constexpr std::size_t kFarthest = 4096;

    struct Part {
        LiteralSection section;
        std::vector<std::uint64_t> named;  // a bit for each byte
        std::size_t next = kNone;          // the constant after the one named last for the first time
    };
    static std::uint64_t low_bits(std::uint64_t address) { return address & ((std::uint64_t{1} << kAddressBits) - 1); }
    // The first constant after the one at `at` that was not named yet.
    static std::size_t after(const Part& p, std::size_t at)
    {
        const std::span<const std::uint8_t> b = p.section.bytes;
        const std::size_t end = std::min(b.size(), at + kFarthest);
        while (at < end) {
            if (p.section.step != 0) {
                at += p.section.step;
            } else {
                while (at < end && b[at] != 0)
                    ++at;
                while (at < end && b[at] == 0)
                    ++at;
            }
            if (at < end && (p.named[at / 64] >> at % 64 & 1) == 0)
                return at;
        }
        return kNone;
    }

    std::vector<Part> parts_;
    std::size_t last_ = kNone;
};

// Code from `begin` to `end`, mostly of one call or several, that goes on at
// the landing pad `pad` when something is thrown in it, or that has none.
struct CallSite {
    static constexpr std::uint32_t kNone = ~std::uint32_t{0};
    std::uint32_t begin = 0, end = 0, pad = kNone;
    auto operator<=>(const CallSite&) const = default;
};

// The call sites of a program, as its code passes them from the first to the last.
class CallSites {
public:
    static constexpr std::uint32_t kNone = CallSite::kNone;

    CallSites() = default;
    // `sites` in order, which must outlive this.
    explicit CallSites(std::span<const CallSite> sites) : sites_(sites)
    {
        for (const CallSite& s : sites)
            if (s.pad != kNone)
                pads_.push_back(s.pad);
        std::sort(pads_.begin(), pads_.end());
        pads_.erase(std::unique(pads_.begin(), pads_.end()), pads_.end());
    }
    // A section starts at the place `here`.
    void start(std::uint32_t here)
    {
        site_ = static_cast<std::size_t>(std::lower_bound(sites_.begin(), sites_.end(), here, [](const CallSite& s, std::uint32_t at) { return s.begin < at; }) - sites_.begin());
        pad_ = static_cast<std::size_t>(std::lower_bound(pads_.begin(), pads_.end(), here) - pads_.begin());
    }
    // The code has come to the place `here`.
    void reach(std::uint32_t here)
    {
        while (site_ < sites_.size() && sites_[site_].end <= here)
            ++site_;
        while (pad_ < pads_.size() && pads_[pad_] < here)
            ++pad_;
    }
    // The next landing pad, which may be here, or kNone.
    std::uint32_t pad() const { return pad_ < pads_.size() ? pads_[pad_] : kNone; }
    // The landing pad of the call that ends at `here`, kNone when it has none
    // or one that lies before it. To be asked before `reach`.
    std::uint32_t pad_of(std::uint32_t here) const
    {
        return site_ < sites_.size() && sites_[site_].begin < here && here <= sites_[site_].end && sites_[site_].pad > here ? sites_[site_].pad : kNone;
    }
    // How far the end of the call site that `here` is in lies ahead, up to
    // `inside`, and 1; before one, how far its start does, up to `before`,
    // and `inside` + 2; else 0.
    std::uint32_t distance(std::uint32_t here, std::uint32_t inside, std::uint32_t before) const
    {
        if (site_ == sites_.size())
            return 0;
        const CallSite& s = sites_[site_];
        if (s.begin <= here)
            return std::min(s.end - here, inside) + 1;
        return s.begin - here <= before ? inside + 2 + s.begin - here : 0;
    }

private:
    std::span<const CallSite> sites_;
    std::vector<std::uint32_t> pads_;
    std::size_t site_ = 0, pad_ = 0;
};

// What a program, which is the part `range` of an input, says of its code.
// Places in the code are a quarter of the address for Arm, for others its lowest 32 bits.
struct CodeHints {
    FileRange range;
    std::vector<LiteralSection> literals;
    std::vector<std::uint32_t> starts;  // of functions and stubs, in order, each once
    std::vector<CallSite> sites;        // in order, each once
    std::vector<std::pair<std::uint32_t, std::uint32_t>> lengths;  // of functions in ELF files: where each starts, and its bytes
    std::vector<FileRange> sources;     // the parts of ELF and Mach-O files, from their starts, that all but the constants is read from, in order
};

namespace hints_detail {

inline constexpr std::size_t kMostSections = 32;  // of constants in a program

// Adds the start of a function at `address`, where instructions stand at every
// `unit`-th; false when the file `file` has as many as it has room for,
// whatever its headers say.
inline bool add_start(CodeHints& out, std::span<const std::uint8_t> file, std::uint64_t address, std::uint32_t unit)
{
    if (out.starts.size() >= file.size() / 4)
        return false;
    out.starts.push_back(static_cast<std::uint32_t>(address / unit));
    return true;
}

// Whether `table` is one of function starts: the distance of each from the one
// before it, the first from `text`, then zeros up to a multiple of 8 bytes. All
// lie before `end`, at every `unit`-th place, where instructions do.
inline bool is_start_table(std::span<const std::uint8_t> table, std::uint64_t text, std::uint64_t end, std::uint32_t unit)
{
    std::size_t next = 0;
    std::uint64_t distance = 0;
    while (next < table.size() && read_varint(table, next, distance) && distance != 0)
        if (distance % unit != 0 || distance >= end - text)
            return false;
        else
            text += distance;
    return next > 1 && distance == 0 && table.size() - next < 8;
}

// Reads the tables of call sites of a program, as those of `file` whatever
// they say: of all together, as many entries as it has room for.
class SiteReader {
public:
    SiteReader(CodeHints& out, std::span<const std::uint8_t> file, std::uint32_t unit) : out_(out), file_(file), unit_(unit), left_(file.size() / 4) {}
    // The table at `at` in the file, before `end`, of the function at the
    // address `function`: call sites as LEB128 numbers or as four bytes each,
    // landing pads as distances from the function.
    void read(std::uint64_t at, std::uint64_t end, std::uint64_t function)
    {
        constexpr std::uint8_t kLeb = 0x01, kFourBytes = 0x03;
        std::uint64_t p = at;
        const auto number = [&](std::uint64_t stop, bool leb) {
            const unwind::Leb n = leb ? unwind::read_leb(file_, p, stop, 9) : stop - p >= 4 ? unwind::Leb{unwind::load(file_, p, 4), 4} : unwind::Leb{};
            p = n.length == 0 ? stop : p + n.length;
            return n;
        };
        if (end > file_.size() || at >= end || end - at < 4 || byte(p++) != unwind::kOmit)
            return;
        if (byte(p++) != unwind::kOmit)
            (void)number(end, true);  // the place of the table of types
        if (p >= end)
            return;
        const std::uint8_t encoding = byte(p++);
        const unwind::Leb length = number(end, true);
        if ((encoding != kLeb && encoding != kFourBytes) || length.length == 0 || length.value > end - p)
            return;
        const std::uint64_t stop = p + length.value;
        for (; p < stop && left_ > 0; --left_) {
            const unwind::Leb begin = number(stop, encoding == kLeb), size = number(stop, encoding == kLeb), pad = number(stop, encoding == kLeb), action = number(stop, true);
            if (action.length == 0)
                return;
            if (pad.value != 0)
                out_.sites.push_back({place(function + begin.value), place(function + begin.value + size.value), place(function + pad.value)});
        }
    }
    // The next of the changes of state in a function, at the address `from`;
    // the state lasts up to `to`. False when there is no room for more.
    bool change(std::uint64_t from, std::uint64_t to)
    {
        if (left_ == 0)
            return false;
        --left_;
        out_.sites.push_back({place(from), place(to), CallSite::kNone});
        return true;
    }

private:
    std::uint8_t byte(std::uint64_t at) const { return file_[static_cast<std::size_t>(at)]; }
    std::uint32_t place(std::uint64_t address) const { return static_cast<std::uint32_t>(address / unit_); }

    CodeHints& out_;
    std::span<const std::uint8_t> file_;
    std::uint32_t unit_;
    std::uint64_t left_;
};

// The compact table for exceptions of a Mach-O file, the `size` bytes at `at`:
// the pairs in its index of a function and its table of call sites, both as
// distances from the address `text`. The latter lie in the `calls_size` bytes
// at `calls_at`, whose address is `calls`.
inline void compact_index(std::span<const std::uint8_t> file, std::uint64_t at, std::uint64_t size, std::uint64_t text, std::uint64_t calls, std::uint64_t calls_at,
                          std::uint64_t calls_size, std::uint32_t unit, CodeHints& out)
{
    constexpr std::uint64_t kHead = 28, kPage = 12, kPair = 8;
    const code_detail::Bytes b(file.subspan(static_cast<std::size_t>(at), static_cast<std::size_t>(size)));
    const std::uint64_t pages = b.le(20, 4), count = b.le(24, 4);
    if (size < kHead || b.le(0, 4) != 1 || count == 0 || !b.has(pages, count * kPage))
        return;
    SiteReader reader(out, file, unit);
    const std::uint64_t first = b.le(pages + 8, 4), last = b.le(pages + (count - 1) * kPage + 8, 4);
    for (std::uint64_t p = first; p < last && b.has(p, kPair); p += kPair)
        if (const std::uint64_t from = text + b.le(p + 4, 4) - calls; from < calls_size)
            reader.read(calls_at + from, calls_at + calls_size, text + b.le(p, 4));
}
// The 64-bit Mach-O file `file`: the sections of strings, that of the string
// objects of Objective-C, of 32 bytes each, and those of pointers to the names
// of messages and to what is in other programs; the table of function
// starts; and the sections of stubs, whose size is in the header, or 32 bytes
// for those of the messages of Objective-C; and the call sites of the
// functions that the index of the compact table for exceptions names. After the
// file come `moved` bytes more of the input: as far has moved what follows an
// unpacked file in it, where nothing else follows the program.
inline void mach_o(std::span<const std::uint8_t> file, std::size_t moved, CodeHints& out)
{
    const code_detail::Bytes b(file);
    constexpr std::uint64_t kArm64 = 0x0100000C;
    const std::uint32_t unit = b.le(4, 4) == kArm64 ? 4 : 1;
    const std::uint64_t commands = std::min(b.le(16, 4), code_detail::kMaxCommands);
    std::uint64_t at = 32, text = 0, end = 0, table = 0, table_size = 0;
    struct Section {
        std::uint64_t address = 0, offset = 0, size = 0;
    };
    Section index, calls;
    for (std::uint64_t i = 0; i < commands && b.has(at, 8); ++i) {
        constexpr std::uint64_t kSegment64 = 0x19, kFunctionStarts = 0x26, kHeader = 72, kSection = 80, kStrings = 2, kNames = 5, kOutside = 6, kStubs = 8;
        const std::uint64_t command = b.le(at, 4), size = b.le(at + 4, 4);
        if (size < 8 || !b.has(at, size))
            return;
        if (command == kFunctionStarts && size >= 16) {
            table = b.le(at + 8, 4);
            table_size = b.le(at + 12, 4);
        }
        if (command == kSegment64 && size >= kHeader && b.names(at + 8, "__TEXT"))
            text = b.le(at + 24, 8);
        if (command == kSegment64)
            for (std::uint64_t s = at + kHeader; s + kSection <= at + size; s += kSection) {
                const std::uint64_t address = b.le(s + 32, 8), bytes = b.le(s + 40, 8), offset = b.le(s + 48, 4), type = b.le(s + 64, 1);
                if (bytes == 0 || !b.has(offset, bytes))
                    continue;
                end = std::max(end, address + bytes);
                if (b.names(s, "__unwind_info"))
                    index = {address, offset, bytes};
                if (std::memcmp(file.data() + s, "__gcc_except_tab", 16) == 0)  // the whole field, with no zero after it
                    calls = {address, offset, bytes};
                const bool objects = b.names(s, "__cfstring");
                if (type == kStrings || type == kNames || type == kOutside || objects)
                    out.literals.push_back({address, file.subspan(static_cast<std::size_t>(offset), static_cast<std::size_t>(bytes)), objects ? 32u : type == kStrings ? 0u : 8u});
                const std::uint64_t stub = type == kStubs ? b.le(s + 72, 4) : b.names(s, "__objc_stubs") && unit == 4 ? 32 : 0;
                if (stub >= 4)
                    for (std::uint64_t k = 0; k < bytes && add_start(out, file, address + k, unit); k += stub) {
                    }
            }
        at += size;
    }
    // Each begins with the same bytes in every program, by which it is known
    // where it has moved.
    const std::span<const std::uint8_t> all(file.data(), file.size() + moved);
    const auto place = [&](const Section& s, std::uint64_t head, int bytes) { return b.le(s.offset, bytes) == head ? s.offset : s.offset + moved; };
    out.sources = {{0, at}, {index.offset, index.offset + index.size + moved}, {calls.offset, calls.offset + calls.size + moved}, {table, table + table_size + moved}};
    if (index.size != 0 && calls.size != 0)
        compact_index(all, place(index, 1, 4), index.size, text, calls.address, place(calls, unwind::kOmit, 1), calls.size, unit, out);
    if (table_size == 0 || !b.has(table, table_size) || end <= text)
        return;
    const auto table_at = [&](std::size_t by) { return std::span(file.data() + table + by, static_cast<std::size_t>(table_size)); };
    std::span<const std::uint8_t> starts = table_at(0);
    if (!is_start_table(starts, text, end, unit)) {
        starts = table_at(moved);
        if (!is_start_table(starts, text, end, unit))
            return;
        // Strings end in a zero.
        for (LiteralSection& s : out.literals)
            if (s.step == 0 && s.bytes.back() != 0)
                s.bytes = {s.bytes.data() + moved, s.bytes.size()};
    }
    std::size_t next = 0;
    std::uint64_t distance = 0;
    while (next < starts.size() && read_varint(starts, next, distance) && distance != 0 && add_start(out, file, text += distance, unit)) {
    }
}
// The ELF file `file`: the constants that are read only; the functions in the
// sorted table of .eh_frame_hdr, where that holds the usual distances from
// itself; the stubs, of the size that the header of their section names; and
// the lengths of the functions in .eh_frame, and the call sites of those that
// have a table of them.
inline void elf(std::span<const std::uint8_t> file, CodeHints& out)
{
    const code_detail::Bytes b(file);
    const bool wide = b.le(4, 1) == 2;
    constexpr std::uint64_t kArm64 = 183;
    const std::uint32_t unit = b.le(18, 2) == kArm64 ? 4 : 1;
    const std::uint64_t table = wide ? b.le(0x28, 8) : b.le(0x20, 4), entry = wide ? b.le(0x3A, 2) : b.le(0x2E, 2), count = wide ? b.le(0x3C, 2) : b.le(0x30, 2);
    const std::uint64_t names_header = table + (wide ? b.le(0x3E, 2) : b.le(0x32, 2)) * entry;
    const std::uint64_t names = wide ? b.le(names_header + 0x18, 8) : b.le(names_header + 0x10, 4);
    struct Section {
        std::uint64_t address = 0, offset = 0, size = 0;
    };
    Section frames, calls;
    for (std::uint64_t i = 0; i < count && b.has(table + i * entry, wide ? 64 : 40); ++i) {
        const std::uint64_t s = table + i * entry, name = names + b.le(s, 4);
        const std::uint64_t address = wide ? b.le(s + 0x10, 8) : b.le(s + 0xC, 4), offset = wide ? b.le(s + 0x18, 8) : b.le(s + 0x10, 4),
                            bytes = wide ? b.le(s + 0x20, 8) : b.le(s + 0x14, 4), each = wide ? b.le(s + 0x38, 8) : b.le(s + 0x24, 4);
        constexpr std::uint64_t kProgram = 1, kSortedTable = 0x3b031b01, kPair = 8, kHead = 12, kStub = 16;
        if (b.le(s + 4, 4) != kProgram || bytes == 0 || !b.has(offset, bytes))
            continue;
        if (b.names(name, ".eh_frame_hdr"))
            out.sources.push_back({offset, offset + bytes});
        if (b.names(name, ".eh_frame"))
            frames = {address, offset, bytes};
        else if (b.names(name, ".gcc_except_table"))
            calls = {address, offset, bytes};
        if (b.names(name, ".rodata")) {
            out.literals.push_back({address, file.subspan(static_cast<std::size_t>(offset), static_cast<std::size_t>(bytes)), 0});
        } else if (b.names(name, ".eh_frame_hdr") && bytes >= kHead && b.le(offset, 4) == kSortedTable) {
            for (std::uint64_t k = 0; k < std::min(b.le(offset + 8, 4), (bytes - kHead) / kPair); ++k) {
                const auto distance = static_cast<std::int32_t>(b.le(offset + kHead + k * kPair, 4));
                if (!add_start(out, file, address + static_cast<std::uint64_t>(distance), unit))
                    break;
            }
        } else if (b.names(name, ".plt") || b.names(name, ".plt.sec") || b.names(name, ".plt.got")) {
            const std::uint64_t stub = each >= 8 && each <= 64 ? each : kStub;
            for (std::uint64_t k = 0; k < bytes && add_start(out, file, address + k, unit); k += stub) {
            }
        }
    }
    const std::uint64_t segments = wide ? 64 + b.le(0x38, 2) * 56 : 52 + b.le(0x2C, 2) * 32;
    out.sources.insert(out.sources.end(), {{0, segments}, {table, table + count * entry}, {frames.offset, frames.offset + frames.size}, {calls.offset, calls.offset + calls.size}});
    if (frames.size == 0)
        return;
    // The reader of .eh_frame takes addresses for places in the file.
    const std::uint64_t moved = frames.address - frames.offset, mask = wide ? ~std::uint64_t{0} : 0xFFFFFFFFu;
    SiteReader reader(out, file, unit);
    for (const unwind::Frame& f : unwind::read_frames(file, {{frames.offset, frames.size}})) {
        out.lengths.emplace_back(static_cast<std::uint32_t>((f.function + moved) / unit), static_cast<std::uint32_t>(f.length));
        if (const std::uint64_t from = (f.lsda + moved - calls.address) & mask; f.has_lsda && from < calls.size)
            reader.read(calls.offset + from, calls.offset + calls.size, f.function + moved);
    }
}
// A number of Microsoft's compressed tables at `at`, which moves on: the ones
// at the bottom of its first byte, up to four, say how many bytes follow.
inline std::uint64_t packed_number(const code_detail::Bytes& b, std::uint64_t& at)
{
    const int more = std::min(std::countr_one(static_cast<std::uint8_t>(b.le(at, 1))), 4);
    const std::uint64_t v = more == 4 ? b.le(at + 1, 4) : b.le(at, more + 1) >> (more + 1);
    at += static_cast<std::uint64_t>(more) + 1;
    return v;
}
// The table of a C++ function of a 64-bit Windows program, which runs from
// the address `begin` to `end`: where its states change, by the description at
// `at` in the file, of one kind or the other, as visual C++ writes them.
// `place` finds an address in the file.
template <class Place>
void state_changes(const code_detail::Bytes& b, std::uint64_t at, std::uint64_t begin, std::uint64_t end, std::uint64_t base, const Place& place, SiteReader& reader)
{
    constexpr std::uint64_t kMagic = 0x19930520, kPair = 8;
    constexpr std::uint64_t kSeparated = 2, kCounts = 4, kUnwinds = 8, kTries = 16, kUnknown = 128;
    std::uint64_t count = 0, table = 0;
    const bool packed = (b.le(at, 4) & ~std::uint64_t{7}) != kMagic;
    if (packed) {
        const std::uint64_t flags = b.le(at++, 1);
        if ((flags & (kUnknown | kSeparated)) != 0)
            return;
        if ((flags & kCounts) != 0)
            (void)packed_number(b, at);
        at += ((flags & kUnwinds) != 0 ? 4 : 0) + ((flags & kTries) != 0 ? 4 : 0);
        table = place(b.le(at, 4), 1);
        count = table != 0 ? packed_number(b, table) : 0;
    } else {
        count = b.le(at + 20, 4);
        table = place(b.le(at + 24, 4), count * kPair);
    }
    if (table == 0 || begin == 0)
        return;
    std::uint64_t last = 0;  // the change before; 0: none
    for (std::uint64_t k = 0, now = begin; k < count && b.has(table, 1); ++k) {
        if (packed) {
            now += packed_number(b, table);
            (void)packed_number(b, table);  // the state
        } else {
            now = b.le(table, 4);
            table += kPair;
        }
        if (now < std::max(begin, last) || now >= end || (last != 0 && !reader.change(base + last, base + now)))
            return;
        last = now;
    }
    if (last != 0)
        (void)reader.change(base + last, base + end);
}
// The Windows program `file`: its sections of constants; and, for 64-bit
// Intel processors, the functions that the table for its exceptions names, but
// for the parts of functions that lie apart from their beginnings, with those
// that it gives to other programs, and the changes of state in those of C++.
// The functions that it gives alone are too few to be of use.
inline void pe(std::span<const std::uint8_t> file, CodeHints& out)
{
    const code_detail::Bytes b(file);
    constexpr std::uint64_t kWide = 0x20B, kX86_64 = 0x8664, kMostParts = 96, kEntry = 40;
    const std::uint64_t header = b.le(0x3C, 4), options = header + 24, table = options + b.le(header + 20, 2);
    const bool wide = b.le(options, 2) == kWide;
    const std::uint64_t base = wide ? b.le(options + 24, 8) : b.le(options + 28, 4), folders = options + (wide ? 112 : 96);
    struct Part {
        std::uint64_t address, size, offset, flags;
    };
    std::vector<Part> parts;
    for (std::uint64_t i = 0; i < std::min(b.le(header + 6, 2), kMostParts) && b.has(table + i * kEntry, kEntry); ++i) {
        const std::uint64_t s = table + i * kEntry;
        const Part p{b.le(s + 12, 4), b.le(s + 16, 4), b.le(s + 20, 4), b.le(s + 36, 4)};
        if (p.size == 0 || !b.has(p.offset, p.size))
            continue;
        parts.push_back(p);
        if (b.names(s, ".rdata"))
            out.literals.push_back({base + p.address, file.subspan(static_cast<std::size_t>(p.offset), static_cast<std::size_t>(p.size)), 0});
    }
    // The part that holds the `bytes` bytes at `address`, null when none does; and where in the file they are.
    const auto holder = [&](std::uint64_t address, std::uint64_t bytes) -> const Part* {
        for (const Part& p : parts)
            if (address >= p.address && address - p.address < p.size && bytes <= p.size - (address - p.address))
                return &p;
        return nullptr;
    };
    const auto place = [&](std::uint64_t address, std::uint64_t bytes) {
        const Part* const p = holder(address, bytes);
        return p != nullptr ? p->offset + (address - p->address) : 0;
    };
    constexpr std::uint64_t kExceptions = 3, kFunction = 12, kHandled = 0x18, kContinues = 0x20, kExports = 40, kCode = 0x20;
    const std::uint64_t functions = b.le(folders + 8 * kExceptions + 4, 4) / kFunction, first = place(b.le(folders + 8 * kExceptions, 4), functions * kFunction);
    if (b.le(header + 4, 2) != kX86_64 || first == 0)
        return;
    SiteReader reader(out, file, 1);
    for (std::uint64_t k = 0; k < functions; ++k) {
        const std::uint64_t f = first + k * kFunction, begin = b.le(f, 4), how = place(b.le(f + 8, 4), 4);
        if (how == 0 || (b.le(how, 1) & kContinues) != 0)
            continue;
        if (!add_start(out, file, base + begin, 1))
            return;
        // Two bytes for each step of the unwinding, up to a multiple of 4,
        // then the handler and what is for it.
        const std::uint64_t steps = (b.le(how + 2, 1) + 1) / 2 * 4;
        if ((b.le(how, 1) & kHandled) != 0)
            if (const std::uint64_t description = place(b.le(how + 4 + steps + 4, 4), 1); description != 0)
                state_changes(b, description, begin, b.le(f + 4, 4), base, place, reader);
    }
    const std::uint64_t exports = place(b.le(folders, 4), kExports), given = b.le(exports + 20, 4), list = place(b.le(exports + 28, 4), given * 4);
    for (std::uint64_t k = 0; exports != 0 && list != 0 && k < given; ++k) {
        const std::uint64_t to = b.le(list + 4 * k, 4);
        if (const Part* const p = holder(to, 1); p != nullptr && (p->flags & kCode) != 0 && !add_start(out, file, base + to, 1))
            return;
    }
}

}  // namespace hints_detail

// The hints of all programs of `input`, in order; `input` must outlive them.
// Together the sections of constants are never larger than the input.
inline std::vector<CodeHints> find_code_hints(std::span<const std::uint8_t> input)
{
    std::vector<CodeHints> found;
    std::uint64_t left = input.size();
    for (const ProgramFile& f : find_programs(input)) {
        CodeHints p{f.range, {}, {}, {}, {}, {}};
        const std::span<const std::uint8_t> file = input.subspan(static_cast<std::size_t>(f.range.begin), static_cast<std::size_t>(f.range.end - f.range.begin));
        if (f.format == ProgramFormat::kMachO && code_detail::Bytes(file).le(0, 4) == 0xFEEDFACFu)
            hints_detail::mach_o(file, static_cast<std::size_t>(input.size() - f.range.end), p);
        else if (f.format == ProgramFormat::kElf)
            hints_detail::elf(file, p);
        else if (f.format == ProgramFormat::kPe)
            hints_detail::pe(file, p);
        if (p.literals.size() > hints_detail::kMostSections)
            p.literals.resize(hints_detail::kMostSections);
        std::sort(p.starts.begin(), p.starts.end());
        p.starts.erase(std::unique(p.starts.begin(), p.starts.end()), p.starts.end());
        std::sort(p.sites.begin(), p.sites.end());
        p.sites.erase(std::unique(p.sites.begin(), p.sites.end()), p.sites.end());
        std::erase_if(p.sources, [](const FileRange& r) { return r.begin >= r.end; });
        std::sort(p.sources.begin(), p.sources.end(), [](const FileRange& x, const FileRange& y) { return std::pair{x.begin, x.end} < std::pair{y.begin, y.end}; });
        for (LiteralSection& s : p.literals) {
            s.bytes = s.bytes.first(static_cast<std::size_t>(std::min<std::uint64_t>(s.bytes.size(), left)));
            left -= s.bytes.size();
        }
        if (!p.literals.empty() || !p.starts.empty() || !p.sites.empty())
            found.push_back(std::move(p));
    }
    return found;
}
// Whether two inputs say the same of their code, up to what the constants are.
inline bool same_code_places(const std::vector<CodeHints>& a, const std::vector<CodeHints>& b)
{
    const auto same_range = [](const FileRange& x, const FileRange& y) { return x.begin == y.begin && x.end == y.end; };
    return std::equal(a.begin(), a.end(), b.begin(), b.end(), [&](const CodeHints& x, const CodeHints& y) {
        return same_range(x.range, y.range) && x.starts == y.starts && x.sites == y.sites && x.lengths == y.lengths &&
               std::equal(x.sources.begin(), x.sources.end(), y.sources.begin(), y.sources.end(), same_range) &&
               std::equal(x.literals.begin(), x.literals.end(), y.literals.begin(), y.literals.end(), [](const LiteralSection& s, const LiteralSection& t) {
                   return s.address == t.address && s.step == t.step && s.bytes.size() == t.bytes.size();
               });
    });
}
// Whether they say the same of it altogether.
inline bool same_code_hints(const std::vector<CodeHints>& a, const std::vector<CodeHints>& b)
{
    return same_code_places(a, b) && std::equal(a.begin(), a.end(), b.begin(), [](const CodeHints& x, const CodeHints& y) {
        return std::equal(x.literals.begin(), x.literals.end(), y.literals.begin(),
                          [](const LiteralSection& s, const LiteralSection& t) { return std::equal(s.bytes.begin(), s.bytes.end(), t.bytes.begin()); });
    });
}

}  // namespace flz::detail
