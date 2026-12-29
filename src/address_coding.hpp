// The addresses of functions that lie in the data of a program.
//
// A program names its functions in many tables: those of the virtual
// functions of C++ and of the messages of Objective-C, those of commands and
// their handlers, the symbols it gives to others, and the list of the places
// that hold an address, for the system to correct when it loads the program.
// To a compressor of bytes, such an address is a number like any other. But
// hardly one in a thousand numbers of a program is the start of a function,
// and all of them are known (code_hints.hpp). So where one stands, it is taken
// out and coded as the number of its function; a mark takes its place, four
// bytes that stand nowhere else.
//
// Which function comes next is foreseen from the ones before. The table of a
// class repeats most of that of the class it derives from: what followed the
// same function before is expected, from a place that is kept over single
// differences, as a class puts functions of its own in place of some. New
// functions come mostly in order: the one after the last, the one after the
// largest so far. A symbol has the size of its function beside the address,
// and the program says how long its functions are, so it is coded as one of
// those with that length.
//
// Found are the addresses in ELF files and in 64-bit Mach-O files: whole ones,
// which count for their lowest 32 bits, and in the read-only part of Mach-O
// files, distances of 32 bits from the place itself. The parts of a program
// that say where its functions are stay as they are. The addresses are written
// back once all the rest of the program is unpacked, before its code is, which
// asks for what lies around it.
//
// The code of an input's addresses is one stream, coded by a FieldModel
// (field_model.hpp), which computes in whole numbers only.
#pragma once

#include <algorithm>
#include <array>
#include <bit>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <span>
#include <unordered_map>
#include <utility>
#include <vector>

#include "code_hints.hpp"
#include "field_model.hpp"

namespace flz::detail {

// What takes the place of the addresses, whole ones and distances, and their code.
struct AddressTable {
    std::array<std::uint32_t, 2> marks{};
    std::vector<std::uint8_t> code;

    bool empty() const { return code.empty(); }
};

namespace address_detail {

using word_detail::hash;

inline constexpr std::uint32_t kNone = ~std::uint32_t{0};
inline constexpr field_detail::FieldSettings kAddressSettings{
    .contexts = 24, .last_pace = 6, .node_fields = 1, .by_choice = true, .refiner_bits = 12, .fine = true, .first_weight = 400};
template <bool kDecode> using AddressModel = field_detail::FieldModel<kDecode, kAddressSettings>;
inline constexpr int kTableBits = 12;
// Fewer addresses than this are left as they are.
inline constexpr std::size_t kMinAddresses = 32;

// How a place names a function: by its address, by the address and the size
// beside it, or by the distance from the place.
enum class Form : std::uint8_t { kWhole, kSymbol, kDistance };

// A place in a program that may hold the address of a function.
struct Place {
    std::uint64_t at = 0;       // in the file of the program
    std::uint32_t address = 0;  // of the place, its lowest 32 bits
    Form form = Form::kWhole;

    std::size_t mark() const { return form == Form::kDistance ? 1 : 0; }
    // What stands here for the function at `function`, and the function of what stands here.
    std::uint32_t value(std::uint32_t function) const { return form == Form::kDistance ? function - address : function; }
    std::uint32_t function(std::uint32_t value) const { return form == Form::kDistance ? value + address : value; }
};

// The places in a program that may hold addresses, by its headers.
class Places {
public:
    // `sources` are the parts of `file` to leave out (CodeHints::sources).
    Places(std::span<const std::uint8_t> file, std::span<const FileRange> sources) : sources_(sources)
    {
        const code_detail::Bytes b(file);
        constexpr std::uint64_t kElf = 0x464C457F, kMachO64 = 0xFEEDFACF;
        if (b.le(0, 4) == kElf)
            elf(b, file.size());
        else if (b.le(0, 4) == kMachO64)
            mach_o(b);
    }
    bool wide() const { return wide_; }      // whole addresses take 8 bytes
    std::uint32_t unit() const { return unit_; }  // CodeHints::starts are addresses divided by this
    // Whether the bytes after a whole address can belong to one: the others of its 8, `high`.
    bool may_be(std::uint32_t high) const
    {
        constexpr std::uint32_t kSigned = std::uint32_t{1} << 31, kBound = std::uint32_t{1} << 30;
        return !wide_ || (mach_o_ ? high == high_ || (high & kSigned) != 0 || (high & kBound) == 0 : high == 0);
    }
    // Asks `take` for each place in order whether an address is taken there, as no two overlap.
    template <class Take> void go_through(const Take& take) const
    {
        std::size_t source = 0, symbols = 0;
        for (const Area& a : areas_)
            for (std::uint64_t at = a.begin; at + 4 <= a.end; at += a.step) {
                while (source < sources_.size() && sources_[source].end <= at)
                    ++source;
                if (source < sources_.size() && sources_[source].begin < at + 4) {
                    at += (sources_[source].end - at - 1) / a.step * a.step;
                    continue;
                }
                while (symbols < symbols_.size() && symbols_[symbols].end <= at)
                    ++symbols;
                const bool symbol = symbols < symbols_.size() && symbols_[symbols].begin <= at &&
                                    (at - symbols_[symbols].begin) % (wide_ ? 24 : 16) == (wide_ ? 8 : 4);
                take(Place{at, static_cast<std::uint32_t>(a.address + (at - a.begin)), a.distances ? Form::kDistance : symbol ? Form::kSymbol : Form::kWhole});
            }
    }

private:
    struct Area {
        std::uint64_t begin = 0, end = 0;  // in the file
        std::uint64_t address = 0;
        std::uint64_t step = 8;
        bool distances = false;
    };

    void elf(const code_detail::Bytes& b, std::uint64_t size)
    {
        constexpr std::uint64_t kArm64 = 183, kSymbols = 2, kDynamicSymbols = 11;
        wide_ = b.le(4, 1) == 2;
        unit_ = b.le(18, 2) == kArm64 ? 4 : 1;
        areas_.push_back({0, size, 0, wide_ ? 8u : 4u, false});
        const std::uint64_t table = wide_ ? b.le(0x28, 8) : b.le(0x20, 4), entry = wide_ ? b.le(0x3A, 2) : b.le(0x2E, 2), count = wide_ ? b.le(0x3C, 2) : b.le(0x30, 2);
        for (std::uint64_t i = 0; i < count && b.has(table + i * entry, wide_ ? 64 : 40); ++i) {
            const std::uint64_t s = table + i * entry, type = b.le(s + 4, 4);
            const std::uint64_t offset = wide_ ? b.le(s + 0x18, 8) : b.le(s + 0x10, 4), bytes = wide_ ? b.le(s + 0x20, 8) : b.le(s + 0x14, 4);
            if ((type == kSymbols || type == kDynamicSymbols) && b.has(offset, bytes) && (symbols_.empty() || offset >= symbols_.back().end))
                symbols_.push_back({offset, offset + bytes});
        }
    }
    void mach_o(const code_detail::Bytes& b)
    {
        constexpr std::uint64_t kArm64 = 0x0100000C, kSegment64 = 0x19;
        mach_o_ = true;
        unit_ = b.le(4, 4) == kArm64 ? 4 : 1;
        std::uint64_t at = 32;
        for (std::uint64_t i = std::min(b.le(16, 4), code_detail::kMaxCommands); i > 0 && b.has(at, 8); --i) {
            const std::uint64_t size = b.le(at + 4, 4);
            if (size < 8 || !b.has(at, size))
                return;
            const std::uint64_t address = b.le(at + 24, 8), offset = b.le(at + 40, 8), bytes = b.le(at + 48, 8);
            if (b.le(at, 4) == kSegment64 && b.has(offset, bytes) && (areas_.empty() || offset >= areas_.back().end)) {
                const bool text = b.names(at + 8, "__TEXT");
                if (text)
                    high_ = static_cast<std::uint32_t>(address >> 32);
                areas_.push_back({offset, offset + bytes, address, text ? 4u : 8u, text});
            }
            at += size;
        }
    }

    std::vector<Area> areas_;
    std::span<const FileRange> sources_;
    std::vector<FileRange> symbols_;  // the tables of symbols of an ELF file
    std::uint32_t unit_ = 1, high_ = 0;
    bool wide_ = true, mach_o_ = false;
};

// The functions of a program, by number and by the lowest 32 bits of their addresses.
class Functions {
public:
    Functions(std::span<const std::uint32_t> starts, std::uint32_t unit) : starts_(starts), unit_(unit)
    {
        by_address_.reserve(starts.size());
        for (std::uint32_t k = 0; k < count(); ++k)
            by_address_.emplace_back(address(k), k);
        std::sort(by_address_.begin(), by_address_.end());
    }
    std::uint32_t count() const { return static_cast<std::uint32_t>(starts_.size()); }
    std::uint32_t address(std::uint32_t k) const { return starts_[k] * unit_; }
    // The number of the function at `address`, or kNone.
    std::uint32_t at(std::uint32_t address) const
    {
        const auto i = std::lower_bound(by_address_.begin(), by_address_.end(), std::pair{address, std::uint32_t{0}});
        return i != by_address_.end() && i->first == address ? i->second : kNone;
    }

private:
    std::span<const std::uint32_t> starts_;
    std::uint32_t unit_;
    std::vector<std::pair<std::uint32_t, std::uint32_t>> by_address_;
};

// Codes the functions named in one program after the other.
template <bool kDecode> class AddressCoder {
public:
    AddressCoder(AddressModel<kDecode>& model, const CodeHints& program, std::span<const std::uint8_t> file, bool wide)
        : model_(model), file_(file), wide_(wide), count_(static_cast<std::uint32_t>(program.starts.size())), bits_(static_cast<int>(std::bit_width(count_))),
          last_place_(count_, 0), named_(count_, 0)
    {
        for (const auto& [start, length] : program.lengths) {
            const auto i = std::lower_bound(program.starts.begin(), program.starts.end(), start);
            if (length != 0 && i != program.starts.end() && *i == start)
                as_long_[length].push_back(static_cast<std::uint32_t>(i - program.starts.begin()));
        }
        for (auto& [length, functions] : as_long_) {
            std::sort(functions.begin(), functions.end());
            functions.erase(std::unique(functions.begin(), functions.end()), functions.end());
        }
    }
    // Codes `function`, which the place `p` names, or returns the one that was
    // coded; count or above for a code that names none. What lies before the
    // place in the file is as it was, and after it as it is packed.
    std::uint32_t code(const Place& p, std::uint32_t function)
    {
        if (p.form != Form::kSymbol)
            return code_number(p, function);
        const std::uint32_t f = code_symbol(p, function);
        if (f < count_) {
            named_[f] = 1;
            last_symbol_ = f;
        }
        return f;
    }

private:
    using u32 = std::uint32_t;
    using u64 = std::uint64_t;

    // The functions named in places of one form.
    struct Row {
        u32 last = kNone, before = kNone, largest = kNone;
        u32 kept = 0, missed = 0;  // the place in `list_` that this row is followed along, and its misses in a row
        u32 right = 0;             // which guess came true, the last times
        u64 at = 0;
        std::array<u32, 5> runs{};  // for how long each guess has come true
    };

    static int trust(u32 run) { return run == 0 ? 0 : std::min(static_cast<int>(std::bit_width(run)), 6); }
    // Sets the context `k` to what `a` and `b` say, and moves on.
    void say(std::size_t& k, u64 a, u64 b = 0)
    {
        model_.context[k] = hash(k + 1, a, b);
        ++k;
    }

    u32 code_number(const Place& p, u32 function)
    {
        const code_detail::Bytes b(file_);
        const u64 form = static_cast<u64>(p.form);
        Row& r = rows_[static_cast<std::size_t>(p.form)];
        // What may come: what followed the last function the time before; what
        // follows in the row followed; the next one; the one after the largest;
        // the one before.
        const auto listed = [&](u32 place) { return place != 0 && place < list_.size() ? list_[place] : kNone; };
        const auto within = [&](u32 f) { return f < count_ ? f : kNone; };
        const u32 follows = r.last != kNone && last_place_[r.last] != 0 ? listed(last_place_[r.last] + 1) : kNone;
        const u32 kept = listed(r.kept), next = within(r.last + 1), larger = within(r.largest + 1), lower = r.last != kNone ? within(r.last - 1) : kNone;
        const std::array<u32, 5> guesses{follows, kept, next, larger, lower};
        for (auto& e : model_.expected)
            e.trust = -1;
        const auto expect = [&](std::size_t k, bool useful, int more = 0) {
            if (guesses[k] != kNone && useful)
                model_.expected[k] = {guesses[k], trust(r.runs[k]) * 2 + more};
        };
        expect(0, true, kept == follows ? 1 : 0);
        expect(1, kept != follows);
        expect(2, true, r.last == r.largest ? 1 : 0);
        expect(3, larger != next);
        expect(4, true);

        const u64 gap = std::min<u64>(p.at - r.at, 255), row = hash(form, gap), right = r.right & 0xFFF;
        const u64 before = p.at >= 8 ? b.le(p.at - 8, 8) : 0, byte = hash(form, before >> 56), pair = hash(form, before >> 48);
        const u64 after = b.le(p.at + 4, 4), after2 = b.le(p.at + 8, 4), after3 = b.le(p.at + 12, 8);
        std::size_t k = 0;
        say(k, row, right);
        say(k, form, r.last);
        say(k, hash(form, r.last), r.before);
        say(k, row, r.last >> 6);
        say(k, form, r.last >> 3);
        say(k, row, r.largest >> 4);
        say(k, form, r.last >> 9);
        say(k, row);
        say(k, form, before);
        say(k, form, after);
        say(k, hash(form, before >> 32), after);
        say(k, form, follows);
        say(k, form, kept);
        say(k, hash(form, next), follows);
        say(k, form, after2);
        say(k, hash(row, right & 0xFF), r.last >> 8);
        say(k, byte, r.last);
        say(k, pair, r.last);
        say(k, pair);
        say(k, byte, r.before);
        say(k, byte, hash(r.last, r.before));
        say(k, byte, follows);
        say(k, pair, r.largest >> 3);
        say(k, hash(form, after2), after3);
        model_.kind = static_cast<std::size_t>(form * 16 + (right & 15));
        model_.choice = static_cast<std::size_t>(form * 64 + (right & 63));
        const u32 f = model_.code(static_cast<std::size_t>(form), bits_, function);

        u32 which = 0;
        for (std::size_t g = guesses.size(); g-- > 0;) {
            r.runs[g] = guesses[g] == f ? r.runs[g] + 1 : guesses[g] == kNone ? r.runs[g] : 0;
            if (guesses[g] == f)
                which = static_cast<u32>(g) + 1;
        }
        r.right = r.right << 3 | (which != 0 ? which : f > r.last && f - r.last < 16 ? 6 : f < r.largest ? 7 : 0);
        if (f >= count_)
            return f;
        constexpr u32 kMostMissed = 4;
        if (kept == f) {
            r.missed = 0;
        } else if (last_place_[f] != 0 && (r.kept == 0 || r.missed >= kMostMissed)) {
            r.kept = last_place_[f];
            r.missed = 0;
        } else {
            ++r.missed;
        }
        r.kept += r.kept != 0 ? 1 : 0;
        last_place_[f] = static_cast<u32>(list_.size());
        list_.push_back(f);
        r.before = r.last;
        r.last = f;
        r.largest = r.largest == kNone ? f : std::max(r.largest, f);
        r.at = p.at;
        return f;
    }

    // The function of a symbol: its place among those as long as the symbol
    // says, from the last symbol's on, first those without a symbol so far.
    u32 code_symbol(const Place& p, u32 function)
    {
        // A place among more than this many is not looked for.
        constexpr std::size_t kMost = 1024;
        const code_detail::Bytes b(file_);
        const auto found = as_long_.find(static_cast<u32>(b.le(p.at + (wide_ ? 8 : 4), 4)));
        if (found == as_long_.end())
            return code_number(p, function);
        const std::vector<u32>& all = found->second;
        const std::size_t from = static_cast<std::size_t>(std::lower_bound(all.begin(), all.end(), last_symbol_) - all.begin()), most = std::min(all.size(), kMost);
        order_.clear();
        std::size_t fresh = 0;
        for (const std::uint8_t named : {std::uint8_t{0}, std::uint8_t{1}}) {
            for (std::size_t i = 0; i < most; ++i)
                if (const u32 f = all[(from + i) % all.size()]; named_[f] == named)
                    order_.push_back(f);
            fresh = named == 0 ? order_.size() : fresh;
        }
        const int bits = static_cast<int>(std::bit_width(most));
        const std::size_t place = static_cast<std::size_t>(std::find(order_.begin(), order_.end(), function) - order_.begin());
        for (auto& e : model_.expected)
            e.trust = -1;
        model_.expected[0] = {1, static_cast<int>(first_ & 3)};
        const u64 length = static_cast<u64>(bits), right = first_ & 15, info = b.le(wide_ ? p.at - 4 : p.at + 8, 4), many = hash(most, fresh);
        std::size_t k = 0;
        const auto symbol = [&](u64 a, u64 c = 0) { say(k, hash(kSymbols, a), c); };
        symbol(many);
        symbol(most);
        symbol(most, right);
        symbol(fresh, right);
        symbol(fresh, info);
        symbol(most, info);
        symbol(many, right);
        symbol(found->first);
        symbol(hash(length, info), right);
        symbol(length, static_cast<u64>(std::bit_width(fresh)));
        symbol(length, first_ & 255);
        symbol(length, info);
        while (k < kAddressSettings.contexts)
            symbol(length);
        model_.kind = 48 + static_cast<std::size_t>(bits);
        model_.choice = 192 + (first_ & 63);
        const u32 told = model_.code(kSymbolField + static_cast<std::size_t>(bits), bits, place < order_.size() ? static_cast<u32>(place) + 1 : 0);
        first_ = first_ << 1 | (told == 1 ? 1 : 0);
        if (told == 0)
            return code_number(p, function);
        return told <= order_.size() ? order_[told - 1] : kNone;
    }

    static constexpr u64 kSymbols = 101;           // apart from the forms in contexts
    static constexpr std::size_t kSymbolField = 8;  // the first of the fields of places among functions as long
    AddressModel<kDecode>& model_;
    std::span<const std::uint8_t> file_;
    bool wide_;
    u32 count_;
    int bits_;
    std::array<Row, 3> rows_{};
    std::vector<u32> list_ = {0};     // the functions named, in order, from the second on
    std::vector<u32> last_place_;     // where in it each function was named last, or 0
    std::vector<std::uint8_t> named_;  // by a symbol, per function
    std::unordered_map<u32, std::vector<u32>> as_long_;  // the functions by their length
    std::vector<u32> order_;
    u32 last_symbol_ = 0, first_ = 0;  // the function of the last symbol; whether each of the last ones was first in its order
};

inline std::span<const std::uint8_t> file_of(std::span<const std::uint8_t> input, const CodeHints& p)
{
    return input.subspan(static_cast<std::size_t>(p.range.begin), static_cast<std::size_t>(p.range.end - p.range.begin));
}
inline std::span<std::uint8_t> file_of(std::span<std::uint8_t> input, const CodeHints& p)
{
    return input.subspan(static_cast<std::size_t>(p.range.begin), static_cast<std::size_t>(p.range.end - p.range.begin));
}
inline std::uint32_t load(std::span<const std::uint8_t> file, const Place& p) { return code_detail::load_le(file.data() + p.at); }
inline void store(std::span<std::uint8_t> file, const Place& p, std::uint32_t value) { code_detail::store_le(file.data() + p.at, value); }

// Two values that stand at no place of the programs, for the marks; false where none of those tried will do.
inline bool find_marks(std::span<const std::uint8_t> input, const std::vector<CodeHints>& programs, std::array<std::uint32_t, 2>& marks)
{
    constexpr std::uint32_t kTried = 256, kFirst = 0x01010100;
    std::array<bool, kTried> stands{};
    for (const CodeHints& p : programs) {
        const std::span<const std::uint8_t> file = file_of(input, p);
        Places(file, p.sources).go_through([&](const Place& place) {
            if (const std::uint32_t v = load(file, place) - kFirst; v < kTried)
                stands[v] = true;
        });
    }
    std::size_t found = 0;
    for (std::uint32_t v = 1; v < kTried && found < marks.size(); ++v)
        if (!stands[v])
            marks[found++] = kFirst + v;
    return found == marks.size();
}

}  // namespace address_detail

// About the bytes that unpacking `addresses` addresses takes, of some of `functions` functions.
constexpr std::uint64_t address_memory(std::uint64_t addresses, std::uint64_t functions)
{
    return address_detail::AddressModel<true>::bytes(address_detail::kTableBits) + addresses * 8 + functions * 32;
}

// Takes the addresses of functions out of `input`, whose code is not there,
// and marks their places; `programs` are its hints. What is left has the same
// hints. Returns how many were taken, none where there are few.
inline std::size_t take_addresses(std::span<std::uint8_t> input, const std::vector<CodeHints>& programs, AddressTable& table)
{
    using namespace address_detail;
    table = {};
    struct Taken {
        Place place;
        std::uint32_t function = 0;
    };
    std::vector<std::vector<Taken>> taken(programs.size());
    std::size_t count = 0;
    if (!find_marks(input, programs, table.marks))
        return 0;
    for (std::size_t i = 0; i < programs.size(); ++i) {
        const CodeHints& p = programs[i];
        const std::span<const std::uint8_t> file = file_of(std::span<const std::uint8_t>(input), p);
        const Places places(file, p.sources);
        const Functions functions(p.starts, places.unit());
        // Small numbers are seldom addresses.
        constexpr std::uint32_t kLeast = 4096;
        places.go_through([&](const Place& place) {
            const std::uint32_t v = load(file, place);
            if (v == 0 || (place.form != Form::kDistance && (v < kLeast || !places.may_be(static_cast<std::uint32_t>(code_detail::Bytes(file).le(place.at + 4, 4))))))
                return;
            if (const std::uint32_t f = functions.at(place.function(v)); f != kNone)
                taken[i].push_back({place, f});
        });
        count += taken[i].size();
    }
    if (count < kMinAddresses)
        return 0;
    const auto each = [&](const auto& set) {
        for (std::size_t i = 0; i < programs.size(); ++i)
            for (const Taken& t : taken[i])
                set(file_of(input, programs[i]), programs[i], t);
    };
    const auto mark = [&] { each([&](std::span<std::uint8_t> file, const CodeHints&, const Taken& t) { store(file, t.place, table.marks[t.place.mark()]); }); };
    mark();
    if (!same_code_places(programs, find_code_hints(input))) {
        for (std::size_t i = 0; i < programs.size(); ++i) {
            const Functions functions(programs[i].starts, Places(file_of(std::span<const std::uint8_t>(input), programs[i]), {}).unit());
            for (const Taken& t : taken[i])
                store(file_of(input, programs[i]), t.place, t.place.value(functions.address(t.function)));
        }
        return 0;
    }
    // Each is written back as it is coded: the coder looks around in the file.
    const auto model = std::make_unique<AddressModel<false>>(kTableBits, &table.code, std::span<const std::uint8_t>{});
    for (std::size_t i = 0; i < programs.size(); ++i) {
        const CodeHints& p = programs[i];
        const std::span<std::uint8_t> file = file_of(input, p);
        const Places places(file, p.sources);
        const Functions functions(p.starts, places.unit());
        AddressCoder<false> coder(*model, p, file, places.wide());
        for (const Taken& t : taken[i]) {
            (void)coder.code(t.place, t.function);
            store(file, t.place, t.place.value(functions.address(t.function)));
        }
    }
    model->finish();
    mark();
    return count;
}

// Writes the addresses back into `input`, unpacked but for them and the code;
// `programs` are its hints. False for a code that is not one.
inline bool restore_addresses(std::span<const std::uint8_t> code, const std::array<std::uint32_t, 2>& marks, const std::vector<CodeHints>& programs, std::span<std::uint8_t> input)
{
    using namespace address_detail;
    const auto model = std::make_unique<AddressModel<true>>(kTableBits, nullptr, code);
    bool good = true;
    for (const CodeHints& p : programs) {
        const std::span<std::uint8_t> file = file_of(input, p);
        const Places places(file, p.sources);
        const Functions functions(p.starts, places.unit());
        AddressCoder<true> coder(*model, p, file, places.wide());
        places.go_through([&](const Place& place) {
            if (!good || load(file, place) != marks[place.mark()])
                return;
            const std::uint32_t f = coder.code(place, 0);
            good = f < functions.count();
            if (good)
                store(file, place, place.value(functions.address(f)));
        });
    }
    return good;
}

}  // namespace flz::detail
