// The symbol table (.dynsym) and the table of addresses (.got) of ECOFF
// programs for Alpha processors, coded together, program after program.
//
// The linker writes the symbols of a program in a few lists, each in an order
// of its own: the functions in the order of the code, the tables and other data
// by address, what comes from other libraries by the library. So a value is
// told by its place in such a list: the next function without a symbol, the
// next address in the same section, or what the library that defines the name
// says, where that program came before. The table of addresses holds the values
// of the global symbols again, and before them the addresses of functions and
// data without a symbol. The numbers are coded by the model of field_model.hpp.
#pragma once

#include <algorithm>
#include <array>
#include <bit>
#include <cstddef>
#include <cstdint>
#include <map>
#include <span>
#include <string>
#include <string_view>
#include <type_traits>
#include <utility>
#include <vector>

#include "alpha_sections.hpp"
#include "field_model.hpp"

namespace flz::detail {
namespace alpha_symbol_detail {

using u8 = std::uint8_t;
using u32 = std::uint32_t;
using u64 = std::uint64_t;
using word_detail::hash;

using object_detail::kSymbolBytes;
using object_detail::unzigzag;
using object_detail::zigzag;

inline constexpr std::size_t kAddressBytes = 8, kNoEntry = ~std::size_t{0};
inline constexpr u32 kNone = ~u32{0};
inline constexpr field_detail::FieldSettings kSettings{
    .contexts = 24, .last_pace = 12, .node_fields = 1, .by_choice = true, .refiner_bits = 12, .fine = true, .first_weight = 450, .at_once = true};
inline constexpr int kTableBits = 15;

template <class T> T load(const u8* p)
{
    T v = 0;
    for (std::size_t k = sizeof(T); k-- > 0;)
        v = static_cast<T>(v << 8 | p[k]);
    return v;
}
template <class T> void store(u8* p, T v)
{
    for (std::size_t k = 0; k < sizeof(T); ++k)
        p[k] = static_cast<u8>(v >> (8 * k));
}

inline u64 hash_of(std::string_view s)
{
    u64 h = s.size();
    for (const char c : s)
        h = (h ^ static_cast<u8>(c)) * 0x9E3779B97F4A7C15ULL, h ^= h >> 29;
    return h;
}

// The parts of a name as the C++ compiler makes it: what stands before the
// first class, that class, the last class of a row, and what follows.
struct Parts {
    u64 whole = 0, stem = 0, first = 0, last = 0, rest = 0, classes = 0;
};
inline Parts parts_of(std::string_view s)
{
    const auto digit = [&](std::size_t i) { return i < s.size() && s[i] >= '0' && s[i] <= '9'; };
    Parts p;
    p.whole = hash_of(s);
    std::size_t at = 1;
    for (; at < s.size(); ++at)
        if (digit(at) && !digit(at - 1) && (s[at - 1] == '_' || ((s[at - 1] == 'C' || s[at - 1] == 'g') && at >= 3 && (s[at - 2] == '_' || s[at - 2] == 'i'))))
            break;
    if (at >= s.size()) {
        // No class: the arguments follow "__X", the family of a C name ends
        // with the first '_'.
        const std::size_t x = s.find("__X", 1);
        p.stem = hash_of(s.substr(0, x));
        const std::size_t family = s.find('_', 1);
        p.first = p.last = hash(1, hash_of(s.substr(0, family == std::string_view::npos ? std::min<std::size_t>(s.size(), 2) : family)));
        p.rest = x == std::string_view::npos ? 0 : hash_of(s.substr(x));
        return p;
    }
    p.stem = hash_of(s.substr(0, at));
    for (bool first = true; digit(at); first = false) {
        std::size_t length = 0;
        while (digit(at) && length < 1000)
            length = length * 10 + static_cast<std::size_t>(s[at++] - '0');
        length = std::min(length, s.size() - at);
        p.last = hash_of(s.substr(at, length));
        if (first)
            p.first = p.last;
        ++p.classes;
        at += length;
    }
    p.rest = hash_of(s.substr(at));
    return p;
}

// Codes the tables in both directions: the same steps, which read the values
// when packing and set them when unpacking.
template <bool kDecode> class SymbolCoder {
public:
    using Model = field_detail::FieldModel<kDecode, kSettings, field_detail::CodePort<kDecode>>;
    using Bytes = std::span<std::conditional_t<kDecode, u8, const u8>>;
    // Writes to `out`, or reads `in` with kDecode.
    SymbolCoder(std::vector<u8>* out, std::span<const u8> in) : model_(kTableBits, out, in) { infos_.reserve(kMostInfos); }
    void finish() { model_.finish(); }
    // The bytes of its model.
    static constexpr std::uint64_t memory() { return Model::bytes(kTableBits); }

    // Whether this form takes the tables of `p`; both sides ask first.
    static bool fits(const AlphaProgram& p, std::size_t symbols, std::size_t addresses)
    {
        constexpr u64 kMost = u64{1} << 31;
        return p.sections.size() <= AlphaProgram::kMostSections && symbols < kMost && addresses < kMost &&
               std::all_of(p.bytes.begin(), p.bytes.end(), [](const auto& b) { return b.size() < kMost; });
    }
    // Codes both tables of `p`; when unpacking they are written. False where
    // the code cannot be right; the coder is of no use after that.
    bool code(const AlphaProgram& p, Bytes symbols, Bytes addresses)
    {
        p_ = &p;
        good_ = true;
        read_program();
        n_ = symbols.size() / kSymbolBytes;
        symbols_.assign(n_, {});
        for (std::size_t i = 0; i < n_ && !kDecode; ++i) {
            const u8* const s = &symbols[i * kSymbolBytes];
            symbols_[i] = {load<u32>(s), load<u32>(s + 4), load<u64>(s + 8), load<u32>(s + 16), load<u32>(s + 20)};
        }
        choose_ways();
        code_records();
        if (!good_)
            return false;
        members_.clear();
        for (const Symbol& s : symbols_)
            if (s.way == kFunction)
                ++members_[s.parts.first];
        code_functions();
        code_data();
        if (!good_)
            return false;
        for (std::size_t i = 0; i < n_ && kDecode; ++i)
            write(symbols, i);
        code_rest(symbols, n_ * kSymbolBytes);
        code_addresses(addresses);
        if (!good_)
            return false;
        remember();
        ++programs_;
        return true;
    }

private:
    struct Symbol {
        u32 name = 0, reserved = 0;
        u64 value = 0;
        u32 size = 0, info = 0;
        Parts parts{};
        u32 id = kNone;
        u8 way = 0;
        u64 border = 0;
    };
    // What earlier programs said of a name.
    struct Name {
        u32 info = 0, size = 0;
        u8 way = 0;
        u64 border = 0;                           // which one it was at, as border_name says
        u64 value = 0;                            // the last small one
        u64 address = 0;                          // the last one it had as an import, 0 for none
        std::vector<std::pair<u32, u64>> places;  // the programs that define it, and its address there
    };
    // How the value of a symbol is told.
    enum Way : u8 { kSmall, kBorder, kPointer, kKnown, kFunction, kData, kFar };
    enum Field : std::size_t {
        kNameField,
        kReservedField,
        kInfoField,
        kSizeField = 3,
        kWayField = 5,
        kBorderField,
        kSmallField,
        kFarField = 9,
        kOwnerField = 11,
        kListField = 12,
        kSameSectionField,
        kSectionField,
        kStepField = 15,
        kGlobalField = 17,
        kNewField = 18,
        kLocalSectionField = 20,
        kLocalFunctionField,
        kCountedField,
        kLocalStepField = 23,
        kLiteralField = 25,
        kLowField,
        kTextField,
        kSizeKnownField,
        kLocalKindField,
        kLocalConstantField,
        kLocalPlaceField
    };
    static constexpr std::size_t kMostInfos = 63, kMostPlaces = 256;
    static constexpr std::size_t kNoBorder = 127, kZeroEntry = 31;  // told in place of a border and of a section

    // Sets the contexts that are not set yet to what the field alone says.
    template <class... C> void say(C... c)
    {
        static_assert(sizeof...(C) <= kSettings.contexts);
        std::size_t k = 0;
        ((model_.context[k] = hash(k + 1, static_cast<u64>(c)), ++k), ...);
        for (; k < kSettings.contexts; ++k)
            model_.context[k] = k;
        for (auto& e : model_.expected)
            e.trust = -1;
        model_.kind = 0;
        model_.choice = 0;
    }
    void expect(std::size_t k, u32 value, int trust) { model_.expected[k] = {value, trust}; }
    u32 field(std::size_t f, int bits, u64 v) { return model_.code(f, bits, static_cast<u32>(v)); }
    bool flag(std::size_t f, bool v) { return field(f, 1, v ? 1 : 0) != 0; }
    // A number with its length first; takes the field `f` and the one after it.
    u64 number(std::size_t f, u64 v)
    {
        for (auto& e : model_.expected)
            e.trust = -1;
        const int length = static_cast<int>(field(f, 7, static_cast<u64>(std::bit_width(v))));
        good_ = good_ && length <= 64;
        if (length < 2 || length > 64)
            return length == 1 ? 1 : 0;
        for (auto& c : model_.context)
            c += static_cast<u64>(length) * 0xD6E8FEB86659FD93ULL;
        u64 out = 1;
        for (int left = length - 1; left > 0;) {
            const int part = left % 8 != 0 ? left % 8 : 8;
            left -= part;
            const u32 was = field(f + 1, part, v >> left & 0xFF);
            out = out << part | was;
            // Every other context forgets the higher bits.
            for (std::size_t k = 0; k < kSettings.contexts; ++k)
                model_.context[k] = hash(model_.context[k], k % 2 == 0 ? was : 256);
        }
        return out;
    }
    // A distance either way, most often a multiple of 2^`unit`.
    u64 distance(std::size_t f, u64 d, int unit, u64 what)
    {
        const u64 high = number(f, zigzag(static_cast<u64>(static_cast<std::int64_t>(d) >> unit)));
        say(hash(f, what), hash(f, what, high), f, hash(f, what, static_cast<u64>(std::bit_width(high))));
        return unzigzag(high) << unit | field(kLowField, unit, d & ((u64{1} << unit) - 1));
    }

    void read_program()
    {
        const std::span<const u8> dynamic = (*p_)[SectionKind::kDynamic], procedures = (*p_)[SectionKind::kProcedures], unwind = (*p_)[SectionKind::kUnwind];
        ends_.fill(0);
        starts_.fill(0);
        std::size_t locals = 0, globals = 0;
        first_name_ = 0;
        needed_.clear();
        for (std::size_t at = 0; at + 16 <= dynamic.size(); at += 16) {
            const u64 tag = load<u64>(&dynamic[at]), v = load<u64>(&dynamic[at + 8]);
            if (tag == 0)
                break;
            if (tag == 0x7000000a && locals < 2)
                ends_[locals++] = static_cast<std::size_t>(v);
            if (tag == 0x70000013 && globals < 2)
                starts_[globals++] = static_cast<std::size_t>(v);
            if (tag == 1 || tag == 14 || tag == 15 || tag == 0x70000004) {
                const std::string_view s = name_at(static_cast<u32>(v));
                first_name_ = std::max<std::size_t>(first_name_, (v & 0xffffffffu) + s.size() + 1);
                if (tag == 1)
                    needed_.push_back(s);
            }
        }
        const AlphaProgram::Section *const text = section(".text"), *const table = section(".pdata"), *const records = section(".xdata");
        functions_.clear();
        std::vector<std::pair<u64, u64>> found;  // the functions, and what they do with the stack
        const auto distance = [](u32 v) { return static_cast<u64>(static_cast<std::int64_t>(static_cast<std::int32_t>(v & ~u32{3}))); };
        if (text != nullptr && table != nullptr)
            for (std::size_t at = 0; at + 8 <= procedures.size(); at += 8) {
                const u32 second = load<u32>(&procedures[at + 4]);
                const u64 a = table->address + distance(load<u32>(&procedures[at])), r = table->address + distance(second) + 4;
                if (a - text->address >= text->size)
                    continue;
                const u64 inside = records != nullptr ? r - records->address : ~u64{0};
                found.push_back({a, second == 0                                             ? 0
                                    : inside < unwind.size() && unwind.size() - inside >= 8 ? load<u64>(&unwind[static_cast<std::size_t>(inside)]) | 1
                                                                                            : 2});
            }
        std::sort(found.begin(), found.end());
        found.erase(std::unique(found.begin(), found.end(), [](const auto& x, const auto& y) { return x.first == y.first; }), found.end());
        frames_.clear();
        for (const auto& [address, frame] : found) {
            functions_.push_back(address);
            frames_.push_back(frame);
        }
        text_end_ = text != nullptr ? text->address + text->size : 0;
        rank_libraries();
    }
    const AlphaProgram::Section* section(std::string_view name) const
    {
        for (const AlphaProgram::Section& s : p_->sections)
            if (s.name == name)
                return &s;
        return nullptr;
    }
    // The section `a` lies in, or the number of sections.
    std::size_t section_of(u64 a) const
    {
        std::size_t k = 0;
        while (k < p_->sections.size() && !p_->sections[k].has(a))
            ++k;
        return k;
    }
    std::string_view name_at(u32 at) const
    {
        if (at >= (*p_)[SectionKind::kStrings].size())
            return {};
        const auto s = (*p_)[SectionKind::kStrings].subspan(at);
        constexpr std::size_t kLongest = 4096;  // of a name; where a longer one is cut, less is foreseen
        const std::size_t most = std::min(s.size(), kLongest);
        std::size_t n = 0;
        while (n < most && s[n] != 0)
            ++n;
        return {reinterpret_cast<const char*>(s.data()), n};
    }
    std::size_t group(std::size_t i) const { return i < starts_[0] ? 0 : i < starts_[1] ? 1 : 2; }
    std::size_t function_at(u64 a) const
    {
        const auto f = std::lower_bound(functions_.begin(), functions_.end(), a);
        return f != functions_.end() && *f == a ? static_cast<std::size_t>(f - functions_.begin()) : kNoEntry;
    }
    u64 function_size(std::size_t f) const { return (f + 1 < functions_.size() ? functions_[f + 1] : text_end_) - functions_[f]; }
    static bool in_section(u32 info) { return info >> 24 == 0xFF && (info >> 16 & 0xF0) == 0; }
    static bool allocated(u32 info) { return info >> 16 == 0xFF00; }

    // Packing: how the value of every symbol is told. Those in order must go
    // up within their list, a function has one symbol.
    void choose_ways()
    {
        if constexpr (kDecode)
            return;
        std::array<std::size_t, 3> next{};
        std::array<u64, 6> last{};
        std::vector<u8> taken(functions_.size(), 0);
        for (std::size_t i = 0; i < n_; ++i) {
            Symbol& s = symbols_[i];
            const auto known = names_.find(name_at(s.name));
            const Name* const k = known != names_.end() ? &all_[known->second] : nullptr;
            const std::size_t g = group(i);
            if (!in_section(s.info)) {
                s.way = s.value < 0x10000 ? kSmall : s.value == p_->global_pointer ? kPointer : kKnown;
                continue;
            }
            const bool may = (s.info & 0xF0) == 0 || (s.info & 15) == 3 || (k != nullptr && k->way == kBorder);
            if (may && border_of(s.value, k, name_at(s.name)) != kNoBorder) {
                s.way = kBorder;
                continue;
            }
            const std::size_t f = function_at(s.value), section = section_of(s.value);
            if (f != kNoEntry && f >= next[g] && taken[f] == 0) {
                s.way = kFunction;
                taken[f] = 1;
                next[g] = f + 1;
                continue;
            }
            const std::size_t list = g + (allocated(s.info) ? 3 : 0);
            if (section < p_->sections.size() && f == kNoEntry && s.value >= last[list]) {
                s.way = kData;
                last[list] = s.value;
                continue;
            }
            s.way = kFar;
        }
    }
    // The borders of the program: where every section begins and ends, and the
    // first function.
    std::size_t borders() const { return 2 * p_->sections.size() + 1; }
    u64 border(std::size_t b) const
    {
        if (b / 2 >= p_->sections.size())
            return functions_.empty() ? 0 : functions_[0];
        return p_->sections[b / 2].address + (b % 2 != 0 ? p_->sections[b / 2].size : 0);
    }
    u64 border_name(std::size_t b) const { return b + 1 >= borders() ? 1 : hash(hash_of(p_->sections[b / 2].name), b % 2) | 2; }
    // The border where `name` is expected: where it was before, or that of the
    // section with this name.
    std::size_t likely_border(const Name* k, std::string_view name) const
    {
        const u64 likely = k != nullptr && k->border != 0 ? k->border : hash(hash_of(name), 0) | 2;
        for (std::size_t b = 0; b < borders(); ++b)
            if (border_name(b) == likely)
                return b;
        return kNoBorder;
    }
    // Packing: the border that `v` is told by, kNoBorder for none.
    std::size_t border_of(u64 v, const Name* k, std::string_view name) const
    {
        const std::size_t likely = likely_border(k, name);
        if (likely < borders() && border(likely) == v)
            return likely;
        std::size_t b = 0;
        while (b < borders() && border(b) != v)
            ++b;
        return b < borders() ? b : kNoBorder;
    }

    void code_records()
    {
        std::size_t end = 0;
        u32 i1 = 0, i2 = 0, way1 = 0, size1 = 0;
        u64 far = 0, far_step = 0, stem1 = 0;
        for (std::size_t i = 0; i < n_ && good_; ++i) {
            Symbol& s = symbols_[i];
            const std::size_t g = group(i);
            const u64 first = i == 1 ? 1 : 0;
            const u32 at = static_cast<u32>(i == 0 ? 0 : i == 1 ? first_name_ : end);
            say(first);
            expect(0, at, 0);
            s.name = field(kNameField, 32, s.name);
            const std::string_view text = name_at(s.name);
            end = s.name + text.size() + 1;
            s.parts = parts_of(text);
            s.id = id_of(text);
            const Name& known = all_[s.id];

            code_reserved(s, i);

            const u64 stem = s.parts.stem;
            say(hash(i1, i2, g), hash(known.info, g), hash(known.info, i1, g), hash(stem, g), hash(stem, i1, g), hash(s.parts.whole, 0), hash(i < 20 ? i : 20, i1),
                hash(stem1, i1, stem), hash(s.parts.first, g), hash(known.info, i1, i2, stem));
            model_.choice = g * 8 + (known.info != 0 ? 4 : 0);
            const u32 k = field(kInfoField, 6, info_number(s.info));
            if (k >= infos_.size()) {
                say(0);
                s.info = field(kLiteralField, 32, s.info);
                if (infos_.size() < kMostInfos)
                    infos_.push_back(s.info);
            } else {
                s.info = infos_[k];
            }

            say(hash(known.info, s.info, known.size), hash(s.info, stem), hash(s.info, size1), hash(s.info, stem, size1), hash(s.info, s.parts.first), hash(s.info, 0),
                hash(s.info, i1, size1), hash(s.info, stem, s.parts.rest));
            if (const bool same = flag(kSizeKnownField, s.size == known.size); same)
                s.size = known.size;
            else
                s.size = static_cast<u32>(number(kSizeField, s.size));

            say(hash(s.info, known.way), hash(s.info, stem), hash(s.info, s.parts.whole), hash(s.info, way1, g), hash(s.info, i1, way1), hash(s.info, s.size));
            s.way = static_cast<u8>(field(kWayField, 3, s.way));
            if (s.way == kBorder) {
                const std::size_t likely = likely_border(&known, text);
                say(hash(likely, known.border != 0), s.parts.whole, hash(s.parts.whole, likely), s.info, hash(known.border != 0, likely != kNoBorder));
                expect(0, static_cast<u32>(likely), likely == kNoBorder ? 0 : known.border != 0 ? 1 : 2);
                const std::size_t b = field(kBorderField, 7, kDecode ? 0 : border_of(s.value, &known, text));
                s.value = b < borders() ? border(b) : 0;
                s.border = b < borders() ? border_name(b) : 0;
            } else if (s.way == kSmall) {
                say(hash(s.info, stem), hash(s.info, s.size), hash(s.parts.whole, known.value), hash(s.info, s.parts.whole), hash(s.info, 1), hash(s.info, known.value));
                // The number of functions, or one of its own.
                if (const u64 count = (*p_)[SectionKind::kProcedures].size() / 8 - 1; flag(kCountedField, s.value == count))
                    s.value = count;
                else
                    s.value = number(kSmallField, s.value);
            } else if (s.way == kPointer) {
                s.value = p_->global_pointer;
            } else if (s.way == kKnown) {
                s.value = code_import(s, s.value);
            } else if (s.way == kFar) {
                say(stem, s.parts.first, far_step, hash(stem, far_step), 0);
                far_step = number(kFarField, zigzag(s.value - far));
                s.value = far += unzigzag(far_step);
            }
            i2 = i1;
            i1 = s.info;
            way1 = s.way;
            size1 = s.size;
            stem1 = stem;
        }
    }
    u32 info_number(u32 info) const { return static_cast<u32>(std::find(infos_.begin(), infos_.end(), info) - infos_.begin()); }

    // The reserved word is 0, or what the linker's memory held there before:
    // 4 of every 24 bytes of a long text, much the same one in many programs.
    void code_reserved(Symbol& s, std::size_t i)
    {
        // What followed where the last words stood before, those of a longer row first.
        if (i == 0)
            text_.insert(text_.end(), 4, 0);
        const std::size_t n = text_.size();
        const auto word = [&](std::size_t back) { return n >= back ? text_[n - back] : 0; };
        const u64 r0 = word(1), r1 = word(2), r2 = word(3), r3 = word(4);
        const std::array<u64, 3> rows{hash(1, hash(r0, r1), hash(r2, r3)), hash(2, r0, r1), hash(3, r0)};
        std::array<u32, 3> before{};
        for (std::size_t k = 0; k < rows.size(); ++k) {
            u32& at = row_ends_[static_cast<std::size_t>(rows[k] >> (64 - kRowBits))];
            before[k] = std::exchange(at, static_cast<u32>(n));
        }
        if (i == 0)
            same_ = 0;
        if (same_ < 4)
            for (std::size_t k = 0; k < rows.size(); ++k)
                if (before[k] != 0) {
                    followed_ = before[k];
                    same_ = k == 0 ? 4 : 3 - static_cast<u32>(k);
                    break;
                }
        const u32 likely = followed_ < n ? text_[followed_] : 0, second = before[1] != 0 && before[1] < n ? text_[before[1]] : 0;
        const u64 place = i < 2 ? i : 2, trust = std::min<u32>(same_, 20);
        say(hash(place, r0 != 0, trust), hash(place, right_text_ & 15, trust), hash(r0, r1, place), hash(place, right_text_ & 255, r0 != 0),
            hash(place, trust, likely != 0, second == likely), hash(place, r0));
        const bool is = flag(kReservedField, s.reserved == likely);
        if (is) {
            s.reserved = likely;
        } else {
            u32 v = 0;
            for (u64 k = 0; k < 4; ++k) {
                const u64 begun = hash(k, v), c1 = v >> 24, c2 = v >> 16, c3 = v >> 8;
                say(begun, hash(begun, r0), hash(begun, r0, r1), hash(k, r0 >> 24, c1), hash(begun, r0 >> 16), c1 | 256 * (k > 0), hash(c2, k > 1), hash(c3, k > 2),
                    hash(k, c1), hash(k, c2), k, hash(begun, r1), hash(k, r0, c1), hash(begun, r0 & 0xFFFF), hash(begun, i == 1));
                const u32 mask = (u32{1} << (8 * k)) - 1;
                if (second != likely && k > 0 && ((second ^ (v >> (32 - 8 * k))) & mask) == 0)
                    expect(0, second >> (8 * k) & 0xFF, static_cast<int>(k));
                if (second != likely && k == 0)
                    expect(0, second & 0xFF, 0);
                model_.kind = k;
                const u32 c = field(kTextField, 8, s.reserved >> (8 * k) & 0xFF);
                v = v >> 8 | c << 24;
            }
            s.reserved = v;
        }
        if (s.reserved != 0 || r0 != 0)
            right_text_ = right_text_ << 1 | (is ? 1 : 0);
        same_ = is ? same_ + 1 : 0;
        ++followed_;
        text_.push_back(s.reserved);
    }

    // The functions in order: which of them the next symbols of the groups name.
    void code_functions()
    {
        std::array<std::vector<u32>, 3> lists;
        for (std::size_t i = 0; i < n_; ++i)
            if (symbols_[i].way == kFunction)
                lists[group(i)].push_back(static_cast<u32>(i));
        std::array<std::size_t, 3> next{};
        std::size_t left = lists[0].size() + lists[1].size() + lists[2].size();
        named_.assign(functions_.size(), kNone);
        const Symbol* last = nullptr;
        u64 owners = 0, size1 = 0, size2 = 0;
        std::size_t recent = 0;
        for (std::size_t f = 0; f < functions_.size() && left > 0; ++f) {
            const u64 size = function_size(f), large = static_cast<u64>(std::bit_width(size)), frame = frames_[f];
            std::array<const Symbol*, 3> heads{};
            u64 same = 0;
            for (std::size_t g = 0; g < 3; ++g)
                if (next[g] < lists[g].size()) {
                    heads[g] = &symbols_[lists[g][next[g]]];
                    same |= (last != nullptr && heads[g]->parts.first == last->parts.first ? 2u : 1u) << (2 * g);
                }
            const std::size_t rest = functions_.size() - f;
            const u64 full = left * 16 / rest;
            std::size_t owner = 0;
            u64 asked = 0;
            // The name that another group waits with, if it is of the same class.
            const auto rival = [&](std::size_t g, std::size_t k) {
                const Symbol* const other = heads[(g + k) % 3];
                return other != nullptr && other->parts.first == heads[g]->parts.first ? other->parts.stem : u64{0};
            };
            for (std::size_t q = 0; q < 3 && owner == 0; ++q) {
                // First the group of the last function named, then the others.
                const std::size_t g = q == 0 ? recent : q <= recent ? q - 1 : q;
                if (heads[g] == nullptr)
                    continue;
                const Parts& h = heads[g]->parts;
                const bool same_class = last != nullptr && h.first == last->parts.first;
                const u64 stem1 = last != nullptr ? last->parts.stem : 0;
                const u64 state = hash(same, g, asked), share = (lists[g].size() - next[g]) * 16 / rest;
                say(hash(state, recent), hash(h.stem, size), hash(h.stem, large, state), hash(state, owners & 0xFFF), hash(h.whole, size), hash(state, size),
                    hash(state, large, size1), hash(h.stem, stem1, state), hash(full, state), hash(h.rest, size, h.stem), hash(state, owners & 0xFFFFFF, large),
                    hash(share, state), hash(full, state, owners & 0xFF), hash(h.stem, size, size1), hash(share, full, g, large), hash(size, size1, size2),
                    hash(h.stem, size, frame), hash(h.whole, frame), hash(frame, state), hash(frame, size, same_class), hash(h.stem, state),
                    hash(h.stem, rival(g, 1), rival(g, 2), same_class), hash(frame, large, state, owners & 0xF), hash(h.stem, frame));
                model_.kind = g * 4 + (same_class ? 2 : 0) + (asked != 0 ? 1 : 0);
                model_.choice = static_cast<std::size_t>(full * 8 + large / 2) & 255;
                const u32 i = lists[g][next[g]];
                // Where an earlier program found it.
                if (const u64 told = all_[heads[g]->id].address; told - functions_[0] <= functions_.back() - functions_[0])
                    expect(0, told == functions_[f] ? 1 : 0, told == functions_[f] ? 1 : 0);
                if (flag(kOwnerField, !kDecode && symbols_[i].value == functions_[f]))
                    owner = g + 1;
                asked |= u64{1} << g;
            }
            if (owner != 0) {
                named_[f] = lists[owner - 1][next[owner - 1]++];
                Symbol& s = symbols_[named_[f]];
                s.value = functions_[f];
                last = &s;
                recent = owner - 1;
                --left;
            }
            owners = owners << 4 | owner;
            size2 = size1;
            size1 = size;
        }
        good_ = good_ && left == 0;
    }

    // What is no function, in the order of the addresses.
    void code_data()
    {
        std::array<std::vector<u32>, 6> lists;
        for (std::size_t i = 0; i < n_; ++i)
            if (symbols_[i].way == kData)
                lists[group(i) + (allocated(symbols_[i].info) ? 3 : 0)].push_back(static_cast<u32>(i));
        std::array<std::size_t, 6> next{};
        std::size_t left = 0;
        for (const auto& l : lists)
            left += l.size();
        const Symbol none{};
        const Symbol* last = &none;
        u64 at = 0, owners = 0, step1 = 0, run = 0;
        std::size_t in = p_->sections.size();
        for (; left > 0; --left) {
            std::size_t best = 6;
            u64 open = 0, same = 0;
            std::array<u64, 6> stems{};
            for (std::size_t l = 0; l < 6; ++l)
                if (next[l] < lists[l].size()) {
                    const Symbol& s = symbols_[lists[l][next[l]]];
                    open |= u64{1} << l;
                    same |= (s.parts.first == last->parts.first || s.parts.last == last->parts.last ? u64{1} : 0) << l;
                    stems[l] = s.parts.stem;
                    if (!kDecode && (best == 6 || s.value < symbols_[lists[best][next[best]]].value))
                        best = l;
                }
            const u64 state = hash(open, same);
            const u64 kind = last->info;
            say(hash(state, owners & 0xF), hash(state, owners & 0xFFF), hash(open, last->parts.stem, stems[owners & 7]), hash(stems[0], stems[1], stems[2], open),
                hash(stems[3], stems[4], stems[5], state), hash(state, kind, in), hash(open, owners & 0xFFFFFF), hash(stems[4], stems[5], last->parts.stem, state),
                hash(open, in), hash(stems[owners & 7], owners & 0xF, step1), hash(stems[4], stems[5], owners & 0xFFFF, same),
                hash(open, owners & 7, std::min<u64>(run, 20), in), hash(stems[owners & 7], last->parts.stem, owners & 0xFF),
                hash(stems[0], stems[1], stems[2], last->parts.stem), hash(same, last->parts.stem, owners & 7), hash(open, owners & 0xFFFFFFFF));
            best = field(kListField, 3, best);
            if (best >= 6 || next[best] >= lists[best].size()) {
                good_ = false;
                return;
            }
            Symbol& s = symbols_[lists[best][next[best]++]];
            const u64 stem = s.parts.stem, stem_before = last->parts.stem;
            std::size_t section = kDecode ? 0 : section_of(s.value);
            say(hash(s.info, in, stem), hash(s.info, in), hash(s.info, kind, in), hash(stem, stem_before, in));
            if (flag(kSameSectionField, section == in)) {
                section = in;
            } else {
                say(hash(s.info, in), hash(s.info, stem), s.info, in);
                section = field(kSectionField, 5, section);
                if (section >= p_->sections.size()) {
                    good_ = false;
                    return;
                }
                at = p_->sections[section].address;
                last = &none;
                step1 = 0;
            }
            // From where an earlier program found it, or where the last one
            // ends, if it says how long it is.
            const u64 told = all_[s.id].address;
            const bool known = section_of(told) == section && told >= at;
            const u64 base = known ? told : last->size != 0 ? (at + last->size + 7) & ~u64{7} : at;
            const u64 z = hash(last->size != 0, section == in, allocated(s.info), known);
            const u64 single = std::min<u64>(last->parts.classes, 3), row = hash(z, stem_before, single);
            const auto of_class = members_.find(last->parts.first);
            const u64 members = of_class != members_.end() ? of_class->second : 0;
            say(hash(z, s.info), hash(row, stem), hash(z, last->parts.whole), hash(row, last->parts.first), hash(z, step1, stem), hash(z, owners & 7, best),
                hash(row, last->parts.first, stem), hash(row, last->parts.last), hash(z, section), hash(row, last->size, s.size), hash(z, stem, s.parts.first), row,
                hash(row, stem, members), hash(row, stem, static_cast<u64>(std::bit_width(members))), hash(row, stem, s.parts.first == last->parts.first),
                hash(row, stem, s.parts.classes), hash(row, stem, step1));
            model_.kind = section;
            const u64 step = distance(kStepField, s.value - base, 3, hash(section, stem, base & 7));
            s.value = base + step;
            in = section;
            at = s.value;
            step1 = step;
            last = &s;
            run = (owners & 0xF) == best ? run + 1 : 0;
            owners = owners << 4 | best;
        }
    }

    // The address of a name that another program defines.
    u64 code_import(const Symbol& s, u64 value)
    {
        Name& known = all_[s.id];
        const u64 defined = resolve(known), last = known.address;
        u64 likely = defined != 0 ? defined : last;
        const u64 what = (defined != 0 ? 1u : 0u) + (last != 0 ? 2u : 0u) + (defined == last ? 4u : 0u) + (known.places.size() > 1 ? 8u : 0u);
        say(what, hash(what, s.info), hash(what, s.parts.stem), hash(what, right_ & 15));
        if (likely != 0) {
            const bool is = flag(kGlobalField, value == likely);
            right_ = right_ << 1 | (is ? 1 : 0);
            if (is) {
                known.address = value = likely;
                if (s.parts.classes != 0)
                    mates_[s.parts.first] = value;
                return value;
            }
            const u64 other = likely == last ? 0 : last;
            if (other != 0) {
                say(hash(what, 1), hash(what, s.info, 1));
                if (flag(kGlobalField, value == other))
                    return other;
            }
            for (const auto& [program, address] : known.places) {
                if (address == likely || address == other)
                    continue;
                say(hash(what, 2), hash(what, s.info, 2));
                if (flag(kGlobalField, value == address)) {
                    known.address = address;
                    return address;
                }
            }
        }
        // Near the last import of the same class, or that with the name most
        // like this one.
        const auto mate = mates_.find(s.parts.first);
        const Neighbours near = s.parts.classes != 0 && mate != mates_.end() ? Neighbours{mate->second, 16, far_, 0} : neighbours(name_at(s.name));
        const u64 base = near.alike != 0 ? near.address : far_, room = near.other - base, z = hash(near.alike, likely != 0, s.info & 15);
        const u64 between = hash(static_cast<u64>(std::bit_width(zigzag(room))), room >> 63, near.other_alike);
        say(z, hash(z, s.parts.first), hash(s.parts.first, s.info & 15), near.alike, hash(between, z), hash(between, near.alike > 3), hash(z, right_new_ & 0xFF),
            hash(s.parts.first, right_new_ & 0xFF));
        value = base + distance(kNewField, value - base, 4, s.info);
        right_new_ = right_new_ << 8 | static_cast<u64>(std::bit_width(zigzag(value - base)));
        far_ = mates_[s.parts.first] = value;
        known.address = value;
        return value;
    }
    // The imports with the names next to `name`, with how many letters they
    // begin alike: first the one more alike.
    struct Neighbours {
        u64 address = 0, alike = 0, other = 0, other_alike = 0;
    };
    Neighbours neighbours(std::string_view name) const
    {
        constexpr int kMostSteps = 100;
        Neighbours found;
        const auto look = [&](const auto& entry) {
            const u64 address = all_[entry.second].address;
            if (address == 0)
                return false;
            const auto [x, y] = std::mismatch(name.begin(), name.end(), entry.first.begin(), entry.first.end());
            const u64 alike = std::min<u64>(static_cast<u64>(x - name.begin()), 15);
            found.other = address;
            found.other_alike = alike;
            if (alike > found.alike) {
                std::swap(found.address, found.other);
                std::swap(found.alike, found.other_alike);
            }
            return true;
        };
        const auto at = names_.lower_bound(name);
        auto before = at, after = at;
        for (int k = 0; k < kMostSteps && before != names_.begin(); ++k)
            if (look(*--before))
                break;
        for (int k = 0; k < kMostSteps && after != names_.end(); ++k)
            if (look(*after++))
                break;
        return found;
    }
    // Where the first library that the program asks for has the name.
    u64 resolve(const Name& k) const
    {
        u64 address = 0;
        u32 rank = kNone;
        for (const auto& [program, value] : k.places)
            if (program < ranks_.size() && (ranks_[program] < rank || address == 0)) {
                rank = ranks_[program];
                address = value;
            }
        return address;
    }

    void code_addresses(Bytes addresses)
    {
        const std::size_t count = addresses.size() / kAddressBytes;
        // The first table: entries of its own, then those of the symbols up to
        // the second one, which begins with one entry of its own.
        std::vector<u32> owner(count, kNone);
        for (std::size_t t = 0; t < 2; ++t)
            for (std::size_t i = starts_[t], k = ends_[t]; i < (t == 0 ? std::min(starts_[1], n_) : n_) && k < count; ++i, ++k)
                owner[k] = static_cast<u32>(i);
        for (const bool symbol : {true, false}) {
            if (!symbol)
                start_locals();
            for (std::size_t k = 0; k < count; ++k) {
                if (!good_)
                    return;
                if ((owner[k] != kNone) != symbol)
                    continue;
                u64 v = 0;
                if constexpr (!kDecode)
                    v = load<u64>(&addresses[k * kAddressBytes]);
                v = symbol ? code_global(symbols_[owner[k]], v) : code_local(k, v, k < ends_[0]);
                if constexpr (kDecode)
                    store<u64>(&addresses[k * kAddressBytes], v);
            }
        }
        code_rest(addresses, count * kAddressBytes);
    }
    u64 code_global(const Symbol& s, u64 v)
    {
        const bool own = in_section(s.info) || s.info >> 16 == 0xFFF1;
        say(hash(own, s.info), hash(own, 0), hash(s.info, s.parts.stem), hash(s.info, s.way), hash(s.info, all_[s.id].places.size()), hash(own, s.parts.whole));
        if (flag(kLiteralField, v == s.value))
            return s.value;
        return code_import(s, v);
    }
    // The entries that are of no symbol: the addresses that each object file
    // uses of its functions and of its part of every section, in the order of
    // the files. In every section they go up.
    void start_locals()
    {
        last_local_.fill(0);
        entries_.fill(kZeroEntry);
        marks_.clear();
        for (std::size_t i = 0; i < n_; ++i)
            if (symbols_[i].way == kData)
                marks_.push_back({symbols_[i].value, static_cast<u32>(i)});
        std::sort(marks_.begin(), marks_.end());
        marks_.erase(std::unique(marks_.begin(), marks_.end(), [](const auto& x, const auto& y) { return x.first == y.first; }), marks_.end());
    }
    u64 code_local(std::size_t k, u64 v, bool first)
    {
        const std::size_t sections = p_->sections.size();
        std::size_t in = kDecode ? 0 : v == 0 ? kZeroEntry : std::min(section_of(v), AlphaProgram::kMostSections);
        const u64 place = k == 0 ? 0 : first ? 1 : 2, l1 = entries_[0], l2 = entries_[1], l3 = entries_[2], l4 = entries_[3];
        say(hash(place, l1), hash(place, l1, l2), hash(place, l1, l2, l3), place, hash(l1, l2, l3, l4), hash(place, l1, seen_since_), hash(l1, l2, seen_since_),
            hash(l1, k < 8 ? k : 8));
        in = field(kLocalSectionField, 5, in);
        // The sections of one object file so far.
        seen_since_ = in < AlphaProgram::kMostSections && (in <= l1 || l1 >= AlphaProgram::kMostSections) ? 0 : seen_since_;
        seen_since_ |= in < AlphaProgram::kMostSections ? u64{1} << in : 0;
        entries_ = {in, entries_[0], entries_[1], entries_[2]};
        if (in == kZeroEntry)
            return 0;
        if (in >= sections) {
            say(0);
            return number(kLocalStepField, v);
        }
        const AlphaProgram::Section& s = p_->sections[in];
        if (last_local_[in] == 0)
            last_local_[in] = s.address;
        const bool text = s.name == ".text", constants = s.name == ".rconst";
        const u64 least = last_local_[in];
        const u64 kind = text ? 1 : constants ? 2 : 0;
        const std::size_t f = kDecode || !text ? kNoEntry : function_at(v);
        const bool regular = v >= least && (text ? f != kNoEntry : !constants || (v - s.address) % 8 == 0) &&
                             (!constants || (v - s.address < (*p_)[SectionKind::kConstants].size() && (*p_)[SectionKind::kConstants].size() - (v - s.address) >= 8));
        say(hash(kind, least == s.address), kind);
        if (!flag(kLocalKindField, regular)) {
            if (!text) {
                say(kind);
                return number(kLocalStepField, v);
            }
            // Within a function, as a rule the same one in every program.
            std::size_t inside = kDecode ? 0 : static_cast<std::size_t>(std::upper_bound(functions_.begin(), functions_.end(), v) - functions_.begin());
            say(0);
            inside = static_cast<std::size_t>(number(kLocalStepField, inside));
            const u64 base = inside > 0 && inside <= functions_.size() ? functions_[inside - 1] : 0;
            say(1);
            return base + number(kLocalStepField, v - base);
        }
        const u64 value = text ? local_function(f, l1 == in) : constants ? local_constant(v, s, l1) : local_data(v, s, in, l1);
        good_ = good_ && value >= least;
        last_local_[in] = std::max(value, least) + 1;
        return value;
    }
    // The next function `f` that an object file uses, counted from the last one.
    u64 local_function(std::size_t f, bool again)
    {
        const std::size_t from = static_cast<std::size_t>(std::lower_bound(functions_.begin(), functions_.end(), last_local_[entries_[0]]) - functions_.begin());
        std::size_t at = from;
        for (u64 steps = 0, unnamed = 0; at < functions_.size(); ++at, ++steps) {
            const u64 size = function_size(at), large = static_cast<u64>(std::bit_width(size));
            const Symbol* const s = named_[at] != kNone ? &symbols_[named_[at]] : nullptr;
            const u64 g = s != nullptr ? group(named_[at]) + 1 : 0, stem = s != nullptr ? s->parts.stem : 0;
            const auto next_to = [&](std::size_t i) { return i < functions_.size() ? named_[i] == kNone ? u64{1} : u64{2} : u64{0}; };
            const u64 around = hash(next_to(at - 1), next_to(at + 1), g);
            const u64 left = std::min<u64>(unnamed, 6);
            say(hash(again, g, left), hash(again, g, size), hash(large, around, left == 0), hash(stem, size), hash(around, again, steps == 0), hash(g, stem),
                hash(around, next_to(at + 2), next_to(at - 2), left), hash(g, std::min<u64>(steps, 20)), hash(g, right_local_ & 15), hash(g, right_local_ & 255, large));
            model_.kind = g;
            const bool is = flag(kLocalFunctionField, at == f);
            if (g == 0)
                right_local_ = right_local_ << 1 | (is ? 1 : 0);
            if (is)
                break;
            unnamed += g == 0 ? 1 : 0;
        }
        return at < functions_.size() ? functions_[at] : 0;
    }
    // Where the constants of an object file begin, as what stands there says.
    u64 local_constant(u64 v, const AlphaProgram::Section& s, u64 l1)
    {
        const std::span<const u8> b = (*p_)[SectionKind::kConstants];
        const u64 from = (std::min<u64>(last_local_[entries_[0]] - s.address, b.size()) + 7) & ~u64{7}, to = v - s.address;
        u64 at = from;
        for (; at + 8 <= b.size(); at += 8) {
            const u64 now = load<u64>(&b[at]), before = at >= 8 ? load<u64>(&b[at - 8]) : 1, after = at + 16 <= b.size() ? load<u64>(&b[at + 8]) : 0;
            const u64 zeros = static_cast<u64>(std::countl_zero(before)) / 8, half = at & 8, far = static_cast<u64>(std::bit_width((at - from) >> 3));
            const u64 kind = field_detail::class_of(now & 0xFF) * 8 + field_detail::class_of(now >> 8 & 0xFF),
                      last = field_detail::class_of(before >> 56) * 8 + field_detail::class_of(before >> 48 & 0xFF);
            say(now, hash(now, zeros), hash(zeros, half), hash(zeros, half, kind), hash(far, zeros), hash(now & 0xFFFFFFFF, half), hash(now, after), before,
                hash(kind, last, half), hash(far, l1), hash(after, zeros), hash(now == 0, before == 0, after == 0, zeros), hash(kind, zeros, far), hash(before, now));
            model_.kind = zeros;
            model_.choice = static_cast<std::size_t>(far * 8);
            if (flag(kLocalConstantField, at == to))
                break;
        }
        return s.address + at;
    }
    // Where its part of another section begins: at a symbol or between two.
    u64 local_data(u64 v, const AlphaProgram::Section& s, std::size_t in, u64 l1)
    {
        const u64 from = last_local_[in], end = s.address + s.size;
        auto at = std::lower_bound(marks_.begin(), marks_.end(), std::pair<u64, u32>{from, 0});
        const Symbol none{};
        const auto symbol = [&](auto i) -> const Symbol& {
            return i >= marks_.begin() && i < marks_.end() && i->first - s.address < s.size ? symbols_[i->second] : none;
        };
        for (u64 steps = 0;; ++at, ++steps) {
            const Symbol &next = symbol(at), &last = at == marks_.begin() ? none : symbol(at - 1);
            const bool is = &next != &none;
            const u64 low = (std::max(from, &last != &none ? last.value + 1 : s.address) + 7) & ~u64{7}, high = is ? next.value : end;
            const u64 gap = static_cast<u64>(std::bit_width((std::max(high, low) - low) >> 3)), same = next.parts.last == last.parts.last ? 1 : 0;
            const u64 a = last.parts.stem, b = next.parts.stem, z = hash(in, is);
            say(hash(z, gap, steps == 0), hash(z, a, b), hash(z, a, b, same), hash(z, gap, b), hash(z, gap, a), hash(z, same, std::min<u64>(steps, 8)),
                hash(z, a, b, gap), hash(z, last.info, next.info), hash(z, allocated(next.info), steps == 0), hash(z, a, last.size, high - low),
                hash(z, last.parts.first, next.parts.first), hash(z, l1, steps == 0));
            model_.kind = in;
            const u32 what = field(kLocalPlaceField, 2, v == high && is ? 1 : v < high || !is ? 2 : 0);
            if (what == 1)
                return high;
            if (what == 0 && is)
                continue;
            say(hash(z, gap), hash(z, a, b), hash(z, a), hash(z, b), z, hash(z, gap, a), hash(z, steps == 0), hash(z, l1));
            // Behind the symbols that were passed, so that no other entry passes them again.
            const u64 value = low + distance(kLocalStepField, v - low, 3, hash(in, low & 7));
            good_ = good_ && (steps == 0 || value > last.value);
            return value;
        }
    }

    // The bytes after the last whole entry.
    void code_rest(Bytes b, std::size_t from)
    {
        for (std::size_t i = from; i < b.size(); ++i) {
            say(0);
            const u32 v = field(kLowField, 8, b[i]);
            if constexpr (kDecode)
                b[i] = static_cast<u8>(v);
        }
    }
    void write(Bytes out, std::size_t i) const
    {
        if constexpr (kDecode) {
            const Symbol& s = symbols_[i];
            u8* const p = &out[i * kSymbolBytes];
            store<u32>(p, s.name);
            store<u32>(p + 4, s.reserved);
            store<u64>(p + 8, s.value);
            store<u32>(p + 16, s.size);
            store<u32>(p + 20, s.info);
        }
    }

    u32 id_of(std::string_view text)
    {
        const auto at = names_.find(text);
        if (at != names_.end())
            return at->second;
        const u32 id = static_cast<u32>(all_.size());
        names_.emplace(text, id);
        all_.emplace_back();
        return id;
    }
    // The order in which the program's libraries are asked for a name: those it
    // names, then those that these name.
    void rank_libraries()
    {
        ranks_.assign(programs_, kNone);
        u32 rank = 0;
        std::vector<std::string_view> asked(needed_.begin(), needed_.end());
        for (std::size_t k = 0; k < asked.size() && k < 4096; ++k) {
            const auto at = libraries_.find(asked[k]);
            if (at == libraries_.end() || ranks_[at->second] != kNone)
                continue;
            ranks_[at->second] = rank++;
            for (const std::string_view s : needs_[at->second])
                asked.push_back(s);
        }
    }
    void remember()
    {
        for (const Symbol& s : symbols_) {
            Name& k = all_[s.id];
            k.info = s.info;
            k.size = s.size;
            k.way = s.way;
            if (s.way == kBorder)
                k.border = s.border;
            if (s.way == kSmall)
                k.value = s.value;
            if (in_section(s.info) && (s.info & 0xF0) != 0 && k.places.size() < kMostPlaces)
                k.places.push_back({static_cast<u32>(programs_), s.value});
        }
        std::string_view own;
        const std::span<const u8> dynamic = (*p_)[SectionKind::kDynamic];
        for (std::size_t at = 0; at + 16 <= dynamic.size(); at += 16)
            if (load<u64>(&dynamic[at]) == 14)
                own = name_at(load<u32>(&dynamic[at + 8]));
        if (!own.empty())
            libraries_.emplace(own, programs_);
        needs_.push_back(needed_);
    }

    Model model_;
    const AlphaProgram* p_ = nullptr;
    bool good_ = true;
    std::size_t n_ = 0, first_name_ = 0;
    std::array<std::size_t, 2> ends_{}, starts_{};  // of the entries without symbols in each table, and its first symbol
    std::vector<std::string_view> needed_;
    std::vector<u64> functions_, frames_;  // where the functions begin, and what they do with the stack
    std::vector<u32> named_;               // the symbol of every function, kNone for none
    u64 text_end_ = 0;
    std::vector<Symbol> symbols_;
    std::map<u64, u32> members_;              // the functions of every class with a symbol
    std::vector<std::pair<u64, u32>> marks_;  // the symbols that are no functions, by address
    std::array<u64, 32> last_local_{};        // the lowest address of the next entry in every section
    std::array<std::size_t, 4> entries_{};    // the sections of the last entries
    u64 seen_since_ = 0;
    // Of all programs so far.
    std::size_t programs_ = 0;
    std::map<std::string_view, u32> names_;  // in the names of the programs, which stay where they are
    std::vector<Name> all_;
    std::vector<u32> infos_;
    std::vector<u32> text_;  // the reserved words
    static constexpr int kRowBits = 18;
    std::vector<u32> row_ends_ = std::vector<u32>(std::size_t{1} << kRowBits);  // where some of them in a row ended last
    std::size_t followed_ = 0;                                                  // the place in them that is followed, and for how long
    u32 same_ = 0;
    std::map<u64, u64> mates_;  // the last import of every class
    u64 far_ = 0, right_ = 0, right_text_ = 0, right_local_ = 0, right_new_ = 0;
    std::map<std::string_view, std::size_t> libraries_;
    std::vector<std::vector<std::string_view>> needs_;
    std::vector<u32> ranks_;
};

// The programs in an order in which a library stands before those that need it.
inline std::vector<std::size_t> libraries_first(std::span<const AlphaProgram* const> programs)
{
    const auto text = [](const AlphaProgram& p, u64 at) {
        const std::span<const u8> names = p[SectionKind::kStrings];
        std::size_t end = static_cast<std::size_t>(std::min<u64>(at & 0xffffffffu, names.size()));
        const std::size_t from = end;
        while (end < names.size() && names[end] != 0 && end - from < 4096)
            ++end;
        return std::string_view(reinterpret_cast<const char*>(names.data()) + from, end - from);
    };
    std::map<std::string_view, std::size_t> made;
    std::vector<std::vector<std::string_view>> needs(programs.size());
    for (std::size_t i = 0; i < programs.size(); ++i) {
        const std::span<const u8> dynamic = (*programs[i])[SectionKind::kDynamic];
        for (std::size_t at = 0; at + 16 <= dynamic.size(); at += 16) {
            const u64 tag = load<u64>(&dynamic[at]), v = load<u64>(&dynamic[at + 8]);
            if (tag == 14)
                made.emplace(text(*programs[i], v), i);
            if (tag == 1)
                needs[i].push_back(text(*programs[i], v));
        }
    }
    std::vector<std::size_t> order, next(programs.size(), 0), open;
    std::vector<u8> seen(programs.size(), 0);
    for (std::size_t i = 0; i < programs.size(); ++i) {
        if (seen[i] != 0)
            continue;
        seen[i] = 1;
        open.push_back(i);
        while (!open.empty()) {
            const std::size_t p = open.back();
            if (next[p] == needs[p].size()) {
                order.push_back(p);
                open.pop_back();
                continue;
            }
            const auto at = made.find(needs[p][next[p]++]);
            if (at != made.end() && seen[at->second] == 0) {
                seen[at->second] = 1;
                open.push_back(at->second);
            }
        }
    }
    return order;
}

// Writes the table .msym as the linker makes it, which follows from the
// others: for every symbol the hash of its name, and the number of the first
// relocation (.rel.dyn) that names it, times 256, or 0 for none; then zeros.
// False where `out` is shorter than the symbols ask for.
inline bool write_name_table(std::span<const u8> symbols, std::span<const u8> names, std::span<const u8> relocations, std::span<u8> out)
{
    const std::vector<u32> hashes = object_detail::name_hashes(symbols, names);
    std::vector<u32> first(hashes.size(), 0);
    for (std::size_t i = 1; i < relocations.size() / object_detail::kRelocationBytes; ++i)
        if (const u32 symbol = load<u32>(&relocations[i * object_detail::kRelocationBytes + 8]) >> 8; symbol < first.size() && first[symbol] == 0)
            first[symbol] = static_cast<u32>(i);
    if (out.size() / 8 < hashes.size())
        return false;
    std::fill(out.begin(), out.end(), u8{0});
    for (std::size_t i = 0; i < hashes.size(); ++i) {
        store<u32>(&out[i * 8], hashes[i]);
        store<u32>(&out[i * 8 + 4], first[i] << 8);
    }
    return true;
}

}  // namespace alpha_symbol_detail
}  // namespace flz::detail
