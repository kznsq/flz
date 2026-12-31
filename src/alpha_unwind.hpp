// The table of functions (.pdata) and the unwind records (.xdata) of ECOFF
// programs for Alpha processors, coded together, function by function, in one
// stream for all programs of an input.
//
// An entry of .pdata holds the distance of a function's start from the table
// and the distance of its unwind record from the place that names it, whose
// lowest two bits are flags. The linker writes the entries in the order of the
// code, and the records in the order of the entries, one after another: an
// object file's records start at a multiple of 16 bytes, so 8 zeros may lie
// between two of them. So for a function there is to say only whether it has a
// record, what the record holds and how far the next function is; places and
// distances follow. The last entry stands for the end of .text; where the
// table's size would not be a multiple of 16, an entry of zeros follows it.
// What does not fit (an entry whose start is not where the function before it
// ends, a record that is not further on in .xdata) is coded byte by byte.
//
// A record has 8 bytes: flags, where the return address is kept, a bit for
// each floating-point register saved and one for each other, the room on the
// stack in units of 8 bytes (2 bytes), the number of the instruction that makes
// it, and how many instructions the function starts with. Everything else in
// .xdata (addresses of handlers, a table at its end) is coded as words of 8
// bytes: the address or the size of a section, or the distance of the global
// pointer from its address, and how far the word is from that.
//
// The fields are coded by the model of field_model.hpp, in whole numbers.
#pragma once

#include <algorithm>
#include <array>
#include <bit>
#include <cstddef>
#include <cstdint>
#include <span>
#include <type_traits>
#include <vector>

#include "alpha_sections.hpp"
#include "field_model.hpp"

namespace flz::detail {
namespace alpha_unwind_detail {

using field_detail::FieldModel;
using field_detail::FieldSettings;
using object_detail::load32;
using object_detail::load64;
using object_detail::store32;
using object_detail::store64;
using word_detail::hash;

inline constexpr std::size_t kEntryBytes = object_detail::kProcedureBytes, kRecordBytes = 8, kWordBytes = 8;

// What is coded of an entry of .pdata.
struct Function {
    std::uint64_t token = 0;                          // of all below, hashed
    std::uint32_t step = 0;                           // from its start to that of the next one
    std::array<std::uint8_t, kRecordBytes> record{};  // zeros when it has none
    std::uint8_t kind = 0;
};

// An entry's kind: how its record is found. kFlagged is added when the flags
// beside the distance are not zero.
enum Kind : std::uint8_t { kNoRecord, kNextRecord, kAfterZeros, kAfterWords, kOdd, kEmpty, kFlagged = 8 };

inline constexpr FieldSettings kSettings{
    .contexts = 32, .last_pace = 6, .node_fields = 32, .by_choice = true, .field_in_contexts = true, .refiner_bits = 12, .fine = true, .others = 2, .first_weight = 500};

// Codes the tables of one file after another. With kDecode, `in` is what the
// encoder wrote to `out`.
template <bool kDecode> class UnwindCoder {
public:
    using Byte = std::conditional_t<kDecode, std::uint8_t, const std::uint8_t>;

    // `bits`: table_bits() of the number of entries of all tables together, the
    // same for both ways.
    UnwindCoder(int bits, std::vector<std::uint8_t>* out, std::span<const std::uint8_t> in) : model_(bits, out, in)
    {
        for (Match& m : matches_)
            m.heads.assign(std::size_t{1} << kMatchBits, 0);
        functions_.reserve(1 << 12);
    }
    // The binary logarithm of the number of buckets per context.
    static constexpr int table_bits(std::uint64_t entries) { return std::clamp(static_cast<int>(std::bit_width(entries)) - 1, 10, 16); }
    // About the bytes that it takes for `entries` entries.
    static constexpr std::uint64_t bytes(std::uint64_t entries)
    {
        return FieldModel<kDecode, kSettings>::bytes(table_bits(entries)) + (sizeof(std::uint32_t) * kMatches << kMatchBits) + 2 * sizeof(Function) * entries;
    }

    // The two sections of a program, either of which may be empty; reads them, or
    // writes them with kDecode. False when the stream makes no sense.
    bool code(const AlphaProgram& program, std::span<Byte> procedures, std::span<Byte> unwind)
    {
        const AlphaProgram::Section table = program.find(SectionKind::kProcedures), records = program.find(SectionKind::kUnwind), text = program.find(SectionKind::kCode);
        const std::size_t count = procedures.size() / kEntryBytes;
        ++file_;
        std::uint64_t here = text.address;
        const std::uint64_t end = text.address + text.size;
        const auto start_of = [&](std::size_t i) { return table.address + extended(load32(&procedures[i * kEntryBytes])); };
        // How far entry `i` starts from `here`; 0 when that cannot be said as a step.
        const auto step_to = [&](std::size_t i) -> std::uint32_t {
            if (kDecode || i >= count || load64(&procedures[i * kEntryBytes]) == 0 || start_of(i) - here > kLongestStep)
                return 0;
            return static_cast<std::uint32_t>(start_of(i) - here);
        };
        Function before;  // stands for what precedes the first function
        before.step = step_to(0);
        so_far_ = kBeforeFirst;
        latest_ = latest2_ = 0;
        code_step(before, 0);
        here += before.step;
        next_ = 0;
        for (std::size_t i = 0; i < count; ++i) {
            Byte* const entry = &procedures[i * kEntryBytes];
            Function f;
            std::uint64_t target = 0;  // of the record in .xdata
            std::uint32_t flags = 0;
            if constexpr (!kDecode) {
                const std::uint32_t distance = load32(entry + 4);
                flags = distance & 3;
                target = table.address + i * kEntryBytes + 4 + extended(distance - flags) - records.address;
                f.kind = load64(entry) == 0                                                                                                        ? kEmpty
                         : start_of(i) != here                                                                                                     ? kOdd
                         : distance == flags                                                                                                       ? kNoRecord
                         : target < next_ || (target - next_) % kWordBytes != 0 || target > unwind.size() || unwind.size() - target < kRecordBytes ? kOdd
                         : target == next_                                                                                                         ? kNextRecord
                         : target - next_ == kWordBytes && load64(&unwind[next_]) == 0                                                             ? kAfterZeros
                                                                                                                                                   : kAfterWords;
                if (f.kind < kOdd && flags != 0)
                    f.kind |= kFlagged;
            }
            set_out(here == end);
            f.kind = static_cast<std::uint8_t>(code_kind(f, std::min<std::size_t>(count - 1 - i, 3)));
            const std::uint8_t kind = f.kind & 7;
            if (kind > kEmpty || (f.kind > kFlagged && kind >= kOdd))
                return false;
            if ((f.kind & kFlagged) != 0)
                flags = plain_field(kFlagsField, 2, flags, 0);
            if (kind == kEmpty || kind == kOdd) {
                std::uint8_t bytes[kEntryBytes] = {};
                if (kind == kOdd)
                    for (std::size_t k = 0; k < kEntryBytes; ++k)
                        bytes[k] = code_byte(kDecode ? std::uint8_t{0} : entry[k]);
                if constexpr (kDecode)
                    std::copy(std::begin(bytes), std::end(bytes), entry);
                here = kind == kOdd ? start_of(i) : here;
            } else {
                if constexpr (kDecode)
                    store32(entry, static_cast<std::uint32_t>(here - table.address));
                std::uint32_t distance = 0;
                if (kind != kNoRecord) {
                    std::size_t gap = kind == kAfterWords   ? code_number(kDecode ? 0 : static_cast<std::size_t>(target - next_) / kWordBytes)
                                      : kind == kAfterZeros ? 1
                                                            : 0;
                    if (next_ > unwind.size() || gap > (unwind.size() - next_) / kWordBytes || unwind.size() - next_ - gap * kWordBytes < kRecordBytes)
                        return false;
                    for (; gap > 0; --gap, next_ += kWordBytes)
                        if (kind == kAfterWords)
                            code_word(program, &unwind[next_]);
                        else if constexpr (kDecode)
                            store64(&unwind[next_], 0);
                    distance = static_cast<std::uint32_t>(records.address + next_ - (table.address + i * kEntryBytes + 4));
                    if constexpr (!kDecode)
                        std::copy_n(&unwind[next_], kRecordBytes, f.record.begin());
                    code_record(f);
                    if constexpr (kDecode)
                        std::copy(f.record.begin(), f.record.end(), &unwind[next_]);
                    next_ += kRecordBytes;
                }
                if constexpr (kDecode)
                    store32(entry + 4, (distance & ~std::uint32_t{3}) | flags);
            }
            if (kind != kEmpty) {
                f.step = step_to(i + 1);
                const std::uint64_t left = end - here;
                code_step(f, count - 1 - i <= 2 && left <= kLongestStep ? static_cast<std::uint32_t>(left) : 0);
                here += f.step;
            }
            pass(f);
        }
        for (std::size_t k = count * kEntryBytes; k < procedures.size(); ++k)
            code_byte_at(procedures, k);
        for (; unwind.size() - next_ >= kWordBytes; next_ += kWordBytes)
            code_word(program, &unwind[next_]);
        for (; next_ < unwind.size(); ++next_)
            code_byte_at(unwind, next_);
        return true;
    }
    void finish() { model_.finish(); }

private:
    // The fields. The bytes of a record are fields of their own, in the order
    // of kRecordOrder.
    enum Field : std::size_t {
        kKindField,
        kFlagsField,
        kRecordField,
        kSizeField = kRecordField + kRecordBytes,
        kHighField,
        kLowField,
        kRestField,
        kNumberField,
        kBaseField,
        kBytesField,
        kWordField,
        kByteField
    };
    // The flags, the instruction that makes room, the registers saved, the
    // instructions at the start, then the rest: each says most of those after
    // it.
    static constexpr std::array<std::size_t, kRecordBytes> kRecordOrder{0, 6, 3, 7, 1, 2, 5, 4};
    static constexpr std::size_t kMatches = 5;
    static constexpr std::array<std::size_t, kMatches> kMatchLengths{16, 8, 4, 2, 1};
    static constexpr int kMatchBits = 16;
    static constexpr std::uint32_t kLongestStep = 0x7fffffff;
    static constexpr std::uint64_t kBeforeFirst = 77;  // in place of what was coded of a function

    // Functions that go on as others did after the same ones.
    struct Match {
        std::vector<std::uint32_t> heads;
        std::size_t place = 0;
        std::uint32_t length = 0, missed = 0;
        bool agrees = false;  // with what is coded of the function so far
    };
    static std::uint64_t extended(std::uint32_t v) { return static_cast<std::uint64_t>(std::int64_t{static_cast<std::int32_t>(v)}); }
    static std::uint64_t bits_of(std::uint32_t v) { return static_cast<std::uint64_t>(std::bit_width(v)); }

    void clear()
    {
        added_ = 0;
        model_.expected = {};
        model_.kind = model_.choice = 0;
    }
    void add(std::uint64_t h)
    {
        model_.context[added_] = hash(added_, h);
        ++added_;
    }
    std::uint32_t coded(Field field, std::size_t part, int bits, std::uint32_t value)
    {
        while (added_ < kSettings.contexts)
            add(0);
        const std::size_t set = (field + part) * 64;
        const auto& r = seen_.record;
        model_.others = {set + size_, set + static_cast<std::size_t>(std::popcount(r[3])) * 7 + std::min<std::size_t>(r[6], 6)};
        return model_.code(field + part, bits, kDecode ? 0u : value);
    }
    // A field that hardly occurs, after what `context` says.
    std::uint32_t plain_field(Field field, int bits, std::uint32_t value, std::uint64_t context)
    {
        clear();
        add(0);
        add(context);
        add(hash(context, plain_));
        add(hash(context, plain_, plain2_));
        const std::uint32_t v = coded(field, 0, bits, value);
        plain2_ = plain_;
        plain_ = hash(field, v);
        return v;
    }
    std::uint8_t code_byte(std::uint8_t v) { return static_cast<std::uint8_t>(plain_field(kByteField, 8, v, 0)); }
    void code_byte_at(std::span<Byte> bytes, std::size_t k)
    {
        const std::uint8_t v = code_byte(kDecode ? std::uint8_t{0} : bytes[k]);
        if constexpr (kDecode)
            bytes[k] = v;
        (void)v;
    }
    // A number, seven bits at a time.
    std::size_t code_number(std::size_t v)
    {
        std::size_t n = 0;
        for (int shift = 0; shift < 35; shift += 7) {
            const std::uint32_t part = plain_field(kNumberField, 8, static_cast<std::uint32_t>((v & 127) | (v > 127 ? 128 : 0)), static_cast<std::uint64_t>(shift));
            n |= static_cast<std::size_t>(part & 127) << shift;
            v >>= 7;
            if ((part & 128) == 0)
                break;
        }
        return n;
    }

    // What a word may be close to: 0, or the address or the size of a section,
    // or how far the global pointer is from it.
    static std::uint64_t base_of(const AlphaProgram& p, std::uint32_t base)
    {
        const std::size_t k = (base - 1) / 3;
        if (base == 0 || k >= kSectionNames.size())
            return 0;
        const AlphaProgram::Section s = p.find(static_cast<SectionKind>(k));
        if (s.size == 0)
            return 0;
        return base % 3 == 1 ? s.address : base % 3 == 2 ? s.size : p.global_pointer - s.address;
    }
    void code_word(const AlphaProgram& program, Byte* word)
    {
        constexpr std::uint64_t kNear = 4096;
        std::uint32_t base = 0;
        std::uint64_t v = 0, delta = 0;
        if constexpr (!kDecode) {
            v = load64(word);
            const auto away = [&](std::uint32_t b) { return object_detail::zigzag(v - base_of(program, b)); };
            for (std::uint32_t b = 1; b <= 3 * kSectionNames.size(); ++b)
                if (base_of(program, b) != 0 && away(b) < std::min(away(base), kNear))
                    base = b;
            delta = away(base);
        }
        base = plain_field(kBaseField, 6, base, 0);
        const std::uint32_t bytes = plain_field(kBytesField, 4, static_cast<std::uint32_t>(std::bit_width(delta) + 7) / 8, base);
        std::uint64_t d = 0;
        for (std::uint32_t k = 0; k < std::min<std::uint32_t>(bytes, 8); ++k)
            d |= std::uint64_t{plain_field(kWordField, 8, static_cast<std::uint32_t>(delta >> (8 * k) & 255), k)} << (8 * k);
        if constexpr (kDecode)
            store64(word, base_of(program, base) + object_detail::unzigzag(d));
    }

    const Function& back(std::size_t n) const { return functions_.size() >= n ? functions_[functions_.size() - n] : none_; }
    void set_out(bool at_end)
    {
        so_far_ = at_end ? 1 : 0;
        latest_ = latest2_ = 0;
        size_ = 0;
        seen_ = Function{};
        std::uint64_t h = 0;
        for (std::size_t n = 1; n <= after_.size(); ++n)
            after_[n - 1] = h = hash(h, back(n).token);
        for (Match& m : matches_)
            m.agrees = m.length != 0;
    }
    // What all fields of a function have for contexts.
    void set_common()
    {
        clear();
        const Function &p1 = back(1), &p2 = back(2);
        const std::uint64_t record = load64(p1.record.data()), p = so_far_;
        add(0);
        add(p);
        for (const std::size_t n : {0u, 1u, 2u, 3u, 5u})
            add(hash(p, after_[n]));
        add(latest_);
        add(hash(latest_, latest2_));
        add(hash(p, record));
        add(hash(p, p1.step));
        add(hash(p, last_record_));
        add(hash(p, p1.kind, p2.kind));
        add(hash(latest_, p1.step));
        add(hash(latest_, file_));
        add(hash(p, p2.token));
    }
    // Hands what the matches expect of a field to the model; `value` takes it
    // from a function.
    template <class Value> void expect(const Value& value)
    {
        std::size_t e = 0;
        std::array<std::uint32_t, kMatches> used{};
        std::size_t kind = 0;
        for (std::size_t m = 0; m < kMatches; ++m) {
            const Match& match = matches_[m];
            if (!match.agrees)
                continue;
            kind = std::max(kind, kMatches - m);
            const std::uint32_t v = value(functions_[match.place]);
            if (std::find(used.begin(), used.begin() + static_cast<std::ptrdiff_t>(e), v) != used.begin() + static_cast<std::ptrdiff_t>(e))
                continue;
            used[e++] = v;
            model_.expected[m] = {v, static_cast<int>(std::min<std::uint32_t>(match.length, 7) * 4 + std::min<std::uint32_t>(match.missed, 3))};
        }
        model_.kind = kind * 4 + ((back(1).kind & 7) != kNoRecord ? 2 : 0) + ((back(2).kind & 7) != kNoRecord ? 1 : 0);
    }
    // After a field was coded as `v`.
    template <class Value> void note(const Value& value, Field field, std::size_t part, std::uint32_t v)
    {
        for (Match& m : matches_)
            m.agrees = m.agrees && value(functions_[m.place]) == v;
        so_far_ = hash(so_far_, v, field + part);
        latest2_ = latest_;
        latest_ = hash(v, field + part);
    }

    std::uint32_t code_kind(const Function& f, std::size_t left)
    {
        const auto value = [](const Function& x) { return std::uint32_t{x.kind}; };
        const Function &p1 = back(1), &p2 = back(2), &p3 = back(3), &p4 = back(4);
        set_common();
        expect(value);
        const std::uint64_t odd = next_ / kRecordBytes % 2;  // whether an object file's records could end here
        add(hash(left, so_far_, odd));
        add(kinds_ & 0xff);
        add(kinds_ & 0xffff);
        add(hash(bits_of(p1.step), bits_of(p2.step), bits_of(p3.step), kinds_ & 0xfff));
        add(hash(p1.step, kinds_ & 0xffff));
        add(hash(p1.step, p2.step, p3.step));
        add(hash(kinds_ & 0xfff, file_));
        add(hash(p1.step, p2.step, p3.step, p4.step));
        add(hash(odd, so_far_, kinds_ & 0xf));
        model_.choice = static_cast<std::size_t>(odd);
        const std::uint32_t v = coded(kKindField, 0, 4, f.kind);
        note(value, kKindField, 0, v);
        return v;
    }
    void code_record(Function& f)
    {
        for (std::size_t part = 0; part < kRecordBytes; ++part) {
            const std::size_t k = kRecordOrder[part];
            const auto value = [k](const Function& x) { return std::uint32_t{x.record[k]}; };
            set_common();
            expect(value);
            const auto& r = seen_.record;
            const std::uint64_t saved = r[3], set = r[6], prologue = r[7], room = r[4] | std::uint64_t{r[5]} << 8, more = static_cast<std::uint64_t>(std::popcount(r[3])),
                                p1 = before_[0].record[k], p2 = before_[1].record[k], extra = prologue - set;
            add(hash(saved, set));
            add(hash(saved, prologue));
            add(hash(saved, set, prologue));
            add(hash(set, prologue));
            add(hash(extra, saved));
            add(hash(saved, room));
            add(hash(extra, more, r[2]));
            add(hash(latest_, p1));
            add(hash(latest_, p1, p2));
            add(hash(so_far_, p1));
            add(hash(p1, file_));
            add(hash(saved, prologue, bits_of(back(1).step)));
            model_.choice = saved;
            f.record[k] = seen_.record[k] = static_cast<std::uint8_t>(coded(kRecordField, part, 8, f.record[k]));
            note(value, kRecordField, part, f.record[k]);
        }
        last_record_ = load64(f.record.data());
        before_[1] = before_[0];
        before_[0] = f;
    }
    // The step to the next function: how many bits it has without the lowest
    // four, those below the first of them, and the lowest four. `likely`: what
    // is left to the end of the code when that is near, or 0.
    void code_step(Function& f, std::uint32_t likely)
    {
        const std::uint32_t step = f.step;
        const auto size_of = [](std::uint32_t s) { return static_cast<std::uint32_t>(std::bit_width(s >> 4)); };
        std::uint32_t got = 0;
        bool still = likely != 0;
        const auto one = [&](Field field, int bits, auto part_of) {
            const auto value = [&](const Function& x) { return part_of(x.step); };
            set_common();
            expect(value);
            const auto& r = seen_.record;
            const std::uint64_t saved = r[3], room = r[4] | std::uint64_t{r[5]} << 8, which = hash(size_, field), kinds = kinds_ & 0xffff;
            const Function &p1 = back(1), &p2 = back(2), &p3 = back(3);
            add(hash(saved, room, which));
            add(hash(saved, r[7], which));
            add(hash(saved, r[6], which));
            add(hash(room, r[6] | std::uint64_t{r[7]} << 8, which));
            add(hash(which, kinds));
            add(hash(so_far_, kinds));
            add(hash(so_far_, bits_of(p1.step), bits_of(p2.step), bits_of(p3.step)));
            add(hash(which, p1.step, p2.step));
            add(hash(which, file_));
            add(hash(which, f.kind & 7, p1.step));
            add(hash(which, saved, room / 4));
            model_.choice = size_ * 2 + ((f.kind & 7) != kNoRecord ? 1 : 0);
            if (still)
                model_.expected[kMatches] = {part_of(likely), 0};
            const std::uint32_t v = coded(field, 0, bits, part_of(step));
            still = still && v == part_of(likely);
            note(value, field, 0, v);
            return v;
        };
        size_ = one(kSizeField, 5, size_of);
        if (size_ > 27)
            size_ = 27;  // a damaged stream
        if (size_ > 0)
            got = 1;
        for (int left = static_cast<int>(size_) - 1; left > 0;) {
            const int bits = std::min(left, 8);
            left -= bits;
            const std::uint32_t mask = (1u << bits) - 1;
            got = got << bits | one(got == 1 ? kHighField : kLowField, bits, [&](std::uint32_t s) { return s >> 4 >> left & mask; });
        }
        got = got << 4 | one(kRestField, 4, [](std::uint32_t s) { return s & 15; });
        f.step = got;
    }
    // Everything of a function is coded: the matches move on.
    void pass(Function& f)
    {
        f.token = hash(f.step, load64(f.record.data()), f.kind == kAfterZeros ? std::uint8_t{kNextRecord} : f.kind);
        functions_.push_back(f);
        kinds_ = kinds_ << 4 | f.kind;
        const std::size_t size = functions_.size();
        for (std::size_t k = 0; k < kMatches; ++k) {
            Match& m = matches_[k];
            if (m.length != 0) {
                if (functions_[m.place].token == f.token) {
                    ++m.length;
                    ++m.place;
                    if (m.missed != 0 && m.length % 8 == 0)
                        --m.missed;
                } else if (m.length >= 8 && m.missed < 4) {
                    ++m.missed;
                    ++m.place;
                    m.length = 1 + m.length / 4;
                } else {
                    m.length = 0;
                }
            }
            const std::size_t need = kMatchLengths[k];
            if (size < need)
                continue;
            std::uint64_t h = 0;
            for (std::size_t n = 1; n <= need; ++n)
                h = hash(h, functions_[size - n].token);
            std::uint32_t& head = m.heads[static_cast<std::size_t>(h >> (64 - kMatchBits))];
            if (m.length == 0 && head != 0) {
                std::size_t n = 1;
                while (n <= need && functions_[head - n].token == functions_[size - n].token)
                    ++n;
                if (n > need) {
                    m.place = head;
                    m.length = 1;
                    m.missed = 0;
                }
            }
            head = static_cast<std::uint32_t>(size);
        }
    }

    FieldModel<kDecode, kSettings> model_;
    std::size_t added_ = 0;                 // contexts of the field at hand
    std::uint64_t plain_ = 0, plain2_ = 0;  // the last fields that `plain_field` coded
    std::vector<Function> functions_;       // of all files
    std::array<Match, kMatches> matches_;
    std::size_t next_ = 0;    // where the next record is due in .xdata
    std::uint64_t file_ = 0;  // its number
    const Function none_{};
    // Of the function at hand: what is coded of it, all together and the last
    // two fields; the tokens of those before, one, two and so on.
    std::uint64_t so_far_ = 0, latest_ = 0, latest2_ = 0;
    std::array<std::uint64_t, 6> after_{};
    std::uint32_t size_ = 0;  // of its step in bits
    Function seen_;
    // Of those before: the last two with a record, and the kinds of the last ones.
    std::array<Function, 2> before_;
    std::uint64_t last_record_ = 0, kinds_ = 0;
};

}  // namespace alpha_unwind_detail
}  // namespace flz::detail
