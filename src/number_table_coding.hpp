// Binary data coded byte by byte as tables of numbers: what the data sections
// of programs and libraries hold, above all the tables that turn one character
// set into another.
//
// It is the coding of record_coding.hpp with three things more. The data is
// divided into stretches, each with a layout of its own: how long its records
// are, and which of its bytes make a number. The bytes of a number are coded
// from the highest to the lowest, so that each says what to expect of the
// next. And tables that follow from earlier ones, lists of ranges, and tables
// that hold every number once are foreseen by rules of their own
// (number_tables.hpp).
//
// The encoder looks for such tables (table_finder.hpp) and chooses the
// stretches (stretch_choice.hpp); the plan it makes goes before the data.
//
// Region of kind kNumberTables (format.hpp), after the code region table: a
// byte with the binary logarithm of the number of the model's buckets per
// context, then, to the end, one range-coded stream: the plan, a sequence of
// numbers (PlanCoder), and the bytes of the data that lie outside the runs of
// zeros that the plan names. The model computes in whole numbers only.
#pragma once

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <memory>
#include <span>
#include <string>
#include <type_traits>
#include <utility>
#include <vector>

#include "field_model.hpp"
#include "number_tables.hpp"
#include "record_coding.hpp"
#include "sample_coding.hpp"

namespace flz::detail {
namespace number_table_detail {

using field_detail::class_of;
using field_detail::Expected;
using field_detail::FieldModel;
using field_detail::FieldSettings;
using field_detail::Match;
using word_detail::hash;
using u64 = std::uint64_t;

inline constexpr FieldSettings kTableSettings = [] {
    FieldSettings s = record_detail::kWideSettings2;
    s.contexts = 48;
    s.others = 1;
    s.counted = true;
    return s;
}();

using record_detail::kMinTableBits;
using record_detail::place_bits;
using record_detail::table_bits;

// The rules of the format for a plan: it has at most kMostItems of a kind, a
// table that a run follows from has at most kMostTable numbers, and reading
// all of them takes no more than some steps for each byte of the data.
inline constexpr u64 kMostTable = u64{1} << 17;
inline constexpr u64 kMostItems = u64{1} << 20;  // of each kind in a plan
constexpr u64 most_steps(u64 bytes) { return (u64{1} << 24) + 32 * bytes; }

// What reading a run takes, and what a table does that holds each number once.
constexpr u64 steps_of(const TableRun& r) { return r.goes_on ? 1 : r.size + r.count + 2 * u64{kNoNumber}; }
inline constexpr u64 kOnceSteps = kNoNumber;

// Leaves out the runs and tables that the rules above have no room for: runs
// that follow from too large a table, and, where all together take too many
// steps, those that foresee the fewest numbers. A run goes with those that go
// on with what it has learned. `big_once` says something about each of `once`.
inline void keep_to_rules(std::vector<TableRun>& runs, std::vector<OnceTable>& once, std::vector<bool>& big_once, u64 size)
{
    struct Item {
        u64 numbers = 0, steps = 0;
        std::size_t first = 0, last = 0;  // of the runs, or of the tables after them
        bool fits = true;
    };
    std::vector<Item> items;
    for (std::size_t k = 0; k < runs.size(); ++k) {
        if (k == 0 || !runs[k].goes_on)
            items.push_back({0, 0, k, k, true});
        Item& i = items.back();
        i.numbers += runs[k].count;
        i.steps += steps_of(runs[k]);
        i.last = k + 1;
        i.fits = i.fits && runs[k].size <= kMostTable && runs[k].before <= kMostTable;
    }
    for (std::size_t k = 0; k < once.size(); ++k)
        items.push_back({once[k].count, kOnceSteps, runs.size() + k, runs.size() + k + 1, true});
    std::stable_sort(items.begin(), items.end(), [](const Item& a, const Item& b) { return a.numbers > b.numbers; });
    std::vector<bool> kept(runs.size() + once.size());
    u64 steps = 0;
    for (const Item& i : items)
        if (i.fits && i.steps <= most_steps(size) - steps) {
            steps += i.steps;
            std::fill(kept.begin() + static_cast<std::ptrdiff_t>(i.first), kept.begin() + static_cast<std::ptrdiff_t>(i.last), true);
        }
    std::size_t left = 0;
    for (std::size_t k = 0; k < runs.size(); ++k)
        if (kept[k])
            runs[left++] = TableRun(runs[k]);
    const std::size_t all = runs.size();
    runs.resize(left);
    left = 0;
    for (std::size_t k = 0; k < once.size(); ++k)
        if (kept[all + k]) {
            big_once[left] = static_cast<bool>(big_once[k]);
            once[left++] = OnceTable(once[k]);
        }
    once.resize(left);
    big_once.resize(left);
}

// The bytes that unpacking `size` bytes takes beside them.
constexpr u64 memory(u64 size, int bits)
{
    return FieldModel<true, kTableSettings>::bytes(bits) + (u64{12} << place_bits(size)) + size + (u64{1} << 22);
}

constexpr unsigned width_of(NumberKind k)
{
    return k == NumberKind::kBytes ? 1u : k == NumberKind::kFours ? 4u : k == NumberKind::kEights ? 8u : 2u;
}
constexpr bool highest_first(NumberKind k) { return k == NumberKind::kBytes || k == NumberKind::kBigPairs || k == NumberKind::kBigRanges; }

// Where the byte of the data is that is coded at place `i` of the stretch from
// `begin` to `end`: a number that the stretch cuts stays as it is.
constexpr std::size_t place_of(std::size_t i, std::size_t begin, std::size_t end, NumberKind kind)
{
    const std::size_t width = width_of(kind), first = begin + (i - begin) / width * width;
    return highest_first(kind) || first + width > end ? i : first + width - 1 - (i - first);
}

// Whether the plan, with `zeros`, is one that data of `size` bytes can have,
// so that nothing is looked up that is not known yet.
inline bool is_sound(const TablePlan& plan, const std::vector<SampleRange>& zeros, u64 size)
{
    const u64 numbers = size / 2;
    if (plan.stretches.empty() || plan.stretches[0].begin != 0 || std::max({plan.stretches.size(), plan.runs.size(), plan.once.size(), zeros.size()}) > kMostItems)
        return false;
    for (std::size_t s = 0; s < plan.stretches.size(); ++s) {
        const TableStretch& x = plan.stretches[s];
        if (x.begin >= size || x.length == 1 || x.length > kMaxStretchRecord || (s != 0 && x.begin <= plan.stretches[s - 1].begin))
            return false;
    }
    const auto lies_before = [](const RangeList& l, u64 at) { return l.count <= at / 3 && l.at <= at - 3 * l.count; };
    u64 steps = 0, end = 0;
    std::size_t in = 0, next_zeros = 0;  // the stretch that a run begins in, and the first zeros that end behind its begin
    for (const TableRun& r : plan.runs) {
        if (r.at < end || r.count == 0 || r.at > numbers || r.count > numbers - r.at)
            return false;
        end = r.at + r.count;
        while (in + 1 < plan.stretches.size() && plan.stretches[in + 1].begin <= 2 * r.at)
            ++in;
        while (next_zeros < zeros.size() && zeros[next_zeros].end <= 2 * r.at)
            ++next_zeros;
        // It begins with a whole number, and none of its numbers is left out.
        if ((2 * r.at - plan.stretches[in].begin) % width_of(plan.stretches[in].numbers) != 0 || (next_zeros < zeros.size() && zeros[next_zeros].begin < 2 * end))
            return false;
        if (r.goes_on ? &r == plan.runs.data() : r.size > kMostTable || r.size > r.at || r.from > r.at - r.size || !lies_before(r.keys, r.at) || !lies_before(r.earlier_keys, r.at))
            return false;
        steps += steps_of(r);
        if (steps > most_steps(size) || r.before > kMostTable || r.empty > kNoNumber || r.skipped > kNoNumber)
            return false;
    }
    end = 0;
    for (const OnceTable& t : plan.once) {
        steps += kOnceSteps;
        if (t.at < end || t.count == 0 || t.at > numbers || t.count > numbers - t.at || t.least > t.most || t.most >= kNoNumber || steps > most_steps(size))
            return false;
        end = t.at + t.count;
    }
    end = 0;
    for (const SampleRange& z : zeros) {
        if (z.begin < end || z.end <= z.begin || z.end > size)
            return false;
        end = z.end;
    }
    return true;
}

// Whether PlanCoder has words for the plan: a run that goes on has the tables of
// the one before it, and the lists of keys lie where they are looked for.
inline bool can_be_told(const TablePlan& plan)
{
    for (std::size_t k = 0; k < plan.runs.size(); ++k) {
        const TableRun& r = plan.runs[k];
        if (r.goes_on) {
            if (k == 0)
                return false;
            const TableRun& before = plan.runs[k - 1];
            if (r.from != before.from || r.size != before.size || r.skipped != before.skipped || r.keys != before.keys || r.earlier_keys != before.earlier_keys)
                return false;
        } else if (r.from > r.at || (r.keys.count != 0 && (r.keys.at > r.at || r.keys.table < r.keys.at)) ||
                   (r.earlier_keys.count != 0 && (r.earlier_keys.at > r.from || r.earlier_keys.table < r.earlier_keys.at))) {
            return false;
        }
    }
    return true;
}

// Codes the numbers of a plan with the model that codes the data after it:
// seven bits a byte, the lowest first, told by what the number is and by those
// before it of the same meaning.
template <bool kDecode, class Model> class PlanCoder {
public:
    // `size`: that of the data.
    PlanCoder(Model& model, u64 size) : model_(model), size_(size) {}

    // Codes `plan` and `zeros`, or reads them; false for numbers that are none of a plan.
    bool code(TablePlan& plan, std::vector<SampleRange>& zeros)
    {
        return list(kStretches, plan.stretches, [&](TableStretch& s, u64& last) {
                   u32 kind = static_cast<u32>(s.numbers);
                   const u64 before = last;
                   ahead(kBegin, s.begin, last);
                   number(kLength, s.length);
                   number(kKind, kind);
                   last = s.begin;
                   s.numbers = static_cast<NumberKind>(std::min(kind, u32{kLastNumberKind}));
                   const bool behind = &s == plan.stretches.data() || s.begin > before;
                   return kind <= kLastNumberKind && behind && s.begin < size_;
               }) &&
               list(kZeros, zeros, [&](SampleRange& z, u64& last) {
                   u64 begin = z.begin, end = z.end;
                   ahead(kZerosBegin, begin, last);
                   ahead(kZerosEnd, end, begin);
                   z = {static_cast<std::size_t>(begin), static_cast<std::size_t>(end)};
                   last = end;
                   return begin < end && end <= size_;
               }) &&
               list(kOnce, plan.once, [&](OnceTable& t, u64& last) {
                   ahead(kOnceAt, t.at, last);
                   number(kOnceCount, t.count);
                   number(kLeast, t.least);
                   number(kMost, t.most);
                   last = t.at + std::min(t.count, kMostPlace);
                   return t.count != 0 && last <= size_ / 2;
               }) &&
               runs(plan.runs);
    }

private:
    enum Meaning : u32 {
        kStretches, kBegin, kLength, kKind, kZeros, kZerosBegin, kZerosEnd, kOnce, kOnceAt, kOnceCount, kLeast, kMost,
        kRuns, kAt, kCount, kFlags, kFrom, kSize, kBefore, kEmpty, kSkipped, kListAt, kListCount, kListTable, kMeanings
    };
    enum Flags : u32 { kSamePlaces = 1, kGoesOn = 2, kBig = 4, kHasKeys = 8, kHasEarlierKeys = 16 };

    template <class T> void number(Meaning what, T& value)
    {
        u64 v = 0, left = kDecode ? 0 : static_cast<u64>(value), so_far = 0;
        const auto [last, before] = last_[what];
        for (u64 k = 0; k < 10; ++k) {
            const u64 id = 256 + what * 16 + k;
            for (std::size_t c = 0; c < Model::kContexts; ++c)
                model_.context[c] = hash(c + 1, id);
            model_.context[1] = hash(2, id, so_far);
            model_.context[2] = hash(3, id, last >> (7 * k) & 127);
            model_.context[3] = hash(4, id, so_far, last);
            model_.context[4] = hash(5, id, last_what_);
            model_.context[5] = hash(6, id, last >> (7 * k) & 127, before >> (7 * k) & 127);
            const u32 byte = model_.code(0, 8, static_cast<u32>((left & 127) | (left > 127 ? 128 : 0)));
            v |= u64{byte & 127} << (7 * k);
            so_far = hash(so_far, byte);
            left >>= 7;
            if (byte < 128)
                break;
        }
        last_[what] = {v, last};
        last_what_ = std::min<u64>(v, 255) << 8 | what;
        if constexpr (kDecode)
            value = v > std::numeric_limits<T>::max() ? std::numeric_limits<T>::max() : static_cast<T>(v);
    }
    // A place at `from` or behind it.
    void ahead(Meaning what, u64& place, u64 from)
    {
        u64 distance = place - from;
        number(what, distance);
        if constexpr (kDecode)
            place = from + std::min(distance, kMostPlace);
    }
    // A place at `from` or before it.
    void back(Meaning what, u64& place, u64 from)
    {
        u64 distance = from - place;
        number(what, distance);
        if constexpr (kDecode)
            place = from - std::min(distance, from);
    }
    template <class T, class One> bool list(Meaning what, std::vector<T>& items, const One& one)
    {
        u64 count = items.size(), last = 0;
        number(what, count);
        for (u64 k = 0; k < count; ++k) {
            if constexpr (kDecode) {
                if (k == kMostItems)
                    return false;
                items.emplace_back();
            }
            if (!one(items[static_cast<std::size_t>(k)], last))
                return false;
        }
        return true;
    }
    void keys(RangeList& l, u64 from)
    {
        back(kListAt, l.at, from);
        number(kListCount, l.count);
        ahead(kListTable, l.table, l.at);
    }
    bool runs(std::vector<TableRun>& all)
    {
        const TableRun* before = nullptr;
        return list(kRuns, all, [&](TableRun& r, u64& last) {
            u32 flags = (r.same_places ? kSamePlaces : 0u) | (r.goes_on ? kGoesOn : 0u) | (r.big ? kBig : 0u) | (r.keys.count != 0 ? kHasKeys : 0u) |
                        (r.earlier_keys.count != 0 ? kHasEarlierKeys : 0u);
            ahead(kAt, r.at, last);
            number(kCount, r.count);
            number(kFlags, flags);
            number(kEmpty, r.empty);
            number(kBefore, r.before);
            if ((flags & kGoesOn) == 0) {
                back(kFrom, r.from, r.at);
                number(kSize, r.size);
                number(kSkipped, r.skipped);
                if ((flags & kHasKeys) != 0)
                    keys(r.keys, r.at);
                if ((flags & kHasEarlierKeys) != 0)
                    keys(r.earlier_keys, r.from);
            } else if (kDecode && &r != all.data()) {
                before = &r - 1;
                r.from = before->from;
                r.size = before->size;
                r.skipped = before->skipped;
                r.keys = before->keys;
                r.earlier_keys = before->earlier_keys;
            }
            r.same_places = (flags & kSamePlaces) != 0;
            r.goes_on = (flags & kGoesOn) != 0;
            r.big = (flags & kBig) != 0;
            last = r.at + std::min(r.count, kMostPlace);
            return flags < 32 && r.count != 0 && last <= size_ / 2;
        });
    }

    static constexpr u64 kMostPlace = u64{1} << 40;

    Model& model_;
    u64 size_;
    std::array<std::pair<u64, u64>, kMeanings> last_{};  // the last two numbers of every meaning
    u64 last_what_ = 0;
};

// Codes the bytes of data by its plan. `plain` is the data as it is; `turned`,
// of the same size, holds it as it is coded: the highest byte of a number
// first, and the numbers of ranges as distances from what is expected of them.
template <bool kDecode, class Model> class TableCoder {
public:
    using Byte = std::conditional_t<kDecode, std::uint8_t, const std::uint8_t>;

    TableCoder(Model& model, const TablePlan& plan, const std::vector<SampleRange>& zeros, std::span<Byte> plain, std::span<std::uint8_t> turned)
        : model_(model), plan_(plan), zeros_(zeros), plain_(plain), data_(turned), matches_{Match(24, place_bits(plain.size())), Match(10, place_bits(plain.size())), Match(5, place_bits(plain.size()))}
    {
        for (const TableRun& r : plan.runs)
            if (r.keys.count != 0 && !r.goes_on && r.from + r.size <= r.keys.at && r.earlier_keys.at + 3 * r.earlier_keys.count <= r.keys.at)
                by_list_.push_back(&r);
        std::stable_sort(by_list_.begin(), by_list_.end(), [](const TableRun* a, const TableRun* b) { return a->keys.at < b->keys.at; });
    }

    // Codes all bytes; `before` is told of each one that is not left out.
    template <class Before> void run(const Before& before)
    {
        std::size_t next_zeros = 0;
        for (i_ = 0; i_ < data_.size(); ++i_) {
            if (next_zeros < zeros_.size() && zeros_[next_zeros].begin == i_) {
                i_ = static_cast<std::size_t>(zeros_[next_zeros++].end) - 1;
                continue;
            }
            model_.coded.add(1);
            before(i_);
            enter();
            look_back();
            take(model_.code(field_, 8, kDecode ? 0u : data_[i_]));
        }
    }

private:
    static constexpr std::size_t kContexts = Model::kContexts;
    static_assert(kContexts == 48);

    // The number at place `k` of the data, which is known.
    u32 number_at(u64 k, bool big) const
    {
        const auto p = static_cast<std::size_t>(2 * k);
        if (p + 1 >= plain_.size())
            return 0;
        return big ? static_cast<u32>(plain_[p] << 8 | plain_[p + 1]) : static_cast<u32>(plain_[p] | plain_[p + 1] << 8);
    }
    auto numbers(bool big) const
    {
        return [this, big](u64 k) { return number_at(k, big); };
    }

    // The stretch, the run and the tables that begin at this byte.
    void enter()
    {
        while (next_stretch_ < plan_.stretches.size() && plan_.stretches[next_stretch_].begin <= i_) {
            stretch_ = plan_.stretches[next_stretch_++];
            begin_ = static_cast<std::size_t>(stretch_.begin);
            end_ = next_stretch_ < plan_.stretches.size() ? static_cast<std::size_t>(plan_.stretches[next_stretch_].begin) : data_.size();
            if (in_ranges(stretch_.numbers)) {
                ranges_ = {};
                followed_ = false;
                // A run that takes its keys from this list, when its earlier table is known here.
                const auto r = std::lower_bound(by_list_.begin(), by_list_.end(), begin_, [](const TableRun* x, u64 begin) { return 2 * x->keys.at < begin; });
                if (r != by_list_.end() && 2 * (*r)->keys.at == begin_) {
                    next_keys_.open(**r, numbers((*r)->big));
                    followed_ = true;
                }
            }
        }
        if (next_run_ < plan_.runs.size() && i_ >= 2 * plan_.runs[next_run_].at) {
            const TableRun& r = plan_.runs[next_run_++];
            relation_.open(r, numbers(r.big));
            run_end_ = static_cast<std::size_t>(2 * (r.at + r.count));
        }
        if (next_once_ < plan_.once.size() && i_ >= 2 * plan_.once[next_once_].at) {
            const OnceTable& t = plan_.once[next_once_++];
            unused_.open(t);
            once_end_ = static_cast<std::size_t>(2 * (t.at + t.count));
            in_order_ = 0;
            previous_ = t.least;
        }
        if (i_ % 8 == 0 && !in_item_) {
            item_before_ = std::exchange(item_, 0);
            item_at_ = i_;
        }
    }

    u64 at(std::size_t back) const { return i_ >= back ? data_[i_ - back] : 0u; }
    void set(std::size_t context, u64 h) { model_.context[context] = hash(context + 1, h); }
    void expect(std::size_t slot, u32 value, int trust) { model_.expected[slot] = {value, trust}; }

    // Sets what the model is told of the next byte.
    void look_back()
    {
        const u64 c1 = at(1), c2 = at(2), c3 = at(3), c4 = at(4), c5 = at(5), c6 = at(6);
        const u64 two = c1 | c2 << 8, three = two | c3 << 16, four = three | c4 << 24;
        const u64 eight = four | c5 << 32 | c6 << 40 | at(7) << 48 | at(8) << 56, rough = (four & 0xe0e0e0e0) | c5 >> 5 << 32 | c6 >> 5 << 40;
        const std::size_t length = stretch_.length, column = length != 0 ? (i_ - begin_) % length : 0;
        const u64 layout = length == 0 ? 0 : u64{length} << 4 | static_cast<u64>(stretch_.numbers);
        std::size_t k = 0;
        const auto add = [&](u64 h) { set(k++, h); };
        const auto add_here = [&](u64 h) {  // what holds for this layout only
            model_.context[k] = hash(k + 1, h, layout);
            ++k;
        };
        model_.expected = {};
        model_.left_over = nullptr;
        add(0);
        add(c1);
        add(two);
        add(three);
        add(four);
        add(hash(at(8), at(9), c1, 26));
        // The bytes around this one in the records above, or as in words of 8 bytes.
        u64 up = at(8), up2 = at(16), up_left = at(9), up_left2 = at(10), up_right = at(7), col = i_ & 7;
        if (length != 0) {
            up = at(length);
            up2 = at(2 * length);
            up_left = at(length + 1);
            up_left2 = at(length + 2);
            up_right = at(length - 1);
            col = column;
            add_here(col << 16 | up);
            add_here(col << 16 | up | c1 << 8);
            add_here(col << 24 | up | up2 << 8);
            add_here(col << 16 | c1);
            add_here(col << 24 | two);
            add(up | c1 << 8 | up_left << 16);
            add_here(col);
            add_here(col << 32 | up | c1 << 8 | up_left << 16 | up2 << 24);
            add(c2 | c3 << 8);
            add_here(col << 24 | up2 | at(3 * length) << 8 | up << 16);
            add(eight);
            add(c1 | c3 << 8 | c5 << 16);
            add(c4 | at(8) << 8 | at(12) << 16);
            add(rough);
            add(three & 0xf0ffff);
            add_here(col << 32 | up >> 3 | c1 >> 4 << 8 | up2 >> 4 << 16);
            add_here(col << 32 | three);
            add_here(col << 32 | up | up_right << 8);
            expect(3, static_cast<u32>(up), (up == up2 ? 1 : 0) + (c1 == up_left ? 2 : 0) + (c2 == up_left2 ? 4 : 0) + 8);
            field_ = 1 + (length <= 16 ? column : std::min<std::size_t>(column * 16 / length, 15));
        } else {
            const u64 by_four = i_ & 3;
            add(hash(word_, c1));
            add(hash(word_, word_before_));
            add(c2 | c3 << 8);
            add(c2 | 1 << 8);
            add(c3 | c4 << 8);
            add(c4 | c1 << 8 | by_four << 16);
            add(by_four | c1 << 8 | c2 << 16);
            add(four & 0xf0f0f0f0);
            add(four | c5 << 32);
            add(c4 | at(8) << 8);
            add(eight);
            add(c1 | c3 << 8 | c5 << 16);
            add(c4 | at(8) << 8 | at(12) << 16);
            add(rough);
            add(three & 0xf0ffff);
            add(c3 | c1 << 8);
            add(hash(word_, word_before_, c1));
            add(c5 | c6 << 8 | c4 << 16);
            field_ = 17 + class_of(c1);
        }
        // What followed the last places with the same bytes before them: the
        // longest repeat, and the shortest that lies elsewhere; 256: nothing.
        u64 first = 256, last = 256, trust = 0;
        for (std::size_t m = 0, used = ~std::size_t{0}; m < matches_.size(); ++m)
            if (matches_[m].found() && matches_[m].place() != used) {
                used = matches_[m].place();
                last = data_[used];
                expect(m, data_[used], matches_[m].trust());
                if (first == 256) {
                    first = last;
                    trust = static_cast<u64>(matches_[m].trust()) + 1;
                }
            }
        add(hash(first, trust >> 2));
        add(hash(first, c1));
        add(hash(first, last, up));
        add_here(hash(first, col));
        add_here(hash(col, (up + c1 - up_left) & 255, 5));
        add_here(hash(col, (2 * up - up2) & 255, 6));
        add_here(hash(col, up, c1 << 8 | c2, up_left));
        add_here(hash(col, up, c2));
        add_here(hash(col, (c1 == up_left ? 1u : 0u) + (c2 == up_left2 ? 2u : 0u) + (up == up2 ? 4u : 0u), up));
        add_here(hash(first, up, c1, col));
        add(hash(up, up_right, up_left, 8));
        add_here(hash(col, c1 << 16 | c2 << 8 | c3, up));
        add(hash(shape_, c1, 9));
        add_here(hash(col, c1 >> 2, up >> 2, 10));
        add(hash(first, two));
        add(hash(first, three));
        // Bytes at even distances, whether they are numbers of two, four or
        // eight bytes, and the numbers above this one.
        const std::size_t row = length != 0 ? length : 8;
        add(hash(c4, at(8), at(12), at(16)));
        add(hash(c2, c4, c6, at(8)));
        add(hash(up, up2, at(3 * row), at(4 * row)));
        // The item this byte is in, a text above all, from where it starts.
        const u64 into = std::min<u64>(i_ - item_at_, 63);
        add(hash(item_, into));
        add(hash(item_before_, item_));
        add(hash(kinds_, i_ & 7, c1));
        add(hash(kinds_ & 0xfff, into, 3));
        add(hash(three, c4 | c5 << 8 | c6 << 16, at(7)));
        model_.kind = class_of(c2) * 6 + (matches_[0].found() ? 3u : 0u) + (matches_[1].found() ? (matches_[1].length() > 16 ? 2u : 1u) : 0u);
        model_.choice = length != 0 ? column & 255 : static_cast<std::size_t>(c1);
        model_.others[0] = std::min<std::size_t>(length, 63) * 8 + (i_ & 7);

        in_pair_ = in_pairs(stretch_.numbers) || in_ranges(stretch_.numbers);
        low_ = in_pair_ && ((i_ - begin_) & 1) != 0;
        in_run_ = i_ < run_end_ && in_pairs(stretch_.numbers);
        once_ = i_ < once_end_ && in_pairs(stretch_.numbers) && !in_run_;
        if (in_ranges(stretch_.numbers))
            look_at_ranges(static_cast<u32>(c1));
        else if (in_run_)
            look_at_run(static_cast<u32>(c1));
        else if (in_pair_)
            look_at_pair(static_cast<u32>(c1), static_cast<u32>(c2), static_cast<u32>(c3));
    }

    // A byte of a number of two bytes that no earlier table tells.
    void look_at_pair(u32 c1, u32 c2, u32 c3)
    {
        const u32 last_low = last_low_[c1];
        if (low_) {
            // The last number with the same high byte, and the one after it.
            expect(5, (last_low + 1) & 255, 0);
            set(41, hash(last_low, c2 >> 2, c1 == c3));
            set(43, hash(last_low, c1));
            set(44, hash(last_low, c1 == c3));
        }
        if (!once_)
            return;
        model_.left_over = unused_.tree();
        model_.left_from = low_ ? 256 + c1 : 1;
        if (!low_)
            next_unused_ = unused_.above(previous_);
        const bool good = next_unused_ < kNoNumber && (!low_ || c1 == next_unused_ >> 8);
        const u32 next = next_unused_ >= kNoNumber ? 256 : low_ ? next_unused_ & 255 : next_unused_ >> 8;
        if (good)
            expect(4, next, 16 + static_cast<int>(in_order_ & 7) + (low_ ? 8 : 0));
        set(40, hash(next, low_, in_order_ & 15));
        set(42, hash(next, c1, good));
        field_ = low_ ? 31 : 30;
        if (low_) {
            // The least one left above the last one with this high byte.
            const u32 above = unused_.above(c1 << 8 | last_low), low = above < kNoNumber && above >> 8 == c1 ? above & 255 : 256;
            if (low < 256)
                expect(5, low, 1);
            set(44, hash(low, 1));
            set(45, hash(low, last_low == low, 2));
        }
    }

    // A byte of a number of a list of ranges, which is coded as the distance from what is expected.
    void look_at_ranges(u32 c1)
    {
        const u32 expected = ranges_.expected(), column = ranges_.column();
        field_ = 27 + column;
        const u32 zero = (0u - expected) & 65535;  // the distance of the number 0
        const auto agrees = [&](u32 distance) { return !low_ || c1 == distance >> 8; };
        const auto byte = [&](u32 distance) { return low_ ? distance & 255 : distance >> 8; };
        if (agrees(zero))
            expect(3, byte(zero), (low_ ? 1 : 0) + 8);
        if (!followed_ || column == RangeNumbers::kPlace)
            return;
        // Where the keys of the earlier table begin or end.
        u32 most = 0, least = 0;
        u64 around = 0;
        if (column == RangeNumbers::kFirst) {
            most = least = next_keys_.after(expected);
            around = std::min(next_keys_.reach(most) - most, u32{20});
        } else {
            most = next_keys_.reach(expected);
            least = next_keys_.least_reach(expected);
            around = std::min(most - expected, u32{9}) * 64 + std::min(next_keys_.after(most) - most, u32{31}) * 2 + (least == most ? 1 : 0);
        }
        const u32 far = (most - expected) & 65535, near = (least - expected) & 65535, far_byte = byte(far), near_byte = byte(near);
        const bool good = agrees(far);
        const int trust = (low_ ? 1 : 0) + 2 * static_cast<int>(column);
        if (good)
            expect(4, far_byte, trust);
        if (agrees(near) && (near_byte != far_byte || !good))
            expect(5, near_byte, trust);
        const u64 what = 900 + u64{2} * column + (low_ ? 1u : 0u);
        set(40, hash(far_byte, what, good));
        set(41, hash(far_byte, around, what));
        set(42, hash(near_byte, far_byte, what));
        set(43, hash(around, what, c1));
        set(44, hash(around, near_byte, hash(what, far_byte)));
        set(45, hash(far_byte, c1, what));
    }

    // A byte of a number that follows from an earlier table.
    void look_at_run(u32 c1)
    {
        if (!low_)
            guess_count_ = relation_.guess(guesses_);
        field_ = low_ ? 26 : 25;
        // The guesses that agree with the high byte, each value once.
        expect(3, 0, -1);
        expect(4, 0, -1);
        expect(5, 0, -1);
        std::array<u64, Relation::kGuesses> said{};
        std::size_t count = 0;
        u32 before = 256;
        for (std::size_t g = 0; g < guess_count_; ++g) {
            const u32 byte = low_ ? guesses_[g].value & 255 : guesses_[g].value >> 8;
            if ((low_ && guesses_[g].value >> 8 != c1) || byte == before)
                continue;
            before = byte;
            said[count] = byte + 1;
            expect(3 + count++, byte, guesses_[g].trust);
        }
        const u64 state = relation_.state(), best_trust = guess_count_ != 0 ? static_cast<u64>(guesses_[0].trust) : 99;
        model_.kind = 48 + ((state << 3 | count) & 15);
        model_.choice = ((guess_count_ != 0 ? (best_trust & 31) * 4 + count : 128) + (low_ ? 128 : 0)) & 255;
        // Contexts that know the guesses, in place of those that know the column.
        const auto put = [&](std::size_t c, u64 h) { model_.context[c] = hash(c + 1, h, 77); };
        put(3, hash(said[0], state));
        put(5, hash(said[0], best_trust, state));
        put(6, hash(said[0], said[1]));
        put(8, hash(said[0], said[1], state));
        put(9, hash(said[0], c1));
        put(10, hash(state, best_trust));
    }

    // The byte was `v`.
    void take(u32 v)
    {
        const auto byte = static_cast<std::uint8_t>(v);
        const u32 c1 = static_cast<u32>(at(1));
        if constexpr (kDecode) {
            data_[i_] = byte;
            plain_[place_of(i_, begin_, end_, stretch_.numbers)] = byte;
        }
        if (low_) {
            u32 value = c1 << 8 | v;
            if (in_ranges(stretch_.numbers)) {
                value = (value + ranges_.expected()) & 65535;
                if constexpr (kDecode) {
                    const bool big = stretch_.numbers == NumberKind::kBigRanges;
                    plain_[i_ - 1] = static_cast<std::uint8_t>(big ? value >> 8 : value);
                    plain_[i_] = static_cast<std::uint8_t>(big ? value : value >> 8);
                }
                if (followed_ && ranges_.column() == RangeNumbers::kPlace)
                    next_keys_.take(ranges_.first(), ranges_.last(), ranges_.in_line(value));
                ranges_.take(value);
            } else {
                last_low_[c1] = byte;
                if (once_) {
                    in_order_ = in_order_ << 1 | (value == next_unused_ ? 1u : 0u);
                    if (unused_.holds(value)) {
                        unused_.take(value);
                        previous_ = value;
                    }
                }
                if (in_run_)
                    relation_.learn(value);
            }
        }
        for (Match& m : matches_)
            m.next(data_.data(), i_ + 1);
        item_ = hash(item_, v + 1);
        in_item_ = v != 0;
        if (i_ % 8 == 7)
            kinds_ = kinds_ << 4 | (v == 0 ? c1 == 0 ? 1u : 2u : v < 32 ? 3u : v < 127 ? 4u : 5u);
        shape_ = i_ % 8 == 7 ? 0 : hash(shape_, class_of(v) + 1);
        if (v >= 128 || (class_of(v) >= 4 && class_of(v) <= 6)) {
            word_ = hash(word_, v);
        } else if (word_ != 0) {
            word_before_ = word_;
            word_ = 0;
        }
    }

    Model& model_;
    const TablePlan& plan_;
    const std::vector<SampleRange>& zeros_;
    std::span<Byte> plain_;
    std::span<std::uint8_t> data_;
    std::array<Match, 3> matches_;  // of 24, 10 and 5 bytes
    std::size_t i_ = 0, field_ = 0;

    TableStretch stretch_;
    std::size_t next_stretch_ = 0, begin_ = 0, end_ = 0;
    bool in_pair_ = false, low_ = false;          // of a number of two bytes; its lower one
    std::array<std::uint8_t, 256> last_low_{};    // of the last number with each high byte

    Relation relation_;
    std::array<Relation::Guess, Relation::kGuesses> guesses_{};
    std::size_t guess_count_ = 0, next_run_ = 0, run_end_ = 0;
    bool in_run_ = false;

    RangeNumbers ranges_;
    NextKeys next_keys_;
    bool followed_ = false;
    std::vector<const TableRun*> by_list_;  // the runs that may foresee their lists of ranges, by the places of those

    Unused unused_;
    std::size_t next_once_ = 0, once_end_ = 0;
    u32 in_order_ = 0, previous_ = 0, next_unused_ = kNoNumber;
    bool once_ = false;

    u64 word_ = 0, word_before_ = 0;  // of letters and digits, hashed
    u64 shape_ = 0;                   // the classes of the bytes of this word of 8, hashed
    u64 kinds_ = 0;                   // what the last words of 8 bytes ended with, four bits each
    // What stands between zeros, from a multiple of 8 on, hashed so far, and the same before it.
    u64 item_ = 0, item_before_ = 0;
    std::size_t item_at_ = 0;
    bool in_item_ = false;
};

// `data` as TableCoder codes it.
inline std::vector<std::uint8_t> turned(std::span<const std::uint8_t> data, const std::vector<TableStretch>& stretches)
{
    std::vector<std::uint8_t> out(data.size());
    for (std::size_t s = 0; s < stretches.size(); ++s) {
        const TableStretch& x = stretches[s];
        const auto begin = static_cast<std::size_t>(x.begin), end = s + 1 < stretches.size() ? static_cast<std::size_t>(stretches[s + 1].begin) : data.size();
        for (std::size_t i = begin; i < end; ++i)
            out[i] = data[place_of(i, begin, end, x.numbers)];
        RangeNumbers ranges;
        for (std::size_t i = begin; in_ranges(x.numbers) && i + 1 < end; i += 2) {
            const u32 value = static_cast<u32>(out[i] << 8 | out[i + 1]), distance = value - ranges.expected();
            out[i] = static_cast<std::uint8_t>(distance >> 8);
            out[i + 1] = static_cast<std::uint8_t>(distance);
            ranges.take(value);
        }
    }
    return out;
}

// The long runs of zeros of `data`, turned, that lie in no run and no table of the plan.
inline std::vector<SampleRange> zeros_beside(std::span<const std::uint8_t> data, const TablePlan& plan)
{
    std::vector<SampleRange> taken;
    for (const TableRun& r : plan.runs)
        taken.push_back({static_cast<std::size_t>(2 * r.at), static_cast<std::size_t>(2 * (r.at + r.count))});
    for (const OnceTable& t : plan.once)
        taken.push_back({static_cast<std::size_t>(2 * t.at), static_cast<std::size_t>(2 * (t.at + t.count))});
    for (std::size_t s = 0; s < plan.stretches.size(); ++s)
        if (in_ranges(plan.stretches[s].numbers))
            taken.push_back({static_cast<std::size_t>(plan.stretches[s].begin), s + 1 < plan.stretches.size() ? static_cast<std::size_t>(plan.stretches[s + 1].begin) : data.size()});
    std::sort(taken.begin(), taken.end(), [](const SampleRange& a, const SampleRange& b) { return a.begin != b.begin ? a.begin < b.begin : a.end < b.end; });
    std::vector<SampleRange> zeros;
    std::size_t next = 0, reached = 0;  // the first taken part that may lie at the zeros or behind, and how far those before it reach
    for (const SampleRange& z : record_detail::zero_runs(data)) {
        for (; next < taken.size() && taken[next].begin < z.end; ++next)
            reached = std::max<std::size_t>(reached, static_cast<std::size_t>(taken[next].end));
        if (reached <= z.begin)
            zeros.push_back(z);
    }
    return zeros;
}

}  // namespace number_table_detail

// How much code there is before every byte whose place is a multiple of
// kPart, and, last, before the end: what each part of the data takes.
struct TableCosts {
    static constexpr std::size_t kPart = 16;
    std::vector<std::uint32_t> before;

    std::int64_t of(std::uint64_t begin, std::uint64_t end) const
    {
        const auto at = [&](std::uint64_t place) { return std::int64_t{before[std::min(static_cast<std::size_t>((place + kPart / 2) / kPart), before.size() - 1)]}; };
        return at(end) - at(begin);
    }
};

// The code of `input`, which is not empty, by `plan`, with 2^bits buckets per
// context: what follows the code region table; nothing for a plan that the
// format does not allow. `progress` is told how far the coder is, and `costs`
// takes what the parts of the input take.
inline std::vector<std::uint8_t> encode_number_tables(std::span<const std::uint8_t> input, TablePlan plan, int bits, const Progress& progress = {}, TableCosts* costs = nullptr)
{
    using namespace number_table_detail;
    std::vector<std::uint8_t> out{static_cast<std::uint8_t>(bits)}, code, data = turned(input, plan.stretches);
    std::vector<SampleRange> zeros = zeros_beside(data, plan);
    if (!is_sound(plan, zeros, input.size()) || !can_be_told(plan))
        return {};
    const auto model = std::make_unique<FieldModel<false, kTableSettings>>(bits, &code, std::span<const std::uint8_t>{});
    model->coded = {.progress = progress, .all = input.size()};
    PlanCoder<false, FieldModel<false, kTableSettings>>(*model, input.size()).code(plan, zeros);
    std::vector<std::uint32_t> before;
    TableCoder<false, FieldModel<false, kTableSettings>>(*model, plan, zeros, input, data).run([&](std::size_t place) {
        while (costs != nullptr && before.size() * TableCosts::kPart <= place)
            before.push_back(static_cast<std::uint32_t>(code.size()));
    });
    if (costs != nullptr) {
        before.resize(input.size() / TableCosts::kPart + 2, static_cast<std::uint32_t>(code.size()));
        costs->before = std::move(before);
    }
    model->finish();
    out.insert(out.end(), code.begin(), code.end());
    return out;
}

// Unpacks into `output`, which is not empty, what encode_number_tables made; false for what is truncated or impossible.
inline bool decode_number_tables(std::span<const std::uint8_t> in, std::span<std::uint8_t> output)
{
    using namespace number_table_detail;
    if (in.empty() || in[0] < kMinTableBits || in[0] > table_bits(output.size()))
        return false;
    TablePlan plan;
    std::vector<SampleRange> zeros;
    const auto model = std::make_unique<FieldModel<true, kTableSettings>>(int{in[0]}, nullptr, in.subspan(1));
    if (!PlanCoder<true, FieldModel<true, kTableSettings>>(*model, output.size()).code(plan, zeros) || !is_sound(plan, zeros, output.size()))
        return false;
    std::vector<std::uint8_t> data(output.size());
    std::fill(output.begin(), output.end(), std::uint8_t{0});
    TableCoder<true, FieldModel<true, kTableSettings>>(*model, plan, zeros, output, data).run([](std::size_t) {});
    return true;
}

}  // namespace flz::detail
