// Finds the tables of 16-bit numbers in data that follow from earlier ones,
// and what else number_tables.hpp has a rule for: lists of ranges, and tables
// that hold each number once. Only packing asks for it; what it finds is
// stated in the packed data.
//
// Tables are told from other data by their numbers: but for one that stands
// where a table has nothing, a number hardly ever comes twice. Lists of ranges
// are told by their places, each of which is where the range before ended.
//
// Two tables go together when they say the same of the same keys, or when one
// of them turns around what the other says. Either way three numbers in a row
// in one of them are found again in the other: as far from each other as three
// numbers in a row there, or as the places of three numbers that follow each
// other in size. So every table gives two rows: its numbers in the order of
// their places, and its keys in the order of their numbers; and the same two
// distances in a row of this table and in one of an earlier table are a sign.
// Signs that agree on how far the keys of the earlier table are from the
// places of the later one are followed up: the numbers are foreseen as they
// will be when they are coded (Relation), and what that saves is held against
// what they cost without.
//
// Everything is computed in whole numbers, and the work is bounded: a sign is
// looked up among a few earlier ones, a table is held against a few others, and
// only so many numbers are foreseen on trial: more where tables were found.
#pragma once

#include <algorithm>
#include <array>
#include <bit>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <span>
#include <utility>
#include <vector>

#include "number_tables.hpp"

namespace flz::detail {

// What find_number_tables() found, each kind in the order of the places. A run
// says itself in which order its bytes are; for the others, big_once and
// big_ranges say whether the highest byte comes first.
struct FoundTables {
    std::vector<TableRun> runs;
    std::vector<OnceTable> once;
    std::vector<bool> big_once;
    std::vector<RangeList> ranges;  // all lists of ranges, whether or not a run uses them
    std::vector<bool> big_ranges;
};

namespace table_finder_detail {

using number_table_detail::keys_of;
using number_table_detail::kNone;
using number_table_detail::Relation;
using u32 = std::uint32_t;
using u64 = std::uint64_t;
using i64 = std::int64_t;

// Costs are counted in 64ths of a bit.
inline constexpr i64 kBit = 64;
// What each number costs, in 8ths of a bit.
inline constexpr i64 kPrice = kBit / 8;
using Prices = std::vector<std::uint8_t>;

// The binary logarithms of 1 to 4095, in 64ths, rounded down.
inline constexpr std::array<std::uint16_t, 4096> kLog2 = [] {
    std::array<std::uint16_t, 4096> logs{};
    for (u32 x = 1; x < logs.size(); ++x) {
        u32 log = 0;
        while (x >> (log + 1) != 0)
            ++log;
        u64 left = u64{x} << (31 - log);  // from 1 up to 2, as 2^31ths
        for (int bit = 0; bit < 6; ++bit) {
            left = left * left >> 31;
            log = log << 1 | static_cast<u32>(left >> 32);
            left >>= left >> 32;
        }
        logs[x] = static_cast<std::uint16_t>(log);
    }
    return logs;
}();

// What symbols cost that are coded by how often each has come lately.
template <std::size_t kSymbols> class SymbolCost {
public:
    SymbolCost() { count_.fill(1); }
    i64 take(std::size_t s)
    {
        const i64 cost = i64{kLog2[sum_]} - i64{kLog2[count_[s]]};
        count_[s] = static_cast<std::uint16_t>(count_[s] + kStep);
        sum_ += kStep;
        if (sum_ > kMost) {
            sum_ = 0;
            for (std::uint16_t& n : count_) {
                n = static_cast<std::uint16_t>((n + 1) / 2);
                sum_ += n;
            }
        }
        return cost;
    }

private:
    static constexpr u32 kStep = 12, kMost = 3000;
    std::array<std::uint16_t, kSymbols> count_{};
    u32 sum_ = kSymbols;
};

// The data as numbers of two bytes.
class Numbers {
public:
    explicit Numbers(std::span<const std::uint8_t> data) : numbers_(data.size() / 2)
    {
        for (std::size_t k = 0; k < numbers_.size(); ++k)
            numbers_[k] = static_cast<std::uint16_t>(data[2 * k] | data[2 * k + 1] << 8);
    }
    std::size_t size() const { return numbers_.size(); }
    // The number at place `k` with the lowest byte first: good for all that asks whether numbers are equal.
    u32 operator[](std::size_t k) const { return numbers_[k]; }
    auto begin() const { return numbers_.begin(); }
    u32 at(std::size_t k, bool big) const { return in_order(numbers_[k], big); }
    // What `x`, read with the lowest byte first, is when the highest is the first.
    static u32 in_order(u32 x, bool big) { return big && x < kNoNumber ? (x << 8 | x >> 8) & 65535 : x; }

private:
    std::vector<std::uint16_t> numbers_;
};

// What the numbers of a table cost that no other table foretells: they are a
// copy of numbers that came before, or stand for nothing, or lie near the last
// number, or have its high byte, or are new.
class PlainCost {
public:
    // What `value` costs: `copied` when it was foretold by what came before, `empty` when it stands for nothing.
    i64 take(u32 value, bool copied, bool empty)
    {
        std::size_t kind = kOther;
        const i64 step = i64{value} - i64{last_};
        if (copied)
            kind = kCopied;
        else if (empty)
            kind = kEmpty;
        else if (step == 1)
            kind = kNext;
        else if (step > 1 && step <= 17)
            kind = kUp;
        else if (step <= 0 && step > -16)
            kind = kDown;
        else if (value >> 8 == last_ >> 8)
            kind = kSameHigh;
        i64 cost = kinds_[before_].take(kind);
        cost += kind == kUp || kind == kDown ? 4 * kBit : kind == kSameHigh ? 8 * kBit : kind == kOther ? 8 * kBit + high_.take(value >> 8) : 0;
        before_ = before_ % kKinds * kKinds + kind;
        if (!empty)
            last_ = value;
        return cost;
    }

private:
    enum Kind : std::size_t { kCopied, kEmpty, kNext, kUp, kDown, kSameHigh, kOther, kKinds };
    std::array<SymbolCost<kKinds>, kKinds * kKinds> kinds_;
    SymbolCost<256> high_;
    std::size_t before_ = 0;
    u32 last_ = 0;
};

// A table that may follow from another, or another from it.
struct Table {
    std::size_t from = 0, to = 0;
    u32 empty = kNoNumber;           // the number where it has nothing, read with the lowest byte first
    RangeList keys;                  // where a list says the keys of its places ...
    std::size_t names = 0;           // ... and where those are kept
    bool big = false;                // whether its numbers have the highest byte first
    bool cheap = false;              // too cheap to gain from an earlier table: a copy, say
    std::size_t size() const { return to - from; }
};

class Finder {
public:
    explicit Finder(std::span<const std::uint8_t> data) : v_(data), list_work_(kMinWork + static_cast<i64>(v_.size()) * kMostWork) {}

    FoundTables find()
    {
        if (v_.size() >= kMostNumbers)
            return {};
        find_ranges();
        find_tables();
        price_tables();
        relate_tables();
        find_once();
        drop_cheap_lists();
        return std::move(found_);
    }

private:
    static constexpr std::size_t kMostNumbers = std::size_t{1} << 28;  // that are looked at: half a gigabyte
    static constexpr u32 kPlaceBits = (u32{1} << 31) - 1;
    static constexpr std::size_t kBlock = 64;       // numbers looked at together
    static constexpr std::size_t kLeast = 64;       // the smallest table
    static constexpr std::size_t kLeastRanges = 16; // that must be new in a list for it to be worth stating
    static constexpr std::size_t kGap = 16384;      // the most places in a row where a table has nothing
    static constexpr std::size_t kRepeats = 6;      // numbers that came twice, less one for every block, before a table is over
    static constexpr std::size_t kCommon = 3;       // numbers of a table that may come again and again
    static constexpr std::size_t kLook = 8;         // distances that a sign is made of at most ...
    static constexpr int kSaid = 8;                 // ... and the bits in them that it takes
    static constexpr std::size_t kSigns = 4;        // earlier signs that one is compared with
    static constexpr std::size_t kTries = 4;        // earlier tables that one is held against
    static constexpr std::size_t kNear = 256;       // places between two signs that go together
    static constexpr std::int32_t kDrift = 40;      // and how far apart what they say may be
    static constexpr i64 kLeastHints = 10, kLeastWorth = 120 * kBit;  // of hints that are followed up
    static constexpr std::size_t kFailures = 12;    // leads to nothing before an earlier table is given up
    // The work that may be done on trial: some to start with, and for each number
    // of the data; and more for each number that a run is found for, as long as
    // it is no more in all than so much for each number of the data.
    static constexpr i64 kMinWork = 1 << 20, kWork = 3, kFoundWork = 100, kMostWork = 32;
    // What it takes to state a run, and a table that holds each number once.
    static constexpr i64 kRunCost = 20 * 8 * kBit, kOnceCost = 10 * 8 * kBit;
    // Where a run foresees nearly all, it is sure to save what is reckoned
    // here; where much is left to say, that may be cheaper without it. So
    // it must save as much as is left, but for no more than this, and a bit.
    static constexpr i64 kDoubt = 40 * 8 * kBit;
    static constexpr i64 kPatience = 250 * kBit;    // what may be lost before a run is taken to be over

    // --- Lists of ranges ---

    // Finds lists of ranges, and the table that each one belongs to.
    void find_ranges()
    {
        for (std::size_t h = 0; h + 6 <= v_.size();) {
            std::size_t end = 0;
            for (const bool big : {false, true})
                if (end == 0)
                    end = ranges_at(h, big);
            h = end != 0 ? end : h + 1;
        }
    }

    // Takes the list of ranges that starts at `h`, when there is one; its end, or 0.
    std::size_t ranges_at(std::size_t h, bool big)
    {
        const auto at = [&](std::size_t k) { return v_.at(k, big); };
        if (at(h + 2) != 0 || at(h + 1) <= at(h) || at(h + 3) <= at(h + 1))
            return 0;
        // Ranges that are not in line stand for something else: single keys, say.
        std::size_t count = 0, in_line = 0;
        u32 next = 0;
        for (std::size_t k = 0; h + 3 * k + 3 <= v_.size() && next < 65536; ++k) {
            const std::size_t p = h + 3 * k;
            if (at(p + 2) == next && at(p + 1) >= at(p)) {
                next += at(p + 1) - at(p) + 1;
                ++in_line;
                count = k + 1;
            } else if (k - count >= 48 || k > in_line * 8 + 48) {
                break;
            }
        }
        if (in_line < 5 || next < kLeast || in_line * 8 < count)
            return 0;
        RangeList list{h, count, 0};
        find_table(list, next, big);
        found_.ranges.push_back(list);
        found_.big_ranges.push_back(big);
        return h + 3 * static_cast<std::size_t>(list.count);
    }

    // Finds the table of `size` numbers whose keys `list` gives. It starts
    // right behind the list, but for zeros that may fill the room up to a round
    // address; and the list may first go on with keys that are no ranges. The
    // right start is the one where most ranges start and end with a key that the
    // table has something for, and start with a number that does not just go on
    // from the one before.
    void find_table(RangeList& list, u32 size, bool big)
    {
        if (list_work_ <= 0)
            return;
        const auto at = [&](std::size_t k) { return v_.at(k, big); };
        const std::size_t begin = static_cast<std::size_t>(list.at), count = static_cast<std::size_t>(list.count);
        std::size_t most = 0;
        u32 before = at(begin + 3 * count - 2);
        for (std::size_t end = begin + 3 * count; end + size <= v_.size(); end += 3) {
            for (std::size_t from = end; from < end + 8 && from + size <= v_.size() && (from == end || v_[from - 1] == 0); ++from) {
                const u32 empty = common_number(from, from + size);
                list_work_ -= i64{size} + static_cast<i64>(count);
                std::size_t good = 1;
                u32 next = 0;
                for (std::size_t p = begin; p < begin + 3 * count; p += 3) {
                    if (at(p + 2) != next || at(p + 1) < at(p))
                        continue;
                    const std::size_t first = from + next, last = first + at(p + 1) - at(p);
                    good += (v_[first] != empty) + (v_[last] != empty) + (at(first) != at(first - 1) + 1);
                    next = static_cast<u32>(last + 1 - from);
                }
                if (good > most) {
                    most = good;
                    list.count = (end - begin) / 3;
                    list.table = from;
                }
            }
            if (end - begin >= 3 * count + 24 || at(end) <= before || at(end + 1) >= at(end))
                break;
            before = at(end);
        }
        if (most == 0)
            return;
        Table t;
        t.from = static_cast<std::size_t>(list.table);
        t.to = t.from + size;
        t.keys = list;
        t.big = big;
        keyed_.push_back(t);
    }

    // Drops the lists that no run needs and that are not worth stating: what is
    // saved is a byte or so for the place of each range, but nothing for one
    // that came before, in a list of which this one is a copy.
    void drop_cheap_lists()
    {
        std::vector<std::pair<u64, std::size_t>> all;  // ranges, and the list that each is in
        std::vector<u64> needed;
        for (std::size_t k = 0; k < found_.ranges.size(); ++k)
            for (std::size_t p = static_cast<std::size_t>(found_.ranges[k].at), end = p + 3 * static_cast<std::size_t>(found_.ranges[k].count); p < end; p += 3)
                all.emplace_back(u64{v_[p]} << 32 | u64{v_[p + 1]} << 16 | v_[p + 2], k);
        std::sort(all.begin(), all.end());
        std::vector<std::size_t> fresh(found_.ranges.size());
        for (std::size_t k = 0; k < all.size(); ++k)
            fresh[all[k].second] += k == 0 || all[k].first != all[k - 1].first;
        for (const TableRun& run : found_.runs)
            for (const RangeList* const list : {&run.keys, &run.earlier_keys})
                if (list->count != 0)
                    needed.push_back(list->at);
        std::sort(needed.begin(), needed.end());
        std::size_t kept = 0;
        for (std::size_t k = 0; k < found_.ranges.size(); ++k)
            if (fresh[k] >= kLeastRanges || std::binary_search(needed.begin(), needed.end(), found_.ranges[k].at)) {
                found_.ranges[kept] = found_.ranges[k];
                found_.big_ranges[kept++] = found_.big_ranges[k];
            }
        found_.ranges.resize(kept);
        found_.big_ranges.resize(kept);
    }

    // The number that comes most often from `from` to `to`; kNoNumber when none is common.
    u32 common_number(std::size_t from, std::size_t to) const
    {
        u32 number = kNoNumber, most = static_cast<u32>((to - from) / 24 + 2);
        for (std::size_t k = from; k < to; ++k)
            if (++count_[v_[k]] > most) {
                most = count_[v_[k]];
                number = v_[k];
            }
        for (std::size_t k = from; k < to; ++k)
            count_[v_[k]] = 0;
        return number;
    }

    // --- Tables ---

    // All tables in the order of their places: those that lists of ranges
    // belong to, and what else looks like one between them.
    void find_tables()
    {
        std::size_t from = 0, list = 0;
        const auto cut_up_to = [&](std::size_t to) {
            for (; list < found_.ranges.size() && found_.ranges[list].at < to; ++list) {
                const std::size_t at = static_cast<std::size_t>(found_.ranges[list].at);
                if (at > from)
                    cut(from, at);
                from = std::max(from, at + 3 * static_cast<std::size_t>(found_.ranges[list].count));
            }
            if (to > from)
                cut(from, to);
        };
        for (Table& t : keyed_) {
            if (t.from < from)
                continue;
            cut_up_to(t.from);
            t.empty = common_number(t.from, t.to);
            tables_.push_back(t);
            from = std::max(from, t.to);
        }
        cut_up_to(v_.size());
    }

    // Finds tables between `from` and `to`.
    void cut(std::size_t from, std::size_t to)
    {
        for (std::size_t p = from; p + kLeast <= to;) {
            if (!mostly_once(p)) {
                p += kBlock;
                continue;
            }
            // The table goes on up to the last number that is new to it, and
            // starts at the first. Numbers that come again and again are not
            // counted as repeats; but where one takes the place of another that
            // came before, another table starts.
            ++round_;
            std::array<u32, kCommon> common;
            common.fill(kNoNumber);
            common[0] = common_number(p, std::min(to, p + 8 * kBlock));
            std::size_t repeats = 0, numbers = 0, end = p, begin = p;
            for (std::size_t q = p; q < to && q - end < kGap && repeats <= kRepeats; ++q) {
                const u32 x = v_[q];
                if ((q - p) % kBlock == kBlock - 1 && repeats > 0)
                    --repeats;
                if (std::find(common.begin(), common.end(), x) != common.end())
                    continue;
                if (seen_[x] != round_) {
                    seen_[x] = round_;
                    first_[x] = {static_cast<u32>(q), 0};
                    ++numbers;
                    end = q + 1;
                } else {
                    ++repeats;
                    if (++first_[x].second == 4) {
                        u32* const free = std::find(common.data(), common.data() + kCommon, kNoNumber);
                        if (free != common.data() && takes_place(x, common[0], first_[x].first, to)) {
                            end = first_[x].first;
                            break;
                        }
                        if (free != common.data() + kCommon) {
                            *free = x;
                            repeats -= std::min<std::size_t>(repeats, 4);
                        }
                    }
                }
            }
            for (std::size_t q = p; q > from && p - q < kGap; --q) {
                const u32 x = v_[q - 1];
                if (std::find(common.begin(), common.end(), x) != common.end())
                    continue;
                if (seen_[x] == round_)
                    break;
                seen_[x] = round_;
                ++numbers;
                begin = q - 1;
            }
            if (end - begin >= kLeast && numbers >= kLeast / 2) {
                Table t;
                t.from = begin;
                t.to = end;
                t.empty = common_number(begin, end);
                if (!random(t) && !records(t))
                    tables_.push_back(t);
            }
            from = std::max(from, end);
            p = std::max(end, p + kBlock);
        }
    }

    // Whether from `p` on the number `next` is as common as `old` was before.
    bool takes_place(u32 next, u32 old, std::size_t p, std::size_t to) const
    {
        const auto begin = v_.begin() + static_cast<std::ptrdiff_t>(p), end = v_.begin() + static_cast<std::ptrdiff_t>(std::min(to, p + 8 * kBlock));
        return std::find(begin, end, old) == end && common_number(p, std::min(to, p + 8 * kBlock)) == next;
    }

    // Whether hardly a number comes twice in the block at `p`, but for the most common one.
    bool mostly_once(std::size_t p) const
    {
        u32 most = 0;
        std::size_t different = 0;
        for (std::size_t k = p; k < p + kBlock; ++k) {
            const u32 n = ++count_[v_[k]];
            different += n == 1;
            most = std::max(most, n);
        }
        for (std::size_t k = p; k < p + kBlock; ++k)
            count_[v_[k]] = 0;
        return different >= 8 && (kBlock - most) - (different - 1) <= kRepeats;
    }

    // Whether the numbers lie all over the place, as those of packed data do:
    // in tables, some values of the high byte come far more often than others.
    bool random(const Table& t) const
    {
        std::array<std::array<u32, 256>, 2> bytes{};
        u64 numbers = 0;
        for (std::size_t k = t.from; k < t.to; ++k)
            if (v_[k] != t.empty) {
                ++bytes[0][v_[k] & 255];
                ++bytes[1][v_[k] >> 8];
                ++numbers;
            }
        u64 pairs = 0;
        for (const auto& counts : bytes) {
            u64 sum = 0;
            for (const u64 n : counts)
                sum += n * n;
            pairs = std::max(pairs, sum - numbers);
        }
        return pairs * 256 < numbers * numbers * 5 / 4 + numbers * 64;
    }

    // Whether most of a table is made of small records, some fields of which
    // always hold the common number while the others never do. In a table, the
    // places with nothing do not keep to such a beat.
    bool records(const Table& t) const
    {
        std::size_t blocks = 0, steady = 0;
        for (std::size_t p = t.from; p + kBlock <= t.to; p += kBlock) {
            ++blocks;
            for (std::size_t length = 3; length <= 8; ++length)
                if (in_step(p, length, t.empty)) {
                    ++steady;
                    break;
                }
        }
        return steady * 2 > blocks;
    }
    // Whether the block at `p` is made of records of `length` numbers. Records of
    // two are none: every other number is the upper half of one of four bytes.
    bool in_step(std::size_t p, std::size_t length, u32 empty) const
    {
        u32 always = 0;
        for (std::size_t field = 0; field < length; ++field) {
            std::size_t times = 0, all = 0;
            for (std::size_t k = field; k < kBlock; k += length, ++all)
                times += v_[p + k] == empty;
            if (times > 1 && times + 1 < all)
                return false;
            always |= times > 1 ? 1u << field : 0u;
        }
        const u32 whole = (1u << length) - 1, moved = (always << 2 | always >> (length - 2)) & whole;
        return always != 0 && always != whole && (length % 2 != 0 || moved != always);
    }

    std::size_t numbers_in_tables() const
    {
        std::size_t numbers = 1;
        for (const Table& t : tables_)
            numbers += t.size();
        return numbers;
    }

    // Where the numbers were like the last ones, for foretelling the next: the
    // place that came last after the same few numbers, and a copy that was
    // right for a while, which is followed on over some that differ.
    class Copies {
    public:
        explicit Copies(std::size_t numbers) : places_(std::bit_ceil(numbers), kNone) {}
        // The next number may be a copy of the one at `place`; kNone when nothing says so.
        void start(u32 place)
        {
            copy_ = place;
            wrong_ = 0;
        }
        // Whether number `k` is foretold: `same(place)` says whether it is like
        // that at `place`. `key` is made of the numbers before it, which are all
        // the same when `plain`: those say nothing of where they come from.
        template <class Same> bool take(std::size_t k, u32 key, bool plain, const Same& same)
        {
            const u32 place = std::exchange(places_[(key ^ key >> 15) & (places_.size() - 1)], static_cast<u32>(k));
            bool right = place != kNone && same(place);
            if (copy_ == kNone) {
                if (right && !plain)
                    start(place + 1);
                return right;
            }
            // It is left when more than one in eight was wrong for a while.
            if (same(copy_)) {
                right = true;
                wrong_ -= wrong_ > 0;
            } else {
                wrong_ += 8;
            }
            copy_ = wrong_ > 32 ? kNone : copy_ + 1;
            return right;
        }

    private:
        std::vector<u32> places_;
        u32 copy_ = kNone, wrong_ = 0;
    };

    // What every number of the tables costs that no other table foretells, and
    // from that the order of their bytes: neighbours are alike in the high byte.
    void price_tables()
    {
        for (Prices& p : prices_)
            p.assign(tables_.empty() ? 0 : v_.size(), 0);
        if (tables_.empty())
            return;
        std::array<PlainCost, 2> model;
        i64 all_less = 0;                                 // what all cost less with the lowest byte first
        std::vector<Table*> in_doubt;
        const std::size_t all = numbers_in_tables();
        Copies copies(all);                               // of numbers ...
        std::array<Copies, 2> steps{Copies(all), Copies(all)};  // ... and of the steps from number to number
        std::vector<u32> starts(std::bit_ceil(tables_.size()), kNone);
        for (Table& t : tables_) {
            std::array<i64, 2> sum{};
            copies.start(like_before(starts, t.from));
            for (Copies& c : steps)
                c.start(kNone);
            for (std::size_t k = t.from; k < t.to; ++k) {
                const bool known = k >= 3, plain = known && v_[k - 1] == v_[k - 2] && v_[k - 2] == v_[k - 3];
                const u32 last = known ? v_[k - 1] * 0x9E3779B1u ^ v_[k - 2] * 0x85EBCA77u ^ v_[k - 3] * 0xC2B2AE3Du : 0;
                const bool copied = known && copies.take(k, last, plain, [&](std::size_t place) { return v_[place] == v_[k]; });
                for (const bool big : {false, true}) {
                    const auto step = [&](std::size_t place) { return v_.at(place, big) - v_.at(place - 1, big); };
                    const u32 last_steps = known ? step(k - 1) * 0x9E3779B1u ^ step(k - 2) * 0x85EBCA77u : 0;
                    const bool stepped = known && steps[big].take(k, last_steps, step(k - 1) == step(k - 2), [&](std::size_t place) { return step(place) == step(k); });
                    const i64 cost = model[big].take(v_.at(k, big), copied || stepped || goes_on_in_records(k, t.from, big), v_[k] == t.empty);
                    sum[big] += cost;
                    // A number that stands for something is never quite free.
                    prices_[big][k] = static_cast<std::uint8_t>(std::min<i64>(cost / kPrice + (v_[k] != t.empty), 255));
                }
            }
            t.cheap = std::max(sum[0], sum[1]) <= kRunCost;
            all_less += sum[1] - sum[0];
            if (t.keys.count != 0)
                continue;
            t.big = sum[1] < sum[0];
            if (std::abs(sum[1] - sum[0]) <= sum[t.big ? 0 : 1] / 64)
                in_doubt.push_back(&t);
        }
        // Where a table does not tell the order, all of them together do.
        for (Table* const t : in_doubt)
            t->big = all_less < 0;
    }

    // The start of an earlier table that has the same numbers before it as the
    // one at `from`, which may well be a copy with all around it; kNone when
    // there is none. `starts` holds where tables start, by those numbers.
    u32 like_before(std::vector<u32>& starts, std::size_t from) const
    {
        constexpr std::size_t kBefore = 8;
        if (from < kBefore)
            return kNone;
        const auto begin = v_.begin() + static_cast<std::ptrdiff_t>(from - kBefore);
        u32 key = 0;
        for (std::size_t k = from - kBefore; k < from; ++k)
            key = (key ^ v_[k]) * 0x9E3779B1u;
        const u32 last = std::exchange(starts[(key ^ key >> 15) & (starts.size() - 1)], static_cast<u32>(from));
        return last != kNone && std::equal(begin, begin + kBefore, v_.begin() + static_cast<std::ptrdiff_t>(last - kBefore)) ? last : kNone;
    }

    // Whether number `k` is as far from the one a small record before as that is
    // from the one before it: what records of any kind foretell by themselves.
    bool goes_on_in_records(std::size_t k, std::size_t from, bool big) const
    {
        for (const std::size_t length : {2u, 3u, 4u, 6u, 8u})
            if (k >= from + 2 * length && v_.at(k, big) + v_.at(k - 2 * length, big) == 2 * v_.at(k - length, big))
                return true;
        return false;
    }

    // --- Tables that go together ---

    // A sign: some distances in one of the two rows of a table, and the place
    // of the number that they start from.
    struct Sign {
        u32 before = 0;         // the one before with the same end of `look`, plus 1
        u32 place : 31 = 0;
        u32 by_number : 1 = 0;  // in the row of keys, in the order of their numbers
        u32 look = 0;           // made of the distances
    };
    // What two like signs say: `shift` added to the key of a place of the
    // later table (or to its number in the table, where no list says its key) is
    // the key of the earlier table that it goes with.
    struct Hint {
        u32 what = 0;  // the earlier table, times 4, plus 2 where the list of the later one says its keys, plus 1 for same_places
        std::int32_t shift = 0;
        u32 place = 0;

        auto operator<=>(const Hint&) const = default;
    };
    // Runs that follow from one earlier table, what they save, and what is left to say.
    struct Trail {
        std::vector<TableRun> runs;
        i64 gain = 0, left = 0;

        bool pays() const { return !runs.empty() && gain > std::min(left, kDoubt) + left / 32; }
        void add(const TableRun& run, i64 saved, i64 rest)
        {
            gain += saved - kRunCost;
            left += rest;
            runs.push_back(run);
        }
    };

    void relate_tables()
    {
        if (tables_.size() < 2)
            return;
        heads_.resize(std::bit_ceil(numbers_in_tables()));
        std::size_t signs = 0;
        for (const Table& t : tables_)
            signs += t.cheap ? 0 : 2 * t.size();
        signs_.reserve(signs);
        for (std::size_t t = 0; t < tables_.size(); ++t)
            for (std::size_t block = first_table_.size(); block * kBlock < tables_[t].to; ++block)
                first_table_.push_back(static_cast<u32>(t));
        std::vector<Hint> hints;
        work_ = kMinWork;
        for (std::size_t t = 0, seen = 0; t < tables_.size(); ++t) {
            work_ += static_cast<i64>(tables_[t].to - seen) * kWork;
            spare_work_ += static_cast<i64>(tables_[t].to - seen) * (kMostWork - kWork);
            seen = tables_[t].to;
            hints.clear();
            const std::size_t old = signs_.size();
            if (!tables_[t].cheap)
                add_signs(tables_[t], hints);
            for (std::size_t s = old; s < signs_.size(); ++s) {
                u32& head = heads_[signs_[s].look & (heads_.size() - 1)];
                signs_[s].before = std::exchange(head, static_cast<u32>(s + 1));
            }
            if (const std::vector<Lead> leads = leads_of(hints, prices_[tables_[t].big]); !leads.empty())
                relate(tables_[t], leads);
        }
    }

    // Adds the signs of table `t`, and to `hints` what earlier signs like them say.
    void add_signs(Table& t, std::vector<Hint>& hints)
    {
        if (t.keys.count != 0) {
            const std::vector<u32> names = keys_of(t.keys, t.from, t.size(), [&](u64 k) { return v_.at(static_cast<std::size_t>(k), t.big); });
            t.names = names_.size();
            names_.insert(names_.end(), names.begin(), names.end());
        }
        std::vector<std::pair<u32, u32>>& row = row_;  // numbers and places
        row.clear();
        for (std::size_t k = t.from; k < t.to; ++k)
            if (v_[k] != t.empty && key_in(t, k) != kNone)
                row.emplace_back(v_.at(k, t.big), static_cast<u32>(k));
        const std::size_t old = signs_.size();
        for (std::size_t k = 0; k < row.size(); ++k)
            if (const u32 look = look_of(row, k, [](const auto& x) { return x.first; }); look != 0)
                signs_.push_back({0, row[k].second & kPlaceBits, 0, look});
        std::sort(row.begin(), row.end());
        for (std::size_t k = 0; k < row.size(); ++k)
            if (const u32 look = look_of(row, k, [&](const auto& x) { return key_in(t, x.second); }); look != 0)
                signs_.push_back({0, row[k].second & kPlaceBits, 1, look});
        for (std::size_t s = old; s < signs_.size(); ++s) {
            const Sign sign = signs_[s];
            const std::size_t mine = hints.size();
            u32 other = heads_[sign.look & (heads_.size() - 1)];
            for (std::size_t tries = 0; other != 0 && tries < kSigns; ++tries) {
                const Sign& earlier = signs_[other - 1];
                other = earlier.before;
                if (earlier.look != sign.look)
                    continue;
                const std::size_t e = table_at(earlier.place);
                if (tables_[e].big != t.big)
                    continue;
                const bool same_places = earlier.by_number == sign.by_number, named = may_use_keys(t, tables_[e]);
                const u32 key = same_places ? key_in(tables_[e], earlier.place) : v_.at(earlier.place, t.big);
                const u32 what = static_cast<u32>(e) << 2 | (same_places ? 1u : 0u), place = static_cast<u32>(sign.place - t.from);
                if (named && key == key_in(t, sign.place))
                    hints.push_back({what | 2u, 0, sign.place});
                // The keys of an earlier table that has no list may start anywhere: then only the order of both tells what goes together.
                if (!named || (same_places && tables_[e].keys.count == 0))
                    hints.push_back({what, static_cast<std::int32_t>(key) - static_cast<std::int32_t>(place), sign.place});
            }
            if (hints.size() - mine > 2)
                drop_repeats(hints, mine);
        }
    }

    // Leaves out what a sign, whose hints start at `from`, says of an earlier
    // table that has it more than once: such a sign tells nothing apart.
    static void drop_repeats(std::vector<Hint>& hints, std::size_t from)
    {
        std::sort(hints.begin() + static_cast<std::ptrdiff_t>(from), hints.end());
        std::size_t kept = from;
        for (std::size_t k = from, next = from; k < hints.size(); k = next) {
            while (next < hints.size() && hints[next].what == hints[k].what)
                ++next;
            if (next - k <= 2)
                for (; k < next; ++k)
                    hints[kept++] = hints[k];
        }
        hints.resize(kept);
    }

    // What a sign is made of: the distances from number `k` of a row to those
    // behind it, as many as it takes to say something; 0 where they say too little.
    template <class Row, class Get> static u32 look_of(const Row& row, std::size_t k, const Get& get)
    {
        u64 h = 0;
        int said = 0;
        std::int32_t before = static_cast<std::int32_t>(get(row[k]));
        for (std::size_t n = 1; n <= kLook && k + n < row.size(); ++n) {
            const std::int32_t x = static_cast<std::int32_t>(get(row[k + n]));
            const u32 distance = static_cast<u32>(x - before);
            before = x;
            h = (h + distance + 1) * 0x9E3779B97F4A7C15u;
            h ^= h >> 32;
            said += std::bit_width(static_cast<u32>(std::abs(static_cast<std::int32_t>(distance))) | 1u) - 1;
            if (n >= 2 && said >= kSaid)
                return static_cast<u32>(h) | 1u << 31;
        }
        return 0;
    }

    std::size_t table_at(std::size_t place) const
    {
        std::size_t t = first_table_[place / kBlock];
        while (tables_[t].to <= place)
            ++t;
        return t;
    }
    // The key of a place of `t`: the one that its list says, or its number in the table.
    u32 key_in(const Table& t, std::size_t place) const { return t.keys.count == 0 ? static_cast<u32>(place - t.from) : names_[t.names + place - t.from]; }
    // Whether the list of `t` can serve a run that follows from `earlier`:
    // it is foreseen itself from that table, which has to lie before it.
    static bool may_use_keys(const Table& t, const Table& earlier) { return t.keys.count != 0 && earlier.to <= t.keys.at; }

    // Hints near each other that agree, or nearly: a table may leave out keys
    // that the other one has. How many there are, and what the numbers at
    // their places cost so far, says whether they mean something: few agree by
    // chance, and many where the numbers are cheap anyway.
    struct Chain {
        u32 what = 0;
        std::int32_t shift = 0;  // of the last one
        u32 place = 0;           // of the last one
        i64 count = 0, worth = 0;
        std::size_t lead = 0;    // the last of its leads
        bool strong() const { return count >= kLeastHints && worth >= kLeastWorth; }
    };
    // Those of a chain that agree in full, from the first place to the last.
    struct Lead {
        u32 what = 0;
        i64 shift = 0;
        std::size_t first = 0, last = 0, chain = 0;
        bool strong = false;
        i64 worth = 0;
    };
    std::vector<Lead> leads_of(std::vector<Hint>& hints, const Prices& prices) const
    {
        std::sort(hints.begin(), hints.end(), [](const Hint& a, const Hint& b) { return a.what != b.what ? a.what < b.what : a.place != b.place ? a.place < b.place : a.shift < b.shift; });
        hints.erase(std::unique(hints.begin(), hints.end()), hints.end());
        std::vector<Chain> chains;
        std::vector<Lead> leads;
        for (const Hint& h : hints) {
            std::size_t best = chains.size();
            std::int32_t least = kDrift + 1;
            for (std::size_t c = chains.size(); c > 0 && chains.size() - c < 24 && chains[c - 1].what == h.what; --c)
                if (const std::int32_t drift = std::abs(chains[c - 1].shift - h.shift); drift < least && h.place - chains[c - 1].place < kNear) {
                    least = drift;
                    best = c - 1;
                }
            if (best == chains.size())
                chains.push_back({h.what, h.shift, h.place, 0, 0, 0});
            Chain& chain = chains[best];
            if (chain.count == 0 || leads[chain.lead].shift != h.shift) {
                chain.lead = leads.size();
                leads.push_back({h.what, h.shift, h.place, h.place, best, false, 0});
            }
            leads[chain.lead].last = h.place;
            if (chain.count == 0 || chain.place != h.place) {
                const i64 worth = i64{prices[h.place]} * kPrice;
                ++chain.count;
                chain.worth += worth;
                leads[chain.lead].worth += worth;
            }
            chain.shift = h.shift;
            chain.place = h.place;
        }
        for (Lead& lead : leads)
            lead.strong = chains[lead.chain].strong();
        std::erase_if(leads, [&](const Lead& lead) { return chains[lead.chain].count < 2; });
        for (std::size_t first = 0, last = 0, hint = 0; first < leads.size(); first = last) {
            while (last < leads.size() && leads[last].what == leads[first].what)
                ++last;
            while (hints[hint].what != leads[first].what)
                ++hint;
            const std::size_t begin = hint;
            while (hint < hints.size() && hints[hint].what == leads[first].what)
                ++hint;
            if (rise_together(std::span(hints).subspan(begin, hint - begin), prices))
                for (std::size_t k = first; k < last; ++k)
                    leads[k].strong = true;
        }
        return leads;
    }

    // Whether the keys that `hints` about one earlier table name go up with the
    // places all along, however far apart they are. The longest row of such
    // hints among n that say nothing is about twice the root of n.
    static bool rise_together(std::span<const Hint> hints, const Prices& prices)
    {
        std::vector<i64> ends;  // the least key that a row of each length ends with
        i64 worth = 0;
        for (std::size_t k = 0, next = 0; k < hints.size(); k = next) {
            while (next < hints.size() && hints[next].place == hints[k].place)
                ++next;
            worth += i64{prices[hints[k].place]} * kPrice;
            // The highest key first, so that a row takes only one of each place.
            for (std::size_t h = next; h > k; --h) {
                const i64 key = i64{hints[h - 1].place} + hints[h - 1].shift;
                const auto end = std::lower_bound(ends.begin(), ends.end(), key);
                if (end == ends.end())
                    ends.push_back(key);
                else
                    *end = key;
            }
        }
        const i64 row = static_cast<i64>(ends.size()), all = static_cast<i64>(hints.size());
        return row >= kLeastHints && row * row >= 9 * all && worth * row >= kLeastWorth * all;
    }

    // Looks for the earlier tables that foretell table `t` best, as `leads` say.
    void relate(const Table& t, std::span<const Lead> leads)
    {
        struct Try {
            std::size_t first = 0, last = 0;  // which leads
            i64 worth = 0;                    // of all of them
            bool proven = false;              // a run follows from that table
        };
        std::vector<Try> tries;
        for (std::size_t first = 0, last = 0; first < leads.size(); first = last) {
            Try x{first, first, 0, false};
            const bool keyed = (leads[first].what & 2) != 0;
            bool good = false;
            for (; last < leads.size() && leads[last].what == leads[first].what; ++last)
                if (keyed ? leads[last].shift == 0 : leads[last].strong) {
                    good = true;
                    x.worth += leads[last].worth;
                }
            x.last = last;
            if (good)
                tries.push_back(x);
        }
        std::stable_sort(tries.begin(), tries.end(), [](const Try& a, const Try& b) { return a.worth > b.worth; });
        tries.resize(std::min(tries.size(), kTries));
        // The best one, and then others for what it leaves at both ends.
        std::vector<std::pair<std::size_t, std::size_t>> open{{t.from, t.to}};
        std::vector<TableRun> runs;
        while (!open.empty()) {
            const auto [begin, end] = open.back();
            open.pop_back();
            Trail best;
            Try* chosen = nullptr;
            for (Try& x : tries) {
                Trail trail = follow(t, leads.subspan(x.first, x.last - x.first), x.proven, begin, end);
                if (trail.pays() && trail.gain > best.gain) {
                    best = std::move(trail);
                    chosen = &x;
                }
            }
            if (chosen == nullptr)
                continue;
            chosen->proven = true;
            const std::size_t first = static_cast<std::size_t>(best.runs.front().at), last = static_cast<std::size_t>(best.runs.back().at + best.runs.back().count);
            runs.insert(runs.end(), best.runs.begin(), best.runs.end());
            const i64 more = std::min(spare_work_, static_cast<i64>(last - first) * kFoundWork);
            work_ += more;
            spare_work_ -= more;
            if (first - begin >= kLeast / 2)
                open.emplace_back(begin, first);
            if (end - last >= kLeast / 2)
                open.emplace_back(last, end);
        }
        std::sort(runs.begin(), runs.end(), [](const TableRun& a, const TableRun& b) { return a.at < b.at; });
        found_.runs.insert(found_.runs.end(), runs.begin(), runs.end());
    }

    // The runs of table `t` between `begin` and `end` that follow from the
    // table that `leads` name. Leads that are not strong only say how a table
    // goes on, or, where it is `proven` that the two go together, how it starts.
    Trail follow(const Table& t, std::span<const Lead> leads, bool proven, std::size_t begin, std::size_t end)
    {
        const Table& e = tables_[leads[0].what >> 2];
        TableRun run;
        run.same_places = (leads[0].what & 1) != 0;
        run.big = t.big;
        run.from = e.from;
        run.size = e.size();
        run.empty = Numbers::in_order(t.empty, run.big);
        run.skipped = Numbers::in_order(e.empty, run.big);
        run.earlier_keys = e.keys;
        Trail trail;
        if ((leads[0].what & 2) != 0) {
            run.keys = t.keys;
            run.at = begin;
            Part part = best_part(run, end, end, false);
            if (part.first != begin) {
                run.at = part.first;
                part = best_part(run, part.last, part.last, true);
            }
            if (part.gain > 0) {
                run.at = part.first;
                run.count = part.last - part.first;
                trail.add(run, part.gain, part.left);
            }
            return trail;
        }
        work_ -= static_cast<i64>(leads.size() / 16);
        std::size_t open = begin, failed = 0;
        std::size_t tried = 0;  // where the last lead to nothing started ...
        i64 shift_tried = 0;    // ... and what it said
        bool learned = false;   // whether known_ knows the last run
        for (const Lead& lead : leads) {
            const i64 shift = lead.shift - static_cast<i64>(t.from);  // from a place in the data to its key
            const std::size_t lowest = std::max(open, static_cast<std::size_t>(std::max<i64>(0, 1 - shift)));
            const std::size_t place = std::max(lead.first, lowest);
            if (place > lead.last || place >= end || (trail.runs.empty() && !lead.strong && !proven))
                continue;
            // A run passes over keys by itself: what failed just before said the same.
            if (failed > 0 && place - tried < kNear / 2 && std::abs(lead.shift - shift_tried) <= kDrift)
                continue;
            if (work_ <= 0 || failed > kFailures)
                break;
            if (!trail.runs.empty() && !learned) {
                // What the last run leaves behind is only asked for when another may go on from it.
                const TableRun& last = trail.runs.back();
                open_relation(known_, last);
                for (std::size_t p = static_cast<std::size_t>(last.at); p < open; ++p)
                    foresee(known_, last, p);
                run.goes_on = learned = true;
            }
            const auto start = [&](std::size_t at) {
                run.at = at;
                run.before = static_cast<u32>(static_cast<i64>(at) + shift - (run.same_places ? 0 : 1));
            };
            // Where it starts: from the first hint on; and, where that pays, from before it.
            const std::size_t least = std::min(end, place + kNear / 2), most = std::min(end, place + 2 * kNear);
            start(place);
            Part part = best_part(run, least, most, false);
            for (std::size_t back = kNear / 2; part.gain > 0 && part.first == run.at && run.at > lowest; back *= 16) {
                start(place - lowest > back ? place - back : lowest);
                part = best_part(run, least, most, false);
            }
            // And how far it goes.
            if (part.gain > 0) {
                start(part.first);
                part = best_part(run, part.first, end, true);
            }
            if (part.gain <= kRunCost || (!run.same_places && run.before >= kNoNumber)) {
                ++failed;
                tried = place;
                shift_tried = lead.shift;
                continue;
            }
            run.count = part.last - part.first;
            trail.add(run, part.gain, part.left);
            open = part.last;
            learned = false;
        }
        return trail;
    }

    // The part of a run that saves the most, and what is left to say of it.
    struct Part {
        std::size_t first = 0, last = 0;
        i64 gain = 0, left = 0;
    };
    // Foresees the numbers from run.at up to `end` at most, and gives up where it
    // does not pay, but not before `least`. The part starts where it saves
    // most, or `right_there`. A run that goes on knows what `known_` has learned.
    Part best_part(TableRun run, std::size_t least, std::size_t end, bool right_there)
    {
        run.count = end - run.at;
        if (run.goes_on)
            trial_ = known_;
        open_relation(trial_, run);
        Part best{static_cast<std::size_t>(run.at), static_cast<std::size_t>(run.at), 0, 0};
        i64 sum = 0, plain = 0;  // what the part so far saves, and what it costs without
        std::size_t first = best.first, p = first;
        for (; p < end && work_ > 0; ++p) {
            sum += foresee(trial_, run, p);
            plain += i64{prices_[run.big][p]} * kPrice;
            if (sum > best.gain) {
                best = {first, p + 1, sum, plain - sum};
            } else if (p >= least && sum < best.gain - kPatience) {
                break;
            } else if (sum < 0 && !right_there) {
                if (p >= least)
                    break;
                sum = plain = 0;
                first = p + 1;
            }
        }
        return best;
    }

    void open_relation(Relation& r, const TableRun& run)
    {
        r.open(run, [&](u64 k) { return k < v_.size() ? v_.at(static_cast<std::size_t>(k), run.big) : 0u; });
        work_ -= static_cast<i64>(run.size) / 4 + 512;
    }

    // Has `r` foresee the number at place `p` and learn it; what that saves.
    i64 foresee(Relation& r, const TableRun& run, std::size_t p)
    {
        std::array<Relation::Guess, Relation::kGuesses> guesses;
        const std::size_t count = r.guess(guesses);
        const u32 value = v_.at(p, run.big);
        std::size_t symbol = 0;
        while (symbol < count && guesses[symbol].value != value)
            ++symbol;
        if (symbol == count)
            symbol = value == run.empty ? 3 : 4;
        const i64 plain = i64{prices_[run.big][p]} * kPrice;
        const std::size_t trust = count > 0 ? static_cast<std::size_t>(guesses[0].trust) : 32;
        const i64 cost = relation_[trust * 16 + r.state()].take(symbol) + (symbol == 4 ? plain + kBit : 0);
        r.learn(value);
        // Looking far around for a number that nothing near foretells takes the longest.
        const bool alone = count > 0 && guesses[0].trust >= 16, far = (r.state() & 3) >= 2;
        work_ -= 1 + (alone ? 8 : 0) + (far ? 2 : 0) + (symbol == 4 ? 3 : 0);
        return plain - cost;
    }

    // --- Numbers that come once ---

    // Finds the tables, or what no run has of them, whose numbers fill enough of
    // a span that those left say something of the next.
    void find_once()
    {
        std::size_t next = 0;
        for (const Table& t : tables_) {
            std::size_t from = t.from;
            for (; next < found_.runs.size() && found_.runs[next].at < t.to; ++next) {
                once_between(t, from, static_cast<std::size_t>(found_.runs[next].at));
                from = static_cast<std::size_t>(found_.runs[next].at + found_.runs[next].count);
            }
            once_between(t, from, t.to);
        }
    }

    void once_between(const Table& t, std::size_t from, std::size_t to)
    {
        if (to < from + kLeast)
            return;
        OnceTable best;
        i64 most = kOnceCost;
        // How many numbers come with each high byte.
        std::array<u32, 256> cells{};
        ++round_;
        for (std::size_t k = from; k < to; ++k)
            if (v_[k] != t.empty && seen_[v_[k]] != round_) {
                seen_[v_[k]] = round_;
                ++cells[v_.at(k, t.big) >> 8];
            }
        // The span where they are denser than one in 8, in 4, in 2.
        for (const i64 least : {32, 64, 128}) {
            i64 sum = 0, top = 0;
            std::size_t begin = 0, first = 0, last = 0;
            for (std::size_t c = 0; c < cells.size(); ++c) {
                sum += i64{cells[c]} - least;
                if (sum <= 0) {
                    sum = 0;
                    begin = c + 1;
                } else if (sum > top) {
                    top = sum;
                    first = begin;
                    last = c;
                }
            }
            if (top == 0)
                continue;
            OnceTable x{from, to - from, 65535, 0};
            for (std::size_t k = from; k < to; ++k)
                if (const u32 n = v_.at(k, t.big); v_[k] != t.empty && n >> 8 >= first && n >> 8 <= last) {
                    x.least = std::min(x.least, n);
                    x.most = std::max(x.most, n);
                }
            if (const i64 gain = once_gain(x, t.big); gain > most) {
                most = gain;
                best = x;
            }
        }
        if (best.count != 0) {
            found_.once.push_back(best);
            found_.big_once.push_back(t.big);
        }
    }

    // What it saves to know which numbers of table `x` are left. The next one
    // left above the last number is likely to follow it. Else, the low byte
    // costs no more than the logarithm of how many are left with the same high
    // byte, but may cost less anyway.
    i64 once_gain(const OnceTable& x, bool big)
    {
        std::array<u32, 256> left{};
        for (u32 n = x.least; n <= x.most; ++n)
            ++left[n >> 8];
        const std::array<u32, 256> all = left;
        i64 gain = 0;
        u32 last = x.most;
        ++round_;
        for (std::size_t k = static_cast<std::size_t>(x.at), end = k + static_cast<std::size_t>(x.count); k < end; ++k) {
            const u32 n = v_.at(k, big);
            if (n < x.least || n > x.most || seen_[v_[k]] == round_)
                continue;
            seen_[v_[k]] = round_;
            const i64 price = i64{prices_[big][k]} * kPrice;
            u32 next = last + 1;
            while (next < n && n - last < 16 && seen_[Numbers::in_order(next, big)] == round_)
                ++next;
            u32& same_high = left[n >> 8];
            gain += std::max<i64>(0, next == n && next != last + 1 ? price - 2 * kBit : std::min(i64{kLog2[all[n >> 8]]}, price) - i64{kLog2[same_high]});
            --same_high;
            last = n;
        }
        return gain;
    }

    Numbers v_;
    FoundTables found_;
    std::vector<Table> keyed_, tables_;
    mutable std::vector<u32> count_ = std::vector<u32>(65536);  // of each number; zeros between uses
    std::vector<u32> seen_ = std::vector<u32>(65536);           // the round that each number was seen in last
    std::vector<std::pair<u32, u32>> first_ = std::vector<std::pair<u32, u32>>(65536);  // where it was seen first in that round, and how often again
    u32 round_ = 0;
    std::array<Prices, 2> prices_;                    // with no other table to foretell the numbers, for both orders of their bytes
    std::vector<Sign> signs_;
    std::vector<u32> heads_;                          // the last sign with an end of `look`, plus 1
    std::vector<u32> first_table_;                    // that ends behind the start of each block
    std::vector<std::pair<u32, u32>> row_;            // of the table whose signs are looked for
    std::vector<u32> names_;                          // the keys of the places of all tables that have a list for them
    std::array<SymbolCost<5>, 33 * 16> relation_;
    Relation known_, trial_;
    i64 list_work_;                                   // numbers that may still be looked at for the tables of lists
    i64 work_ = 0, spare_work_ = 0;                   // what may still be done, and what may be added to it
};

}  // namespace table_finder_detail

// Finds the runs of numbers in `data` that follow from earlier tables, the
// tables that hold each number once, and the lists of ranges. For packing.
inline FoundTables find_number_tables(std::span<const std::uint8_t> data)
{
    return table_finder_detail::Finder(data).find();
}

}  // namespace flz::detail
