// What tables of 16-bit numbers say of each other, and of their own numbers.
//
// Programs and libraries hold tables of numbers that say one thing twice: a
// table that turns the characters of one set into those of another, and the
// one that turns them back; or two tables that turn the same characters into
// those of two other sets. Here the later table is foreseen from the earlier
// one (Relation). Where a table leaves out what it has nothing for, a list of
// ranges says which keys its places have; such lists have a rule of their own
// (RangeNumbers), and an earlier table says which keys to expect in them
// (NextKeys). The numbers of a table that holds each of them once are foreseen
// from those that are left (Unused).
//
// All places are counted in numbers of two bytes from the start of the data.
// What is computed here is the same when packing and unpacking: from numbers
// before the one that is coded, whatever they are.
#pragma once

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <utility>
#include <vector>

namespace flz::detail {

// How the bytes of a stretch of data stand for numbers.
enum class NumberKind : std::uint8_t {
    kBytes,
    kPairs,      // of 2 bytes, the lowest first
    kFours,      // of 4
    kEights,     // of 8
    kBigPairs,   // of 2 bytes, the highest first
    kRanges,     // of 2 bytes, the lowest first, in threes: a range's first key, its last, and the place of the first in the table
    kBigRanges,  // the same, the highest first
};
inline constexpr std::uint8_t kLastNumberKind = static_cast<std::uint8_t>(NumberKind::kBigRanges);
constexpr bool in_pairs(NumberKind k) { return k == NumberKind::kPairs || k == NumberKind::kBigPairs; }
constexpr bool in_ranges(NumberKind k) { return k == NumberKind::kRanges || k == NumberKind::kBigRanges; }

// Data from `begin` on, up to the next stretch: records of `length` bytes, or
// of no known length when it is 0. The numbers are counted from `begin` on.
struct TableStretch {
    std::uint64_t begin = 0;
    std::uint32_t length = 0;  // at most kMaxStretchRecord; 6 for ranges
    NumberKind numbers = NumberKind::kBytes;

    bool operator==(const TableStretch&) const = default;
};
inline constexpr std::uint32_t kMaxStretchRecord = 255;

// `count` ranges from the place `at` on, three numbers each, that say which
// keys the places of the table at `table` have. None when `count` is 0.
struct RangeList {
    std::uint64_t at = 0, count = 0, table = 0;

    bool operator==(const RangeList&) const = default;
};

inline constexpr std::uint32_t kNoNumber = 65536;

// A run of `count` numbers from `at` on that follows from the `size` numbers
// from `from` on, which lie before it.
struct TableRun {
    std::uint64_t at = 0, count = 0, from = 0, size = 0;
    // What a place of the run goes with: a number of the earlier table with
    // the same value, or the place with the same key.
    bool same_places = false;
    bool goes_on = false;               // with what the run before has learned of the same table
    bool big = false;                   // both tables hold the highest byte first
    std::uint32_t before = 0;           // the key of the place before the run, or that of its first one with `same_places`
    std::uint32_t empty = kNoNumber;    // the number of a place that the run has nothing for
    std::uint32_t skipped = kNoNumber;  // the same in the earlier table
    RangeList keys, earlier_keys;       // of the table that the run is in, and of the earlier one

    bool operator==(const TableRun&) const = default;
};

// `count` numbers from `at` on that lie from `least` to `most`, nearly all of them once.
struct OnceTable {
    std::uint64_t at = 0, count = 0;
    std::uint32_t least = 0, most = 0;

    bool operator==(const OnceTable&) const = default;
};

// How data is coded as tables of numbers: stretches that cover it, the first
// from 0 on, and the runs and tables in them, each in the order of their places.
struct TablePlan {
    std::vector<TableStretch> stretches;
    std::vector<TableRun> runs;
    std::vector<OnceTable> once;
};

namespace number_table_detail {

using u32 = std::uint32_t;
inline constexpr u32 kNone = ~u32{0};

// The keys of the `size` places from `from` on, as `list` says; kNone for a
// place that no range has. `number(k)` gives the number at place k.
template <class Numbers> std::vector<u32> keys_of(const RangeList& list, std::uint64_t from, std::uint64_t size, const Numbers& number)
{
    std::vector<u32> keys(static_cast<std::size_t>(size), kNone);
    u32 next = number(list.at + 2);  // the place in the table that the next range goes on from
    for (std::uint64_t i = 0; i < list.count; ++i) {
        const u32 first = number(list.at + 3 * i), last = number(list.at + 3 * i + 1), place = number(list.at + 3 * i + 2);
        if (place != next || last < first)
            continue;
        for (u32 key = first; key <= last; ++key)
            if (const std::uint64_t p = list.table + place + (key - first) - from; p < size)
                keys[static_cast<std::size_t>(p)] = key;
        next = place + last - first + 1;
        if (next >= 65536)
            break;
    }
    return keys;
}

// Foresees the numbers of a run from the earlier table and from the numbers of
// the run so far.
//
// The earlier table gives a sorted list of keys, each with a partner: for its
// numbers, the places they stand at; for its places, the numbers there. The
// run holds one number for each key in turn, and that number goes up with the
// partner: where two partners are neighbours, so are, nearly always, the
// numbers of the run. What the run has for the neighbours of a partner thus
// says what it has for that one, or that it has nothing.
class Relation {
public:
    // A number that may come next, and the class of trust in it, below 32.
    struct Guess {
        u32 value = 0;
        int trust = 0;
    };
    static constexpr std::size_t kGuesses = 3;

    // Starts `run`. `number(k)` gives the number at place k, before the run.
    template <class Numbers> void open(const TableRun& run, const Numbers& number)
    {
        by_places_ = run.same_places;
        empty_ = run.empty;
        now_ = run.before;
        exact_now_ = by_places_;
        dense_ = false;
        lucky_ = 0;
        pending_ = {};
        if (!run.goes_on)
            read_tables(run, number);
        next_ = rank_from(exact_now_ ? now_ : now_ + 1);
    }

    // Up to three guesses for the next number, the best first; how many.
    std::size_t guess(std::array<Guess, kGuesses>& guesses)
    {
        count_ = 0;
        if (place_ < own_keys_.size() && own_keys_[place_] != kNone) {
            now_ = own_keys_[place_];
            exact_now_ = true;
            next_ = rank_from(now_);
        }
        const u32 key = exact_now_ ? now_ : now_ + 1;
        key_known_ = next_ < keys_.size() && keys_[next_] == key;
        // The first key from here on that the run has something for, as the neighbours of its partner say.
        likely_ = kNone;
        for (u32 r = next_; r < keys_.size() && r - next_ < kAhead; ++r)
            if (!left_out(partners_[r])) {
                likely_ = r;
                break;
            }
        const bool here = key_known_ && likely_ == next_, told = earlier_named_ && !by_places_ && here;
        Near near;
        if (likely_ != kNone && !told)
            near = near_to(partners_[likely_], kNearest);
        const u32 gap = likely_ == kNone ? 3 : here ? 0 : keys_[likely_] - key < 64 ? 1 : 2;
        // Each kind of guess has a record of how often it was right.
        const auto put = [&](u32 value, std::size_t kind) {
            for (std::size_t k = 0; k < count_; ++k)
                if (guesses[k].value == value)
                    return;
            if (count_ < kGuesses) {
                guesses[count_].value = value;
                kinds_[count_++] = kind;
            }
        };
        if (told)
            put(partners_[next_], 11);
        if (here) {
            for (std::size_t k = 0; k < near.count; ++k)
                put(near.values[k], k);
            put(empty_ < kNoNumber ? empty_ : 0, 2);
        } else if (empty_ < kNoNumber) {
            if (gap == 1 || !dense_) {
                put(empty_, 3);
                for (std::size_t k = 0; k < near.count; ++k)
                    put(near.values[k], 4 + k);
            } else {
                if (near.count > 0)
                    put(near.values[0], 6);
                put(empty_, 7);
                if (near.count > 1)
                    put(near.values[1], 8);
            }
        } else {
            for (std::size_t k = 0; k < near.count; ++k)
                put(near.values[k], 9 + k);
        }
        for (std::size_t k = 0; k < count_; ++k) {
            guesses[k].trust = static_cast<int>((right_[kinds_[k]] & 15) + (near.count == 1 ? 16u : 0u));
            said_[k] = guesses[k].value;
        }
        state_ = gap | (key_known_ ? 4u : 0u) | (dense_ ? 8u : 0u);
        return count_;
    }
    // Where the run stands beside the keys, below 16, after guess().
    u32 state() const { return state_; }

    // The number that guess() was asked for is `value`.
    void learn(u32 value)
    {
        for (std::size_t k = 0; k < count_; ++k)
            right_[kinds_[k]] = (right_[kinds_[k]] << 1 | (said_[k] == value ? 1u : 0u)) & 255;
        const u32 key = exact_now_ ? now_ : now_ + 1;
        exact_now_ = false;
        const std::size_t place = place_++;
        if (value == empty_) {
            if (key_known_)
                has_[partners_[next_++]] = kLeftOut;
            now_ = key;
            dense_ = false;
            return;
        }
        dense_ = true;
        const bool told = place < own_keys_.size() && own_keys_[place] != kNone;
        if (told && !key_known_) {
            now_ = key;
            return;
        }
        bool sure = true;
        const u32 rank = whose(value, key, told, sure);
        if (rank >= keys_.size()) {
            now_ = key;
            while (next_ < keys_.size() && keys_[next_] <= now_)
                ++next_;
            return;
        }
        if (sure) {
            // The run passed over the keys before it.
            if (rank >= next_ && rank - next_ <= kStep)
                for (u32 r = next_; r < rank; ++r)
                    if (has_[partners_[r]] == kUnknown)
                        has_[partners_[r]] = kLeftOut;
            has_[partners_[rank]] = static_cast<std::int32_t>(value);
            partner_of_[value] = partners_[rank];
        }
        now_ = keys_[rank];
        next_ = rank + 1;
    }

private:
    static constexpr std::int32_t kUnknown = -1, kLeftOut = -2;
    static constexpr u32 kStep = 40;       // the most keys passed over at once
    static constexpr u32 kAhead = 400;     // how far to look for a key that the run has something for
    static constexpr u32 kNearest = 512;   // how far neighbours may lie
    static constexpr u32 kAgree = 8;      // and how many that say the same are enough
    struct Near {
        std::array<u32, 2> values{};
        std::size_t count = 0;
    };

    template <class Numbers> void read_tables(const TableRun& run, const Numbers& number)
    {
        const std::vector<u32> names = run.earlier_keys.count != 0 ? keys_of(run.earlier_keys, run.from, run.size, number) : std::vector<u32>{};
        earlier_named_ = !names.empty();
        own_keys_ = run.keys.count != 0 ? keys_of(run.keys, run.at, run.count, number) : std::vector<u32>{};
        std::vector<std::pair<u32, u32>> pairs;  // keys and partners
        std::vector<bool> seen(65536);
        for (std::uint64_t i = 0; i < run.size; ++i) {
            const u32 value = number(run.from + i), name = earlier_named_ ? names[static_cast<std::size_t>(i)] : static_cast<u32>(i);
            if (value == run.skipped || name == kNone)
                continue;
            if (by_places_)
                pairs.emplace_back(name, value);
            else if (!seen[value]) {
                seen[value] = true;
                pairs.emplace_back(value, name);
            }
        }
        std::sort(pairs.begin(), pairs.end());
        keys_.clear();
        partners_.clear();
        for (const auto& [key, partner] : pairs) {
            keys_.push_back(key);
            partners_.push_back(partner);
        }
        const std::size_t partners = by_places_ || earlier_named_ ? 65536 : static_cast<std::size_t>(run.size);
        has_.assign(partners, kUnknown);
        rank_of_.assign(partners, kNone);
        for (std::size_t r = keys_.size(); r-- > 0;)
            rank_of_[partners_[r]] = static_cast<u32>(r);
        partner_of_.assign(65536, kNone);
        right_ = {};
        place_ = 0;
        turn_ = 0;
    }

    u32 rank_from(u32 key) const { return static_cast<u32>(std::lower_bound(keys_.begin(), keys_.end(), key) - keys_.begin()); }

    // The rank of the key whose number `value` is, kNone when nothing tells;
    // `sure` when it is worth keeping. `key` is that of the place, and `told`
    // says that the list of ranges gives it.
    u32 whose(u32 value, u32 key, bool told, bool& sure)
    {
        const auto fits = [&](u32 rank) {
            if (rank >= keys_.size())
                return false;
            const Near n = near_to(partners_[rank], kNearest);
            return (n.count > 0 && n.values[0] == value) || (n.count > 1 && n.values[1] == value);
        };
        u32 rank = kNone;
        if (key_known_ && (told || fits(next_)))
            rank = next_;
        else if (likely_ != kNone && fits(likely_))
            rank = likely_;
        if (rank != kNone) {
            lucky_ = std::min(lucky_ + 1, 8);
            if (lucky_ > 2)
                pending_ = {};
            return rank;
        }
        // The ranks of the keys that the numbers on both sides of `value` point to.
        std::array<u32, 2> beside{kNone, kNone};
        for (const std::size_t side : {std::size_t{0}, std::size_t{1}})
            for (u32 d = 1; d <= 64; ++d) {
                if (side == 0 ? value < d : value + d > 65535)
                    break;
                const u32 other = partner_of_[side == 0 ? value - d : value + d];
                if (other == kNone)
                    continue;
                const std::int64_t partner = std::int64_t{other} + (side == 0 ? std::int64_t{d} : -std::int64_t{d});
                if (partner >= 0 && partner < static_cast<std::int64_t>(has_.size()) && rank_of_[static_cast<std::size_t>(partner)] != kNone && has_[static_cast<std::size_t>(partner)] < 0)
                    beside[side] = rank_of_[static_cast<std::size_t>(partner)];
                break;
            }
        for (const u32 r : beside)
            if (r != kNone && r >= next_ && r - next_ <= kStep)
                return r;
        // A key further off, when a number shortly before pointed as far.
        const auto away = [&](u32 r) { return std::int64_t{keys_[r]} - static_cast<std::int64_t>(place_); };
        for (const u32 r : beside)
            if (r != kNone)
                for (const auto& [distance, at] : pending_)
                    if (at != 0 && place_ - at < 40 && distance == away(r)) {
                        lucky_ = 1;
                        return r;
                    }
        for (const u32 r : beside)
            if (r != kNone)
                pending_[turn_++ % pending_.size()] = {away(r), place_};
        lucky_ = std::max(lucky_ - 1, -4);
        if (key_known_) {
            sure = (near_to(partners_[next_], 6).count == 0 && lucky_ > -4) || lucky_ >= 1;
            return next_;
        }
        if (likely_ != kNone && beside[0] == kNone && beside[1] == kNone && keys_[likely_] - key < 64 && near_to(partners_[likely_], 6).count == 0) {
            sure = lucky_ > -4;
            return likely_;
        }
        return kNone;
    }

    // Whether the neighbours of `partner` say that the run has nothing for it.
    bool left_out(u32 partner) const
    {
        int yes = 0, no = 0;
        for (u32 d = 1; d <= 48 && yes + no < 3; ++d)
            for (const bool below : {true, false}) {
                if (below ? partner < d : partner + d >= has_.size())
                    continue;
                const std::int32_t h = has_[below ? partner - d : partner + d];
                yes += h == kLeftOut;
                no += h >= 0;
            }
        return yes > no;
    }
    // What the run may have for `partner`, from what it has for its neighbours, at most `most` away.
    Near near_to(u32 partner, u32 most) const
    {
        Near n;
        u32 agree = 0;
        for (u32 d = 1; d <= most && n.count < 2 && agree < kAgree; ++d)
            for (const bool below : {true, false}) {
                if (n.count == 2 || (below ? partner < d : partner + d >= has_.size()))
                    continue;
                const std::int32_t h = has_[below ? partner - d : partner + d];
                if (h < 0)
                    continue;
                const u32 value = (below ? static_cast<u32>(h) + d : static_cast<u32>(h) - d) & 65535;
                if (n.count == 0 || n.values[0] != value)
                    n.values[n.count++] = value;
                else
                    ++agree;
            }
        return n;
    }

    bool by_places_ = false, earlier_named_ = false;
    u32 empty_ = kNoNumber;
    std::vector<u32> keys_, partners_;   // of the earlier table, by the keys
    std::vector<u32> rank_of_;           // of a partner among the keys
    std::vector<std::int32_t> has_;      // the number that the run has for a partner
    std::vector<u32> partner_of_;        // the partner that the run has a number for
    std::vector<u32> own_keys_;          // of the places of the run, where a list gives them
    std::array<u32, 13> right_{};        // whether the last eight guesses of a kind were right, a bit each
    std::array<std::size_t, kGuesses> kinds_{};
    std::array<u32, kGuesses> said_{};
    std::size_t count_ = 0;
    std::array<std::pair<std::int64_t, std::size_t>, 8> pending_{};  // keys that numbers pointed to: how far off, and when
    std::size_t place_ = 0, turn_ = 0;
    int lucky_ = 0;                      // how well the last numbers fitted
    u32 now_ = 0, next_ = 0;             // the key of the place before, and the rank of the next
    u32 likely_ = kNone, state_ = 0;
    bool dense_ = false, key_known_ = false;
    bool exact_now_ = false;             // `now_` is the key of this place, not of the one before
};

// The numbers of a list of ranges, foreseen one from the other: the first key
// from the end of the range before, the last from the first, and the place
// from where the range before ended.
class RangeNumbers {
public:
    enum Column : std::uint32_t { kFirst, kLast, kPlace };

    u32 expected() const { return column_ == kFirst ? before_ : column_ == kLast ? first_ : next_; }
    std::uint32_t column() const { return column_; }
    u32 first() const { return first_; }
    u32 last() const { return last_; }
    bool in_line(u32 place) const { return place == next_; }
    void take(u32 value)
    {
        if (column_ == kFirst) {
            first_ = value;
        } else if (column_ == kLast) {
            last_ = value;
        } else {
            if (value == next_)
                next_ = (value + last_ - first_ + 1) & 65535;
            before_ = std::max(first_, last_);
        }
        column_ = column_ == kPlace ? 0 : column_ + 1;
    }

private:
    u32 before_ = 0, next_ = 0, first_ = 0, last_ = 0;
    std::uint32_t column_ = kFirst;
};

// The keys that the earlier table of a run has, for the list of ranges that
// gives the run its keys and stands before it.
class NextKeys {
public:
    template <class Numbers> void open(const TableRun& run, const Numbers& number)
    {
        keys_.clear();
        const std::vector<u32> names = run.earlier_keys.count != 0 ? keys_of(run.earlier_keys, run.from, run.size, number) : std::vector<u32>{};
        for (std::uint64_t i = 0; i < run.size; ++i)
            if (const u32 value = number(run.from + i); value != run.skipped) {
                const u32 key = !run.same_places ? value : names.empty() ? static_cast<u32>(i) : names[static_cast<std::size_t>(i)];
                if (key < 65536)
                    keys_.push_back(key);
            }
        std::sort(keys_.begin(), keys_.end());
        keys_.erase(std::unique(keys_.begin(), keys_.end()), keys_.end());
        used_.assign(keys_.size() + 1, false);
        bridged_ = 1;
        ended_ = 4096;
    }
    // The first key above `key` that no range has yet.
    u32 after(u32 key) const
    {
        std::size_t k = rank(key + 1);
        while (k < keys_.size() && used_[k])
            ++k;
        return k < keys_.size() ? keys_[k] : 65535;
    }
    // The last key from `key` on before the first gap wider than those that ranges went over ...
    u32 reach(u32 key) const { return reach(key, bridged_); }
    // ... and before the first as wide as one that a range ended at.
    u32 least_reach(u32 key) const { return reach(key, ended_ - 1); }
    // A range from `first` to `last` came, `in_line` with the ranges before.
    void take(u32 first, u32 last, bool in_line)
    {
        last = std::max(first, last);
        std::size_t k = rank(first);
        for (; k < keys_.size() && keys_[k] <= last; ++k) {
            used_[k] = true;
            if (in_line && k + 1 < keys_.size() && keys_[k + 1] <= last)
                bridged_ = std::max(bridged_, std::min(keys_[k + 1] - keys_[k], u32{4095}));
        }
        if (in_line && k < keys_.size() && k > 0)
            ended_ = std::min(ended_, keys_[k] - keys_[k - 1]);
    }

private:
    std::size_t rank(u32 key) const { return static_cast<std::size_t>(std::lower_bound(keys_.begin(), keys_.end(), key) - keys_.begin()); }
    u32 reach(u32 key, u32 most) const
    {
        std::size_t k = rank(key);
        if (k >= keys_.size() || keys_[k] != key)
            return key;
        while (k + 1 < keys_.size() && !used_[k + 1] && keys_[k + 1] - keys_[k] <= most)
            ++k;
        return keys_[k];
    }

    std::vector<u32> keys_;
    std::vector<bool> used_;
    u32 bridged_ = 1, ended_ = 4096;  // the widest gap within a range, the narrowest at the end of one
};

// The numbers of a table that holds each once, less those that have come: how
// many are left under each node of the tree of their 16 bits, whose root is 1.
class Unused {
public:
    void open(const OnceTable& table)
    {
        table_ = table;
        left_.assign(2 * kNoNumber, 0);
        for (u32 x = table.least; x <= table.most; ++x)
            left_[kNoNumber + x] = 1;
        for (std::size_t node = kNoNumber - 1; node > 0; --node)
            left_[node] = left_[2 * node] + left_[2 * node + 1];
    }
    void take(u32 value)
    {
        if (left_[kNoNumber + value] != 0)
            for (std::size_t node = kNoNumber + value; node > 0; node /= 2)
                --left_[node];
    }
    // The least one left above `value`; kNoNumber when there is none.
    u32 above(u32 value) const
    {
        std::size_t node = kNoNumber + std::size_t{value};
        while (node > 1 && ((node & 1) != 0 || left_[node + 1] == 0))
            node /= 2;
        if (node <= 1)
            return kNoNumber;
        ++node;
        while (node < kNoNumber)
            node = left_[2 * node] != 0 ? 2 * node : 2 * node + 1;
        return static_cast<u32>(node - kNoNumber);
    }
    bool holds(u32 value) const { return value >= table_.least && value <= table_.most; }
    const OnceTable& table() const { return table_; }
    const std::uint32_t* tree() const { return left_.data(); }

private:
    std::vector<std::uint32_t> left_;
    OnceTable table_;
};

}  // namespace number_table_detail
}  // namespace flz::detail
