// Candidate positions for matches, grouped by their first three bytes.
//
// A hash table with linear probing maps the three bytes to the positions that
// share them, kept in a list newest first. Each slot is one 64-bit word: the
// three bytes, the newest entry of the list and how many entries it holds. The
// table holds only the keys in use, at most half full, so a lookup usually
// reads one place of it, and the list starts right there.
#pragma once

#include <algorithm>
#include <cassert>
#include <cstdint>
#include <vector>

namespace flz::detail {

class MatchFinder {
public:
    static constexpr std::size_t kNoSlot = ~std::size_t{0};
    // Entries are numbered in 24 bits: at most this many positions between two clear() calls.
    static constexpr std::size_t kMaxPositions = (std::size_t{1} << 24) - 1;
    // Most positions a list may keep (insert()'s max_entries).
    static constexpr int kMaxListLength = 0xFFFE;
    // prefetch() steps, for insertions further and further ahead.
    static constexpr int kPrefetchSteps = 2;

    MatchFinder() { clear(); }

    // Room for `positions` entries, so the position store does not grow by doubling.
    void reserve(std::size_t positions) { entries_.reserve(positions); }

    // Forgets every position. The table keeps its size: the next stretch of
    // input most likely has about as many keys.
    void clear()
    {
        if (slots_.empty())
            slots_.resize(kFirstSlots);
        std::fill(slots_.begin(), slots_.end(), kEmpty);
        mask_ = slots_.size() - 1;
        used_ = 0;
        entries_.clear();
        free_entry_ = kNone;
    }

    // Slot holding the list for the three bytes at `s`, or kNoSlot when there
    // is none. The slot stays valid until the next insert() or the removal of
    // a list.
    std::size_t find(const std::uint8_t* s) const
    {
        const std::uint32_t key = key_of(s);
        for (std::size_t i = home(key);; i = (i + 1) & mask_) {
            if (slots_[i] == kEmpty)
                return kNoSlot;
            if (key_in(slots_[i]) == key)
                return i;
        }
    }

    // Asks for the memory that inserting the three bytes at `s` will touch: step
    // 0 the slot, step 1 the newest entry it names, which only reads what step 0
    // fetched.
    void prefetch(const std::uint8_t* s, int step) const
    {
        if (step == 0) {
            __builtin_prefetch(&slots_[home(key_of(s))], 1);
            return;
        }
        if (const std::size_t slot = find(s); slot != kNoSlot)
            __builtin_prefetch(&entries_[first_in(slots_[slot])], 1);
    }

    // Adds `position` (whose three bytes start at `s`) as the newest entry. When
    // the list already holds `max_entries`, its oldest entry is reused.
    void insert(const std::uint8_t* s, std::uint32_t position, int max_entries)
    {
        assert(max_entries >= 1 && max_entries <= kMaxListLength);
        const std::uint32_t key = key_of(s);
        std::size_t i = home(key);
        while (slots_[i] != kEmpty && key_in(slots_[i]) != key)
            i = (i + 1) & mask_;
        if (slots_[i] == kEmpty) {
            if (2 * (used_ + 1) > slots_.size()) {
                grow();
                i = home(key);
                while (slots_[i] != kEmpty)
                    i = (i + 1) & mask_;
            }
            const std::uint32_t e = new_entry();
            entries_[e] = Entry{position, e, kNone};
            slots_[i] = pack(key, e, 1);
            ++used_;
            return;
        }

        const std::uint32_t first = first_in(slots_[i]);
        const int count = count_in(slots_[i]);
        std::uint32_t e;
        if (count >= max_entries) {
            // The oldest entry becomes the newest.
            e = entries_[first].prev;
            if (e != first) {
                const std::uint32_t last = entries_[e].prev;
                entries_[last].next = kNone;
                entries_[e] = Entry{position, last, first};
                entries_[first].prev = e;
            } else {
                entries_[e].position = position;
            }
            slots_[i] = pack(key, e, count);
        } else {
            e = new_entry();
            entries_[e] = Entry{position, entries_[first].prev, first};
            entries_[first].prev = e;
            slots_[i] = pack(key, e, count + 1);
        }
    }

    // Visits the list in `slot` newest first. `keep(position, visited_before)`
    // runs for each; returning false drops the position. A list left empty is
    // removed with its slot.
    template <class Visit>
    void scan(std::size_t slot, Visit&& keep)
    {
        std::uint32_t first = first_in(slots_[slot]);
        int count = count_in(slots_[slot]);
        int visited = 0;
        for (std::uint32_t e = first; e != kNone;) {
            const std::uint32_t next = entries_[e].next;
            if (!keep(entries_[e].position, visited)) {
                unlink(first, e);
                free_entry(e);
                --count;
            }
            ++visited;
            e = next;
        }
        update(slot, first, count);
    }

    // Drops every position below `min_position` from the list in `slot`,
    // removing the list when it empties.
    void prune(std::size_t slot, std::int64_t min_position)
    {
        std::uint32_t first = first_in(slots_[slot]);
        int count = count_in(slots_[slot]);
        // Positions fall along the list, so the ones to drop are at its end.
        while (count > 0) {
            const std::uint32_t last = entries_[first].prev;
            if (entries_[last].position >= min_position)
                break;
            unlink(first, last);
            free_entry(last);
            --count;
        }
        update(slot, first, count);
    }

private:
    static constexpr std::size_t kFirstSlots = 1u << 12;
    static constexpr std::uint32_t kNone = 0xFFFFFFu;     // no entry
    static constexpr std::uint64_t kEmpty = ~std::uint64_t{0};  // a free slot: its count is above kMaxListLength

    // An entry links to the next older one; prev links to the next newer one,
    // and from the newest entry to the oldest, so a list is a ring that way.
    struct Entry {
        std::uint32_t position;
        std::uint32_t prev, next;
    };

    // A slot: bits 0-23 the three bytes, 24-47 the newest entry, 48-63 the count.
    static std::uint64_t pack(std::uint32_t key, std::uint32_t first, int count)
    {
        return key | std::uint64_t{first} << 24 | std::uint64_t(count) << 48;
    }
    static std::uint32_t key_in(std::uint64_t slot) { return static_cast<std::uint32_t>(slot) & 0xFFFFFFu; }
    static std::uint32_t first_in(std::uint64_t slot) { return static_cast<std::uint32_t>(slot >> 24) & 0xFFFFFFu; }
    static int count_in(std::uint64_t slot) { return static_cast<int>(slot >> 48); }

    static std::uint32_t key_of(const std::uint8_t* s) { return s[0] | std::uint32_t{s[1]} << 8 | std::uint32_t{s[2]} << 16; }

    std::size_t home(std::uint32_t key) const { return static_cast<std::size_t>((key * 0x9E3779B97F4A7C15ull) >> 32) & mask_; }

    // Twice as many slots, every key moved to its place in them.
    void grow()
    {
        std::vector<std::uint64_t> old(slots_.size() * 2, kEmpty);
        old.swap(slots_);
        mask_ = slots_.size() - 1;
        for (const std::uint64_t x : old) {
            if (x == kEmpty)
                continue;
            std::size_t i = home(key_in(x));
            while (slots_[i] != kEmpty)
                i = (i + 1) & mask_;
            slots_[i] = x;
        }
    }

    std::uint32_t new_entry()
    {
        if (free_entry_ != kNone) {
            const std::uint32_t i = free_entry_;
            free_entry_ = entries_[i].next;
            return i;
        }
        assert(entries_.size() < kMaxPositions);
        entries_.emplace_back();
        return static_cast<std::uint32_t>(entries_.size() - 1);
    }

    void free_entry(std::uint32_t e)
    {
        entries_[e].next = free_entry_;
        free_entry_ = e;
    }

    // Takes entry `e` out of the list whose newest entry is `first`.
    void unlink(std::uint32_t& first, std::uint32_t e)
    {
        const Entry x = entries_[e];
        if (e == first) {
            first = x.next;
            if (first != kNone)
                entries_[first].prev = x.prev;
        } else {
            entries_[x.prev].next = x.next;
            entries_[x.next != kNone ? x.next : first].prev = x.prev;
        }
    }

    // Stores the list's new head and count, or removes the slot when it is empty.
    void update(std::size_t slot, std::uint32_t first, int count)
    {
        if (count > 0)
            slots_[slot] = pack(key_in(slots_[slot]), first, count);
        else
            erase(slot);
    }

    // Frees `slot`; the keys after it in its run move back, so that every key
    // stays reachable from its home slot.
    void erase(std::size_t slot)
    {
        std::size_t hole = slot;
        for (std::size_t i = (hole + 1) & mask_; slots_[i] != kEmpty; i = (i + 1) & mask_) {
            // A key may fill the hole when its home is not between the hole and
            // its place, cyclically.
            const std::size_t h = home(key_in(slots_[i]));
            if (((i - h) & mask_) >= ((i - hole) & mask_)) {
                slots_[hole] = slots_[i];
                hole = i;
            }
        }
        slots_[hole] = kEmpty;
        --used_;
    }

    std::vector<std::uint64_t> slots_;
    std::size_t mask_ = 0;
    std::size_t used_ = 0;  // slots holding a key
    std::vector<Entry> entries_;
    std::uint32_t free_entry_ = kNone;
};

}  // namespace flz::detail
