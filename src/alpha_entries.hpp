// The table of addresses of an Alpha program (GOT), as far as its code
// reaches it from the global pointer: the names of its entries, and which of
// them an instruction loads next (EntryRanking).
//
// The names are the same in every library, the places of the entries are not.
// So what is learned of an entry with a name goes by that name.
#pragma once

#include <algorithm>
#include <array>
#include <bit>
#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

#include "alpha_signature.hpp"
#include "candidate_ranking.hpp"
#include "decision_coding.hpp"
#include "memory_ranking.hpp"
#include "page_memory.hpp"

namespace flz::detail {
namespace instruction_detail {

struct AlphaEntry {
    std::uint32_t displacement = 0;  // from the global pointer, 16 bits
    std::uint32_t name = 0;          // a number for its name; 0: it has none
    std::uint32_t signature = 0;     // of the function of this name (AlphaSection::signatures)
    std::uint32_t kind = 0;          // below kKinds: the section its address lies in, and whether it has a name and is a function known by that

    static constexpr std::uint32_t kKinds = 64;
};

// Finds the entries of one table, which lie one behind the other, by their
// displacements and by their names.
class EntryTable {
public:
    static constexpr std::size_t kMost = (std::size_t{1} << 16) / 8;  // that a displacement can reach
    static constexpr std::uint32_t kNone = ~std::uint32_t{0};

    void start(std::span<const AlphaEntry> entries)
    {
        entries_ = entries.first(std::min(entries.size(), kMost));
        std::fill(places_.begin(), places_.end(), std::uint16_t{0});
        for (std::uint32_t k = 0; k < entries_.size(); ++k)
            if (const std::uint32_t name = entries_[k].name; name != 0)
                if (std::uint16_t& place = places_[slot_of(name)]; place == 0)  // of several with one name, the first
                    place = static_cast<std::uint16_t>(k + 1);
    }
    std::size_t size() const { return entries_.size(); }
    const AlphaEntry& operator[](std::size_t k) const { return entries_[k]; }
    // The number of the entry at `displacement`, or of the one that has `name`; kNone.
    std::uint32_t at(std::uint32_t displacement) const
    {
        const std::uint32_t apart = entries_.empty() ? 1 : (displacement - entries_[0].displacement) & 0xffff;
        return apart % 8 == 0 && apart / 8 < entries_.size() ? apart / 8 : kNone;
    }
    std::uint32_t of(std::uint32_t name) const
    {
        const std::uint32_t place = name == 0 ? 0 : places_[slot_of(name)];
        return place == 0 ? kNone : place - 1;
    }
    std::uint32_t name_at(std::uint32_t displacement) const
    {
        const std::uint32_t k = at(displacement);
        return k == kNone ? 0 : entries_[k].name;
    }

private:
    // The slot of `name`, or the free one where it belongs. At most half of them are taken.
    std::size_t slot_of(std::uint32_t name) const
    {
        std::size_t s = (name * 0x9E3779B1u) >> (32 - kSlotBits);
        while (places_[s] != 0 && entries_[places_[s] - 1u].name != name)
            s = (s + 1) & (places_.size() - 1);
        return s;
    }
    static constexpr int kSlotBits = 14;
    static_assert(std::size_t{1} << kSlotBits == 2 * kMost);

    std::span<const AlphaEntry> entries_;
    std::array<std::uint16_t, std::size_t{1} << kSlotBits> places_{};  // one more than the number of the entry; 0: free
};

// The candidates are the entries used last in this program, those that came
// after the same contexts before, in any program, and those not used yet next
// to the last ones of their kind that were new: compilers number the entries
// in the order in which the code needs them.
class EntryRanking {
public:
    static constexpr std::size_t kFacts = 14, kContexts = 7, kWays = 4, kLast = 40, kKindsAsked = 3, kUp = 8, kDown = 5,
                                 kMost = kLast + 2 + kContexts * kWays + kKindsAsked * (kUp + kDown);
    using Entries = field_detail::Ranking<kFacts, kMost>;
    // `halvings`: how often the usual size of the table of its ranking is halved.
    static constexpr std::uint64_t bytes(std::uint64_t instructions, int halvings)
    {
        return Entries::bytes(Entries::halved(halvings)) + After::bytes(table_bits(instructions)) + (std::uint64_t{1} << kCountBits);
    }
    EntryRanking(std::size_t instructions, int halvings) : entries_(Entries::halved(halvings)), after_(table_bits(instructions)) {}

    // The code of another program follows, with the entries `table`, whose signatures are in `signatures`.
    void start(const EntryTable& table, std::span<const AlphaSignature> signatures)
    {
        table_ = &table;
        signatures_ = signatures;
        std::fill(states_.begin(), states_.end(), State{});
        last_count_ = kinds_count_ = 0;
        before_ = 0;
    }

    struct Asked {
        std::size_t set = 0;                        // chooses the weights
        std::uint64_t what = 0;                     // the operation and the kind of the register
        std::uint32_t reg = 0;                      // the register
        std::uint32_t function = 0;                 // which counts them
        std::uint64_t before = 0, two_before = 0;   // the instruction before, and that with the one before it
        std::uint64_t owner = 0, method = 0;        // the class of this function, and its method
        std::uint64_t call = 0;                     // what was called last
        std::uint64_t first_argument = 0;           // how the value in the register of the first argument came to be, where that is set; else 0
        std::uint32_t arguments = 0;                // a bit for each register of an argument that is set
        std::array<std::uint32_t, 2> guessed{};     // entries, or EntryTable::kNone
    };

    field_detail::Votes weigh(const Asked& a)
    {
        using field_detail::short_hash;
        using word_detail::hash;
        const std::uint64_t key = a.what, code = hash(key, a.before), more_code = hash(key, a.two_before);
        gather(a, code, more_code);
        const std::uint32_t plain = short_hash(key, 1);
        entries_.start(a.set, {plain, plain, short_hash(hash(key, before_), 2), short_hash(code, 3), plain, short_hash(hash(key, a.arguments), 4), short_hash(hash(key, a.owner), 5), plain, plain,
                               short_hash(hash(key, a.call), 6), short_hash(hash(key, a.first_argument), 7), short_hash(more_code, 8), short_hash(hash(key, a.method), 9), plain});
        for (std::size_t i = 0; i < count_; ++i) {
            const std::uint32_t k = list_[i], told = told_of(k);
            const AlphaEntry& e = (*table_)[k];
            const State& s = states_[k];
            const AlphaSignature& g = signatures_[e.signature];
            const bool is_new = s.times == 0;
            const std::uint32_t rank = is_new ? 60 : i < 16 ? static_cast<std::uint32_t>(i) : i < 32 ? 16 + static_cast<std::uint32_t>(i - 16) / 4 : 20;
            const std::uint32_t here = s.function == a.function ? std::min(s.here, 3u) : 0, often = field_detail::age_class(s.times);
            std::uint32_t guessed = 0;
            for (const std::uint32_t q : a.guessed)
                guessed = guessed * 3 + (q == EntryTable::kNone ? 0 : q == k ? 1 : 2);
            const std::uint32_t known = e.name == 0 ? 0 : field_detail::age_class(times_[count_of(e.name)]);
            const std::uint32_t fits = !g.complete ? 0 : (a.arguments >> g.count) == 0 ? 1 + g.count * 2u : 2;
            const std::uint32_t by_name = short_hash(told, 0);
            entries_.add(e.displacement, {short_hash(often + 200, here * 64 + e.kind), short_hash(told, here + 1), by_name, by_name, short_hash(guessed + 300, here * 1024 + (met_[i] & 0x3ff)),
                                          short_hash(fits, e.kind), short_hash(g.owner, 1), short_hash(known + 400, often * 16 + here),
                                          is_new ? short_hash(step_[i] % 100 + 500, 7) : short_hash(s.reg == a.reg ? 601 : 600, here * 16 + rank), by_name, a.first_argument != 0 ? by_name : 0, by_name, by_name, short_hash(met_[i] >> 10, 10 + here)});
        }
        return entries_.weigh(16);
    }
    const Entries& ranking() const { return entries_; }

    // The displacement coded was `displacement`, by the instruction of the last weigh().
    void learn(const Asked& a, std::uint32_t displacement)
    {
        entries_.learn(displacement);
        const std::uint32_t k = table_->at(displacement);
        if (k == EntryTable::kNone)
            return;
        const std::uint32_t told = told_of(k);
        for (const std::uint64_t c : contexts_)
            after_.learn(c, told);
        const AlphaEntry& e = (*table_)[k];
        State& s = states_[k];
        if (s.times == 0) {
            newest_[e.kind] = k;
            to_front(kinds_, kinds_count_, e.kind);
        }
        if (s.function != a.function)
            s.here = 0;
        s = {s.times + 1, a.function, s.here + 1, a.reg};
        if (e.name != 0)
            if (std::uint8_t& times = times_[count_of(e.name)]; times != 255)
                ++times;
        to_front(last_, last_count_, k);
        before_ = told;
    }

private:
    using After = field_detail::LastValues<std::uint32_t, kWays>;
    static constexpr int kCountBits = 18;
    static constexpr int table_bits(std::uint64_t instructions) { return std::clamp(static_cast<int>(std::bit_width(instructions)) - 3, 10, 18); }
    static std::size_t count_of(std::uint32_t name) { return name >> (32 - kCountBits); }

    // What was done with an entry in this program.
    struct State {
        std::uint32_t times = 0;               // it was used,
        std::uint32_t function = 0, here = 0;  // in which function, and how often there,
        std::uint32_t reg = 0;                 // with which register
    };
    // What is told of the entry number k: its name, or else its number, which no name is.
    std::uint32_t told_of(std::uint32_t k) const
    {
        const std::uint32_t name = (*table_)[k].name;
        return name != 0 ? name : k * 2;
    }
    std::uint32_t entry_of(std::uint32_t told) const { return (told & 1) != 0 ? table_->of(told) : told / 2 < table_->size() ? told / 2 : EntryTable::kNone; }

    template <std::size_t kSize> static void to_front(std::array<std::uint32_t, kSize>& list, std::size_t& count, std::uint32_t value)
    {
        const auto end = list.begin() + static_cast<std::ptrdiff_t>(count), at = std::find(list.begin(), end, value);
        if (at == end && count < kSize)
            ++count;
        const auto behind = std::min(at, list.begin() + static_cast<std::ptrdiff_t>(count - 1));
        std::copy_backward(list.begin(), behind, behind + 1);
        list[0] = value;
    }

    // Adds the entry number k to the candidates, and returns its place among them.
    std::size_t put(std::uint32_t k)
    {
        std::uint32_t& place = place_of_[k];
        if (place >= count_ || list_[place] != k) {
            place = static_cast<std::uint32_t>(count_);
            list_[count_] = k;
            met_[count_] = step_[count_] = 0;
            ++count_;
        }
        return place;
    }
    void gather(const Asked& a, std::uint64_t code, std::uint64_t more_code)
    {
        using word_detail::hash;
        count_ = 0;
        for (std::size_t i = 0; i < last_count_; ++i)
            put(last_[i]);
        for (const std::uint32_t k : a.guessed)
            if (k != EntryTable::kNone)
                put(k);
        contexts_ = {hash(code, 1), hash(hash(a.what, before_), 2), hash(hash(a.what, a.owner), 3), hash(hash(a.what, a.first_argument), 4),
                     hash(more_code, 5), hash(hash(a.what, a.method), 6), hash(hash(a.what, a.call), 7)};
        for (std::size_t c = 0; c < kContexts; ++c) {
            const std::span<const std::uint32_t> came = after_.find(contexts_[c]);
            for (std::size_t w = 0; w < came.size(); ++w)
                if (const std::uint32_t k = entry_of(came[w]); k != EntryTable::kNone)
                    met_[put(k)] |= field_detail::met_at(c, w);
        }
        for (std::size_t t = 0; t < std::min(kinds_count_, kKindsAsked); ++t)
            for (const bool up : {true, false})
                add_new(static_cast<std::uint32_t>(t), up);
    }
    // The next entries, up or down, that are not used yet and of the kind that
    // is the t-th of those that new ones were of last. step_ tells them apart
    // by how many there are between them and that one.
    void add_new(std::uint32_t t, bool up)
    {
        const std::uint32_t kind = kinds_[t], from = newest_[kind], most = up ? kUp : kDown;
        for (std::uint32_t by = 1, found = 0; by < 100 && found < most; ++by) {
            const std::uint32_t k = up ? from + by : from - by;
            if (k >= table_->size())
                break;
            if ((*table_)[k].kind != kind || states_[k].times != 0)
                continue;
            ++found;
            if (const std::size_t place = put(k); step_[place] == 0)
                step_[place] = (up ? 50 + found : 50 - found) + 100 * t;
        }
    }

    Entries entries_;
    After after_;                                                 // the entries after each context, as told_of
    std::array<std::uint64_t, kContexts> contexts_{};
    const EntryTable* table_ = nullptr;
    std::span<const AlphaSignature> signatures_;
    PageVector<State> states_ = PageVector<State>(EntryTable::kMost);
    PageVector<std::uint8_t> times_ = PageVector<std::uint8_t>(std::size_t{1} << kCountBits);  // that a name was used, in all programs
    std::array<std::uint32_t, kLast> last_{};                     // the entries used last, the latest first
    std::size_t last_count_ = 0;
    std::array<std::uint32_t, AlphaEntry::kKinds> kinds_{};       // those of the entries that were new last, the latest first,
    std::size_t kinds_count_ = 0;
    std::array<std::uint32_t, AlphaEntry::kKinds> newest_{};      // and the last one of each kind
    std::uint32_t before_ = 0;                                    // the entry used last, as told_of
    // The candidates: their numbers, at which contexts they came (met_at), and how far from the last new one they are.
    std::array<std::uint32_t, kMost> list_{}, met_{}, step_{};
    std::size_t count_ = 0;
    std::array<std::uint32_t, EntryTable::kMost> place_of_{};     // among them, where list_ says so
};

}  // namespace instruction_detail
}  // namespace flz::detail
