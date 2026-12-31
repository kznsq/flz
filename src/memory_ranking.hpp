// Which place in memory an instruction names next: rankings of candidates
// (candidate_ranking.hpp) for what loads, stores and sums that make addresses
// say beside their registers.
//
//   StackRanking   the places of the stack that the function used, by what was
//                  done with each last and what lies there, and the places
//                  next to them that would be new.
//   OffsetRanking  the distances from a pointer that came before from pointers
//                  of the same origin.
#pragma once

#include <algorithm>
#include <array>
#include <bit>
#include <cstddef>
#include <cstdint>
#include <span>

#include "candidate_ranking.hpp"
#include "decision_coding.hpp"
#include "page_memory.hpp"

namespace flz::detail {
namespace field_detail {

inline std::uint32_t short_hash(std::uint64_t a, std::uint64_t b) { return static_cast<std::uint32_t>(word_detail::hash(a, b) >> 32); }

// The class of a number of instructions or of times, below 11.
constexpr std::uint32_t age_class(std::uint32_t n) { return n < 4 ? n : n < 6 ? 4 : n < 9 ? 5 : n < 14 ? 6 : n < 24 ? 7 : n < 50 ? 8 : n < 120 ? 9 : 10; }

// The last kWays different values that came after each context, the latest
// first. A new context takes the place of an old one.
template <class Value, std::size_t kWays> class LastValues {
public:
    // For about 2^bits contexts, which are hashes.
    static constexpr std::uint64_t bytes(int bits) { return std::uint64_t{sizeof(Row)} << bits; }
    explicit LastValues(int bits) : shift_(64 - bits), rows_(std::size_t{1} << bits) {}

    // Before `find`, some time ahead if possible: has the memory fetch what that will read.
    void prefetch(std::uint64_t context) const { detail::prefetch(&rows_[static_cast<std::size_t>(context >> shift_)]); }
    std::span<const Value> find(std::uint64_t context) const
    {
        const Row& r = rows_[static_cast<std::size_t>(context >> shift_)];
        return std::span(r.values).first(r.check == check_of(context) ? r.count : 0);
    }
    void learn(std::uint64_t context, Value v)
    {
        Row& r = rows_[static_cast<std::size_t>(context >> shift_)];
        // No branch asks where `v` was: that would often be guessed wrong.
        const std::uint32_t count = r.check == check_of(context) ? r.count : 0;
        std::uint32_t at = count;
        for (std::uint32_t i = 0; i < kWays; ++i)
            at = std::min(at, r.values[i] == v ? i : count);
        const std::array<Value, kWays> before = r.values;
        for (std::uint32_t i = 1; i < kWays; ++i)
            r.values[i] = i <= at ? before[i - 1] : before[i];
        r.values[0] = v;
        r.check = check_of(context) & 0xffffffu;
        r.count = std::min<std::uint32_t>(count + (at == count), kWays) & 0xffu;
    }

private:
    static_assert(kWays < 256);
    static std::uint32_t check_of(std::uint64_t context) { return static_cast<std::uint32_t>(context) & 0xffffffu; }
    struct Row {
        std::uint32_t check : 24 = 0, count : 8 = 0;
        std::array<Value, kWays> values{};
    };
    int shift_;
    PageVector<Row> rows_;
};

// Notes at which of its contexts a candidate came, 2 bits for each: 3 the
// last time, 2 one of the two times before, 1 before that.
constexpr std::uint32_t met_at(std::size_t context, std::size_t way) { return (way == 0 ? 3u : way < 3 ? 2u : 1u) << 2 * context; }

// The places of the stack, each by its distance from the stack pointer, 16 bits.
class StackRanking {
public:
    static constexpr std::size_t kFacts = 13, kPlaces = 48, kNewPlaces = 18;
    using Places = Ranking<kFacts, kPlaces + kNewPlaces>;
    // `halvings`: how often the usual size of its table is halved.
    static constexpr std::uint64_t bytes(int halvings) { return Places::bytes(Places::halved(halvings)); }
    explicit StackRanking(int halvings) : places_ranking_(Places::halved(halvings)) {}
    static constexpr std::uint32_t kNowhere = ~std::uint32_t{0};

    enum Use : std::uint32_t { kNone, kAddress, kLoad, kStore };
    // An instruction that names a place.
    struct Named {
        Use use = kNone;
        std::uint32_t width = 0;     // of what is loaded or stored, as a class; 0: neither
        std::uint32_t reg = 0;       // the other register of the instruction
        std::uint32_t now = 0;       // counts the instructions
        std::uint64_t argument = 0;  // the type of the argument that the register is for, where it is for one
    };
    // What is known where a place is coded.
    struct Asked {
        std::size_t set = 0;                          // chooses the weights
        std::uint64_t what = 0;                       // the operation and the kind of the register
        std::uint64_t before = 0, two_before = 0;     // the instruction before, and the two before without their numbers
        std::uint32_t since_call = 0;                 // instructions
    };

    // A function starts: its frame has `size` bytes, and it uses those from
    // `begins` on for its variables.
    void start_function(std::uint32_t begins, std::uint32_t size)
    {
        ++function_;
        count_ = 0;
        begins_ = begins;
        size_ = size;
        lowest_ = highest_ = newest_ = outgoing_ = 0;
        last_ = kNowhere;
    }

    Votes weigh(const Asked& a, const Named& n)
    {
        using word_detail::hash;
        const std::uint64_t key = a.what, by_argument = hash(key, n.argument);
        const std::uint32_t plain = short_hash(key, 1), argument = short_hash(by_argument, 2), last = short_hash(hash(key, count_ == 0 ? 0 : life(places_[0])), 3);
        places_ranking_.start(a.set, {plain, argument, plain, plain, last, plain, plain, argument, plain, short_hash(hash(key, a.before), 4), short_hash(hash(key, a.two_before), 5), plain,
                                      short_hash(hash(key, std::min(a.since_call, 12u)), 6)});
        const std::uint32_t follower = last_ != kNowhere && after_[slot_of(last_)].function == function_ ? after_[slot_of(last_)].place : kNowhere;
        const auto add = [&](const Place& p, std::uint32_t rank, std::uint32_t is_new) {
            const std::uint32_t d = p.at, l = life(p), since = age_class(n.now - p.when), same_width = p.width == n.width ? 1 : 0;
            const std::uint32_t apart = last_ == kNowhere ? 999 : d - last_ + 128 < 256 ? d - last_ + 128 : d > last_ ? 998 : 997;
            const std::uint32_t where = d < begins_ ? d / 8 : 50 + (d - begins_) / 8 % 256, from_end = std::min(size_ - d, 999u);
            places_ranking_.add(d, {short_hash(l + 1024, p.times * 16 + since), short_hash(p.passed, l), short_hash(hash(p.value, p.passed), p.reg), short_hash(apart, l + 2048),
                                    short_hash(rank, same_width), short_hash(where, is_new), short_hash(follower == d ? 1 : 0, l + 16 * is_new), short_hash(p.type, l),
                                    short_hash(p.reg, p.use * 8 + same_width), short_hash(rank, l), short_hash(rank, l), short_hash(from_end, is_new), short_hash(l, since)});
        };
        for (std::size_t k = 0; k < count_; ++k) {
            const auto rank = static_cast<std::uint32_t>(k);
            add(places_[k], rank < 12 ? rank : rank < 20 ? 12 : rank < 40 ? 13 : 14, 0);
        }
        // The next place for an argument, and those next to the lowest, the
        // highest, the newest and the last one, or before there are any, those
        // at both ends of the frame and at the end of what it begins with.
        const bool any = newest_ != 0;
        const std::uint32_t last_place = last_ != kNowhere ? last_ : 0;
        const std::array<std::uint32_t, kNewPlaces> fresh{any ? lowest_ - 8 : begins_,      any ? newest_ + 8 : begins_ + 8,  any ? newest_ + 4 : 0,          any ? newest_ - 8 : 8,
                                                          any ? lowest_ - 16 : 16,          outgoing_,                        any ? newest_ - 16 : 24,        any ? newest_ + 16 : begins_ + 16,
                                                          any ? highest_ + 8 : size_ - 16,  any ? newest_ + 24 : size_ - 24,  any ? newest_ + 32 : size_ - 8, any ? lowest_ - 24 : size_ - 32,
                                                          any ? newest_ - 24 : begins_ + 24, any ? highest_ + 16 : begins_ + 32, any ? newest_ + 40 : size_ - 40, last_place + 8,
                                                          last_place - 8,                   any ? lowest_ - 32 : 0};
        std::array<std::uint32_t, kNewPlaces> added;
        std::size_t new_ones = 0;
        for (std::uint32_t k = 0; k < fresh.size(); ++k) {
            const std::uint32_t d = fresh[k] & 0xffff;
            const auto end = added.begin() + static_cast<std::ptrdiff_t>(new_ones);
            if (used_in_[slot_of(d)] == function_ || std::find(added.begin(), end, d) != end)
                continue;
            added[new_ones++] = d;
            add({.at = d}, 41 + k, k + 1);
        }
        return places_ranking_.weigh(16);
    }
    const Places& ranking() const { return places_ranking_; }
    void learn(std::uint32_t place) { places_ranking_.learn(place); }

    // The instruction `n` named `place`. `value` and `type`: two ways to tell what it stored there.
    void named(const Named& n, std::uint32_t place, std::uint64_t value, std::uint64_t type)
    {
        const auto end = places_.begin() + static_cast<std::ptrdiff_t>(count_), at = std::find_if(places_.begin(), end, [&](const Place& p) { return p.at == place; });
        Place p{.at = place};
        if (at != end)
            p = *at;
        else if (count_ < kPlaces)
            ++count_;
        const auto behind = std::min(at, places_.begin() + static_cast<std::ptrdiff_t>(count_ - 1));
        std::copy_backward(places_.begin(), behind, behind + 1);
        p.use = n.use;
        p.reg = n.reg;
        p.times = std::min(p.times + 1, 6u);
        p.when = n.now;
        if (n.use == kAddress)
            p.passed = n.argument;
        else
            p.width = n.width;
        p.unread = n.use == kStore;
        if (p.unread) {
            p.value = value;
            p.type = type;
        }
        places_[0] = p;
        if (last_ != kNowhere)
            after_[slot_of(last_)] = {function_, place};
        last_ = place;
        if (used_in_[slot_of(place)] != function_ && place >= begins_) {
            newest_ = place;
            highest_ = std::max(highest_, place);
            lowest_ = lowest_ == 0 ? place : std::min(lowest_, place);
        }
        used_in_[slot_of(place)] = function_;
        if (place == outgoing_)
            outgoing_ += 8;
    }

private:
    // A place that the function used, and what was done with it last.
    struct Place {
        std::uint32_t at = 0;
        Use use = kNone;
        std::uint32_t reg = 0, times = 0, when = 0, width = 0;
        bool unread = false;                            // stored and not loaded since
        std::uint64_t passed = 0, value = 0, type = 0;  // the argument that its address was for, and what is stored there
    };
    static std::uint32_t life(const Place& p) { return p.use * 2 + (p.unread ? 1 : 0); }
    static constexpr std::size_t kSlots = std::size_t{1} << 14;
    static std::size_t slot_of(std::uint32_t place) { return place >> 2 & (kSlots - 1); }

    Places places_ranking_;
    std::array<Place, kPlaces> places_{};  // the latest first
    std::size_t count_ = 0;
    std::uint32_t function_ = 0;           // counts them
    std::uint32_t begins_ = 0, size_ = 0;
    std::uint32_t lowest_ = 0, highest_ = 0, newest_ = 0;  // of the places for variables; 0: none is used yet
    std::uint32_t outgoing_ = 0;                           // the next place for an argument
    std::uint32_t last_ = kNowhere;
    struct After {
        std::uint32_t function = 0, place = 0;
    };
    PageVector<std::uint32_t> used_in_ = PageVector<std::uint32_t>(kSlots);  // the last function that used a place
    PageVector<After> after_ = PageVector<After>(kSlots);                    // the place that followed it there
};

// The distances from pointers other than the stack pointer, 16 bits each.
class OffsetRanking {
public:
    static constexpr std::size_t kFacts = 8, kContexts = 8, kWays = 8, kNear = 8, kMost = kContexts * kWays + kNear;
    using Offsets = Ranking<kFacts, kMost>;
    // `halvings`: how often the usual size of the table of its ranking is halved.
    static constexpr std::uint64_t bytes(std::uint64_t instructions, int halvings)
    {
        return Offsets::bytes(Offsets::halved(halvings)) + LastValues<std::uint16_t, kWays>::bytes(table_bits(instructions));
    }
    OffsetRanking(std::size_t instructions, int halvings) : offsets_(Offsets::halved(halvings)), after_(table_bits(instructions)) {}

    struct Asked {
        std::size_t set = 0;                           // chooses the weights
        std::uint32_t what = 0;                        // the operation and the kind of its other register
        std::uint32_t operation = 0, width = 0;        // the latter: bytes that are loaded or stored
        std::uint32_t pointer = 0;                     // the register
        std::uint64_t flat = 0, chain = 0, type = 0;   // how the pointer came to be, in three ways to tell it
        std::uint32_t last = 0, before_last = 0;       // the last two distances from it
        std::uint64_t before = 0, head = 0;            // the instruction before, and that without its registers and numbers
        std::uint64_t function = 0, owner = 0;         // this function and its class
        std::uint64_t call = 0;                        // what the function called next still lacks
    };

    Votes weigh(const Asked& a)
    {
        using word_detail::hash;
        contexts_ = {hash(a.type, 1), hash(hash(a.function, a.pointer), 2), hash(a.flat, 3), hash(hash(a.owner, a.chain), 4), hash(hash(a.type, a.last), 5), hash(hash(a.operation, a.flat), 6),
                     hash(hash(hash(a.flat, a.last), a.what), 7), hash(hash(a.function, a.type), 8)};
        std::array<std::uint32_t, kMost> list, met;
        std::size_t n = 0;
        const auto put = [&](std::uint32_t d) {
            const auto end = list.begin() + static_cast<std::ptrdiff_t>(n), at = std::find(list.begin(), end, d);
            const auto i = static_cast<std::size_t>(at - list.begin());
            if (at == end) {
                list[n] = d;
                met[n++] = 0;
            }
            return i;
        };
        for (std::size_t c = 0; c < kContexts; ++c) {
            const std::span<const std::uint16_t> came = after_.find(contexts_[c]);
            for (std::size_t k = 0; k < came.size(); ++k)
                met[put(came[k])] |= met_at(c, k);
        }
        const std::array<std::uint32_t, kNear> near{0, 8, 16, a.last + a.width, a.last - a.width, a.last + 4, a.last + 8, 2 * a.last - a.before_last};
        for (const std::uint32_t d : near)
            put(d & 0xffff);

        const std::uint64_t key = hash(a.what, 7);
        const std::uint32_t plain = short_hash(key, 1);
        offsets_.start(a.set, {plain, short_hash(hash(hash(a.width, 8), a.type), 2), short_hash(hash(hash(a.width, 8), a.flat), 3), plain, plain, short_hash(hash(key, a.before), 4),
                               short_hash(hash(key, a.call), 5), short_hash(hash(hash(key, a.flat), a.head), 6)});
        for (std::size_t i = 0; i < n; ++i) {
            const std::uint32_t d = list[i], m = met[i], apart = d - a.last + 64 < 128 ? d - a.last + 64 : d > a.last ? 999 : 998, itself = short_hash(d, 0);
            offsets_.add(d, {short_hash(m & 0xff, 1), itself, itself, itself, short_hash(apart, m >> 8 & 3), itself, itself, itself});
        }
        return offsets_.weigh(16);
    }
    const Offsets& ranking() const { return offsets_; }
    void learn(std::uint32_t offset)
    {
        offsets_.learn(offset);
        for (const std::uint64_t c : contexts_)
            after_.learn(c, static_cast<std::uint16_t>(offset));
    }

private:
    static constexpr int table_bits(std::uint64_t instructions) { return std::clamp(static_cast<int>(std::bit_width(instructions)) - 1, 10, 20); }

    Offsets offsets_;
    LastValues<std::uint16_t, kWays> after_;       // the distances after each context
    std::array<std::uint64_t, kContexts> contexts_{};
};

}  // namespace field_detail
}  // namespace flz::detail
