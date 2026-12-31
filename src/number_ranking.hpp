// What a number in an instruction says next: rankings of candidates
// (candidate_ranking.hpp) for the numbers of code whose registers are known.
//
//   FrameRanking      the places of the stack that the function used, by what
//                     was done with each last, for the distance of a load, a
//                     store or a sum from the stack or the frame pointer.
//   DistanceRanking   the distances from other pointers, by how the pointer
//                     came to be.
//   RecallRanking     the values that a field had last after contexts like
//                     those of this place: functions called, pages, constants.
//   OperationRanking  the same for operations, which several fields hold
//                     together.
//
// They know nothing of the machine: where a number lies in an instruction,
// and in which units it counts, a NumberForm tells. Each is asked before the
// field is coded (`ask`), weighs its candidates only when the model of the
// field wants their votes (Voters), and is told afterwards what came.
#pragma once

#include <algorithm>
#include <array>
#include <bit>
#include <cstddef>
#include <cstdint>
#include <span>

#include "candidate_ranking.hpp"
#include "decision_coding.hpp"
#include "memory_ranking.hpp"

namespace flz::detail {
namespace field_detail {

// The size of the tables for a number of instructions: 2^this contexts, and 2^that slots for all facts of a ranking.
constexpr int context_bits(std::uint64_t instructions) { return std::clamp(static_cast<int>(std::bit_width(instructions)) - 1, 10, 20); }
constexpr int slot_bits(std::uint64_t instructions) { return std::clamp(static_cast<int>(std::bit_width(instructions)) + 2, 14, 22); }

// How a field of `bits` bits says a place: in steps of 2^unit bytes from the
// place `from`, forward or, with `is_negative`, back.
struct NumberForm {
    static constexpr std::uint32_t kNone = Voters::kNone;

    std::int32_t from = 0;
    int bits = 0, unit = 0;
    bool is_signed = false, is_negative = false;

    // What the field has for `place`; kNone: it cannot say so.
    std::uint32_t field_of(std::int32_t place) const
    {
        const std::uint32_t up = static_cast<std::uint32_t>(place) - static_cast<std::uint32_t>(from);
        const auto distance = static_cast<std::int32_t>(is_negative ? 0 - up : up);
        const std::int32_t steps = distance >> unit, least = is_signed ? -(1 << (bits - 1)) : 0;
        if ((distance & ((1 << unit) - 1)) != 0 || steps < least || steps >= least + (1 << bits))
            return kNone;
        return static_cast<std::uint32_t>(steps) & ((1u << bits) - 1);
    }
};

// Up to kMost different values, each with a number.
template <std::size_t kMost> struct Gathered {
    std::array<std::uint32_t, kMost> value;
    std::size_t count = 0;

    // The number of `v`, which is added if it is not there: the next one then.
    std::size_t add(std::uint32_t v)
    {
        std::uint32_t found = 0;  // one more than its number
        for (std::size_t i = 0; i < count; ++i)
            found |= value[i] == v ? static_cast<std::uint32_t>(i) + 1 : 0;
        if (found != 0)
            return found - 1;
        value[count] = v;
        return count++;
    }
};

// The places of the stack of one function, each by its distance in bytes from
// where the stack pointer stood when the function began.
class FrameRanking final : public Voters {
public:
    static constexpr std::size_t kFacts = 11, kPlaces = 54, kNewPlaces = 10;
    using Places = Ranking<kFacts, kPlaces + kNewPlaces>;
    static constexpr std::uint64_t bytes(std::uint64_t instructions) { return Places::bytes(slot_bits(instructions)); }
    explicit FrameRanking(std::uint64_t instructions) : ranking_(slot_bits(instructions)) {}

    enum Use : std::uint32_t { kNone, kAddress, kLoad, kStore };
    // An instruction that names a place.
    struct Asked {
        std::size_t set = 0;                        // chooses the weights
        std::uint64_t what = 0;                     // the operation and the kind of the other register
        Use use = kNone;
        std::uint32_t width = 0;                    // bytes loaded or stored; 0: neither
        std::uint32_t reg = 0;                      // the other register,
        std::uint64_t holds = 0;                    // and how the value in it came to be
        std::uint32_t now = 0, since_call = 0;      // instructions in this function, and since the last call
        std::uint64_t before = 0, earlier = 0;      // the last two instructions without registers and numbers
        std::int32_t lowest = 0;                    // where the stack pointer stands
    };

    void start_function()
    {
        count_ = 0;
        last_ = newest_ = low_ = high_ = kNowhere;
    }
    // Before a field of the form `form` that names a place.
    void ask(const Asked& a, const NumberForm& form)
    {
        asked_ = a;
        form_ = form;
    }
    void prepare() override
    {
        using word_detail::hash;
        const Asked& a = asked_;
        const std::uint64_t key = hash(a.what, 5);
        const std::uint32_t plain = short_hash(key, 1), last = short_hash(hash(key, count_ == 0 ? 0 : life(places_[0])), 2), before = short_hash(hash(key, a.before), 3),
                            two_before = short_hash(hash(hash(key, a.before), a.earlier), 4), call = short_hash(hash(key, std::min(a.since_call, 12u)), 5);
        ranking_.start(a.set, {plain, plain, plain, last, plain, plain, two_before, plain, call, plain, before}, form_.bits);
        std::int32_t follower = kNowhere;
        for (std::size_t k = 0; k < count_ && follower == kNowhere; ++k)
            if (places_[k].at == last_)
                follower = places_[k].next;
        for (std::size_t k = 0; k < count_; ++k) {
            const auto rank = static_cast<std::uint32_t>(k);
            add(places_[k], rank < 12 ? rank : rank < 20 ? 12 : rank < 40 ? 13 : 14, 0, follower);
        }
        // Places next to the newest one, to the lowest and to the highest, and where the stack pointer stands.
        const auto w = static_cast<std::int32_t>(std::max(a.width, 1u));
        const std::int32_t n = newest_ == kNowhere ? a.lowest : newest_, low = low_ == kNowhere ? a.lowest : low_, high = high_ == kNowhere ? a.lowest : high_;
        const std::array<std::int32_t, kNewPlaces> fresh{further(n, -w), further(n, w), further(low, -w), further(high, w), a.lowest,
                                                         further(n, -2 * w), further(n, 2 * w), further(n, -8), further(n, 8), further(a.lowest, 8)};
        const auto used = places_.begin() + static_cast<std::ptrdiff_t>(count_);
        for (std::size_t k = 0; k < fresh.size(); ++k) {
            const auto here = fresh.begin() + static_cast<std::ptrdiff_t>(k);
            if (std::find(fresh.begin(), here, *here) == here && std::none_of(places_.begin(), used, [here](const Place& p) { return p.at == *here; }))
                add({.at = *here}, 41 + static_cast<std::uint32_t>(k), static_cast<std::uint32_t>(k) + 1, follower);
        }
        ranking_.prepare();
    }
    Votes vote(std::uint32_t refused) override { return ranking_.vote(refused); }
    std::array<Expected, 2> best_two() const override { return ranking_.best_two(); }
    void learn(std::uint32_t v) override { ranking_.learn(v); }

    // An instruction like `a` named the place `at`.
    void named(const Asked& a, std::int32_t at)
    {
        const auto end = places_.begin() + static_cast<std::ptrdiff_t>(count_), found = std::find_if(places_.begin(), end, [at](const Place& p) { return p.at == at; });
        Place p{.at = at};
        if (found != end) {
            p = *found;
        } else {
            count_ = std::min(count_ + 1, kPlaces);
            newest_ = at;
            low_ = low_ == kNowhere ? at : std::min(low_, at);
            high_ = high_ == kNowhere ? at : std::max(high_, at);
        }
        for (std::size_t k = 0; k < count_ && last_ != kNowhere; ++k)
            if (places_[k].at == last_)
                (last_ == at ? p : places_[k]).next = at;
        const auto behind = std::min(found, places_.begin() + static_cast<std::ptrdiff_t>(count_ - 1));
        std::copy_backward(places_.begin(), behind, behind + 1);
        p.use = a.use;
        p.reg = a.reg;
        p.when = a.now;
        p.by = a.before;
        if (a.use != kAddress)
            p.width = a.width;
        p.unread = a.use == kStore;
        if (p.unread)
            p.holds = a.holds;
        places_[0] = p;
        last_ = at;
    }

private:
    static constexpr std::int32_t kNowhere = std::int32_t{1} << 30;
    // A place that the function used, and what was done with it last.
    struct Place {
        std::int32_t at = 0, next = kNowhere;   // the latter: the place named after it the last time
        Use use = kNone;
        std::uint32_t reg = 99, when = 0, width = 0;
        bool unread = false;                    // stored and not loaded since
        std::uint64_t holds = 0, by = 0;        // what is stored there, and the instruction before that one
    };
    static std::uint32_t life(const Place& p) { return p.use * 2 + (p.unread ? 1 : 0); }
    static std::int32_t further(std::int32_t at, std::int32_t by) { return static_cast<std::int32_t>(static_cast<std::uint32_t>(at) + static_cast<std::uint32_t>(by)); }

    // One more candidate; `fresh`: which of the places that were not used it is, 0 for one that was.
    void add(const Place& p, std::uint32_t rank, std::uint32_t fresh, std::int32_t follower)
    {
        const std::uint32_t v = form_.field_of(p.at);
        if (v == NumberForm::kNone)
            return;
        const Asked& a = asked_;
        const auto at = static_cast<std::uint32_t>(p.at);
        const std::uint32_t from_last = at - static_cast<std::uint32_t>(last_) + 128, apart = last_ == kNowhere ? 999 : from_last < 256 ? from_last : p.at > last_ ? 998 : 997;
        const std::uint32_t l = life(p), since = age_class(a.now - p.when), alike = (p.reg == a.reg ? 2u : 0u) + (p.width == a.width ? 1u : 0u);
        ranking_.add(v, {short_hash(p.reg, l * 2 + (alike & 1)), short_hash(p.holds, p.reg), short_hash(apart, l), short_hash(rank, alike & 1), short_hash(follower == p.at ? 1 : 0, l + 16 * fresh),
                         short_hash(p.by, alike), short_hash(l, rank + 64), short_hash(0 - at < 512 ? 0 - at : 1000, fresh), short_hash(l, since + 32), short_hash(alike, l * 64 + rank),
                         short_hash(l * 16 + since, alike)});
    }

    Places ranking_;
    Asked asked_;
    NumberForm form_;
    std::array<Place, kPlaces> places_{};  // the latest first
    std::size_t count_ = 0;
    std::int32_t last_ = kNowhere, newest_ = kNowhere, low_ = kNowhere, high_ = kNowhere;  // the place named last, and of all that were used
};

// Distances from pointers, in bytes, back or forward.
class DistanceRanking final : public Voters {
public:
    static constexpr std::size_t kFacts = 8, kContexts = 8, kWays = 6, kNear = 8, kMost = kContexts * kWays + kNear;
    using Distances = Ranking<kFacts, kMost>;
    static constexpr std::uint64_t bytes(std::uint64_t instructions) { return Distances::bytes(slot_bits(instructions)) + LastValues<std::int32_t, kWays>::bytes(context_bits(instructions)); }
    explicit DistanceRanking(std::uint64_t instructions) : ranking_(slot_bits(instructions)), after_(context_bits(instructions)) {}

    struct Asked {
        std::size_t set = 0;                          // chooses the weights
        std::uint64_t what = 0;                       // the operation and the kind of its other register
        std::uint32_t kind = 0;                       // the latter, and whether it is loaded
        std::uint32_t width = 0;                      // bytes that are loaded or stored
        std::uint32_t pointer = 0;                    // the register
        std::uint64_t flat = 0, chain = 0, type = 0;  // how the pointer came to be, in three ways to tell it
        std::int32_t last = 0, before_last = 0;       // the last two distances from it
        std::uint64_t before = 0;                     // the last instruction without registers and numbers
        std::uint64_t function = 0;                   // counts them
        std::uint64_t call = 0;                       // the last function called, and what the next one still lacks
    };
    // Before a field of the form `form`, which counts from 0.
    void ask(const Asked& a, const NumberForm& form)
    {
        using word_detail::hash;
        asked_ = a;
        form_ = form;
        const auto last = static_cast<std::uint32_t>(a.last);
        contexts_ = {hash(a.type, 1), hash(hash(a.function, a.pointer), 2), hash(a.flat, 3), hash(a.chain, 4), hash(hash(a.type, last), 5), hash(hash(a.what, a.flat), 6),
                     hash(hash(hash(a.flat, last), a.kind), 7), hash(hash(a.function, a.type), 8)};
        for (const std::uint64_t c : contexts_)
            after_.prefetch(c);
    }
    void prepare() override
    {
        using word_detail::hash;
        const Asked& a = asked_;
        Gathered<kMost> list;
        std::array<std::uint32_t, kMost> met{};  // at which contexts each came (met_at)
        for (std::size_t c = 0; c < kContexts; ++c) {
            const std::span<const std::int32_t> came = after_.find(contexts_[c]);
            for (std::size_t k = 0; k < came.size(); ++k)
                met[list.add(static_cast<std::uint32_t>(came[k]))] |= met_at(c, k);
        }
        const auto last = static_cast<std::uint32_t>(a.last);
        const std::array<std::uint32_t, kNear> near{0, 8, 16, last + a.width, last - a.width, last + 4, last + 8, 2 * last - static_cast<std::uint32_t>(a.before_last)};
        for (const std::uint32_t d : near)
            list.add(d);

        const std::uint64_t key = hash(a.what, 9);
        const std::uint32_t plain = short_hash(key, 1);
        ranking_.start(a.set, {plain, plain, short_hash(hash(a.width, a.type), 2), plain, short_hash(hash(hash(key, a.type), last), 3), short_hash(hash(key, a.call), 4),
                               short_hash(hash(hash(key, a.flat), a.before), 5), short_hash(hash(key, a.before), 6)}, form_.bits);
        for (std::size_t i = 0; i < list.count; ++i) {
            const std::uint32_t d = list.value[i], m = met[i], v = form_.field_of(static_cast<std::int32_t>(d));
            if (v == NumberForm::kNone)
                continue;
            const std::uint32_t apart = d - last + 64 < 128 ? d - last + 64 : static_cast<std::int32_t>(d) > a.last ? 999 : 998, itself = short_hash(d, 0);
            ranking_.add(v, {short_hash(m & 0xff, 1), short_hash(m & 0xf0f, m >> 14), itself, short_hash(apart, m >> 8 & 3), itself, itself, itself, short_hash(apart, m & 15)});
        }
        ranking_.prepare();
    }
    Votes vote(std::uint32_t refused) override { return ranking_.vote(refused); }
    std::array<Expected, 2> best_two() const override { return ranking_.best_two(); }
    void learn(std::uint32_t v) override { ranking_.learn(v); }
    // After the field that was asked for: it said `distance`.
    void came(std::int32_t distance)
    {
        for (const std::uint64_t c : contexts_)
            after_.learn(c, distance);
    }

private:
    Distances ranking_;
    LastValues<std::int32_t, kWays> after_;  // the distances after each context
    std::array<std::uint64_t, kContexts> contexts_{};
    Asked asked_;
    NumberForm form_;
};

// Values of a field that came after contexts like those of now.
class RecallRanking final : public Voters {
public:
    static constexpr std::size_t kFacts = 11, kContexts = 8, kWays = 6, kGuesses = 7, kMost = kContexts * kWays + kGuesses;
    using Contexts = std::array<std::uint64_t, kContexts>;
    using Guesses = std::array<std::uint32_t, kGuesses>;
    using Values = Ranking<kFacts, kMost>;
    static constexpr Guesses kNoGuesses = [] {
        Guesses g{};
        g.fill(kNone);
        return g;
    }();
    static constexpr std::uint64_t bytes(std::uint64_t instructions) { return Values::bytes(slot_bits(instructions)) + LastValues<std::uint32_t, kWays>::bytes(context_bits(instructions)); }
    explicit RecallRanking(std::uint64_t instructions) : ranking_(slot_bits(instructions)), after_(context_bits(instructions)) {}

    // Before a field of `bits` bits. `set` chooses the weights; `key`: which
    // field it is, and what else its values depend on in any case; `guesses`:
    // other values that it may have, each for a reason of its own; kNone: there
    // is none.
    void ask(std::size_t set, std::uint64_t key, const Contexts& contexts, const Guesses& guesses, int bits)
    {
        set_ = set;
        key_ = key;
        for (std::size_t c = 0; c < kContexts; ++c) {
            contexts_[c] = word_detail::hash(word_detail::hash(key, contexts[c]), c + 1);
            after_.prefetch(contexts_[c]);
        }
        guesses_ = guesses;
        bits_ = bits;
    }
    void prepare() override
    {
        Gathered<kMost> list;
        std::array<std::uint32_t, kMost> met{};  // at which contexts each came (met_at)
        for (std::size_t c = 0; c < kContexts; ++c) {
            const std::span<const std::uint32_t> came = after_.find(contexts_[c]);
            for (std::size_t k = 0; k < came.size(); ++k)
                met[list.add(came[k])] |= met_at(c, k);
        }
        std::array<std::uint32_t, kMost> guessed{};  // which of the guesses each is
        for (std::size_t q = 0; q < kGuesses; ++q)
            if (guesses_[q] != kNone)
                guessed[list.add(guesses_[q])] |= 1u << (kGuesses - 1 - q);

        Values::Facts keys;
        keys.fill(short_hash(key_, 1));
        for (std::size_t c = 0; c < kContexts; ++c)
            keys[3 + c] = short_hash(contexts_[c], 2);
        ranking_.start(set_, keys, bits_);
        for (std::size_t i = 0; i < list.count; ++i) {
            const std::uint32_t v = list.value[i], m = met[i], itself = short_hash(v, 0);
            ranking_.add(v, {short_hash(m & 0xff, 1 + guessed[i]), short_hash(m >> 8, 2 + guessed[i]), short_hash(m & 0xf0f, m >> 14), itself, itself, itself, itself, itself, itself, itself, itself});
        }
        ranking_.prepare();
    }
    Votes vote(std::uint32_t refused) override { return ranking_.vote(refused); }
    std::array<Expected, 2> best_two() const override { return ranking_.best_two(); }
    void learn(std::uint32_t v) override { ranking_.learn(v); }
    // After the field that was asked for: it had the value `v`.
    void came(std::uint32_t v)
    {
        for (const std::uint64_t c : contexts_)
            after_.learn(c, v);
    }

private:
    Values ranking_;
    LastValues<std::uint32_t, kWays> after_;  // the values after each context
    std::size_t set_ = 0;
    std::uint64_t key_ = 0;
    Contexts contexts_{};
    Guesses guesses_ = kNoGuesses;
    int bits_ = 0;
};

// Whole operations: words of up to 32 bits, of which several fields, coded one
// after the other, hold some bits each. The candidates are weighed once for
// an instruction; each field gets the shares of those that have the bits that
// are known before it.
class OperationRanking final : public Voters {
public:
    static constexpr std::uint64_t bytes(std::uint64_t instructions) { return RecallRanking::bytes(instructions); }
    explicit OperationRanking(std::uint64_t instructions) : last_(instructions) {}

    // Before an instruction; `guesses`: the operations that repeats expect.
    void ask(std::size_t set, const RecallRanking::Contexts& contexts, const RecallRanking::Guesses& guesses)
    {
        last_.ask(set, 0, contexts, guesses, 32);
        known_ = word_ = 0;
        prepared_ = voted_ = false;
    }
    // Before the field that has the `bits` bits from bit `shift` on, and after it.
    void field(int shift, int bits)
    {
        shift_ = shift;
        bits_ = bits;
    }
    void field_was(std::uint32_t value)
    {
        known_ |= mask() << shift_;
        word_ |= value << shift_;
    }
    // After the instruction, whose operation was `word`.
    void came(std::uint32_t word)
    {
        if (voted_)
            last_.learn(word);
        last_.came(word);
    }

    void prepare() override
    {
        if (!prepared_)
            last_.prepare();
        prepared_ = true;
    }
    Votes vote(std::uint32_t refused) override
    {
        if (!voted_)
            all_ = last_.vote(kNone);
        voted_ = true;
        here_.count = 0;
        for (std::size_t i = 0; i < all_.count; ++i) {
            const std::uint32_t v = all_.value[i] >> shift_ & mask();
            if (((all_.value[i] ^ word_) & known_) != 0 || v == refused)
                continue;
            const std::size_t count = here_.count, at = here_.add(v);
            share_[at] = (at < count ? share_[at] : 0) + all_.share[i];
        }
        return {here_.value.data(), share_.data(), here_.count, bits_, nullptr};
    }
    std::array<Expected, 2> best_two() const override
    {
        const std::size_t none = here_.count;
        std::array<std::size_t, 2> best{none, none};
        std::uint64_t sum = 0;
        for (std::size_t i = 0; i < none; ++i) {
            sum += share_[i];
            if (best[0] == none || share_[i] > share_[best[0]])
                best = {i, best[0]};
            else if (best[1] == none || share_[i] > share_[best[1]])
                best[1] = i;
        }
        std::array<Expected, 2> two;
        for (std::size_t k = 0; k < two.size(); ++k)
            if (sum != 0 && best[k] < none)
                two[k] = {here_.value[best[k]], trust_of(static_cast<std::uint32_t>(std::uint64_t{share_[best[k]]} * 65536 / sum))};
        return two;
    }
    // The candidates learn from the whole operation, in came().
    void learn(std::uint32_t) override {}

private:
    std::uint32_t mask() const { return (1u << bits_) - 1; }  // no field has 32 bits

    RecallRanking last_;
    Votes all_;                                             // of whole operations,
    Gathered<RecallRanking::kMost> here_{};                 // and of the values of one field
    std::array<std::uint32_t, RecallRanking::kMost> share_{};
    std::uint32_t known_ = 0, word_ = 0;                    // which bits are known, and these
    int shift_ = 0, bits_ = 0;
    bool prepared_ = false, voted_ = false;
};

}  // namespace field_detail
}  // namespace flz::detail
