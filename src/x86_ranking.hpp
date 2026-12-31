// What Intel code names, as rankings of candidates (candidate_ranking.hpp):
//
//   Registers        those of a bank, each by what made its value and by when
//                    and for what the instructions before named it.
//   StackPlaces      the places of the stack that the function used, for the
//                    displacements from the stack pointer and from every other
//                    register known to point into the stack: each by what was
//                    done with it last and what lies there. Beside them the
//                    places next to these that would be new.
//   PointerOffsets   the displacements that came before from pointers made
//                    like the one that is used.
//   ProgramPlaces    the data and the functions that the code named before:
//                    those that came in a context like this one, and each by how
//                    long ago and by what it was named last.
//
// PushedArguments follows who takes the arguments of calls from the stack in
// 32-bit code, without which the distance of its places is not known.
//
// All of it computes in whole numbers only, and every list has a fixed length.
#pragma once

#include <algorithm>
#include <array>
#include <bit>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <span>

#include "candidate_ranking.hpp"
#include "decision_coding.hpp"
#include "memory_ranking.hpp"
#include "page_memory.hpp"

namespace flz::detail {
namespace x86_detail {

using field_detail::age_class;
using field_detail::Expected;
using field_detail::LastValues;
using field_detail::met_at;
using field_detail::Ranking;
using field_detail::short_hash;
using field_detail::Voters;
using field_detail::Votes;

// What an instruction does with the memory that it names.
enum Does : std::uint32_t { kPoints = 1, kReads = 2, kWrites = 3, kChanges = 4 };
// An instruction that names a place in memory.
inline constexpr std::uint32_t kNoRegister = 32;
struct Access {
    Does does = kReads;
    std::uint32_t width = 0;            // the bytes of the operand there, as far as the opcode tells
    std::uint32_t reg = kNoRegister;    // the other register of the instruction, those of vectors from 16 on; kNoRegister: it has none
    std::uint32_t now = 0;              // counts the instructions

    // As a small number, which chooses weights, and as a hash.
    std::size_t set() const { return does * 4 + (reg == kNoRegister ? 2 : reg >= 16 ? 1 : 0); }
    std::uint64_t key() const { return word_detail::hash(set(), width); }
};
// How the value of a register or of a place came to be, in two ways to tell it.
struct Made {
    std::uint64_t flat = 0, type = 0;
};

// The registers of two banks of 16, the general ones and those of vectors:
// what was done with each, and how likely each is the one that an instruction
// names next. Those of the second bank are numbered from kBank on.
class Registers final : public Voters {
public:
    static constexpr std::uint32_t kBank = 16, kAll = 2 * kBank;
    static constexpr std::size_t kFacts = 14;
    using Shares = Ranking<kFacts, kBank>;
    // For a program of so many instructions.
    explicit Registers(std::size_t instructions) : shares_(slot_bits(instructions)) {}
    static constexpr std::uint64_t bytes(std::uint64_t instructions) { return Shares::bytes(slot_bits(instructions)); }

    // How the value in each register came to be, in three ways to tell it:
    // the last says least, and knows arguments from other values.
    struct Values {
        std::span<const std::uint64_t, kAll> flat, deep, type;
    };
    // What is known where a register is coded.
    struct Asked {
        std::uint64_t what = 0;     // the operation, and which of its registers it is
        std::uint64_t before = 0;   // the instruction before, without its numbers,
        std::uint64_t earlier = 0;  // and the one before that
        std::uint64_t call = 0;     // what was set since the last call
        std::uint32_t place = 0;    // which of the registers of the instruction it is
    };

    // Another instruction begins.
    void next()
    {
        ++now_;
        named_here_ = 0;
        last_named_ = {kNone, kNone};
    }
    // Nothing is known of the register `r` but that it is `as`: at the start of a function, after a call.
    void forget(std::uint32_t r, std::uint32_t as)
    {
        reads_[r] = 0;
        written_[r] = now_;
        use(r, short_hash(as, 0));
        trail_[r] = used_[r];
    }
    void start_function()
    {
        for (std::uint32_t r = 0; r < kAll; ++r) {
            forget(r, 4);
            read_[r] = now_;
        }
    }
    // The register `r` gets a value.
    void wrote(std::uint32_t r)
    {
        reads_[r] = 0;
        written_[r] = now_;
        trail_[r] = used_[r];
        last_written_ = r;
    }
    // This instruction names the register `r`, which held `flat`: `what` as in Asked.
    void named(std::uint32_t r, std::uint64_t what, std::uint64_t flat, bool reads)
    {
        if (reads) {
            reads_[r] = std::min(reads_[r] + 1, 3u);
            read_[r] = now_;
        }
        named_[r] = now_;
        use(r, short_hash(what, 1));
        trail_[r] = short_hash(trail_[r], used_[r]);
        last_named_ = {r, last_named_[0]};
        last_chosen_[chosen_place(what)] = static_cast<std::uint8_t>(r % kBank);
        named_here_ = word_detail::hash(named_here_, word_detail::hash(flat, what));
    }

    // Before one of the `count` registers from `first` on is coded, by its
    // distance from the first. The `values` are read until it is known.
    void ask(const Asked& a, const Values& values, std::uint32_t first, std::uint32_t count)
    {
        asked_ = a;
        values_ = &values;
        first_ = first;
        count_ = count;
    }
    void prepare() override
    {
        using word_detail::hash;
        const Asked& a = asked_;
        const std::uint32_t bank = first_ / kBank, chosen = last_chosen_[chosen_place(a.what)];
        const std::uint64_t what = hash(a.what, bank), before = hash(what, a.before), here = hash(what, named_here_), place = hash(a.place, bank);
        shares_.start(static_cast<std::size_t>(hash(a.what, 9) >> 54),
                      {short_hash(before, 1), short_hash(hash(before, a.earlier), 2), short_hash(hash(what, a.call), 3), short_hash(here, 4), short_hash(here, 5), short_hash(what, 6),
                       short_hash(what, 7), short_hash(what, 8), short_hash(place, 9), short_hash(place, 10), short_hash(before, 11), short_hash(place, 12), short_hash(what, 13), short_hash(place, 14)},
                      count_ == kBank ? 4 : 3);
        for (std::uint32_t k = 0; k < count_; ++k) {
            const std::uint32_t r = first_ + k, reads = reads_[r], used = used_[r];
            const std::uint32_t same = (last_named_[0] == r ? 1u : 0u) | (last_named_[1] == r ? 2u : 0u);
            const std::uint32_t age_read = age_class(now_ - read_[r]), age_named = age_class(now_ - named_[r]);
            const std::uint32_t from_written = (r - last_written_) % kAll, from_chosen = (r - chosen) % kBank;
            shares_.add(k, {short_hash(used, r % kBank), short_hash(used, age_named * 4 + reads), short_hash(values_->type[r], 0), short_hash(values_->flat[r], reads),
                            short_hash(used, age_read * 16 + reads * 4 + same), reads * 4 + same, short_hash(values_->deep[r], 1), short_hash(uses_[r], reads), trail_[r],
                            short_hash(used, age_named * 64 + reads), from_written * 4 + reads, short_hash(used, from_written), short_hash(used, from_chosen * 4 + reads),
                            (from_written * 16 + age_named) * 64 + reads});
        }
        shares_.prepare();
    }
    Votes vote(std::uint32_t refused) override { return shares_.vote(refused); }
    std::array<Expected, 2> best_two() const override { return shares_.best_two(); }
    void learn(std::uint32_t k) override { shares_.learn(k); }

private:
    static constexpr std::uint32_t kNone = 99;
    // The logarithm of how many slots the ranking of so many instructions has.
    static constexpr int slot_bits(std::uint64_t instructions) { return std::clamp(static_cast<int>(std::bit_width(instructions)) + 5, 17, 24); }
    static std::size_t chosen_place(std::uint64_t what) { return static_cast<std::size_t>(what * 0x9E3779B97F4A7C15ULL >> 54); }
    void use(std::uint32_t r, std::uint32_t as)
    {
        uses_[r] = short_hash(used_[r], as);
        used_[r] = as;
    }

    Shares shares_;
    std::array<std::uint32_t, kAll> used_{}, uses_{};                 // by what each register was named last, and the last two times,
    std::array<std::uint32_t, kAll> trail_{};                         // and each time since it was written
    std::array<std::uint32_t, kAll> reads_{};                         // how often it was read since then, up to 3
    std::array<std::uint32_t, kAll> written_{}, read_{}, named_{};    // when that was done with it last
    std::array<std::uint32_t, 2> last_named_{kNone, kNone};           // by this instruction,
    std::uint64_t named_here_ = 0;                                    // and what all of these held
    std::uint32_t now_ = 1000, last_written_ = 0;                     // counts the instructions; the register written last
    std::array<std::uint8_t, 1024> last_chosen_{};                    // where the same was asked, by the hash of Asked::what
    Asked asked_;
    const Values* values_ = nullptr;
    std::uint32_t first_ = 0, count_ = 0;
};

// The logarithm of how many slots the ranking of the places that so many instructions name has.
constexpr int place_bits(std::uint64_t instructions) { return std::clamp(static_cast<int>(std::bit_width(instructions)) + 1, 14, 24); }

// The displacements that a field of 8 or of 32 bits is for: an assembler takes
// the shortest. `none`: whether 0 is one of 8 bits, which most registers need no field for.
struct Reach {
    int bits = 32;
    bool none = false;

    bool has(std::uint32_t d) const
    {
        const bool small = d + 128 < 256;
        return bits == 8 ? small && (d != 0 || none) : !small;
    }
    std::uint32_t mask() const { return bits == 32 ? ~std::uint32_t{0} : (std::uint32_t{1} << bits) - 1; }
};

// Candidates for the lowest bits of a displacement, of a number of them that
// does not depend on the input.
template <std::size_t kMost> struct Candidates {
    std::array<std::uint32_t, kMost> value{}, met{};
    std::size_t count = 0;

    // Where `v` is among them, as the last one if it is new; kMost: there is no room.
    std::size_t put(std::uint32_t v)
    {
        const auto end = value.begin() + static_cast<std::ptrdiff_t>(count), at = std::find(value.begin(), end, v);
        const auto i = static_cast<std::size_t>(at - value.begin());
        if (at == end && count < kMost) {
            value[count] = v;
            met[count++] = 0;
        }
        return i;
    }
};

// The places of the stack, each by its distance from where the stack pointer
// was when the function was entered.
class StackPlaces final : public Voters {
public:
    static constexpr std::int32_t kNowhere = std::numeric_limits<std::int32_t>::min();
    static constexpr std::size_t kFacts = 12, kPlaces = 40, kNew = 8;
    using Places = Ranking<kFacts, kPlaces + kNew>;
    // For a program of so many instructions.
    static constexpr std::uint64_t bytes(std::uint64_t instructions) { return Places::bytes(place_bits(instructions)); }
    explicit StackPlaces(std::size_t instructions) : places_ranking_(place_bits(instructions)) {}

    void start_function(std::uint32_t push_size)
    {
        count_ = 0;
        lowest_ = highest_ = 0;
        push_size_ = push_size;
    }
    // What is known where a displacement is coded.
    struct Asked {
        Access access;
        Made made;                            // what a store puts there
        std::uint64_t before = 0, heads = 0;  // the instruction before; the two before without their numbers
        std::int32_t from = 0;                // where the pointer points to
        bool on_pointer = false;              // whether that is the stack pointer itself
        Reach reach;
    };
    void ask(const Asked& a) { asked_ = a; }
    void prepare() override
    {
        using word_detail::hash;
        const Access& a = asked_.access;
        const std::int32_t from = asked_.from;
        const std::uint64_t key = a.key();
        const std::uint32_t mask = asked_.reach.mask(), plain = short_hash(key, 1);
        const std::uint32_t valued = short_hash(hash(key, a.does == kWrites ? asked_.made.type : 0), 2), last_use = count_ == 0 ? 0 : places_[count_ - 1].does;
        places_ranking_.start(a.set(), {plain, plain, valued, plain, plain, short_hash(hash(key, last_use), 3), plain, plain, valued,
                                          short_hash(hash(key, asked_.before), 4), short_hash(hash(key, asked_.heads), 5), plain},
                              asked_.reach.bits);
        const bool any = count_ != 0;
        const std::int32_t last = any ? places_[count_ - 1].at : 0, follower = any ? places_[count_ - 1].next : kNowhere;
        // `is_new`: 0, or by which rule the place was thought of.
        const auto add = [&](const Place& p, std::uint32_t rank, std::uint32_t is_new) {
            const auto d = static_cast<std::uint32_t>(p.at) - static_cast<std::uint32_t>(from), beside = static_cast<std::uint32_t>(p.at) - static_cast<std::uint32_t>(last) + 128;
            if (!asked_.reach.has(d))
                return;
            const std::uint32_t life = p.does * 2 + (p.unread ? 1 : 0), same = p.width == a.width ? 1 : 0, since = is_new != 0 ? 15 : age_class(a.now - p.when);
            const std::uint32_t apart = !any ? 999 : beside < 256 ? beside : p.at > last ? 998 : 997;
            places_ranking_.add(d & mask, {short_hash(rank, life), short_hash(life, p.times * 16 + since), short_hash(p.made.type, life), short_hash(p.made.flat, p.by),
                                           short_hash(apart, life * 2 + same), short_hash(rank, same), short_hash(d + 512 < 1024 ? d : 9999, asked_.on_pointer ? life : life + 16),
                                           short_hash(follower == p.at ? 1 : 0, life + 16 * is_new), short_hash(p.made.type, p.made.flat), short_hash(life, rank), short_hash(life, rank * 2 + same),
                                           short_hash(p.by, p.does * 8 + same)});
        };
        for (std::uint32_t k = 0; k < count_; ++k)
            add(places_[count_ - 1 - k], k < 12 ? k : k < 20 ? 12 : 13, 0);
        // Beside the place used last, below the lowest and above the highest one, and first ones.
        const auto beyond = [](std::int32_t at, std::uint32_t by) { return static_cast<std::int32_t>(static_cast<std::uint32_t>(at) + by); };
        const std::uint32_t step = std::max(a.width, 1u);
        std::array<std::int32_t, kNew> fresh{beyond(from, 0u - 4), beyond(from, 0u - 8), beyond(from, 0u - 16), beyond(0, push_size_), beyond(from, step), kNowhere, kNowhere, kNowhere};
        if (any)
            fresh = {beyond(last, step),         beyond(last, 0 - step),      beyond(lowest_, 0 - step),    beyond(lowest_, 0u - 4),
                     beyond(lowest_, 0u - 8),    beyond(lowest_, 0u - 16),    beyond(highest_, push_size_), beyond(from, step)};
        for (std::uint32_t k = 0; k < kNew; ++k)
            if (fresh[k] != kNowhere && std::find(fresh.begin(), fresh.begin() + k, fresh[k]) == fresh.begin() + k && find(fresh[k]) == count_)
                add({.at = fresh[k]}, 41 + k, k + 1);
        places_ranking_.prepare();
    }
    Votes vote(std::uint32_t refused) override { return places_ranking_.vote(refused); }
    std::array<Expected, 2> best_two() const override { return places_ranking_.best_two(); }
    void learn(std::uint32_t displacement) override { places_ranking_.learn(displacement); }
    // The instruction names the place `at`; what a store puts there was `made`.
    void used(const Access& a, std::int32_t at, const Made& made)
    {
        const std::size_t i = find(at);
        const auto place = [this](std::size_t k) { return places_.begin() + static_cast<std::ptrdiff_t>(k); };
        if (count_ != 0)
            places_[count_ - 1].next = at;
        Place p{.at = at};
        if (i != count_) {
            p = places_[i];
            std::copy(place(i + 1), place(count_), place(i));
        } else if (count_ == kPlaces) {
            std::copy(place(1), place(count_), place(0));
        } else {
            ++count_;
        }
        p.does = a.does;
        p.by = a.reg;
        p.times = std::min(p.times + 1, 6u);
        p.when = a.now;
        if (a.does != kPoints)
            p.width = a.width;
        p.unread = a.does == kWrites;
        if (p.unread)
            p.made = made;
        places_[count_ - 1] = p;
        lowest_ = count_ == 1 ? at : std::min(lowest_, at);
        highest_ = std::max(highest_, at);
    }

private:
    // A place that the function used, and what was done with it last.
    struct Place {
        std::int32_t at = 0;
        std::uint32_t does = 0, by = 0, times = 0, width = 0, when = 0;
        bool unread = false;            // written and not read since
        Made made{};                    // what lies there
        std::int32_t next = kNowhere;   // the place that was used after it last time
    };
    std::size_t find(std::int32_t at) const
    {
        std::size_t i = 0;
        while (i < count_ && places_[i].at != at)
            ++i;
        return i;
    }

    Places places_ranking_;
    Asked asked_;
    std::array<Place, kPlaces> places_{};  // the one used last at the end
    std::size_t count_ = 0;
    std::int32_t lowest_ = 0, highest_ = 0;
    std::uint32_t push_size_ = 4;
};

// The displacements from pointers that do not point to a known place of the stack.
class PointerOffsets final : public Voters {
public:
    static constexpr std::size_t kFacts = 12, kContexts = 8, kWays = 8, kNear = 8, kMost = 40;
    using Offsets = Ranking<kFacts, kMost>;
    static constexpr std::uint64_t bytes(std::uint64_t instructions) { return Offsets::bytes(place_bits(instructions)) + After::bytes(table_bits(instructions)); }
    explicit PointerOffsets(std::size_t instructions) : offsets_(place_bits(instructions)), after_(table_bits(instructions)) {}

    struct Asked {
        Access access;
        std::uint64_t head = 0;                      // the operation
        std::uint64_t before = 0;                    // the instruction before
        std::uint64_t function = 0;                  // counts the functions
        std::uint32_t pointer = 0;                   // the register
        Made made;                                   // how its value came to be,
        std::uint64_t deep = 0;                      // and in a third way
        std::uint32_t last = 0, before_last = 0;     // the last two displacements from it
        Reach reach;
    };
    void ask(const Asked& a)
    {
        using word_detail::hash;
        asked_ = a;
        contexts_ = {hash(a.made.type, 1), hash(a.made.flat, 2), hash(a.deep, 3), hash(hash(a.function, a.pointer), 4), hash(hash(a.function, a.deep), 5), hash(hash(a.made.type, a.last), 6),
                     hash(hash(a.deep, a.last), 7), hash(hash(a.head, a.made.flat), 8)};
    }
    void prepare() override
    {
        using word_detail::hash;
        const Asked& a = asked_;
        Candidates<kMost> list;
        for (std::size_t c = 0; c < kContexts; ++c) {
            const std::span<const std::uint32_t> came = after_.find(contexts_[c]);
            for (std::size_t k = 0; k < came.size(); ++k)
                if (a.reach.has(came[k]))
                    if (const std::size_t i = list.put(came[k]); i < kMost)
                        list.met[i] |= met_at(c, k);
        }
        const std::uint32_t step = std::max(a.access.width, 1u);
        for (const std::uint32_t d : std::array<std::uint32_t, kNear>{4, 8, 16, a.last + step, a.last - step, a.last + 4, a.last + 8, 2 * a.last - a.before_last})
            if (a.reach.has(d))
                list.put(d);

        const std::uint64_t key = a.access.key(), width = hash(a.access.width, 11);
        const std::uint32_t plain = short_hash(key, 1), by_deep = short_hash(hash(key, a.deep), 2);
        offsets_.start(a.access.set(), {plain, plain, plain, short_hash(hash(key, a.made.type), 3), short_hash(hash(key, a.made.flat), 4), by_deep,
                                         short_hash(hash(key, a.last), 5), short_hash(hash(key, a.before), 6), plain,
                                        short_hash(hash(width, a.made.type), 7), short_hash(hash(width, a.deep), 8), short_hash(hash(hash(key, a.made.type), a.last), 9)},
                       a.reach.bits);
        const std::uint32_t mask = a.reach.mask();
        for (std::size_t i = 0; i < list.count; ++i) {
            const std::uint32_t d = list.value[i], met = list.met[i], beside = d - a.last + 64, apart = beside < 128 ? beside : d - a.last < 0x80000000 ? 999 : 998, itself = short_hash(d, 0);
            offsets_.add(d & mask, {short_hash(met & 0xff, 1), short_hash(met >> 8, 2), short_hash(met & 0xf0f, met >> 14), itself, itself, itself, itself, itself,
                                    short_hash(apart, met >> 8 & 3), itself, itself, itself});
        }
        offsets_.prepare();
    }
    Votes vote(std::uint32_t refused) override { return offsets_.vote(refused); }
    std::array<Expected, 2> best_two() const override { return offsets_.best_two(); }
    void learn(std::uint32_t coded) override { offsets_.learn(coded); }
    // It was `displacement`.
    void came(std::uint32_t displacement)
    {
        for (const std::uint64_t c : contexts_)
            after_.learn(c, displacement);
    }

private:
    using After = LastValues<std::uint32_t, kWays>;
    static constexpr int table_bits(std::uint64_t instructions) { return std::clamp(static_cast<int>(std::bit_width(instructions)) - 1, 8, 17); }

    Offsets offsets_;
    Asked asked_;
    After after_;                                    // the displacements after each context
    std::array<std::uint64_t, kContexts> contexts_{};  // of the pointer that was asked about last
};

// The places of the program that code names: data, and functions called.
class ProgramPlaces final : public Voters {
public:
    static constexpr std::size_t kFacts = 14, kContexts = 8, kWays = 8, kNear = 8, kMost = kContexts * kWays + kNear;
    using Places = Ranking<kFacts, kMost>;
    static constexpr std::uint64_t bytes(std::uint64_t instructions)
    {
        return Places::bytes(place_bits(instructions)) + After::bytes(table_bits(instructions)) + (std::uint64_t{sizeof(Use)} << table_bits(instructions));
    }
    explicit ProgramPlaces(std::size_t instructions)
        : places_(place_bits(instructions)), after_(table_bits(instructions)), shift_(64 - table_bits(instructions)), uses_(std::size_t{1} << table_bits(instructions)) {}

    struct Asked {
        std::uint64_t what = 0;                           // the operation
        std::uint64_t before = 0, with = 0;               // the instruction before; what else tells which place comes
        std::uint64_t function = 0;                       // counts the functions
        std::uint32_t now = 1;                            // counts the instructions, from 1 on
        std::uint32_t last = 0, before_last = 0;          // the places named last
        std::array<std::uint64_t, kContexts> contexts{};  // the places that came after each of these may come again,
        std::array<std::uint32_t, kNear> near{};          // and these
        int bits = 32;                                    // of the field
    };
    void ask(const Asked& a) { asked_ = a; }
    void prepare() override
    {
        using word_detail::hash;
        const Asked& a = asked_;
        const std::uint32_t most = a.bits == 32 ? ~std::uint32_t{0} : (std::uint32_t{1} << a.bits) - 1;
        Candidates<kMost> list;
        std::array<std::uint32_t, kMost> rule{};  // by which of `near` it was thought of; 0: by none
        for (std::size_t c = 0; c < kContexts; ++c) {
            const std::span<const std::uint32_t> came = after_.find(a.contexts[c]);
            for (std::size_t k = 0; k < came.size(); ++k)
                if (came[k] <= most)
                    list.met[list.put(came[k])] |= met_at(c, k);
        }
        for (std::uint32_t k = 0; k < kNear; ++k)
            if (a.near[k] <= most)
                rule[list.put(a.near[k])] = k + 1;

        const std::uint32_t plain = short_hash(a.what, 1), before = short_hash(hash(a.what, a.before), 2);
        places_.start(static_cast<std::size_t>(hash(a.what, 3) >> 54), {plain, plain, plain, plain, plain, plain, plain, plain, short_hash(hash(a.what, a.with), 4), before, plain,
                                                                       short_hash(hash(a.what, a.function), 5), plain, before},
                      a.bits);
        for (std::size_t i = 0; i < list.count; ++i) {
            const std::uint32_t d = list.value[i], met = list.met[i], itself = short_hash(d, 0);
            const auto apart_from = [d](std::uint32_t place) { return d - place + 64 < 128 ? d - place + 64 : d > place ? 999u : 998u; };
            const Use& u = uses_[slot_of(d)];
            const bool known = u.place == d && u.when != 0;
            const std::uint32_t life = known ? age_class(a.now - u.when) + (u.function == static_cast<std::uint32_t>(a.function) ? 16 : 0) + u.times * 32 : 999;
            const std::uint32_t how = known ? u.how : 0, apart = apart_from(a.last);
            places_.add(d, {short_hash(met & 0xff, 1), short_hash(met >> 8, 2), short_hash(met & 0xf0f, met >> 14), short_hash(life, rule[i]), short_hash(how, life & 16),
                            short_hash(apart, met & 3), short_hash(apart_from(a.before_last), apart), itself, itself, itself, short_hash(how, life), itself,
                            short_hash(rule[i], known ? 1 : 0), short_hash(life, how)});
        }
        places_.prepare();
    }
    Votes vote(std::uint32_t refused) override { return places_.vote(refused); }
    std::array<Expected, 2> best_two() const override { return places_.best_two(); }
    void learn(std::uint32_t place) override { places_.learn(place); }
    // It was `place`.
    void came(std::uint32_t place)
    {
        const Asked& a = asked_;
        for (const std::uint64_t c : a.contexts)
            after_.learn(c, place);
        Use& u = uses_[slot_of(place)];
        const std::uint32_t times = u.place == place && u.when != 0 ? std::min(u.times + 1, 7u) : 0;
        u = {place, a.now, static_cast<std::uint32_t>(a.function), static_cast<std::uint32_t>(a.what >> 40), times};
    }

private:
    using After = LastValues<std::uint32_t, kWays>;
    static constexpr int table_bits(std::uint64_t instructions) { return std::clamp(static_cast<int>(std::bit_width(instructions)) - 1, 8, 18); }
    std::size_t slot_of(std::uint32_t place) const { return static_cast<std::size_t>(word_detail::hash(place, 1) >> shift_); }

    // How a place was named last; `when` 0: never.
    struct Use {
        std::uint32_t place = 0, when = 0, function = 0, how = 0, times = 0;
    };
    Places places_;
    Asked asked_;
    After after_;            // the places after each context
    int shift_;
    PageVector<Use> uses_;   // a newer place takes the slot of an older one
};

// The arguments of a call that 32-bit code pushes are taken away by the
// function called when it returns, or by the code after the call: the call
// does not say which, but the instruction after it does.
class PushedArguments {
public:
    // A function starts, or returned.
    void clear() { pushed_ = handed_over_ = left_ = taken_ = 0; }
    void push(std::uint32_t bytes) { pushed_ += bytes; }
    // What was pushed so far is for no call.
    void clear_pushed() { pushed_ = 0; }
    void called(std::uint64_t function)
    {
        called_ = static_cast<std::size_t>(word_detail::hash(function, 91) >> 54);
        handed_over_ = pushed_;
        pushed_ = 0;
    }
    // Another instruction comes, which adds `added` to the stack pointer to
    // take arguments away. By how much the depth of the stack differs from
    // what it was thought to be before, modulo 2^32.
    std::uint32_t settle(std::uint32_t added)
    {
        std::uint32_t change = 0;
        if (handed_over_ != 0) {
            if (added != 0)
                leaving_[called_] = 1;
            if (leaving_[called_] != 0) {
                left_ += handed_over_;
            } else {
                change = 0 - handed_over_;
                taken_ += handed_over_;
            }
            handed_over_ = 0;
        }
        if (added != 0) {
            // More than is left there: functions called before left theirs after all.
            if (added > left_)
                change += std::min(added - left_, taken_);
            left_ -= std::min(left_, added);
            taken_ = 0;
        }
        return change;
    }

private:
    std::uint32_t pushed_ = 0;                   // bytes for the next call,
    std::uint32_t handed_over_ = 0;              // for the last one, until the instruction after it;
    std::uint32_t left_ = 0, taken_ = 0;         // and those of calls before that are still there, and that the functions are thought to have taken away
    std::array<std::uint8_t, 1024> leaving_{};   // the functions that left theirs
    std::size_t called_ = 0;                     // that called last
};

}  // namespace x86_detail
}  // namespace flz::detail
