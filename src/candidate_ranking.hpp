// Which of several candidates is named next: a register of a bank, a place of
// the stack, an entry of a table.
//
// A model that is asked for a number learns which numbers come. These numbers
// are names: what a register is used for next depends on what was put in it,
// by which instruction, and whether that was read since, and not on its
// number. So a Ranking asks about each candidate in turn. What is known of one
// is a list of facts, each a hash. For each fact, together with what is being
// coded (its key), a slot learns two things: how often a candidate like this
// was the one named, of all the times that it could have been, and by how much
// all the slots together were wrong about such candidates. The logarithms of
// the former are added up with weights that are learned, the latter as they
// are, and the exponentials of the sums, divided by all of them together, are
// the shares of the candidates.
//
// Bit by bit, the shares of the candidates that the bits before still leave
// give the chance of a 1 (Votes): that is one more input of a FieldModel, and
// the candidates with the largest shares are values to expect. Most fields are
// settled before their bits are coded: a FieldModel asks its Voters only for
// the others, so that the slots learn from the fields where they are needed.
//
// RegisterRanking keeps what the facts of registers are made of. All of it
// computes in whole numbers only, in loops that compilers turn into vector
// instructions.
#pragma once

#include <algorithm>
#include <array>
#include <bit>
#include <cstddef>
#include <cstdint>
#include <vector>

#include "decision_coding.hpp"
#include "model.hpp"
#include "page_memory.hpp"

namespace flz::detail {
namespace field_detail {

// 65536 / e^(d / 256).
inline constexpr std::array<std::uint32_t, 4096> kFalling = [] {
    std::array<std::uint32_t, 4096> a{};
    std::uint64_t x = std::uint64_t{1} << 31;
    for (std::uint32_t& v : a) {
        v = static_cast<std::uint32_t>((x + (1 << 14)) >> 15);
        x = (x * 4278222805u + (std::uint64_t{1} << 31)) >> 32;  // 2^32 / e^(1 / 256)
    }
    return a;
}();
// 256 times the natural logarithm of 1 + k / 256.
inline constexpr std::array<std::int32_t, 257> kNaturalLog = [] {
    std::array<std::int32_t, 257> a{};
    std::uint64_t sum = 0;  // 40 fractional bits
    for (std::uint64_t k = 0; k < a.size(); ++k) {
        if (k != 0) {  // ln((256 + k) / (255 + k)) = 2 (z + z^3 / 3 + ...) where z = 1 / (511 + 2 k)
            const std::uint64_t z = (std::uint64_t{1} << 40) / (511 + 2 * k), square = (511 + 2 * k) * (511 + 2 * k);
            sum += 2 * (z + z / square / 3);
        }
        a[k] = static_cast<std::int32_t>((sum + (std::uint64_t{1} << 31)) >> 32);
    }
    return a;
}();
// 256 times the natural logarithm of v, which is not 0.
constexpr int natural_log(std::uint32_t v)
{
    const int b = std::bit_width(v) - 1;
    return b * 45426 / 256 + kNaturalLog[(b >= 8 ? v >> (b - 8) : v << (8 - b)) - 256];
}

// A value a field may have, and the class of trust in it (below 32; -1: none).
struct Expected {
    std::uint32_t value = 0;
    int trust = -1;
};

// The candidates for a field of `bits` bits, each with its share of 65536.
struct Votes {
    const std::uint32_t* value = nullptr;
    const std::uint32_t* share = nullptr;
    std::size_t count = 0;
    int bits = 0;
    // Where the values are few: the sum of the shares below each node of the
    // tree of their bits, by the bits from a leading 1. None when null.
    const std::uint32_t* below = nullptr;

    // How likely the next bit is a 1 after the bits `node`, from a leading 1,
    // with `left` bits to follow: 256 times the logarithm of the odds; 0
    // where no candidate has these bits.
    int at(std::uint32_t node, int left) const
    {
        std::uint32_t one = 0, all = 0;
        if (below != nullptr) {
            one = below[2 * node + 1];
            all = below[node];
        } else {
            const std::uint32_t before = node ^ std::uint32_t{1} << (bits - left - 1);
            for (std::size_t i = 0; i < count; ++i) {
                const std::uint32_t v = value[i] >> left, here = share[i] & (0 - static_cast<std::uint32_t>(v >> 1 == before));  // without a branch, also at the end of the loop
                all += here;
                one += here & (0 - (v & 1));
            }
        }
        return all == 0 ? 0 : std::clamp(natural_log(one * 16 + 1) - natural_log((all - one) * 16 + 1), -2047, 2047);
    }
};

// The class of trust in a candidate with the share `share` of 65536, below 32:
// by the share up to one half, and from there on by what is missing.
constexpr int trust_of(std::uint32_t share)
{
    const std::uint32_t s = std::min(share, std::uint32_t{65535});
    if (s < 32768)
        return static_cast<int>(s >> 13);
    const std::uint32_t rest = 65536 - s;
    const int b = std::bit_width(rest);
    return std::min(4 + 2 * (16 - b) + ((rest << (17 - b) >> 15 & 1) != 0 ? 0 : 1), 31);
}

// Who weighs the candidates of a field, once its bits have to be coded.
class Voters {
public:
    static constexpr std::uint32_t kNone = 0xffffffffu;

    // Once before vote(), the earlier the better: thinks of the candidates, and has the memory fetch what is noted of them.
    virtual void prepare() = 0;
    // The candidates with their shares. The field does not have the value
    // `refused`; kNone: nothing is known of that.
    virtual Votes vote(std::uint32_t refused) = 0;
    // The two with the largest shares.
    virtual std::array<Expected, 2> best_two() const = 0;
    // After vote(): the field had this value.
    virtual void learn(std::uint32_t value) = 0;

protected:
    ~Voters() = default;
};

// Up to kMost candidates, of each of which kFacts facts are known. A slot is
// new, says nothing, and has the value 0 until a candidate that has some
// chance comes by it.
template <std::size_t kFacts, std::size_t kMost, int kBits = 18> class Ranking : public Voters {
public:
    static constexpr std::size_t kSets = 1024;  // of weights
    static constexpr int kUsualBits = kBits + static_cast<int>(std::bit_width(kFacts)) - 1;  // about 2^kBits slots for each fact
    // What is left of these with `halvings` halvings.
    static constexpr int halved(int halvings) { return std::max(kUsualBits - halvings, 12); }
    using Facts = std::array<std::uint32_t, kFacts>;

    // All facts share 2^bits slots.
    explicit Ranking(int bits = kUsualBits) : shift_(32 - bits), slots_(std::size_t{1} << bits, 0), weights_(kSets * kFacts, kFirstWeight), learned_(kSets, 0) {}
    static constexpr std::uint64_t bytes(int bits = kUsualBits) { return ((std::uint64_t{1} << bits) + kSets * (kFacts + 1)) * sizeof(std::uint32_t); }

    // Begins with no candidates, for a field of `bits` bits. `keys`: what each
    // fact is asked together with; `set` chooses the weights.
    void start(std::size_t set, const Facts& keys, int bits = 0)
    {
        set_ = set % kSets;
        for (std::size_t j = 0; j < kFacts; ++j)
            keys_[j] = keys[j] + static_cast<std::uint32_t>(j) * 0x85EBCA6Bu;
        bits_ = bits;
        count_ = 0;
    }
    bool full() const { return count_ == kMost; }
    // One more candidate, whose value is none of those before.
    void add(std::uint32_t value, const Facts& facts)
    {
        value_[count_] = value;
        for (std::size_t j = 0; j < kFacts; ++j)
            place_[j][count_] = (keys_[j] + facts[j]) * 0x9E3779B1u >> shift_;
        ++count_;
    }
    // The same for all kMost candidates at once, whose values are 0, 1, 2 and
    // so on: begins with them, and then the fact number j of each. `fact` gives
    // it by the number of the candidate; its high bits must be well mixed, and
    // the key another one for each fact.
    void start_all(std::size_t set, int bits)
    {
        set_ = set % kSets;
        bits_ = bits;
        count_ = kMost;
        for (std::size_t i = 0; i < kMost; ++i)
            value_[i] = static_cast<std::uint32_t>(i);
    }
    template <class Fact> FLZ_ALWAYS_INLINE void add_all(std::size_t j, std::uint32_t key, const Fact& fact)
    {
        std::uint32_t* const place = place_[j].data();
        const int shift = shift_;
        for (std::size_t i = 0; i < kMost; ++i)
            place[i] = (key + fact(i)) >> shift;
    }

    void prepare() override
    {
        const std::uint32_t* const slots = slots_.data();
        for (const auto& places : place_)
            for (std::size_t i = 0; i < count_; ++i)
                prefetch(slots + places[i]);
    }
    // After the last candidate: their shares, for a field of `bits` bits.
    Votes weigh(int bits)
    {
        bits_ = bits;
        return vote(kNone);
    }
    Votes vote(std::uint32_t refused) override
    {
        alignas(64) std::array<std::int32_t, kPlaces> sum;
        if (count_ == kMost)  // a number that the compiler knows, for loops without counting
            add_up(sum, kPlaces);
        else
            add_up(sum, (count_ + 7) / 8 * 8);
        // One that is refused gets the least sum, which only another can make a share of 0.
        std::int32_t most = kLeastSum;
        for (std::size_t i = 0; i < count_; ++i) {
            const std::int32_t is = value_[i] == refused ? -1 : 0;
            sum[i] = (sum[i] >> 8 & ~is) | (kLeastSum & is);
        }
        for (std::size_t i = 0; i < count_; ++i)
            most = std::max(most, sum[i]);
        for (std::size_t i = 0; i < count_; ++i)
            sum[i] = std::min(most - sum[i], 4095);
        std::uint32_t all = 0;
        if (most != kLeastSum)
            for (std::size_t i = 0; i < count_; ++i)
                all += share_[i] = kFalling[static_cast<std::size_t>(sum[i])];
        const std::uint64_t by = all == 0 ? 0 : (std::uint64_t{1} << 32) / all;
        for (std::size_t i = 0; i < count_; ++i)
            share_[i] = static_cast<std::uint32_t>(share_[i] * by >> 16);
        return {value_.data(), share_.data(), count_, bits_, nullptr};
    }
    // The candidates with the largest and the second largest share; kMost: there is none.
    std::array<std::size_t, 2> best() const
    {
        std::array<std::size_t, 2> b{kMost, kMost};
        for (std::size_t i = 0; i < count_; ++i)
            if (b[0] == kMost || share_[i] > share_[b[0]])
                b = {i, b[0]};
            else if (b[1] == kMost || share_[i] > share_[b[1]])
                b[1] = i;
        return b;
    }
    std::array<Expected, 2> best_two() const override
    {
        std::array<Expected, 2> two;
        const std::array<std::size_t, 2> b = best();
        for (std::size_t k = 0; k < two.size(); ++k)
            if (b[k] != kMost)
                two[k] = {value(b[k]), trust(b[k])};
        return two;
    }
    std::uint32_t value(std::size_t i) const { return value_[i]; }
    int trust(std::size_t i) const { return trust_of(share_[i]); }
    // The one named was `value`, whether or not it was a candidate.
    void learn(std::uint32_t value) override
    {
        const std::size_t right = static_cast<std::size_t>(std::find(value_.begin(), value_.begin() + static_cast<std::ptrdiff_t>(count_), value) - value_.begin());
        if (right < count_)
            learn_weights(right);
        // Which of them learn is hard to guess: they are listed first, without a branch.
        std::array<std::uint8_t, kPlaces> who;
        std::size_t learners = 0;
        for (std::size_t i = 0; i < count_; ++i) {
            who[learners] = static_cast<std::uint8_t>(i);
            learners += static_cast<std::size_t>(share_[i] >= kLeastShare) | static_cast<std::size_t>(i == right);
        }
        std::uint32_t* const slots = slots_.data();
        for (std::size_t k = 0; k < learners; ++k) {
            const std::size_t i = who[k];
            // By how much its share was wrong, in the units of a slot.
            const std::int32_t wrong = (i == right ? 65536 : 0) - static_cast<std::int32_t>(share_[i]);
            const std::uint32_t step = static_cast<std::uint32_t>((wrong + 128) >> 8) << 16;
            for (std::size_t j = 0; j < kFacts; ++j) {
                std::uint32_t& s = slots[place_[j][i]];
                const std::uint32_t was = (s ^ kNew) + step;
                s = (i == right ? named(was) : was + kNotNamed[was >> 8 & 255]) ^ kNew;
            }
        }
    }

private:
    static constexpr std::size_t kPlaces = (kMost + 7) / 8 * 8;
    static constexpr std::int32_t kFirstWeight = static_cast<std::int32_t>(230000 / kFacts), kMostWeight = 200000;  // 16 fractional bits
    static constexpr std::int32_t kLeastSum = -(1 << 28);   // of one that is refused; every other sum is larger
    static constexpr std::uint32_t kLeastShare = 64;        // one with a smaller share teaches nothing where it was not named
    // A slot, from its highest bits on: 16 bits that are added to the sum, a
    // signed number of units of 1/4096; 5 bits, how often it was seen; 11
    // bits, 256 times the logarithm of the chance to be named, without its
    // sign. All of it is kept as the difference from what a new one says.
    static constexpr std::uint32_t kNew = 647, kOdds = 2047, kOnce = 1u << 11, kMostSeen = 31;
    // What becomes of the lower 16 bits when a candidate was not the one, by
    // the highest 8 of them: the chance p falls to p (1 - 1 / (n + 1.6)).
    static constexpr std::array<std::uint32_t, 256> kNotNamed = [] {
        std::array<std::uint32_t, 256> a{};
        for (std::uint32_t i = 0; i < a.size(); ++i) {
            const std::uint64_t n = i >> 3;
            // ln((n + 1.6) / (n + 0.6)) = 2 (z + z^3 / 3 + ...) where z = 5 / (10 n + 11), with 32 fractional bits
            const std::uint64_t z = (std::uint64_t{5} << 32) / (10 * n + 11);
            std::uint64_t sum = 0, power = z;
            for (std::uint64_t k = 1; k < 40; k += 2) {
                sum += power / k;
                power = (power * z >> 32) * z >> 32;
            }
            a[i] = (n < kMostSeen ? kOnce : 0) + ((i & 7) == 7 ? 0 : static_cast<std::uint32_t>((sum * 512 + (std::uint64_t{1} << 31)) >> 32));
        }
        return a;
    }();
    // How far the chance rises with what is missing of 1 when it was the one, of 65536.
    static constexpr std::array<std::uint32_t, 32> kRises = [] {
        std::array<std::uint32_t, 32> a{};
        for (std::uint32_t n = 0; n < a.size(); ++n)
            a[n] = 655360 / (10 * n + 16);
        return a;
    }();
    static std::uint32_t named(std::uint32_t s)
    {
        const std::uint32_t seen = s >> 11 & 31, p = kFalling[s & kOdds];
        const std::uint32_t now = p + ((65536 - p) * kRises[seen] >> 16);
        const int odds = std::clamp(natural_log(65536) - natural_log(now), 0, static_cast<int>(kOdds));
        return (s & 0xffff0000u) | std::min(seen + 1, kMostSeen) << 11 | static_cast<std::uint32_t>(odds);
    }

    // The sums of what the slots say of the first `count` candidates, a multiple of 8.
    FLZ_ALWAYS_INLINE void add_up(std::array<std::int32_t, kPlaces>& sum, std::size_t count)
    {
        std::fill_n(sum.begin(), count, 0);
        for (std::size_t j = 0; j < kFacts; ++j)
            read(slots_.data(), place_[j].data(), weights_[set_ * kFacts + j], odds_[j].data(), sum.data(), count);
    }
    // What the slots of one fact at `place` say: their odds, and with the weight `w` the sums.
    static FLZ_ALWAYS_INLINE void read(const std::uint32_t* slots, const std::uint32_t* place, std::int32_t w, std::int16_t* odds, std::int32_t* sum, std::size_t count)
    {
        for (std::size_t i = 0; i < count; i += 8) {
            alignas(32) std::array<std::uint32_t, 8> s;
            for (std::size_t k = 0; k < 8; ++k)
                s[k] = slots[place[i + k]] ^ kNew;
            for (std::size_t k = 0; k < 8; ++k) {
                const std::int32_t x = static_cast<std::int32_t>(kNew) - static_cast<std::int32_t>(s[k] & kOdds);
                odds[i + k] = static_cast<std::int16_t>(x);
                sum[i + k] += (w * x >> 8) + (static_cast<std::int32_t>(s[k]) >> 16) * 16;
            }
        }
    }
    // Moves the weights by what the facts of the one named say more than those of all, by their shares.
    void learn_weights(std::size_t right)
    {
        const std::int32_t pace = 20 + 20000 / (100 + static_cast<std::int32_t>(learned_[set_]));
        learned_[set_] = std::min<std::uint32_t>(learned_[set_] + 1, 20000);
        alignas(64) std::array<std::int16_t, kPlaces> share;  // of 32768
        for (std::size_t i = 0; i < count_; ++i)
            share[i] = static_cast<std::int16_t>(std::min(share_[i] >> 1, 32767u));
        for (std::size_t j = 0; j < kFacts; ++j) {
            std::int32_t mean = 0;
            for (std::size_t i = 0; i < count_; ++i)
                mean += std::int32_t{share[i]} * std::int32_t{odds_[j][i]};
            std::int32_t& w = weights_[set_ * kFacts + j];
            w = std::clamp(w + ((odds_[j][right] - (mean >> 15)) * pace >> 5), -kMostWeight, kMostWeight);
        }
    }

    int shift_;
    PageVector<std::uint32_t> slots_;
    PageVector<std::int32_t> weights_;
    std::vector<std::uint32_t> learned_;  // how often each set of weights did
    std::size_t set_ = 0, count_ = 0;
    int bits_ = 0;
    Facts keys_{};
    alignas(64) std::array<std::uint32_t, kPlaces> value_{}, share_{};
    alignas(64) std::array<std::array<std::uint32_t, kPlaces>, kFacts> place_{};
    alignas(64) std::array<std::array<std::int16_t, kPlaces>, kFacts> odds_{};
};

// The 32 registers of each of two banks: what was done with each, and how
// likely each is the one that an instruction names next. Registers are
// numbered from 0 to 63 here, those of the second bank from 32 on.
class RegisterRanking final : public Voters {
public:
    static constexpr std::size_t kFacts = 14;
    using Shares = Ranking<kFacts, 32>;
    // The bytes that one with 2^bits slots takes.
    static constexpr std::uint64_t bytes(int bits = Shares::kUsualBits) { return Shares::bytes(bits); }

    explicit RegisterRanking(int bits = Shares::kUsualBits) : ranking_(bits) {}

    // How the value in each register came to be, in two ways to tell it.
    struct Values {
        const std::array<std::uint64_t, 64>&flat, &chain;
    };
    // What is known where a register is coded.
    struct Asked {
        std::size_t set = 0;        // chooses the weights
        std::uint64_t what = 0;     // the operation, and which of its registers it is
        std::uint64_t before = 0;   // the instruction before
        std::uint64_t call = 0;     // what the function called next still lacks
        std::uint64_t earlier = 0;  // the instruction before that one
        std::uint32_t group = 0;    // the kind of the operation, which many have in common
        std::uint32_t place = 0;    // which of its registers it is
    };

    // Another instruction begins.
    void next()
    {
        for (std::uint8_t& n : since_named_)
            n = static_cast<std::uint8_t>(n + (n != 255));
        for (std::uint8_t& n : since_read_)
            n = static_cast<std::uint8_t>(n + (n != 255));
        named_here_ = 0;
        last_named_ = {kNone, kNone};
    }
    // Nothing is known of the register `r` but that it is `as`: at the start of a function, after a call.
    void forget(std::uint32_t r, std::uint32_t as)
    {
        reads_[r] = 0;
        use(r, short_hash(as, 0));
        trail_[r] = used_[r];
    }
    void start_function()
    {
        since_read_.fill(0);
        for (std::uint32_t r = 0; r < 64; ++r)
            forget(r, 4);
    }
    // The register `r` gets a value.
    void wrote(std::uint32_t r)
    {
        reads_[r] = 0;
        trail_[r] = used_[r];
        last_written_ = r;
    }
    // This instruction names the register `r`, which held `flat`: `what` is
    // the operation and which of its registers it is, as in Asked.
    void named(std::uint32_t r, std::uint64_t what, std::uint64_t flat, bool reads)
    {
        if (reads) {
            reads_[r] = std::min(reads_[r] + 1, 3u);
            since_read_[r] = 0;
        }
        since_named_[r] = 0;
        use(r, short_hash(what, 1));
        trail_[r] = mixed(trail_[r], used_[r]);
        last_named_ = {r, last_named_[0]};
        last_chosen_[chosen_place(what)] = static_cast<std::uint8_t>(r % 32);
        named_here_ = word_detail::hash(named_here_, word_detail::hash(flat, what));
    }

    // Before the bits of a register of `bank` are coded. `kinds`: the class of
    // each of the 64, by what the conventions of calls say of it. What the
    // arguments refer to is read in prepare().
    void ask(const Asked& a, std::uint32_t bank, const Values& values, const std::array<std::uint8_t, 64>& kinds)
    {
        asked_ = a;
        first_ = bank * 32;
        flat_ = values.flat.data() + first_;
        chain_ = values.chain.data() + first_;
        kinds_ = kinds.data() + first_;
    }
    // Both at once, for a field whose bits are coded in any case.
    Votes weigh(const Asked& a, std::uint32_t bank, const Values& values, const std::array<std::uint8_t, 64>& kinds)
    {
        ask(a, bank, values, kinds);
        prepare();
        return vote(kNone);
    }
    void prepare() override
    {
        const Asked& a = asked_;
        const std::uint64_t what = word_detail::hash(a.what, first_), before = word_detail::hash(what, a.before), here = word_detail::hash(what, named_here_);
        const std::uint64_t place = word_detail::hash(a.place, first_), group = word_detail::hash(place, a.group);
        // Everything about the registers of the bank in arrays of its own, which vector instructions take as they are.
        using Row = std::array<std::uint32_t, 32>;
        alignas(64) Row used, uses, trail, reads, flat, chain, kind, named, read, same{}, from_written, from_chosen;
        std::copy_n(&used_[first_], 32, used.begin());
        std::copy_n(&uses_[first_], 32, uses.begin());
        std::copy_n(&trail_[first_], 32, trail.begin());
        std::copy_n(&reads_[first_], 32, reads.begin());
        folded(flat_, flat);
        folded(chain_, chain);
        const std::uint32_t chosen = last_chosen_[chosen_place(a.what)];
        for (std::uint32_t k = 0; k < 32; ++k) {
            kind[k] = std::uint32_t{kinds_[k]} * 4 + reads[k];
            named[k] = kAge[since_named_[first_ + k]];
            read[k] = kAge[since_read_[first_ + k]];
            from_written[k] = (first_ + k - last_written_) % 64;
            from_chosen[k] = (k - chosen) % 32;
        }
        for (std::uint32_t n = 0; n < last_named_.size(); ++n)
            if (last_named_[n] / 32 == first_ / 32)
                same[last_named_[n] % 32] |= n + 1;

        constexpr std::uint32_t C = kSpread;
        ranking_.start_all(a.set, 5);
        ranking_.add_all(0, short_hash(before, 1), [&](std::size_t k) { return used[k] + static_cast<std::uint32_t>(k) * C; });
        ranking_.add_all(1, short_hash(word_detail::hash(before, a.earlier), 2), [&](std::size_t k) { return used[k] + (named[k] * 4 + reads[k]) * C; });
        ranking_.add_all(2, short_hash(word_detail::hash(what, a.call), 3), [&](std::size_t k) { return chain[k] + (kind[k] >> 2) * C; });
        ranking_.add_all(3, short_hash(here, 4), [&](std::size_t k) { return flat[k] + kind[k] * C; });
        ranking_.add_all(4, short_hash(here, 5), [&](std::size_t k) { return used[k] + (read[k] * 4 + same[k]) * C; });
        ranking_.add_all(5, short_hash(what, 6), [&](std::size_t k) { return (kind[k] * 4 + same[k]) * C; });
        ranking_.add_all(6, short_hash(what, 7), [&](std::size_t k) { return chain[k] + (kind[k] >> 2) * C; });
        ranking_.add_all(7, short_hash(what, 8), [&](std::size_t k) { return uses[k] + reads[k] * C; });
        ranking_.add_all(8, short_hash(group, 9), [&](std::size_t k) { return trail[k]; });
        ranking_.add_all(9, short_hash(place, 10), [&](std::size_t k) { return used[k] + (named[k] * 1024 + kind[k]) * C; });
        ranking_.add_all(10, short_hash(before, 11), [&](std::size_t k) { return (from_written[k] * 4 + reads[k]) * C; });
        ranking_.add_all(11, short_hash(place, 12), [&](std::size_t k) { return used[k] + from_written[k] * C; });
        ranking_.add_all(12, short_hash(what, 13), [&](std::size_t k) { return used[k] + (from_chosen[k] * 4 + reads[k]) * C; });
        ranking_.add_all(13, short_hash(place, 14), [&](std::size_t k) { return ((from_written[k] * 16 + named[k]) * 64 + kind[k]) * C; });
        ranking_.prepare();
    }
    // Weighs the registers of the bank that was asked for against each other.
    Votes vote(std::uint32_t refused) override
    {
        Votes votes = ranking_.vote(refused);
        std::copy_n(votes.share, 32, below_.begin() + 32);
        for (std::size_t n = 32; --n > 0;)
            below_[n] = below_[2 * n] + below_[2 * n + 1];
        votes.below = below_.data();
        return votes;
    }
    std::array<Expected, 2> best_two() const override { return ranking_.best_two(); }
    void learn(std::uint32_t k) override { ranking_.learn(k); }
    const Shares& ranking() const { return ranking_; }

private:
    static constexpr std::uint32_t kNone = 99, kSpread = 0x9E3779B1u;

    static std::size_t chosen_place(std::uint64_t what) { return static_cast<std::size_t>(what * 0x9E3779B97F4A7C15ULL >> 52); }
    static std::uint32_t short_hash(std::uint64_t x, std::uint64_t y) { return static_cast<std::uint32_t>(word_detail::hash(x, y) >> 32); }
    static constexpr std::uint32_t mixed(std::uint32_t x, std::uint32_t y)
    {
        const std::uint32_t z = (x ^ x >> 15) * 0x85EBCA6Bu + y;
        return (z ^ z >> 13) * 0xC2B2AE35u;
    }
    // The class of a number of instructions, below 11.
    static constexpr std::array<std::uint8_t, 256> kAge = [] {
        std::array<std::uint8_t, 256> a{};
        for (std::size_t n = 0; n < a.size(); ++n)
            a[n] = static_cast<std::uint8_t>(n < 4 ? n : n < 6 ? 4 : n < 9 ? 5 : n < 14 ? 6 : n < 24 ? 7 : n < 50 ? 8 : n < 120 ? 9 : 10);
        return a;
    }();
    // 32 bits of each of 32 numbers, some of them hashes and some small.
    static FLZ_ALWAYS_INLINE void folded(const std::uint64_t* from, std::array<std::uint32_t, 32>& to)
    {
        for (std::size_t k = 0; k < 32; ++k)
            to[k] = static_cast<std::uint32_t>(from[k]) * 0x85EBCA6Bu + static_cast<std::uint32_t>(from[k] >> 32);
    }
    void use(std::uint32_t r, std::uint32_t as)
    {
        uses_[r] = mixed(used_[r], as);
        used_[r] = as;
    }

    Shares ranking_;
    alignas(64) std::array<std::uint32_t, 64> used_{};   // by what each register was named last,
    alignas(64) std::array<std::uint32_t, 64> uses_{};   // the last two times,
    alignas(64) std::array<std::uint32_t, 64> trail_{};  // and each time since it was written
    alignas(64) std::array<std::uint32_t, 64> reads_{};  // how often it was read since then, up to 3
    alignas(64) std::array<std::uint8_t, 64> since_named_{}, since_read_{};  // instructions, up to 255
    std::array<std::uint32_t, 2> last_named_{kNone, kNone};                  // by this instruction,
    std::uint64_t named_here_ = 0;                                           // and what all of these held
    std::uint32_t last_written_ = 0;                                         // of all instructions
    std::array<std::uint8_t, 4096> last_chosen_{};                           // where the same was asked, by the hash of Asked::what
    Asked asked_;
    std::uint32_t first_ = 0;  // of the bank asked for
    const std::uint64_t *flat_ = nullptr, *chain_ = nullptr;
    const std::uint8_t* kinds_ = nullptr;
    alignas(64) std::array<std::uint32_t, 64> below_{};  // Votes::below
};

}  // namespace field_detail
}  // namespace flz::detail
