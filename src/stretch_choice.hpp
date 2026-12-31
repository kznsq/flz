// The choice of stretches for data that is coded as tables of numbers
// (number_table_coding.hpp): where one kind of table ends and the next begins,
// how long the records of each are, and which of their bytes make a number.
//
// Everything is measured with a small model of the kind that codes the data.
// It only adds up what the bytes would cost: all bits of a byte are known to
// it at once, which makes it many times as fast.
//
// 1. For every region of a few thousand bytes, the lengths at which bytes come
//    back show how long its records are. Which bytes of a record come back
//    more often than others says which of them make a number: the high bytes of
//    numbers change less than the low ones.
// 2. The small model codes each region with every layout that is likely there,
//    and with none, which gives the cost of each layout for every few bytes.
//    The cheapest way through these costs is a first division, where a change
//    of the layout has a price. What was coded before in the same layout is
//    foreseen as a whole, and in another one it is not, as the bytes of the
//    numbers lie the other way round: so the layout of a part depends on that
//    of the part it repeats, and the way is looked for again with the layouts
//    of the round before.
// 3. These costs take it that a layout has learned from all the data that it
//    may fit. In a division it learns only from its own stretches, and one
//    that has few of them is dearer than it seemed. So the small model codes
//    the data with whole divisions: the one found, one with fewer layouts, and
//    one layout for everything. A new division takes at every place the layout
//    of the one that is cheapest there, and leaves out layouts that do not
//    save what it takes to learn them; it is measured in turn. The cheapest of
//    all is the result.
//
// The computations are in whole numbers and do not depend on the number of
// threads: the same data gives the same stretches everywhere. The work grows
// with the size of the data.
#pragma once

#include <algorithm>
#include <array>
#include <atomic>
#include <bit>
#include <compare>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <functional>
#include <future>
#include <map>
#include <numeric>
#include <span>
#include <utility>
#include <vector>

#include "field_model.hpp"
#include "number_tables.hpp"
#include "sample_coding.hpp"

namespace flz::detail {

// A stretch whose layout is known, with the place where it ends.
struct FixedStretch {
    TableStretch layout;
    std::uint64_t end = 0;
};

namespace stretch_detail {

using word_detail::hash;
using word_detail::kStretch12;
using word_detail::squash16;

inline constexpr std::size_t kPiece = std::size_t{8} << 20;  // of longer data, each is divided for itself
inline constexpr std::size_t kRegion = 2048;                 // bytes that are searched for lengths together
inline constexpr std::size_t kCell = 16;                     // bytes that have one layout; divides kRegion
constexpr std::size_t cell_of(std::size_t place) { return place / kCell; }

// Where numbers of `width` bytes stand: at `first` and every `width` bytes from
// there on. Their lowest byte comes first and they are turned round to be
// coded, but for `big` ones, of two bytes, whose highest byte comes first.
struct View {
    std::uint32_t width = 1, first = 0;
    bool big = false;
    auto operator<=>(const View&) const = default;

    // The same bytes, for all that turning them does.
    View turning() const { return big ? View{} : *this; }
};
struct Layout {
    std::uint32_t length = 0;  // of the records; 0 when none is known
    View view;
    auto operator<=>(const Layout&) const = default;

    // What is learned of a layout does not depend on where its numbers start.
    Layout anywhere() const { return {length, {view.width, 0, view.big}}; }
};

inline NumberKind kind_of(const View& v)
{
    switch (v.width) {
    case 8: return NumberKind::kEights;
    case 4: return NumberKind::kFours;
    case 2: return v.big ? NumberKind::kBigPairs : NumberKind::kPairs;
    default: return NumberKind::kBytes;
    }
}
// Not for lists of ranges.
inline Layout layout_of(const TableStretch& s)
{
    const std::uint32_t width = s.numbers == NumberKind::kEights ? 8 : s.numbers == NumberKind::kFours ? 4 : in_pairs(s.numbers) ? 2 : 1;
    return {s.length, {width, static_cast<std::uint32_t>(s.begin % width), s.numbers == NumberKind::kBigPairs}};
}

// Calls f(k) for every k below `count`, on up to `threads` threads.
template <class F> void side_by_side(std::size_t count, std::size_t threads, const F& f)
{
    std::atomic<std::size_t> next{0};
    const auto work = [&] {
        for (std::size_t k = next++; k < count; k = next++)
            f(k);
    };
    std::vector<std::future<void>> others;
    for (std::size_t t = 1; t < std::min(threads, count); ++t)
        others.push_back(std::async(std::launch::async, work));
    work();
    for (std::future<void>& o : others)
        o.get();
}

// Bytes from `begin` to `end` that are the same as `back` bytes before, and so
// were the `length` bytes before them.
struct Repeat {
    std::size_t begin = 0, end = 0, back = 0;
    std::uint32_t length = 0;

    // The first byte that is foretold, after enough that are the same.
    std::size_t sure_from() const { return begin + (length < kLong ? kLong - length : 0); }
    static constexpr std::uint32_t kLong = 20;  // after so many bytes a repeat is taken to go on
};

// The repeats of `data`, in the order of their places: each goes on until a byte differs.
inline std::vector<Repeat> find_repeats(std::span<const std::uint8_t> data)
{
    constexpr std::size_t kNeed = 6;
    constexpr int kHeadBits = 18;
    constexpr std::uint32_t kLongest = 255;
    std::vector<Repeat> repeats;
    std::vector<std::uint32_t> heads(std::size_t{1} << kHeadBits);  // the last place after each hash of kNeed bytes
    bool open = false;
    for (std::size_t i = kNeed; i < data.size(); ++i) {
        std::uint64_t bytes = 0;
        for (std::size_t k = 1; k <= kNeed; ++k)
            bytes = bytes << 8 | data[i - k];
        std::uint32_t& head = heads[static_cast<std::size_t>(bytes * 0x9E3779B97F4A7C15ULL >> (64 - kHeadBits))];
        if (!open && head != 0) {
            const std::size_t place = head;
            std::uint32_t length = 0;
            while (length < kLongest && place > length && data[place - 1 - length] == data[i - 1 - length])
                ++length;
            if (length >= kNeed) {
                repeats.push_back({i, i, i - place, length});
                open = true;
            }
        }
        head = static_cast<std::uint32_t>(i);
        if (open) {
            Repeat& r = repeats.back();
            open = data[i] == data[i - r.back];
            r.end = open ? i + 1 : i;
        }
    }
    return repeats;
}

// ---- the small model

inline constexpr std::size_t kBits = 8;  // of a byte
using Row = std::array<std::int16_t, kBits>;  // a number for each bit

// What a context has seen of a bit is a state: how likely a 1 is, as the
// logarithm of the odds in kLevels steps of 1/32, and how often the bit came, up to kSeen - 1.
inline constexpr std::uint32_t kLevels = 512, kSeen = 16;
constexpr std::int16_t vote_of(std::uint32_t state)
{
    return static_cast<std::int16_t>((static_cast<std::int32_t>(state / kSeen) - static_cast<std::int32_t>(kLevels / 2)) * 8 + 4);
}
// The state after a 0 and after a 1, for every state: the first times move it most.
inline constexpr std::array<std::uint16_t, 2 * kLevels * kSeen> kNextState = [] {
    std::array<std::uint16_t, 2 * kLevels * kSeen> next{};
    std::array<std::int32_t, kLevels> chance{};
    for (std::uint32_t l = 0; l < kLevels; ++l)
        chance[l] = squash16(vote_of(l * kSeen));
    for (std::uint32_t seen = 0; seen < kSeen; ++seen) {
        const std::int32_t pace = seen + 1 < kSeen ? 655360 / static_cast<std::int32_t>(10 * seen + 16) : 65536 / 24;
        for (const std::uint32_t bit : {0u, 1u}) {
            std::uint32_t near = 0;
            for (std::uint32_t l = 0; l < kLevels; ++l) {
                const auto p = static_cast<std::int32_t>(chance[l] + ((std::int64_t{bit != 0 ? 65535 : 0} - chance[l]) * pace >> 16));
                while (near + 1 < kLevels && chance[near + 1] - p < p - chance[near])
                    ++near;
                next[(l * kSeen + seen) * 2 + bit] = static_cast<std::uint16_t>(near * kSeen + std::min(seen + 1, kSeen - 1));
            }
        }
    }
    return next;
}();
// Where the states of a byte's bits lie in the slots of its two halves: after the bits before them.
inline constexpr std::array<std::array<std::uint8_t, kBits>, 256> kNodes = [] {
    std::array<std::array<std::uint8_t, kBits>, 256> nodes{};
    for (std::uint32_t v = 0; v < 256; ++v)
        for (std::uint32_t b = 0; b < kBits; ++b)
            nodes[v][b] = static_cast<std::uint8_t>(1u << (b & 3) | (b < 4 ? v >> 4 : v & 15) >> (4 - (b & 3)));
    return nodes;
}();
constexpr bool bit_of(std::uint32_t byte, std::size_t b) { return (byte >> (7 - b) & 1) != 0; }

inline constexpr std::uint32_t kBit = 1024;  // the units of a cost in a bit
// The cost of what has a chance of p in 4096.
inline const std::array<std::uint16_t, 4097>& bit_costs()
{
    static const std::array<std::uint16_t, 4097> costs = [] {
        std::array<std::uint16_t, 4097> a{};
        for (std::uint32_t p = 1; p <= 4096; ++p)
            a[p] = static_cast<std::uint16_t>(((12u << 16) - sample_detail::log2_16(p)) * kBit >> 16);
        a[0] = a[1];
        return a;
    }();
    return costs;
}

// The states of one kind of context, in slots of half a byte: a new context takes the place of an old one.
class Slots {
public:
    explicit Slots(int bits) : shift_(64 - bits), slots_(std::size_t{1} << bits, kFresh) {}

    // The votes of the context `h` for the bits of `v`, which it learns.
    FLZ_ALWAYS_INLINE void look(std::uint64_t h, std::uint32_t v, Row& votes)
    {
        const std::array<std::uint8_t, kBits>& nodes = kNodes[v];
        std::array<std::uint16_t, kBits> states;
        Slot& high = at(h);
        for (std::size_t b = 0; b < 4; ++b)
            states[b] = pass(high[nodes[b]], bit_of(v, b));
        Slot& low = at((h + (v >> 4) + 1) * 0x9E3779B97F4A7C15ULL);
        for (std::size_t b = 4; b < kBits; ++b)
            states[b] = pass(low[nodes[b]], bit_of(v, b));
        for (std::size_t b = 0; b < kBits; ++b)
            votes[b] = vote_of(states[b]);
    }

private:
    using Slot = std::array<std::uint16_t, 16>;  // a part of the hash, then the states
    static constexpr Slot kFresh = [] {
        Slot s{};
        std::fill(s.begin() + 1, s.end(), static_cast<std::uint16_t>(kLevels / 2 * kSeen));
        return s;
    }();
    Slot& at(std::uint64_t h)
    {
        Slot& s = slots_[static_cast<std::size_t>(h >> shift_)];
        const auto check = static_cast<std::uint16_t>(h >> 16 | 1);
        if (s[0] != check) {
            s = kFresh;
            s[0] = check;
        }
        return s;
    }
    static std::uint16_t pass(std::uint16_t& state, bool bit)
    {
        const std::uint16_t before = state;
        state = kNextState[std::size_t{before} * 2 + (bit ? 1 : 0)];
        return before;
    }

    int shift_;
    std::vector<Slot> slots_;
};

inline constexpr std::size_t kGeneral = 3;  // contexts that all layouts share
inline constexpr std::size_t kOwn = 5;      // at most, of a layout
inline constexpr std::size_t kInputs = 2 + kGeneral + kOwn;
using Votes = std::array<Row, kInputs>;

// Weighs the votes for every bit; the weights are learned from the errors.
struct Mixer {
    std::array<Row, kInputs> weights;

    // What the byte `v` costs by the first `inputs` votes.
    FLZ_ALWAYS_INLINE std::uint32_t cost(const Votes& votes, std::size_t inputs, std::uint32_t v)
    {
        const std::array<std::int32_t, kBits> sum = weighed(votes, inputs);
        const std::array<std::uint16_t, 4097>& costs = bit_costs();
        std::uint32_t total = 0;
        Row error;
        for (std::size_t b = 0; b < kBits; ++b) {
            const std::int32_t p = squash16(sum[b] >> 13) >> 4, one = bit_of(v, b) ? 1 : 0;
            total += costs[static_cast<std::size_t>(one != 0 ? p : 4096 - p)];
            error[b] = static_cast<std::int16_t>((one * 4096 - p) * 5 / 2);
        }
        learn(votes, inputs, error);
        return total;
    }

private:
#if defined(__GNUC__)
    using Wide = std::int32_t __attribute__((vector_size(32)));
    using Short = std::int16_t __attribute__((vector_size(16)));
    static void widen(const Row& r, Wide& to)
    {
        Short x;
        std::memcpy(&x, r.data(), sizeof x);
        to = __builtin_convertvector(x, Wide);
    }
    std::array<std::int32_t, kBits> weighed(const Votes& votes, std::size_t inputs) const
    {
        Wide sum{};
        for (std::size_t i = 0; i < inputs; ++i) {
            Wide vote, weight;
            widen(votes[i], vote);
            widen(weights[i], weight);
            sum += vote * weight;
        }
        std::array<std::int32_t, kBits> out;
        std::memcpy(out.data(), &sum, sizeof sum);
        return out;
    }
    void learn(const Votes& votes, std::size_t inputs, const Row& error)
    {
        Wide e, vote;
        widen(error, e);
        for (std::size_t i = 0; i < inputs; ++i) {
            widen(votes[i], vote);
            Short w;
            std::memcpy(&w, weights[i].data(), sizeof w);
            w = w > kMost ? Short{} + kMost : w;
            w = w < -kMost ? Short{} - kMost : w;
            w += __builtin_convertvector((vote * e + (1 << 14)) >> 15, Short);
            std::memcpy(weights[i].data(), &w, sizeof w);
        }
    }
#else
    std::array<std::int32_t, kBits> weighed(const Votes& votes, std::size_t inputs) const
    {
        std::array<std::int32_t, kBits> sum{};
        for (std::size_t i = 0; i < inputs; ++i)
            for (std::size_t b = 0; b < kBits; ++b)
                sum[b] += std::int32_t{votes[i][b]} * weights[i][b];
        return sum;
    }
    void learn(const Votes& votes, std::size_t inputs, const Row& error)
    {
        for (std::size_t i = 0; i < inputs; ++i)
            for (std::size_t b = 0; b < kBits; ++b) {
                const std::int16_t w = std::clamp(weights[i][b], static_cast<std::int16_t>(-kMost), kMost);
                weights[i][b] = static_cast<std::int16_t>(w + ((votes[i][b] * error[b] + (1 << 14)) >> 15));
            }
    }
#endif
    static constexpr std::int16_t kMost = 32000;  // one step more still fits 16 bits
};

// A byte to be coded.
struct Place {
    const std::uint8_t* here = nullptr;  // the byte as it is coded, after those before it
    std::size_t at = 0;                  // where it is in the data
    bool low = false;                    // the low byte of a number of two
    bool apart = false;                  // outside of records, whose bytes are learned apart from those in them
    std::uint32_t guess = 0;             // what a repeat foretells
    std::size_t length = 0;              // of the repeat so far; 0 for none

    std::uint64_t before(std::size_t n) const { return *(here - n); }
    // Whether the byte is foretold, which costs next to nothing.
    bool told() const { return length >= Repeat::kLong && guess == *here; }
};

class SmallModel {
public:
    static constexpr std::size_t kLookBack = kMaxStretchRecord + 1;  // the bytes before a place that are read

    // For `bytes` bytes.
    explicit SmallModel(std::size_t bytes) : general_(kGeneral, Slots(bits_for(bytes)))
    {
        for (auto& t : trust_)
            t.fill(3500 << 4);
        votes_[0].fill(256);
    }

    // What a layout has learned.
    class Own {
    public:
        Own(const Layout& layout, std::size_t bytes) : length_(layout.length), slots_(layout.view.width == 2 ? 5 : 4, Slots(bits_for(bytes)))
        {
            Mixer even;
            for (Row& r : even.weights)
                r.fill(2458);
            mixers_.assign(kTrusts * (length_ == 0 ? kClasses : std::clamp<std::size_t>(length_, 8, kColumns)), even);
        }

    private:
        friend class SmallModel;
        std::uint32_t length_;
        std::vector<Slots> slots_;
        std::vector<Mixer> mixers_;  // by the trust in the repeat, and by the column or, when there is none, the class of the byte before
    };

    // Takes the votes for the byte at `p` that all layouts share ...
    void look(const Place& p)
    {
        const std::uint32_t v = *p.here;
        const std::uint64_t c1 = p.before(1), c2 = p.before(2), c3 = p.before(3);
        const std::uint64_t set = p.apart ? kGeneral : 0;
        general_[0].look(hash(set, c1), v, votes_[2]);
        general_[1].look(hash(set + 1, c1 | c2 << 8), v, votes_[3]);
        general_[2].look(hash(set + 2, c1 | c2 << 8 | c3 << 16), v, votes_[4]);
        // A repeat votes for the bits of its byte until one is wrong. Without
        // one, the low byte of a number of two is taken to go on from the last
        // that came after the same high one.
        Row& repeat = votes_[1];
        repeat.fill(0);
        trusted_ = p.length < 6 ? 0 : p.length < 8 ? 1 : p.length < 12 ? 2 : p.length < 16 ? 3 : p.length < 24 ? 4 : p.length < 32 ? 5 : p.length < 64 ? 6 : 7;
        const std::uint32_t guess = trusted_ != 0 ? p.guess : (last_low_[c1] + 1u) & 255;
        for (std::size_t b = 0; b < kBits && (trusted_ != 0 || p.low); ++b) {
            std::uint16_t& t = trust_[trusted_][b];
            const bool one = bit_of(guess, b), right = one == bit_of(v, b);
            const std::int32_t chance = t >> 4;
            const std::int16_t vote = kStretch12[static_cast<std::size_t>(chance)];
            repeat[b] = one ? vote : static_cast<std::int16_t>(-vote);
            t = static_cast<std::uint16_t>((chance + (((right ? 4095 : 0) - chance) >> 5)) << 4);
            if (!right)
                break;
        }
    }
    // ... and gives what the byte costs with a layout, in whose records it stands in `column`.
    std::uint32_t cost(Own& own, const Place& p, std::size_t column)
    {
        const std::uint32_t v = *p.here;
        const std::uint64_t c1 = p.before(1), c2 = p.before(2), c4 = p.before(4);
        std::array<std::uint64_t, kOwn> h{};
        if (own.length_ != 0) {
            const std::uint64_t up = p.before(own.length_), col = std::uint64_t{column} << 32;
            // The fifth is there for numbers of two bytes: the last low byte that came after the same high one.
            h = {col | up, col | up | c1 << 8, col | c1, col | ((up + c1 - p.before(own.length_ + 1)) & 255), p.low ? hash(last_low_[c1], c1 == p.before(3)) : col};
        } else {
            column = field_detail::class_of(c1);
            h = {c2, hash(word_, c1), p.before(8) | (p.at & 7) << 8, c4 | c1 << 8 | (p.at & 3) << 16};
        }
        const std::size_t count = own.slots_.size();
        for (std::size_t c = 0; c < count; ++c)
            own.slots_[c].look(hash(c, h[c]), v, votes_[2 + kGeneral + c]);
        return own.mixers_[std::min(column, kColumns - 1) * kTrusts + trusted_].cost(votes_, 2 + kGeneral + count, v);
    }
    // The byte at `p` has been coded, or left out as it is foretold anyway.
    void pass(const Place& p)
    {
        const std::uint32_t v = *p.here, letter = v | 32;
        if (p.low)
            last_low_[p.before(1)] = static_cast<std::uint8_t>(v);
        word_ = (v >= '0' && v <= '9') || (letter >= 'a' && letter <= 'z') || v >= 128 ? hash(word_, v) : 0;
    }

private:
    static constexpr std::size_t kTrusts = 8, kColumns = 64, kClasses = 8;
    static int bits_for(std::size_t bytes) { return std::clamp(static_cast<int>(std::bit_width(bytes)), 9, 13); }

    Votes votes_{};  // a constant one, that of the repeat, those that layouts share, those of a layout
    std::vector<Slots> general_;
    std::array<std::array<std::uint16_t, kBits>, kTrusts> trust_{};  // how often the guesses were right, by the length of the repeat
    std::size_t trusted_ = 0;
    std::array<std::uint8_t, 256> last_low_{};  // the last low byte after each high one
    std::uint64_t word_ = 0;                    // the letters and digits before, hashed
};

// ---- what the layouts cost, region by region

struct Region {
    std::size_t begin = 0, end = 0;  // both in the same kRegion bytes of the data
    std::size_t repeat = 0;          // the first repeat that ends behind `begin`
    std::uint32_t news = 0;          // bytes that no long repeat foretells
    struct Likely {
        std::uint32_t length = 0;
        std::vector<View> views;  // of its numbers, beside bytes alone
    };
    std::vector<Likely> likely;
    struct Trial {
        Layout layout;
        std::vector<std::uint32_t> costs;  // of the cells
        std::uint64_t total = 0;
    };
    std::vector<Trial> trials;  // the first one with no layout, then one for each of `likely`

    std::size_t cells() const { return cell_of(end - 1) - cell_of(begin) + 1; }
    void attempt(const Layout& l)
    {
        if (std::none_of(trials.begin(), trials.end(), [&](const Trial& t) { return t.layout == l; }))
            trials.push_back({l, std::vector<std::uint32_t>(cells()), 0});
    }
};

// Calls f(i) for the places of `r` that no long repeat foretells.
template <class F> void for_news(const Region& r, const std::vector<Repeat>& repeats, const F& f)
{
    std::size_t i = r.begin;
    for (std::size_t k = r.repeat; k < repeats.size() && repeats[k].begin < r.end; ++k) {
        const std::size_t sure = repeats[k].sure_from();
        if (sure >= repeats[k].end)
            continue;
        for (; i < std::min(sure, r.end); ++i)
            f(i);
        i = std::max(i, std::min(repeats[k].end, r.end));
    }
    for (; i < r.end; ++i)
        f(i);
}

// The sum of `weight` over the places from `from` to `size` that hold the same byte as `lag` places before.
inline std::uint32_t worth_of_same(const std::uint8_t* here, std::size_t lag, const std::uint8_t* weight, std::size_t from, std::size_t size)
{
    // Sums of 256 bytes fit 16 bits, which lets more of them be added at once.
    constexpr std::size_t kAtOnce = 256;
    const std::uint8_t* const before = here - lag;
    std::uint32_t all = 0;
    std::size_t i = from;
    for (; i + kAtOnce <= size; i += kAtOnce) {
        std::uint16_t sum = 0;
        for (std::size_t k = i; k < i + kAtOnce; ++k)
            sum = static_cast<std::uint16_t>(sum + (weight[k] & (here[k] == before[k] ? 255 : 0)));
        all += sum;
    }
    for (; i < size; ++i)
        all += here[i] == before[i] ? weight[i] : 0u;
    return all;
}

// The numbers that records of `length` bytes may consist of. Where the two
// halves of the numbers of some width do not come back equally often in the
// next record, there are numbers of that width. They mostly stand at multiples
// of it. But from the lowest byte of a number to its highest the bytes come
// back more and more often, and the next number starts anew: that may show
// another place, or pairs with the highest byte first.
inline std::vector<View> numbers_in(const Region& r, std::span<const std::uint8_t> data, const std::vector<Repeat>& repeats, std::uint32_t length)
{
    std::array<std::uint32_t, 8> same{}, all{};
    for_news(r, repeats, [&](std::size_t i) {
        ++all[i % 8];
        same[i % 8] += i >= length && data[i] == data[i - length];
    });
    std::array<std::int32_t, 8> share{};  // in 1000
    for (std::size_t c = 0; c < 8; ++c)
        share[c] = all[c] != 0 ? static_cast<std::int32_t>(same[c] * 1000 / all[c]) : 0;
    constexpr std::int32_t kLeast = 8 * 40;  // what is less may be chance
    for (std::uint32_t width = 8; width >= 2; width /= 2) {
        if (length % width != 0)
            continue;
        std::int32_t uneven = 0, most = 0, usual = 0;
        for (std::uint32_t c = 0; c < 8; ++c)
            uneven += std::abs(share[c] - share[(c + width / 2) % 8]);
        if (uneven < kLeast)
            continue;
        std::vector<View> views{{width, 0, false}};
        std::uint32_t place = 0;
        for (std::uint32_t first = 0; first < width; ++first) {
            std::int32_t rise = 0;
            for (std::uint32_t n = 0; n < 8; n += width)
                rise += share[(first + n + width - 1) % 8] - share[(first + n) % 8];
            if (first == 0)
                usual = rise;
            if (rise > most) {
                most = rise;
                place = first;
            }
        }
        if (most >= kLeast && most * 2 > usual * 3) {
            views.push_back({width, place, false});
            if (width == 2)
                views.push_back({width, 0, true});
        }
        return views;
    }
    return {};
}

// Finds the likely layouts of `r`: the lengths at which bytes come back more
// often than at those next to them. A byte counts by how rare it is.
inline void find_lengths(Region& r, std::span<const std::uint8_t> data, const std::vector<Repeat>& repeats)
{
    constexpr std::size_t kLags = kMaxStretchRecord + 1;
    constexpr std::uint32_t kFewest = 32;                // bytes that tell something
    constexpr std::size_t kLengths = 2;                  // to find, beside the usual ones
    constexpr std::int64_t kPart = 32, kUsualPart = 64;  // a peak is at least that part of all the weight; the same for a usual length
    std::array<std::uint32_t, 256> count{};
    for_news(r, repeats, [&](std::size_t i) { ++count[data[i]]; ++r.news; });
    if (r.news < kFewest)
        return;
    std::array<std::uint8_t, 256> rare{};  // in eighths of a bit
    for (std::size_t v = 0; v < 256; ++v)
        if (count[v] != 0)
            rare[v] = static_cast<std::uint8_t>((sample_detail::log2_16(r.news) - sample_detail::log2_16(count[v])) >> 13);
    std::vector<std::uint8_t> weight(r.end - r.begin);
    std::int64_t all = 0;
    for_news(r, repeats, [&](std::size_t i) { all += weight[i - r.begin] = rare[data[i]]; });
    std::array<std::uint32_t, kLags + 1> same{};
    for (std::size_t lag = 1; lag <= kLags; ++lag)
        same[lag] = worth_of_same(data.data() + r.begin, lag, weight.data(), lag > r.begin ? std::min(lag - r.begin, weight.size()) : 0, weight.size());
    const auto peak = [&](std::size_t lag) { return std::int64_t{same[lag]} - (std::int64_t{same[lag - 1]} + same[lag + 1]) / 2; };
    std::vector<std::uint32_t> lengths;
    while (lengths.size() < kLengths) {
        const auto fresh = [&](std::uint32_t lag) { return std::none_of(lengths.begin(), lengths.end(), [&](std::uint32_t l) { return lag % l == 0; }); };
        std::int64_t most = 0;
        for (std::uint32_t lag = 2; lag < kLags; ++lag)
            if (fresh(lag))
                most = std::max(most, peak(lag));
        if (most == 0 || most * kPart < all)
            break;
        // Records also come back at multiples of their length: the first peak nearly as high is the length.
        std::uint32_t lag = 2;
        while (!fresh(lag) || peak(lag) * 5 < most * 4)
            ++lag;
        lengths.push_back(lag);
    }
    for (const std::uint32_t l : {2u, 4u, 8u, 16u})
        if (std::find(lengths.begin(), lengths.end(), l) == lengths.end() && peak(l) * kUsualPart >= all)
            lengths.push_back(l);
    for (const std::uint32_t l : lengths)
        r.likely.push_back({l, numbers_in(r, data, repeats, l)});
}

// Leaves the regions only the lengths that most data may have, so that not too much is learned at once.
inline void keep_common_lengths(std::vector<Region>& regions)
{
    constexpr std::size_t kMost = 64;
    std::array<std::pair<std::uint64_t, std::uint32_t>, kMaxStretchRecord + 1> bytes;
    for (std::uint32_t l = 0; l < bytes.size(); ++l)
        bytes[l] = {0, l};
    for (const Region& r : regions)
        for (const Region::Likely& l : r.likely)
            bytes[l.length].first += r.news;
    std::sort(bytes.begin(), bytes.end(), std::greater<>());
    std::array<bool, kMaxStretchRecord + 1> kept{};
    for (std::size_t k = 0; k < kMost; ++k)
        kept[bytes[k].second] = true;
    for (Region& r : regions)
        std::erase_if(r.likely, [&](const Region::Likely& l) { return !kept[l.length]; });
}

// Of a whole region, every second kTried bytes are coded in a trial.
inline constexpr std::size_t kTried = 64;
inline bool left_out(const Region& r, std::size_t place) { return place / kTried % 2 != 0 && r.end - r.begin == kRegion; }

// Adds to the trials of `regions` in `view` what they cost: each layout learns from all regions that try it.
inline void run_trials(std::span<const std::uint8_t> data, const std::vector<Repeat>& repeats, const View& view, std::vector<Region>& regions)
{
    std::map<Layout, std::size_t> bytes;
    std::size_t all = 0;
    for (const Region& r : regions) {
        bool any = false;
        for (const Region::Trial& t : r.trials)
            if (t.layout.view == view) {
                bytes[t.layout] += r.news;
                any = true;
            }
        all += any ? r.news : 0;
    }
    std::map<Layout, SmallModel::Own> own;
    for (const auto& [layout, count] : bytes)
        own.emplace(layout, SmallModel::Own(layout, count));
    SmallModel model(all);
    const std::size_t width = view.turning().width, first = view.turning().first;
    std::vector<std::uint8_t> turned;
    std::vector<std::pair<SmallModel::Own*, Region::Trial*>> now;
    for (Region& r : regions) {
        now.clear();
        for (Region::Trial& t : r.trials)
            if (t.layout.view == view)
                now.emplace_back(&own.at(t.layout), &t);
        if (now.empty())
            continue;
        // The bytes of the region and those before it as they are coded; zeros before the first.
        const std::size_t from = r.begin > SmallModel::kLookBack ? (r.begin - SmallModel::kLookBack) / 8 * 8 : 0, stop = std::min(data.size(), r.end + 8);
        turned.assign(SmallModel::kLookBack, 0);
        turned.insert(turned.end(), data.begin() + static_cast<std::ptrdiff_t>(from), data.begin() + static_cast<std::ptrdiff_t>(stop));
        std::uint8_t* const plain = turned.data() + SmallModel::kLookBack;  // the byte at `from`
        for (std::size_t i = from + first; width > 1 && i + width <= stop; i += width)
            std::reverse(plain + (i - from), plain + (i - from) + width);
        std::size_t k = r.repeat, back = 0;
        Place p;
        for (std::size_t i = r.begin; i < r.end; ++i) {
            const std::size_t in = (i + width - first) % width, number = i - std::min(in, i);
            if (in == 0 || i == r.begin) {
                while (k < repeats.size() && repeats[k].end < number)
                    ++k;
                p.length = 0;
                if (k < repeats.size() && repeats[k].begin <= number && repeats[k].back >= width) {
                    back = repeats[k].back;
                    p.length = repeats[k].length + (number - repeats[k].begin);
                    // Repeats that are out of step with the numbers are turned in another way; the long ones are weighed later.
                    if (p.length < Repeat::kLong && back % width != 0)
                        p.length = 0;
                }
            }
            p.here = plain + (i - from);
            p.at = i;
            p.low = view.width == 2 && (i + view.first) % 2 == 1;
            if (p.length != 0)
                p.guess = data[(width > 1 && number + width <= stop ? number + width - 1 - in : i) - back];
            if (!left_out(r, i) && !p.told()) {
                model.look(p);
                for (const auto& [o, trial] : now) {
                    const std::uint32_t cost = model.cost(*o, p, trial->layout.length != 0 ? i % trial->layout.length : 0);
                    trial->costs[cell_of(i) - cell_of(r.begin)] += cost;
                    trial->total += cost;
                }
            }
            model.pass(p);
            if (p.guess != *p.here)
                p.length = 0;
        }
    }
}

// What was left out of the trials of `r` costs, byte for byte, as much as what lies on both sides of it.
inline void fill_gaps(Region& r, const std::vector<Repeat>& repeats)
{
    constexpr std::size_t kCells = kTried / kCell;
    if (!left_out(r, r.begin + kTried))
        return;
    std::vector<std::uint32_t> news(r.cells());
    for_news(r, repeats, [&](std::size_t i) { ++news[(i - r.begin) / kCell]; });
    const auto sum = [&](const std::vector<std::uint32_t>& of, std::size_t from) {
        const auto first = of.begin() + static_cast<std::ptrdiff_t>(std::min(from, of.size()));
        return std::accumulate(first, from < of.size() ? first + kCells : first, std::uint64_t{0});
    };
    for (Region::Trial& t : r.trials)
        for (std::size_t gap = kCells; gap < r.cells(); gap += 2 * kCells) {
            const std::uint64_t bytes = sum(news, gap - kCells) + sum(news, gap + kCells), bits = sum(t.costs, gap - kCells) + sum(t.costs, gap + kCells);
            for (std::size_t c = gap; c < gap + kCells; ++c)
                t.costs[c] = bytes != 0 ? static_cast<std::uint32_t>(bits * news[c] / bytes) : 0;
        }
}

// Codes the regions with their likely layouts: first each length with bytes
// alone; those that come near the best one then with their numbers.
inline void try_layouts(std::span<const std::uint8_t> data, const std::vector<Repeat>& repeats, std::vector<Region>& regions, std::size_t threads)
{
    constexpr std::uint64_t kNear = 16;  // at most that part dearer than the best
    for (Region& r : regions)
        if (!r.likely.empty()) {
            r.attempt({});
            for (const Region::Likely& l : r.likely)
                r.attempt({l.length, {}});
        }
    run_trials(data, repeats, {}, regions);
    std::vector<View> views;
    for (Region& r : regions) {
        if (r.trials.empty())
            continue;
        std::uint64_t least = r.trials[0].total;
        for (const Region::Trial& t : r.trials)
            least = std::min(least, t.total);
        for (std::size_t k = 0; k < r.likely.size(); ++k)
            if (r.trials[k + 1].total <= least + least / kNear)
                for (const View& v : r.likely[k].views) {
                    views.push_back(v);
                    r.attempt({r.likely[k].length, v});
                }
    }
    std::sort(views.begin(), views.end());
    views.erase(std::unique(views.begin(), views.end()), views.end());
    side_by_side(views.size(), threads, [&](std::size_t k) { run_trials(data, repeats, views[k], regions); });
    for (Region& r : regions)
        fill_gaps(r, repeats);
}

// ---- whole divisions

// Data from `begin` on, up to the next part, that is coded in `layout`, or that is not looked at.
struct Part {
    std::size_t begin = 0;
    Layout layout;
    bool left_out = false;
};

// What every part and every layout costs beside what the small model sees of
// it: the model that codes the data has more to learn.
inline constexpr std::uint64_t kPartPrice = 160 * kBit;
inline constexpr std::uint64_t kLayoutPrice = 1600 * kBit;  // at most, ...
inline constexpr std::uint64_t kLayoutShare = 12;           // ... and at most that part of what is coded with it
constexpr std::uint64_t layout_price(std::uint64_t taken) { return std::min(taken / kLayoutShare, kLayoutPrice); }

// What `data` costs when it is coded in `parts`, each layout learning from its
// own parts only. `costs` gets what each cell takes, whose places are `cells`.
inline std::uint64_t cost_of_parts(std::span<const std::uint8_t> data, const std::vector<Part>& parts, const std::vector<std::size_t>& cells,
                                   std::vector<std::uint32_t>& costs)
{
    std::vector<std::uint8_t> turned(SmallModel::kLookBack + data.size());
    std::uint8_t* const plain = turned.data() + SmallModel::kLookBack;
    std::copy(data.begin(), data.end(), plain);
    const auto end_of = [&](std::size_t k) { return k + 1 < parts.size() ? parts[k + 1].begin : data.size(); };
    std::map<Layout, std::size_t> bytes;
    std::size_t all = 0;
    for (std::size_t k = 0; k < parts.size(); ++k) {
        const Part& x = parts[k];
        const std::size_t end = end_of(k), width = x.layout.view.turning().width;
        if (x.left_out)
            continue;
        bytes[x.layout.anywhere()] += end - x.begin;
        all += end - x.begin;
        for (std::size_t i = x.begin; width > 1 && i + width <= end; i += width)
            std::reverse(plain + i, plain + i + width);
    }
    std::map<Layout, SmallModel::Own> own;
    for (const auto& [layout, count] : bytes)
        own.emplace(layout, SmallModel::Own(layout, count));
    const std::vector<Repeat> repeats = find_repeats({plain, data.size()});
    SmallModel model(all);
    costs.assign(cells.size(), 0);
    std::map<Layout, std::uint64_t> taken;
    std::size_t repeat = 0, cell = 0;
    for (std::size_t k = 0; k < parts.size(); ++k) {
        const Part& x = parts[k];
        if (x.left_out)
            continue;
        const std::size_t end = end_of(k), length = x.layout.length;
        SmallModel::Own& o = own.at(x.layout.anywhere());
        std::uint64_t& sum = taken[x.layout.anywhere()];
        Place p;
        for (std::size_t i = x.begin; i < end; ++i) {
            while (repeat < repeats.size() && repeats[repeat].end < i)
                ++repeat;
            p.here = plain + i;
            p.at = i;
            p.low = x.layout.view.width == 2 && (i - x.begin) % 2 == 1;
            p.apart = length == 0;
            p.length = 0;
            if (repeat < repeats.size() && repeats[repeat].begin <= i) {
                p.length = repeats[repeat].length + (i - repeats[repeat].begin);
                p.guess = plain[i - repeats[repeat].back];
            }
            if (!p.told()) {
                model.look(p);
                const std::uint32_t cost = model.cost(o, p, length != 0 ? (i - x.begin) % length : 0);
                while (cell + 1 < cells.size() && cells[cell + 1] <= i)
                    ++cell;
                costs[cell] += cost;
                sum += cost;
            }
            model.pass(p);
        }
    }
    std::uint64_t total = parts.size() * kPartPrice;
    for (const auto& [layout, bits] : taken)
        total += bits + layout_price(bits);
    return total;
}

// Finds divisions, first from the costs of the trials, then from those of whole divisions.
class Planner {
public:
    using Way = std::vector<std::uint8_t>;  // the layout of each cell
    // A division with what it was found to cost, in all and cell by cell.
    struct Checked {
        Way way;
        std::vector<TableStretch> stretches;
        std::uint64_t total = 0;
        std::vector<std::uint32_t> costs;
    };

    // `after` gives, for every fixed part, the first region behind it.
    Planner(const std::vector<Region>& regions, const std::vector<Repeat>& repeats, const std::vector<FixedStretch>& fixed, const std::vector<std::size_t>& after)
        : fixed_(fixed)
    {
        choose_layouts(regions);
        std::size_t next = 0;
        for (std::size_t r = 0; r <= regions.size(); ++r) {
            for (; next < fixed.size() && after[next] == r; ++next)
                add_fixed(next);
            if (r < regions.size())
                add_region(regions[r], repeats);
        }
        worth_.resize(cells_.size());
    }

    // The places of the cells.
    std::vector<std::size_t> places() const
    {
        std::vector<std::size_t> places(cells_.size());
        for (std::size_t c = 0; c < cells_.size(); ++c)
            places[c] = cells_[c].begin;
        return places;
    }

    // Divisions that may be the cheapest: no layout at all, one for
    // everything, for each width of the numbers the best, the cheapest way
    // through the costs, and one that takes fewer layouts.
    std::vector<Way> first_ways()
    {
        constexpr std::uint64_t kNear = 4;   // one for everything may be that part dearer than the cheapest way: it learns more
        constexpr std::uint64_t kFewer = 8;  // where fewer are taken, each saves at least that part of what is coded with it
        std::vector<Way> ways{everywhere(0)};
        std::vector<std::pair<std::uint64_t, std::uint8_t>> alone;
        for (std::size_t k = 1; k < layouts_.size(); ++k)
            if (tried_[k])
                alone.emplace_back(weigh(everywhere(k)), static_cast<std::uint8_t>(k));
        std::sort(alone.begin(), alone.end());
        Way best = find_best();
        const std::uint64_t least = weigh(best);
        std::array<bool, 9> had{};
        for (const auto& [cost, k] : alone)
            if (bool& h = had[layouts_[k].view.width]; !h && cost <= least + least / kNear) {
                h = true;
                ways.push_back(everywhere(k));
            }
        for (const std::uint64_t share : {std::uint64_t{0}, kFewer}) {
            drop_layouts(best, share);
            if (std::find(ways.begin(), ways.end(), best) == ways.end())
                ways.push_back(best);
        }
        return ways;
    }

    // The cheapest way that follows one of `ways` or another, when every cell
    // costs what it did in the way that is followed there. Layouts with a bit
    // in `dropped` are taken only where there is nothing else.
    Way cross(const std::vector<Checked>& ways, std::uint32_t dropped)
    {
        Way way(cells_.size());
        const auto find = [&](const Way* before) {
            const std::vector<std::uint8_t> followed = follow(ways, dropped, before);
            for (std::size_t c = 0; c < cells_.size(); ++c)
                way[c] = ways[followed[c]].way[c];
            weigh(way);
            std::uint64_t total = 0;
            for (std::size_t c = 0; c < cells_.size(); ++c)
                total += cost_beside(ways[followed[c]], c) + (astray(c, way[c], way) ? lost(c) : 0) + (c != 0 && way[c] != way[c - 1] ? kSwitch * kFine : 0);
            return std::pair{way, total};
        };
        // From no way at all, where every repeat is taken to be seen, and from the best one so far, where most are.
        const Way& best = std::min_element(ways.begin(), ways.end(), [](const Checked& a, const Checked& b) { return a.total < b.total; })->way;
        auto one = best_of_rounds(find, nullptr);
        weigh(best);
        auto other = best_of_rounds(find, &best);
        return std::move(other.second < one.second ? other.first : one.first);
    }

    // Of the layouts of the last of `ways`, those that save less than their
    // price beside what the other ways have in their places, a bit for each:
    // the worse half of them, as the data of one may go to another.
    std::uint32_t needless(const std::vector<Checked>& ways) const
    {
        constexpr std::uint64_t kLeast = 800 * kBit;  // what any layout has to save beside its price
        const Checked& last = ways.back();
        const std::size_t count = layouts_.size();
        std::vector<std::uint64_t> taken(count), saved(count), sum(ways.size());
        std::uint32_t used = 0;
        for (std::size_t c = 0; c < cells_.size();) {
            const std::uint8_t k = last.way[c];
            used |= std::uint32_t{1} << k;
            std::fill(sum.begin(), sum.end(), 0);
            std::uint64_t cost = kPartPrice;
            for (; c < cells_.size() && last.way[c] == k; ++c) {
                cost += last.costs[c];
                for (std::size_t q = 0; q < ways.size(); ++q)
                    sum[q] += ways[q].way[c] == k ? kAvoid : ways[q].costs[c];
            }
            taken[k] += cost;
            const std::uint64_t other = *std::min_element(sum.begin(), sum.end());
            saved[k] += other >= kAvoid ? 0 : std::max(other, cost) - cost;
        }
        const auto most = static_cast<std::size_t>(std::max_element(taken.begin(), taken.end()) - taken.begin());
        std::vector<std::pair<std::int64_t, std::size_t>> order;
        for (std::size_t k = 0; k < count; ++k)
            if (const std::uint64_t price = layout_price(taken[k]) + kLeast; (used >> k & 1) != 0 && k != most && saved[k] < price)
                order.emplace_back(static_cast<std::int64_t>(saved[k]) - static_cast<std::int64_t>(price), k);
        std::sort(order.begin(), order.end());
        std::uint32_t worst = 0;
        for (std::size_t k = 0; k < (order.size() + 1) / 2; ++k)
            worst |= std::uint32_t{1} << order[k].second;
        return worst;
    }

    // The stretches of data of `size` bytes that `way` stands for.
    std::vector<TableStretch> stretches(const Way& way, std::size_t size) const
    {
        std::vector<TableStretch> out;
        for (std::size_t c = 0; c < cells_.size();) {
            const std::size_t begin = cells_[c].begin;
            if (stands_alone(cells_[c])) {
                out.push_back(fixed_layout(cells_[c]));
                ++c;
                continue;
            }
            const bool after_alone = c == 0 || stands_alone(cells_[c - 1]);
            const std::uint8_t k = way[c];
            const Layout& l = layouts_[k];
            while (c < cells_.size() && !stands_alone(cells_[c]) && way[c] == k)
                ++c;
            // The first bytes, where they are the end of a number, go with the stretch before.
            const std::size_t end = c < cells_.size() ? cells_[c].begin : size, late = (l.view.width + l.view.first - begin % l.view.width) % l.view.width;
            if (late != 0 && after_alone)
                out.push_back({begin, 0, NumberKind::kBytes});
            if (begin + late < end)
                out.push_back({begin + late, l.length, kind_of(l.view)});
        }
        return out;
    }

private:
    static constexpr std::size_t kMostLayouts = 16;
    static constexpr std::uint32_t kSwitch = 160;  // bits that a change of the layout takes, to state it and to learn
    static constexpr std::uint64_t kAvoid = std::uint64_t{1} << 40;  // more than any stretch costs, and little enough to add up
    static constexpr std::uint32_t kFine = 32;     // costs are counted in parts of a bit here, this many
    static constexpr std::uint16_t kForbidden = 65535;
    static constexpr std::uint32_t kNever = std::uint32_t{1} << 28;

    struct Cell {
        std::size_t begin = 0;
        std::int32_t fixed = -1;   // the fixed part that it stands for
        std::uint32_t told = 0;    // bytes that a long repeat foretells, most of which come ...
        std::uint32_t source = 0;  // ... from this cell ...
        std::uint32_t turn = 0;    // ... and lie so far behind it, modulo 8
    };

    const TableStretch& fixed_layout(const Cell& c) const { return fixed_[static_cast<std::size_t>(c.fixed)].layout; }
    // Tables of pairs may go on in the cells beside them; what else is fixed is a stretch of its own.
    static bool may_go_on(const TableStretch& s) { return in_pairs(s.numbers) && s.length == 2; }
    bool stands_alone(const Cell& c) const { return c.fixed >= 0 && !may_go_on(fixed_layout(c)); }
    std::size_t index_of(const Layout& l) const { return static_cast<std::size_t>(std::find(layouts_.begin(), layouts_.end(), l) - layouts_.begin()); }
    std::size_t view_index(const View& v) const { return static_cast<std::size_t>(std::find(views_.begin(), views_.end(), v) - views_.begin()); }

    // One layout for all that is not fixed.
    Way everywhere(std::size_t layout) const
    {
        Way way(cells_.size(), static_cast<std::uint8_t>(layout));
        for (std::size_t c = 0; c < cells_.size(); ++c)
            if (cells_[c].fixed >= 0)
                way[c] = static_cast<std::uint8_t>(stands_alone(cells_[c]) ? 0 : index_of(layout_of(fixed_layout(cells_[c]))));
        return way;
    }

    // Takes those of the fixed parts, and the layouts that save most in the regions.
    void choose_layouts(const std::vector<Region>& regions)
    {
        layouts_ = {{}};
        for (const FixedStretch& f : fixed_)
            if (may_go_on(f.layout) && index_of(layout_of(f.layout)) == layouts_.size())
                layouts_.push_back(layout_of(f.layout));
        std::map<Layout, std::uint64_t> saved;
        for (const Region& r : regions)
            for (const Region::Trial& t : r.trials)
                saved[t.layout] += r.trials[0].total - std::min(r.trials[0].total, t.total);
        std::vector<std::pair<std::uint64_t, Layout>> order;
        for (const auto& [layout, bits] : saved)
            if (index_of(layout) == layouts_.size())
                order.emplace_back(bits, layout);
        std::sort(order.begin(), order.end(), std::greater<>());
        for (std::size_t k = 0; k < order.size() && layouts_.size() < kMostLayouts; ++k)
            layouts_.push_back(order[k].second);
        for (const Layout& l : layouts_) {
            if (view_index(l.view.turning()) == views_.size())
                views_.push_back(l.view.turning());
            view_of_.push_back(static_cast<std::uint8_t>(view_index(l.view.turning())));
            tried_.push_back(saved.count(l) != 0);
        }
        for (const View& v : views_)
            for (std::uint32_t turn = 0; turn < 8; ++turn) {
                after_.push_back(static_cast<std::uint8_t>(view_index({v.width, (v.first + turn) % v.width, false})));
                before_.push_back(static_cast<std::uint8_t>(view_index({v.width, (v.first + 8 - turn) % v.width, false})));
            }
    }

    void add_fixed(std::size_t index)
    {
        const TableStretch& s = fixed_[index].layout;
        Cell c;
        c.begin = static_cast<std::size_t>(s.begin);
        c.fixed = static_cast<std::int32_t>(index);
        cells_.push_back(c);
        const std::size_t own = may_go_on(s) ? index_of(layout_of(s)) : 0;
        for (std::size_t k = 0; k < layouts_.size(); ++k)
            costs_.push_back(k == own || stands_alone(c) ? 0 : std::uint16_t{kForbidden});
    }

    void add_region(const Region& r, const std::vector<Repeat>& repeats)
    {
        const std::size_t first = cells_.size(), count = layouts_.size(), start = costs_.size();
        costs_.resize(start + r.cells() * count);
        for (std::size_t p = 0; p < r.cells(); ++p) {
            Cell c;
            c.begin = p == 0 ? r.begin : (cell_of(r.begin) + p) * kCell;
            cells_.push_back(c);
            // A layout that was not tried here is a little worse than none.
            const std::uint32_t none = r.trials.empty() ? 0 : r.trials[0].costs[p] * kFine / kBit;
            std::fill_n(costs_.begin() + static_cast<std::ptrdiff_t>(start + p * count), count, static_cast<std::uint16_t>(none + none / 32 + 2 * kFine));
            costs_[start + p * count] = static_cast<std::uint16_t>(none);
        }
        for (const Region::Trial& t : r.trials)
            if (const std::size_t k = index_of(t.layout); k < count)
                for (std::size_t p = 0; p < r.cells(); ++p)
                    costs_[start + p * count + k] = static_cast<std::uint16_t>(t.costs[p] * kFine / kBit);
        for (std::size_t k = r.repeat; k < repeats.size() && repeats[k].begin < r.end; ++k) {
            const Repeat& p = repeats[k];
            // What repeats a few bytes over and over is learned at once in any layout.
            constexpr std::size_t kNearest = 64;
            if (p.back < kNearest)
                continue;
            const std::size_t stop = std::min(p.end, r.end);
            for (std::size_t i = std::max(r.begin, p.sure_from()); i < stop;) {
                const std::size_t end = std::min(stop, (cell_of(i) + 1) * kCell);
                Cell& c = cells_[first + cell_of(i) - cell_of(r.begin)];
                if (end - i > c.told) {
                    c.told = static_cast<std::uint32_t>(end - i);
                    c.turn = static_cast<std::uint32_t>(p.back % 8);
                    const auto behind = std::upper_bound(cells_.begin(), cells_.end(), i - p.back, [](std::size_t x, const Cell& y) { return x < y.begin; });
                    c.source = static_cast<std::uint32_t>(behind - cells_.begin() - 1);
                }
                i = end;
            }
        }
    }

    // The view that sees the repeat in `c` when its source has the layout `k`, and the one of the source when the cell has it.
    std::size_t view_after(const Cell& c, std::size_t k) const { return after_[view_of_[k] * std::size_t{8} + c.turn]; }
    std::size_t view_before(const Cell& c, std::size_t k) const { return before_[view_of_[k] * std::size_t{8} + c.turn]; }
    // Whether a repeat in the cell `c` is not seen, as the cell has the layout `k` and its source that of `way` ...
    bool astray(std::size_t c, std::size_t k, const Way& way) const { return cells_[c].told != 0 && view_after(cells_[c], way[cells_[c].source]) != view_of_[k]; }
    // ... and what the cell costs beside its own bytes then.
    std::uint32_t lost(std::size_t c) const
    {
        const Cell& x = cells_[c];
        return x.told != 0 ? static_cast<std::uint32_t>(std::uint64_t{worth_[x.source]} * x.told * 7 / (8 * kCell)) : 0;
    }
    // What the cell `c` costs in `checked`, but for what is lost there.
    std::uint32_t cost_beside(const Checked& checked, std::size_t c) const
    {
        const std::uint32_t cost = checked.costs[c] / (kBit / kFine);
        return cost - (astray(c, checked.way[c], checked.way) ? std::min(cost, lost(c)) : 0);
    }
    // For each cell and view, what the cells that repeat it lose when they have the layouts of `way`.
    std::vector<std::uint32_t> lost_by_copies(const Way& way) const
    {
        const std::size_t views = views_.size();
        std::vector<std::uint32_t> copies(cells_.size() * views);
        for (std::size_t c = 0; c < cells_.size(); ++c)
            if (cells_[c].told != 0) {
                const std::size_t good = view_before(cells_[c], way[c]);
                const std::uint32_t loss = lost(c);
                for (std::size_t v = 0; v < views; ++v)
                    if (std::uint32_t& all = copies[cells_[c].source * views + v]; v != good)
                        all = std::min(all + loss, kNever);
            }
        return copies;
    }

    // What all cells cost with `way`; keeps what each would cost if no repeat foretold it.
    std::uint64_t weigh(const Way& way)
    {
        std::uint64_t total = 0;
        for (std::size_t c = 0; c < cells_.size(); ++c) {
            const Cell& x = cells_[c];
            const std::uint32_t cost = costs_[c * layouts_.size() + way[c]];
            worth_[c] = x.fixed >= 0 ? 0 : cost + (x.told != 0 ? static_cast<std::uint32_t>(std::uint64_t{worth_[x.source]} * x.told / kCell) : 0);
            total += cost + (c != 0 && way[c] != way[c - 1] ? kSwitch * kFine : 0);
            total += astray(c, way[c], way) ? lost(c) : 0;
        }
        return total;
    }

    // The cheapest way through the cells, when the cells that others repeat,
    // and those that repeat them, have the layouts of the way `before`, if any.
    Way find_way(const Way* before) const
    {
        const std::size_t count = layouts_.size(), views = views_.size();
        const std::vector<std::uint32_t> copies = before != nullptr ? lost_by_copies(*before) : std::vector<std::uint32_t>{};
        std::array<std::uint32_t, kMostLayouts> best{}, cost{};  // `best` is what the way to here takes, above the least
        for (std::size_t k = 0; k < count; ++k)
            best[k] = dropped(k) ? kNever : 0;
        std::vector<std::uint32_t> changed(cells_.size());  // a bit for each layout
        std::vector<std::uint8_t> cheapest(cells_.size());
        for (std::size_t c = 0; c < cells_.size(); ++c) {
            for (std::size_t k = 0; k < count; ++k)
                cost[k] = costs_[c * count + k];
            if (before != nullptr) {
                const std::uint32_t* const beside = copies.data() + c * views;
                for (std::size_t k = 0; k < count; ++k)
                    cost[k] += beside[view_of_[k]];
                if (const std::uint32_t loss = lost(c); loss != 0)
                    for (std::size_t k = 0; k < count; ++k)
                        cost[k] += astray(c, k, *before) ? loss : 0;
            }
            const auto low = static_cast<std::size_t>(std::min_element(best.begin(), best.begin() + static_cast<std::ptrdiff_t>(count)) - best.begin());
            const std::uint32_t least = best[low], change = c == 0 ? kNever : kSwitch * kFine;
            cheapest[c] = static_cast<std::uint8_t>(low);
            for (std::size_t k = 0; k < count; ++k) {
                const std::uint32_t stay = best[k] - least;
                changed[c] |= (change < stay ? 1u : 0u) << k;
                best[k] = dropped(k) ? kNever * 4 : std::min(stay, change) + cost[k];
            }
        }
        Way way(cells_.size());
        auto k = static_cast<std::size_t>(std::min_element(best.begin(), best.begin() + static_cast<std::ptrdiff_t>(count)) - best.begin());
        for (std::size_t c = cells_.size(); c-- > 0;) {
            way[c] = static_cast<std::uint8_t>(k);
            if ((changed[c] >> k & 1) != 0)
                k = cheapest[c];
        }
        return way;
    }
    // Which of `ways` the cheapest way through the cells follows, cell by cell, with `before` as for find_way().
    std::vector<std::uint8_t> follow(const std::vector<Checked>& ways, std::uint32_t dropped, const Way* before) const
    {
        constexpr std::uint64_t kCross = 40 * kFine;  // what another way has learned is not known in this one
        const std::size_t count = ways.size(), views = views_.size();
        const std::vector<std::uint32_t> copies = before != nullptr ? lost_by_copies(*before) : std::vector<std::uint32_t>{};
        std::vector<std::uint64_t> best(count), next(count);
        std::vector<std::uint8_t> from(count * cells_.size());
        for (std::size_t c = 0; c < cells_.size(); ++c) {
            const std::uint64_t cheapest = *std::min_element(best.begin(), best.end());
            for (std::size_t k = 0; k < count; ++k) {
                const std::uint8_t layout = ways[k].way[c];
                std::uint64_t least = ~std::uint64_t{0};
                from[c * count + k] = static_cast<std::uint8_t>(k);
                if (c == 0 || (ways[k].way[c - 1] == layout && best[k] <= cheapest + kCross))
                    least = best[k];  // no other way leads here for less
                for (std::size_t q = 0; q < count && least > cheapest + kCross; ++q) {
                    const std::uint64_t cost = best[q] + (c != 0 && ways[q].way[c - 1] != layout ? kSwitch * kFine : 0) + (q != k ? kCross : 0);
                    if (cost < least) {
                        least = cost;
                        from[c * count + k] = static_cast<std::uint8_t>(q);
                    }
                }
                next[k] = least + ((dropped >> layout & 1) != 0 && cells_[c].fixed < 0 ? kAvoid : 0);
                if (before != nullptr)
                    next[k] += cost_beside(ways[k], c) + copies[c * views + view_of_[layout]] + (astray(c, layout, *before) ? lost(c) : 0);
                else
                    next[k] += ways[k].costs[c] / (kBit / kFine);
            }
            best.swap(next);
        }
        std::vector<std::uint8_t> followed(cells_.size());
        auto k = static_cast<std::size_t>(std::min_element(best.begin(), best.end()) - best.begin());
        for (std::size_t c = cells_.size(); c-- > 0;) {
            followed[c] = static_cast<std::uint8_t>(k);
            k = from[c * count + k];
        }
        return followed;
    }

    // The best of some rounds of `find`, which gives a way and what it costs,
    // starting from the way of the round before, the first time from `before`.
    template <class F> static std::pair<Way, std::uint64_t> best_of_rounds(const F& find, const Way* before)
    {
        constexpr int kRounds = 4;
        std::pair<Way, std::uint64_t> now = find(before), best = now;
        for (int round = 1; round < kRounds; ++round) {
            now = find(&now.first);
            if (now.second >= best.second)
                break;
            best = now;
        }
        return best;
    }
    Way find_best()
    {
        return best_of_rounds([&](const Way* before) {
            Way way = find_way(before);
            const std::uint64_t cost = weigh(way);
            return std::pair{std::move(way), cost};
        }, nullptr).first;
    }

    // Leaves out of `way`, one by one, the layouts that save too little beside
    // the others for what it takes to learn them: less than kLearn bits and,
    // when `share` is not 0, that part of what is coded with them.
    void drop_layouts(Way& way, std::uint64_t share)
    {
        constexpr std::uint64_t kLearn = 1600;
        const std::size_t count = layouts_.size();
        for (;;) {
            std::vector<std::uint64_t> taken(count), saved(count);
            std::vector<bool> used(count);
            for (const std::uint8_t k : way)
                used[k] = true;
            for (std::size_t c = 0; c < cells_.size();) {
                const std::size_t k = way[c];
                std::array<std::uint64_t, kMostLayouts> sum{};
                for (; c < cells_.size() && way[c] == k; ++c)
                    for (std::size_t j = 0; j < count; ++j) {
                        const std::uint16_t cost = costs_[c * count + j];
                        sum[j] += cost == kForbidden ? kNever : cost;
                    }
                std::uint64_t other = ~std::uint64_t{0};
                for (std::size_t j = 0; j < count; ++j)
                    if (j != k && used[j])
                        other = std::min(other, sum[j]);
                taken[k] += sum[k];
                saved[k] += std::max(other, sum[k]) - sum[k];
            }
            const auto most = static_cast<std::size_t>(std::max_element(taken.begin(), taken.end()) - taken.begin());
            std::size_t worst = count;
            for (std::size_t k = 0; k < count; ++k) {
                if (!used[k] || k == most)
                    continue;
                saved[k] -= share != 0 ? std::min(saved[k], taken[k] / share) : 0;
                if (worst == count || saved[k] < saved[worst])
                    worst = k;
            }
            if (worst == count || saved[worst] >= kLearn * kFine)
                return;
            dropped_ |= std::uint32_t{1} << worst;
            weigh(way);
            way = find_way(&way);
        }
    }
    bool dropped(std::size_t layout) const { return (dropped_ >> layout & 1) != 0; }

    const std::vector<FixedStretch>& fixed_;
    std::vector<Layout> layouts_;  // the first is none
    std::vector<bool> tried_;      // not only in fixed parts
    std::vector<View> views_;      // as far as they turn bytes
    std::vector<std::uint8_t> view_of_, after_, before_;
    std::vector<Cell> cells_;
    std::vector<std::uint16_t> costs_;  // of each cell, by layouts
    std::vector<std::uint32_t> worth_;
    std::uint32_t dropped_ = 0;  // layouts, a bit for each
};

// The parts that `stretches` of data of `size` bytes consist of, without the fixed ones.
inline std::vector<Part> parts_of(const std::vector<TableStretch>& stretches, const std::vector<FixedStretch>& fixed, std::size_t size)
{
    std::vector<Part> parts;
    std::size_t next = 0;
    for (std::size_t s = 0; s < stretches.size(); ++s) {
        std::size_t begin = static_cast<std::size_t>(stretches[s].begin);
        const std::size_t end = s + 1 < stretches.size() ? static_cast<std::size_t>(stretches[s + 1].begin) : size;
        const Layout l = layout_of(stretches[s]);
        for (; next < fixed.size() && fixed[next].layout.begin < end; ++next) {
            if (begin < fixed[next].layout.begin)
                parts.push_back({begin, l, false});
            parts.push_back({static_cast<std::size_t>(fixed[next].layout.begin), l, true});
            begin = static_cast<std::size_t>(fixed[next].end);
        }
        if (begin < end)
            parts.push_back({begin, l, false});
    }
    return parts;
}

// The stretches of `data`, which is not empty and at most a few times kPiece long.
inline std::vector<TableStretch> divide(std::span<const std::uint8_t> data, const std::vector<FixedStretch>& fixed, std::size_t threads)
{
    constexpr int kRounds = 3;  // of new divisions
    const std::vector<Repeat> repeats = find_repeats(data);
    std::vector<Region> regions;
    std::vector<std::size_t> after;  // the first region behind each fixed part
    std::size_t at = 0, repeat = 0;
    const auto add_regions = [&](std::size_t end) {
        while (at < end) {
            while (repeat < repeats.size() && repeats[repeat].end <= at)
                ++repeat;
            Region r;
            r.begin = at;
            r.end = at = std::min(end, (at / kRegion + 1) * kRegion);
            r.repeat = repeat;
            regions.push_back(std::move(r));
        }
    };
    for (const FixedStretch& f : fixed) {
        add_regions(static_cast<std::size_t>(f.layout.begin));
        after.push_back(regions.size());
        at = static_cast<std::size_t>(f.end);
    }
    add_regions(data.size());
    side_by_side(regions.size(), threads, [&](std::size_t r) { find_lengths(regions[r], data, repeats); });
    keep_common_lengths(regions);
    try_layouts(data, repeats, regions, threads);

    Planner planner(regions, repeats, fixed, after);
    const std::vector<std::size_t> places = planner.places();
    std::vector<Planner::Checked> found;
    const auto check = [&](std::vector<Planner::Way> ways) {
        const std::size_t old = found.size();
        for (Planner::Way& way : ways)
            found.push_back({std::move(way), {}, 0, {}});
        side_by_side(ways.size(), threads, [&](std::size_t k) {
            Planner::Checked& f = found[old + k];
            f.stretches = planner.stretches(f.way, data.size());
            f.total = cost_of_parts(data, parts_of(f.stretches, fixed, data.size()), places, f.costs);
        });
    };
    check(planner.first_ways());
    std::uint32_t dropped = 0;
    for (int round = 0; round < kRounds; ++round) {
        if (round != 0)
            dropped |= planner.needless(found);
        Planner::Way way = planner.cross(found, dropped);
        if (std::any_of(found.begin(), found.end(), [&](const Planner::Checked& f) { return f.way == way; }))
            break;
        check({std::move(way)});
    }
    return std::move(std::min_element(found.begin(), found.end(), [](const Planner::Checked& a, const Planner::Checked& b) { return a.total < b.total; })->stretches);
}

}  // namespace stretch_detail

// Divides `data` into stretches, the first from 0 on, on up to `threads`
// threads. The bytes of the `fixed` parts, which are given in the order of
// their places and do not overlap, keep the layouts these have; a part of
// pairs may be made one stretch with others beside it that are laid out alike.
// Fixed parts that overlap one before, or do not lie in the data, are not
// kept. No stretches for no data.
inline std::vector<TableStretch> choose_stretches(std::span<const std::uint8_t> data, const std::vector<FixedStretch>& fixed, std::size_t threads)
{
    using namespace stretch_detail;
    struct Piece {
        std::size_t begin = 0, end = 0;
        std::vector<FixedStretch> fixed;  // from the start of the piece on
        std::vector<TableStretch> found;
    };
    std::vector<FixedStretch> kept;
    std::uint64_t reached = 0;
    for (const FixedStretch& f : fixed)
        if (f.layout.begin >= reached && f.end > f.layout.begin && f.end <= data.size()) {
            kept.push_back(f);
            reached = f.end;
        }
    std::vector<Piece> pieces;
    std::size_t next = 0;
    while ((pieces.empty() ? 0 : pieces.back().end) < data.size()) {
        Piece p;
        p.begin = pieces.empty() ? 0 : pieces.back().end;
        p.end = data.size() - p.begin < 2 * kPiece ? data.size() : p.begin + kPiece;
        for (; next < kept.size() && kept[next].layout.begin < p.end; ++next) {
            FixedStretch f = kept[next];
            p.end = std::max(p.end, static_cast<std::size_t>(f.end));
            f.layout.begin -= p.begin;
            f.end -= p.begin;
            p.fixed.push_back(f);
        }
        pieces.push_back(std::move(p));
    }
    const std::size_t at_once = std::max<std::size_t>(std::min(threads, pieces.size()), 1);
    side_by_side(pieces.size(), at_once, [&](std::size_t k) {
        Piece& p = pieces[k];
        p.found = divide(data.subspan(p.begin, p.end - p.begin), p.fixed, threads / at_once);
    });
    std::vector<TableStretch> all;
    for (const Piece& p : pieces)
        for (TableStretch s : p.found) {
            s.begin += p.begin;
            // One stretch may go on from piece to piece, when its numbers do.
            if (s.begin == p.begin && !all.empty() && !in_ranges(s.numbers) && s.numbers == all.back().numbers && layout_of(s) == layout_of(all.back()))
                continue;
            all.push_back(s);
        }
    return all;
}

}  // namespace flz::detail
