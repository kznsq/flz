#pragma once

// Strings that a generator of random numbers wrote. Test tables and the data
// of benchmarks fill columns with "random" characters, and the programs that
// make them mostly take a classic generator. One of these is the
// multiplicative generator modulo the prime 2^31 - 1 of Park and Miller, the
// "minimal standard", with the multiplier 16807 or 48271 (std::minstd_rand0
// and std::minstd_rand): its values have 31 bits. A string is written from a
// seed: each value of the generator in turn gives five characters, six bits
// each from its lowest 30 bits, the lowest first or the highest first, out of
// a table of 64 characters. Two values, ten characters, carry 60 bits, all of
// them made by the 31 bits of the seed; and the seeds themselves are often a
// list, numbers of rows or keys, in some order.
//
// The transform finds the fields of 5 * V characters (V of 2 to 16, the same
// for all) whose values follow each other by the generator, and replaces each
// by as many bytes of a filler; the table holds their seeds, as a list of
// numbers on a line in some order (rule_coding.hpp, Lists) or as they are. The
// rest has the size of the input, so the rows of a table keep their layout for
// the coders after this one. Unpacking finds the fields again as the runs of
// the filler, from the start, 5 * V bytes at a time, and writes the strings in
// their place.
//
// The encoder does not know the table of characters. It tries tables made of
// the classes of characters: the digits, the small and the capital letters,
// each in its order, and two other characters, the blocks in any order, the
// letters also by pairs (aA... or Aa...), with both multipliers and both orders
// of the digits, on windows of ten characters taken from the input, and keeps
// the one under which the most windows are two values of the generator, one
// after the other. The table is written whole, so that unpacking knows nothing
// of these tables.
//
// The table of the transform, after the region table: a byte with flags (1: the
// multiplier 48271, not 16807; 2: the highest digit first; 4: the seeds as a
// list), a byte with V, the 64 characters by their digit, the byte of the
// filler, a varint with the number of fields (fewer than 2^27); then, for a
// list, 8 bytes with its first number and 8 with its step, in 2^-32, the least
// significant first, a varint with the size of its code and the code; else 4
// bytes for each seed, the least significant first. Then the packed stream of
// the rest, with its own byte 0, which may hold a region of kind kRules,
// kSamples, kTextApart, kRecords, kNumbers or kWords, but none of any other of
// these kinds. DESIGN.md describes it, "Generated strings (kind 35)".

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <span>
#include <utility>
#include <vector>

#include "code_filter.hpp"
#include "rule_coding.hpp"

namespace flz::detail {
namespace generated_detail {

inline constexpr std::uint64_t kModulus = 2147483647;  // 2^31 - 1, a prime
inline constexpr std::array<std::uint64_t, 2> kMultipliers{16807, 48271};
inline constexpr std::size_t kDigits = 5;                          // characters of a value, of its lowest 30 bits
inline constexpr std::uint64_t kLow = (std::uint64_t{1} << 30) - 1;
inline constexpr std::size_t kSymbols = 64;
inline constexpr std::size_t kLeastValues = 2, kMostValues = 16;  // of a field
inline constexpr std::size_t kLeastFields = 64;
inline constexpr std::uint64_t kMostFields = (std::uint64_t{1} << 27) - 1;
inline constexpr std::uint8_t kLarger = 1, kHighestFirst = 2, kAsList = 4;  // flags
inline constexpr std::size_t kWindow = kLeastValues * kDigits;

constexpr std::uint64_t power(std::uint64_t a, std::uint64_t e)
{
    std::uint64_t r = 1;
    for (; e != 0; e >>= 1, a = a * a % kModulus)
        if ((e & 1) != 0)
            r = r * a % kModulus;
    return r;
}
// What undoes a step of the generator.
inline constexpr std::array<std::uint64_t, 2> kInverses{power(16807, kModulus - 2), power(48271, kModulus - 2)};

struct Generator {
    bool larger = false;         // the multiplier 48271, not 16807
    bool highest_first = false;  // the digits of a value from its highest
    std::array<std::uint8_t, kSymbols> symbols{};  // by digit

    std::uint64_t multiplier() const { return kMultipliers[larger ? 1 : 0]; }
    std::uint64_t inverse() const { return kInverses[larger ? 1 : 0]; }
};

// The digit of every byte under a table of characters, -1 for none.
using Digits = std::array<std::int16_t, 256>;
inline Digits digits_of(const std::array<std::uint8_t, kSymbols>& symbols)
{
    Digits d;
    d.fill(-1);
    for (std::size_t k = 0; k < kSymbols; ++k)
        d[symbols[k]] = static_cast<std::int16_t>(k);
    return d;
}

// Writes the 5 * `values` characters that `seed` makes at `out`.
inline void write_field(const Generator& g, std::size_t values, std::uint64_t seed, std::uint8_t* out)
{
    const std::uint64_t a = g.multiplier();
    std::uint64_t x = seed;
    for (std::size_t v = 0; v < values; ++v) {
        x = x * a % kModulus;
        for (std::size_t j = 0; j < kDigits; ++j)
            *out++ = g.symbols[x >> (6 * (g.highest_first ? kDigits - 1 - j : j)) & 63];
    }
}

// The lowest 30 bits of the value written at `p`; -1 where a byte is none of
// the table's characters.
inline std::int64_t low_bits(const Digits& d, const std::uint8_t* p, bool highest_first)
{
    std::int64_t v = 0;
    for (std::size_t j = 0; j < kDigits; ++j) {
        const std::int64_t digit = d[p[highest_first ? j : kDigits - 1 - j]];
        if (digit < 0)
            return -1;
        v = v << 6 | digit;
    }
    return v;
}

// The first value of the ten characters at `p`, where they are two values of
// the generator one after the other; else 0, which is no value.
inline std::uint64_t first_value(const Generator& g, const Digits& d, const std::uint8_t* p)
{
    const std::int64_t low = low_bits(d, p, g.highest_first);
    const std::int64_t next = low < 0 ? -1 : low_bits(d, p + kDigits, g.highest_first);
    if (next < 0)
        return 0;
    for (auto x = static_cast<std::uint64_t>(low); x < kModulus; x += kLow + 1)
        if (x != 0 && (x * g.multiplier() % kModulus & kLow) == static_cast<std::uint64_t>(next))
            return x;
    return 0;
}

// How many values follow each other from the first, `x`, at `p`, within
// `room` bytes: 2 and more, and kMostValues + 1 for any more than kMostValues.
inline std::size_t chain(const Generator& g, const Digits& d, const std::uint8_t* p, std::size_t room, std::uint64_t x)
{
    std::size_t k = kLeastValues;
    x = x * g.multiplier() % kModulus;
    while (k <= kMostValues && (k + 1) * kDigits <= room) {
        x = x * g.multiplier() % kModulus;
        if (low_bits(d, p + k * kDigits, g.highest_first) != static_cast<std::int64_t>(x & kLow))
            break;
        ++k;
    }
    return k;
}

// The tables that the encoder tries, with the places of the two characters
// that are no letter and no digit; these are found later.
struct Shape {
    std::array<std::uint8_t, kSymbols> symbols{};
    std::size_t first_other = 0, second_other = 0;
};
inline std::vector<Shape> shapes()
{
    enum Block : std::uint8_t { kDigit, kSmall, kCapital, kSmallCapital, kCapitalSmall, kFirst, kSecond };
    std::vector<Shape> out;
    const auto add = [&](std::span<const Block> order) {
        Shape s;
        std::size_t n = 0;
        for (const Block b : order) {
            switch (b) {
            case kDigit:
                for (int c = '0'; c <= '9'; ++c)
                    s.symbols[n++] = static_cast<std::uint8_t>(c);
                break;
            case kSmall:
            case kCapital:
                for (int c = 0; c < 26; ++c)
                    s.symbols[n++] = static_cast<std::uint8_t>((b == kSmall ? 'a' : 'A') + c);
                break;
            case kSmallCapital:
            case kCapitalSmall:
                for (int c = 0; c < 26; ++c) {
                    s.symbols[n++] = static_cast<std::uint8_t>((b == kSmallCapital ? 'a' : 'A') + c);
                    s.symbols[n++] = static_cast<std::uint8_t>((b == kSmallCapital ? 'A' : 'a') + c);
                }
                break;
            case kFirst:
                s.first_other = n;
                s.symbols[n++] = 0;
                break;
            case kSecond:
                s.second_other = n;
                s.symbols[n++] = 1;
                break;
            }
        }
        out.push_back(s);
    };
    std::array<Block, 5> apart{kDigit, kSmall, kCapital, kFirst, kSecond};
    do {
        if (std::find(apart.begin(), apart.end(), kFirst) < std::find(apart.begin(), apart.end(), kSecond))
            add(apart);
    } while (std::next_permutation(apart.begin(), apart.end()));
    for (const Block pairs : {kSmallCapital, kCapitalSmall}) {
        std::array<Block, 4> together{kDigit, pairs, kFirst, kSecond};
        std::sort(together.begin(), together.end());
        do {
            if (std::find(together.begin(), together.end(), kFirst) < std::find(together.begin(), together.end(), kSecond))
                add(together);
        } while (std::next_permutation(together.begin(), together.end()));
    }
    return out;
}

inline bool letter_or_digit(std::uint8_t c) { return (c >= '0' && c <= '9') || (c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z'); }

// The places of windows of ten bytes in parts spread over `input` with
// exactly `others` bytes that are no letter or digit, all one byte value;
// at most `most`, picked evenly.
inline std::vector<std::size_t> windows(std::span<const std::uint8_t> input, std::size_t others, std::size_t most)
{
    constexpr std::size_t kParts = 16, kPart = std::size_t{1} << 16;
    std::vector<std::size_t> all;
    const std::size_t part = std::min(kPart, input.size()), parts = input.size() <= kParts * kPart ? 1 : kParts;
    const std::size_t span = parts == 1 ? input.size() : part;
    for (std::size_t k = 0; k < parts; ++k) {
        const std::size_t begin = parts == 1 ? 0 : (input.size() - span) / (parts - 1) * k;
        for (std::size_t p = begin; p + kWindow <= begin + span; ++p) {
            std::size_t count = 0;
            int value = -1;
            bool alike = true;
            for (std::size_t j = 0; j < kWindow && count <= others; ++j)
                if (!letter_or_digit(input[p + j])) {
                    ++count;
                    alike = alike && (value < 0 || value == input[p + j]);
                    value = input[p + j];
                }
            if (count == others && alike)
                all.push_back(p);
        }
    }
    if (all.size() <= most)
        return all;
    std::vector<std::size_t> picked(most);
    for (std::size_t i = 0; i < most; ++i)
        picked[i] = all[i * all.size() / most];
    return picked;
}

// How many different strings among the windows at `places` are two values
// of the generator under `g`: a string that repeats counts once.
inline std::size_t hits(std::span<const std::uint8_t> input, std::span<const std::size_t> places, const Generator& g)
{
    const Digits d = digits_of(g.symbols);
    std::vector<std::uint64_t> values;
    for (const std::size_t p : places)
        if (const std::uint64_t x = first_value(g, d, &input[p]); x != 0)
            values.push_back(x);
    std::sort(values.begin(), values.end());
    return static_cast<std::size_t>(std::unique(values.begin(), values.end()) - values.begin());
}

// The generator and table under which the most different windows of `input`
// are two of its values; the two other characters are those that fit the most
// different windows that hold one of them. None where few windows fit.
inline std::optional<Generator> find_generator(std::span<const std::uint8_t> input)
{
    constexpr std::size_t kFirstLook = 1024, kSecondLook = 8192, kLeastHits = 8;
    const std::vector<std::size_t> plain = windows(input, 0, kSecondLook);
    if (plain.size() < kLeastHits)
        return std::nullopt;
    std::vector<std::size_t> first;
    for (std::size_t i = 0; i < std::min(plain.size(), kFirstLook); ++i)
        first.push_back(plain[i * plain.size() / std::min(plain.size(), kFirstLook)]);
    // First on a few windows, then the tables that fit any on all.
    struct Tried {
        Generator g;
        Shape shape;
        std::size_t hits = 0;
    };
    std::vector<Tried> some;
    for (const Shape& s : shapes())
        for (const bool larger : {false, true})
            for (const bool highest_first : {false, true}) {
                Tried t{{larger, highest_first, s.symbols}, s, 0};
                if (hits(input, first, t.g) != 0)
                    some.push_back(t);
            }
    std::optional<Tried> best;
    for (Tried& t : some) {
        t.hits = hits(input, plain, t.g);
        if (t.hits >= kLeastHits && (!best || t.hits > best->hits))
            best = t;
    }
    if (!best)
        return std::nullopt;
    // The other two characters, from windows that hold one of them.
    Generator g = best->g;
    const std::vector<std::size_t> with_other = windows(input, 1, kSecondLook), with_two = windows(input, 2, kSecondLook);
    std::array<std::array<std::vector<std::uint64_t>, 256>, 2> values;
    for (const std::span<const std::size_t> places : {std::span<const std::size_t>(with_other), std::span<const std::size_t>(with_two)})
        for (const std::size_t p : places) {
            std::size_t j = 0;
            while (letter_or_digit(input[p + j]))
                ++j;
            const std::uint8_t c = input[p + j];
            for (std::size_t slot = 0; slot < 2; ++slot) {
                Generator tried = g;
                tried.symbols[slot == 0 ? best->shape.first_other : best->shape.second_other] = c;
                if (const std::uint64_t x = first_value(tried, digits_of(tried.symbols), &input[p]); x != 0)
                    values[slot][c].push_back(x);
            }
        }
    std::array<std::array<std::size_t, 256>, 2> fits{};
    for (std::size_t slot = 0; slot < 2; ++slot)
        for (std::size_t c = 0; c < 256; ++c) {
            std::vector<std::uint64_t>& v = values[slot][c];
            std::sort(v.begin(), v.end());
            fits[slot][c] = static_cast<std::size_t>(std::unique(v.begin(), v.end()) - v.begin());
        }
    std::array<int, 2> chosen{-1, -1};
    for (std::size_t slot = 0; slot < 2; ++slot)
        for (int c = 0; c < 256; ++c)
            if (c != chosen[0] && fits[slot][static_cast<std::size_t>(c)] >= 2 &&
                (chosen[slot] < 0 || fits[slot][static_cast<std::size_t>(c)] > fits[slot][static_cast<std::size_t>(chosen[slot])]))
                chosen[slot] = c;
    // A character that no window shows: the lowest byte value that is none of the others.
    std::array<bool, 256> used{};
    for (std::size_t k = 0; k < kSymbols; ++k)
        if (k != best->shape.first_other && k != best->shape.second_other)
            used[g.symbols[k]] = true;
    for (const int c : chosen)
        if (c >= 0)
            used[static_cast<std::size_t>(c)] = true;
    for (int& c : chosen)
        if (c < 0) {
            c = 0;
            while (used[static_cast<std::size_t>(c)])
                ++c;
            used[static_cast<std::size_t>(c)] = true;
        }
    g.symbols[best->shape.first_other] = static_cast<std::uint8_t>(chosen[0]);
    g.symbols[best->shape.second_other] = static_cast<std::uint8_t>(chosen[1]);
    return g;
}

// A place where a field may stand: where it starts, how many values it holds,
// its seed, and the group of places that overlap it, of which one at most is
// taken.
struct Spot {
    std::uint32_t at = 0, seed = 0, group = 0;  // inputs hold less than 4 GiB
    std::uint8_t values = 0;
};

// The places in `input` where two values and more of the generator under `g`
// follow each other, none across a start of a joined file. A window that
// starts a character or a few before or after a field can be two values as
// well: modulo 2^31 - 1, moving a value by six bits turns its bits round, and
// that goes with every step of the generator. So the four starts after each
// place found are looked at too, and all that are found make one group. A
// string of more than kMostValues values is taken in pieces of kMostValues.
inline std::vector<Spot> find_fields(std::span<const std::uint8_t> input, const Generator& g, std::span<const std::uint64_t> member_starts)
{
    const Digits d = digits_of(g.symbols);
    std::vector<Spot> out;
    const auto across = [&](std::size_t at, std::size_t length) {
        const auto next = std::upper_bound(member_starts.begin(), member_starts.end(), std::uint64_t{at});
        return next != member_starts.end() && *next < at + length;
    };
    std::size_t group = 0;
    for (std::size_t p = 0, end = 0; p + kWindow <= input.size();) {
        // `end`: the first byte from `p` on that is no character of the table.
        if (end < p)
            end = p;
        while (end < input.size() && d[input[end]] >= 0)
            ++end;
        if (end - p < kWindow) {
            p = end + 1;
            continue;
        }
        const std::uint64_t x = first_value(g, d, &input[p]);
        if (x == 0) {
            ++p;
            continue;
        }
        std::size_t reach = p + 1;
        for (std::size_t q = p; q < p + kDigits && q + kWindow <= end; ++q) {
            const std::uint64_t y = q == p ? x : first_value(g, d, &input[q]);
            if (y == 0)
                continue;
            const std::size_t values = std::min(chain(g, d, &input[q], end - q, y), kMostValues);
            reach = std::max(reach, q + values * kDigits);
            if (!across(q, values * kDigits))
                out.push_back({static_cast<std::uint32_t>(q), static_cast<std::uint32_t>(y * g.inverse() % kModulus), static_cast<std::uint32_t>(group),
                               static_cast<std::uint8_t>(values)});
        }
        ++group;
        p = reach;
    }
    return out;
}

// Calls `field(at)` for every field of `rest`, from its start: a run of
// `filler` holds as many fields of `length` bytes as fit in it, one after the
// other; the bytes left over stay. Stops where `field` gives false, and gives
// false then.
template <class Visit> bool each_field(std::span<const std::uint8_t> rest, std::uint8_t filler, std::size_t length, Visit field)
{
    for (std::size_t i = 0; i < rest.size();) {
        if (rest[i] != filler) {
            ++i;
            continue;
        }
        std::size_t end = i;
        while (end < rest.size() && rest[end] == filler)
            ++end;
        for (; end - i >= length; i += length)
            if (!field(i))
                return false;
        i = end;
    }
    return true;
}

}  // namespace generated_detail

struct GeneratedTransform {
    generated_detail::Generator generator;
    std::size_t values = 0;     // of every field
    std::uint8_t filler = 0;
    std::vector<std::size_t> fields;   // where they stand in the input, in order
    std::vector<std::uint32_t> seeds;  // of the fields, in order
    bool as_list = false;
    rule_detail::List line;            // with its code, for seeds as a list
    std::vector<std::uint8_t> rest;    // the input with the filler in the fields
};

// The fields of `input` that a generator wrote, with their seeds; none where
// they would not save. `member_starts` are the starts of joined files.
inline GeneratedTransform take_generated(std::span<const std::uint8_t> input, std::span<const std::uint64_t> member_starts)
{
    using namespace generated_detail;
    GeneratedTransform t;
    const std::optional<Generator> g = find_generator(input);
    if (!g)
        return t;
    const std::vector<Spot> all = find_fields(input, *g, member_starts);
    // For each length of field: the places whose seed is there only once (a
    // string that repeats is better left to the coders that copy), one of each
    // group, and what their seeds cost, as a list or as they are. The length
    // that saves the most.
    std::int64_t best_gain = 0;
    const auto keep = [&](std::size_t values, bool as_list, std::span<const std::uint32_t> chosen) {
        t.values = values;
        t.as_list = as_list;
        t.fields.clear();
        t.seeds.clear();
        for (const std::uint32_t i : chosen) {
            t.fields.push_back(all[i].at);
            t.seeds.push_back(all[i].seed);
        }
    };
    // The places by length, then seed, then where they stand.
    std::vector<std::uint32_t> by_seed(all.size());
    for (std::size_t i = 0; i < by_seed.size(); ++i)
        by_seed[i] = static_cast<std::uint32_t>(i);
    std::sort(by_seed.begin(), by_seed.end(), [&](std::uint32_t a, std::uint32_t b) {
        return all[a].values != all[b].values ? all[a].values < all[b].values : all[a].seed != all[b].seed ? all[a].seed < all[b].seed : a < b;
    });
    for (std::size_t from = 0, to = 0; from < by_seed.size(); from = to) {
        const std::size_t values = all[by_seed[from]].values;
        while (to < by_seed.size() && all[by_seed[to]].values == values)
            ++to;
        std::vector<std::uint32_t> once;  // into `all`
        for (std::size_t k = from; k < to; ++k) {
            const std::uint32_t seed = all[by_seed[k]].seed;
            if ((k == from || all[by_seed[k - 1]].seed != seed) && (k + 1 == to || all[by_seed[k + 1]].seed != seed))
                once.push_back(by_seed[k]);
        }
        if (once.size() < kLeastFields || once.size() > kMostFields)
            continue;
        std::sort(once.begin(), once.end());
        const auto bits = static_cast<std::int64_t>(values * kDigits * 6);
        // As they are: the first of each group.
        std::vector<std::uint32_t> first;
        for (const std::uint32_t i : once)
            if (first.empty() || all[first.back()].group != all[i].group)
                first.push_back(i);
        const std::int64_t plain = static_cast<std::int64_t>(first.size()) * (bits - 32);
        if (first.size() >= kLeastFields && plain > best_gain) {
            best_gain = plain;
            keep(values, false, first);
        }
        // As a list: of each group the first whose seed lies on the line, no
        // two at one place.
        std::vector<std::uint32_t> sorted;
        for (const std::uint32_t i : once)
            sorted.push_back(all[i].seed);
        std::sort(sorted.begin(), sorted.end());
        std::optional<rule_detail::List> line = rule_detail::find_line(sorted);
        if (!line || line->step >> 32 == 0)
            continue;
        const std::uint64_t most = std::uint64_t{once.size()} * 5;
        std::vector<std::uint8_t> held(static_cast<std::size_t>(most));
        std::vector<std::uint32_t> places;
        std::vector<std::uint32_t> on;  // into `all`
        for (const std::uint32_t i : once) {
            if (!on.empty() && all[on.back()].group == all[i].group)
                continue;
            const std::optional<std::uint32_t> n = rule_detail::place_on(*line, all[i].seed, most);
            if (!n || held[*n] != 0)
                continue;
            held[*n] = static_cast<std::uint8_t>(1 + rule_detail::kMostOff + static_cast<std::int64_t>(all[i].seed) - static_cast<std::int64_t>(line->at(*n)));
            places.push_back(*n);
            on.push_back(i);
        }
        if (on.size() < kLeastFields || *std::max_element(places.begin(), places.end()) >= std::uint64_t{on.size()} * 8)
            continue;
        std::uint64_t order = 0;
        for (std::size_t k = 1; k <= on.size(); ++k)
            order += sample_detail::log2_16(static_cast<std::uint32_t>(k));
        const std::int64_t listed = static_cast<std::int64_t>(on.size()) * bits - static_cast<std::int64_t>(order >> 16) - 8 * 32;
        if (listed > best_gain) {
            best_gain = listed;
            keep(values, true, on);
            line->code = rule_detail::list_code(held, places);
            t.line = std::move(*line);
        }
    }
    if (t.fields.empty())
        return t;
    t.generator = *g;
    // Every field must be written again as it stands.
    const std::size_t length = t.values * kDigits;
    std::vector<std::uint8_t> made(length);
    for (std::size_t k = 0; k < t.fields.size(); ++k) {
        write_field(t.generator, t.values, t.seeds[k], made.data());
        if (!std::equal(made.begin(), made.end(), input.begin() + static_cast<std::ptrdiff_t>(t.fields[k]))) {
            t.fields.clear();
            return t;
        }
    }
    // The filler: a byte value whose runs in the rest are the fields, and
    // nothing else; the rarest that is.
    std::array<std::uint64_t, 256> counts{};
    for (const std::uint8_t c : input)
        ++counts[c];
    std::array<std::uint8_t, 256> by_count;
    for (std::size_t c = 0; c < 256; ++c)
        by_count[c] = static_cast<std::uint8_t>(c);
    std::stable_sort(by_count.begin(), by_count.end(), [&](std::uint8_t a, std::uint8_t b) { return counts[a] < counts[b]; });
    constexpr std::size_t kFillersTried = 16;
    for (std::size_t k = 0; k < kFillersTried; ++k) {
        const std::uint8_t filler = by_count[k];
        t.rest.assign(input.begin(), input.end());
        for (const std::size_t at : t.fields)
            std::fill_n(t.rest.begin() + static_cast<std::ptrdiff_t>(at), length, filler);
        std::size_t next = 0;
        const bool same = each_field(t.rest, filler, length, [&](std::size_t at) { return next < t.fields.size() && t.fields[next++] == at; });
        if (same && next == t.fields.size()) {
            t.filler = filler;
            return t;
        }
    }
    t.fields.clear();
    t.rest.clear();
    return t;
}

// The table of a region of kind kGenerated.
inline void write_generated_table(std::vector<std::uint8_t>& out, const GeneratedTransform& t)
{
    using namespace generated_detail;
    out.push_back(static_cast<std::uint8_t>((t.generator.larger ? kLarger : 0) | (t.generator.highest_first ? kHighestFirst : 0) | (t.as_list ? kAsList : 0)));
    out.push_back(static_cast<std::uint8_t>(t.values));
    out.insert(out.end(), t.generator.symbols.begin(), t.generator.symbols.end());
    out.push_back(t.filler);
    write_varint(out, t.fields.size());
    const auto eight = [&](std::uint64_t v) {
        for (int k = 0; k < 8; ++k)
            out.push_back(static_cast<std::uint8_t>(v >> (8 * k)));
    };
    if (t.as_list) {
        eight(t.line.first);
        eight(t.line.step);
        write_varint(out, t.line.code.size());
        out.insert(out.end(), t.line.code.begin(), t.line.code.end());
    } else {
        for (const std::uint32_t seed : t.seeds)
            for (int k = 0; k < 4; ++k)
                out.push_back(static_cast<std::uint8_t>(seed >> (8 * k)));
    }
}

// What the table of a region of kind kGenerated says.
struct GeneratedTable {
    generated_detail::Generator generator;
    std::size_t values = 0;
    std::uint8_t filler = 0;
    std::uint64_t count = 0;  // of the fields
    bool as_list = false;
    rule_detail::List line;
    std::span<const std::uint8_t> code;  // of the list, or the seeds as they are
};

// Reads the table at `at`, after the region table, for an output of
// `output_size` bytes, and moves `at` past it; false for what no encoder
// writes.
inline bool read_generated_table(std::span<const std::uint8_t> packed, std::size_t& at, std::uint64_t output_size, GeneratedTable& t)
{
    using namespace generated_detail;
    if (packed.size() - at < 3 + kSymbols)
        return false;
    const std::uint8_t flags = packed[at++];
    t.values = packed[at++];
    if (flags > (kLarger | kHighestFirst | kAsList) || t.values < kLeastValues || t.values > kMostValues)
        return false;
    t.generator.larger = (flags & kLarger) != 0;
    t.generator.highest_first = (flags & kHighestFirst) != 0;
    t.as_list = (flags & kAsList) != 0;
    std::array<bool, 256> seen{};
    for (std::uint8_t& c : t.generator.symbols) {
        c = packed[at++];
        if (seen[c])
            return false;
        seen[c] = true;
    }
    t.filler = packed[at++];
    if (!read_varint(packed, at, t.count) || t.count == 0 || t.count > output_size / (t.values * kDigits) || t.count > kMostFields)
        return false;
    if (t.as_list) {
        const auto eight = [&](std::uint64_t& v) {
            if (packed.size() - at < 8)
                return false;
            v = 0;
            for (int k = 0; k < 8; ++k)
                v |= std::uint64_t{packed[at++]} << (8 * k);
            return true;
        };
        std::uint64_t size = 0;
        if (!eight(t.line.first) || !eight(t.line.step) || t.line.step >> 32 == 0 || !read_varint(packed, at, size) || size > packed.size() - at)
            return false;
        t.code = packed.subspan(at, static_cast<std::size_t>(size));
        at += static_cast<std::size_t>(size);
    } else {
        if (t.count > (packed.size() - at) / 4)
            return false;
        t.code = packed.subspan(at, static_cast<std::size_t>(t.count * 4));
        at += static_cast<std::size_t>(t.count * 4);
    }
    return true;
}

// The seeds of the fields, in order; false for damaged ones.
inline bool generated_seeds(const GeneratedTable& t, std::vector<std::uint32_t>& seeds)
{
    using namespace generated_detail;
    if (t.as_list) {
        if (!rule_detail::read_list(t.line, t.count, t.code, seeds))
            return false;
    } else {
        seeds.resize(static_cast<std::size_t>(t.count));
        for (std::size_t k = 0; k < seeds.size(); ++k)
            seeds[k] = std::uint32_t{t.code[4 * k]} | std::uint32_t{t.code[4 * k + 1]} << 8 | std::uint32_t{t.code[4 * k + 2]} << 16 | std::uint32_t{t.code[4 * k + 3]} << 24;
    }
    return std::all_of(seeds.begin(), seeds.end(), [](std::uint32_t s) { return s != 0 && s < kModulus; });
}

// Writes the strings of the fields into `output`, which holds the rest; false
// where the fields do not fit it.
inline bool put_generated(const GeneratedTable& t, std::span<const std::uint32_t> seeds, std::span<std::uint8_t> output)
{
    using namespace generated_detail;
    const std::size_t length = t.values * kDigits;
    std::size_t next = 0;
    const bool fits = each_field(output, t.filler, length, [&](std::size_t at) {
        if (next == seeds.size())
            return false;
        write_field(t.generator, t.values, seeds[next++], &output[at]);
        return true;
    });
    return fits && next == seeds.size();
}

}  // namespace flz::detail
