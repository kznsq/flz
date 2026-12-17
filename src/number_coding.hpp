// Lossless coding of the numbers in a text: tables (CSV and the like), logs,
// colour tables, 3D models written as text, any text that is largely decimal
// numerals. A text coder takes a numeral digit by digit, as it takes a word;
// but the numerals of such a text follow each other arithmetically: the next
// time stamp is the last one plus a step, a value of a colour table lies on
// the plane through its neighbours. Here every numeral leaves the text and is
// coded as a number.
//
// A numeral is an optional sign, digits, and optionally a point and more
// digits, of at most kMaxDigits digits in all; an exponent is the letter 'e'
// between two numerals. Each numeral taken is replaced in the input by one
// byte the input does not use, the mark. What is left, the skeleton, is
// packed like any other input. Which numerals are taken is the encoder's
// choice alone, as the decoder only puts one numeral in for every mark: those
// of joined files that are less than a tenth digits stay in the text, and so
// do the digits of words of six or more hexadecimal digits with a letter
// among them (hashes, colours) and of runs of 32 or more letters, digits, '+'
// and '/' (base64 data, long names).
//
// The numerals are coded in order by an adaptive binary range coder
// (model.hpp), all in integer arithmetic. A numeral is a value (its digits as
// one whole number, with its sign), the number of digits after its point,
// and how it is written (digits before the point, a plus sign).
//
// Lanes. A numeral's lanes are the roles it plays, read from the skeleton:
// the start of its line with its place in the line (the byte before it and
// how often that byte stood in the line before), the place alone, the text
// since the numeral before, and the byte before. Each lane keeps its last
// value, its last step, how its numerals are written and how well each
// prediction has done in it.
//
// Predictions of the value: per lane its last value, and that plus its last
// step; each of the kBack numerals before, and the nearest kDrift of them
// plus the distance they had in the lane last time (in a table, the plane
// through the left, upper and upper-left neighbours); and for a lane with a
// long history (Ring), whose values are searched for a row length and a layer
// length as those of a grid written row by row have, the value a row back, the
// plane through it and the block through the layer. The prediction whose
// misses were the smallest in the numeral's lanes lately is the best one.
//
// Coding, in this order until the value is known:
//   1. Exact guesses, each one yes or no: the next numeral of an earlier run
//      of numerals being followed (found through the last four numerals),
//      the numeral that followed the last two the time before, the best
//      prediction, the numeral that followed the last one, the second best
//      prediction.
//   2. Either the rank of the value among the values used lately (0 for the
//      latest), or the number of digits after the point and the distance
//      from the best prediction: its sign, its bit length through a tree,
//      its two bits under the leading one, the rest as they are.
// Where nearly all values of a ring are whole multiples of 1/den written as
// decimals (a table of 16-bit numbers saved as text), for den a power of two
// or one less, the best predictions move to the nearest multiple and the
// distance is counted in multiples.
// Then how the numeral is written: a minus sign for 0, a plus sign, and the
// digits before the point, predicted by the lane or by the place the same
// value was found at.
//
// The model starts afresh every kModelNumerals numerals, which bounds its
// memory.
//
// Table, after a code region table whose one region, of kind kNumbers, covers
// the whole input: a varint with the size of the skeleton, the mark byte, a
// varint with the number of numerals taken, a varint with the size of their
// code and the code. Then the packed stream of the skeleton, with its own
// byte 0; it never holds the table of a transform of the whole input itself.
#pragma once

#include <algorithm>
#include <array>
#include <bit>
#include <cstdint>
#include <memory>
#include <span>
#include <vector>

#include "code_filter.hpp"
#include "model.hpp"

namespace flz::detail {

namespace number_detail {

inline constexpr int kMaxDigits = 18;
inline constexpr std::int64_t kLimit = 1'000'000'000'000'000'000;  // 10^kMaxDigits: every value is below it in size
inline constexpr std::array<std::int64_t, 19> kPow10 = {1,
                                                        10,
                                                        100,
                                                        1'000,
                                                        10'000,
                                                        100'000,
                                                        1'000'000,
                                                        10'000'000,
                                                        100'000'000,
                                                        1'000'000'000,
                                                        10'000'000'000,
                                                        100'000'000'000,
                                                        1'000'000'000'000,
                                                        10'000'000'000'000,
                                                        100'000'000'000'000,
                                                        1'000'000'000'000'000,
                                                        10'000'000'000'000'000,
                                                        100'000'000'000'000'000,
                                                        1'000'000'000'000'000'000};

// The numerals one model takes before the next starts afresh.
inline constexpr std::size_t kModelNumerals = std::size_t{1} << 22;

// A numeral is taken only from a joined file of which at least one byte in
// kMinDigitShare is a digit, and numerals are taken at all only when there
// are at least kMinNumerals.
inline constexpr std::size_t kMinDigitShare = 10;
inline constexpr std::size_t kMinNumerals = 64;

// A numeral as written: sign character, `width` digits before the point,
// `frac` digits after it, and all digits read as one whole number.
struct Numeral {
    std::uint8_t sign = 0;  // 0 none, 1 '-', 2 '+'
    std::uint8_t width = 0;
    std::uint8_t frac = 0;
    std::uint64_t digits = 0;
};

constexpr bool is_digit(std::uint8_t c) { return c >= '0' && c <= '9'; }
constexpr bool is_letter(std::uint8_t c) { return (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z'); }
constexpr bool is_hex_letter(std::uint8_t c) { return (c >= 'a' && c <= 'f') || (c >= 'A' && c <= 'F'); }

// Reads the numeral that starts at `pos` and ends before `end`, if one does,
// without the digits marked in `keep`; returns its length or 0.
inline std::size_t read_numeral(std::span<const std::uint8_t> in, const std::vector<std::uint8_t>& keep, std::size_t pos, std::size_t end, Numeral& n)
{
    const auto digit_at = [&](std::size_t i) { return i < end && is_digit(in[i]) && !keep[i]; };
    std::size_t i = pos;
    n = Numeral{};
    if (in[i] == '-' || in[i] == '+') {
        if (!(digit_at(i + 1) || (i + 2 < end && in[i + 1] == '.' && digit_at(i + 2))))
            return 0;
        n.sign = in[i] == '-' ? 1 : 2;
        ++i;
    }
    int count = 0;
    while (digit_at(i) && count < kMaxDigits) {
        n.digits = n.digits * 10 + static_cast<std::uint64_t>(in[i] - '0');
        ++i;
        ++count;
    }
    n.width = static_cast<std::uint8_t>(count);
    if (count < kMaxDigits && i + 1 < end && in[i] == '.' && digit_at(i + 1)) {
        ++i;
        while (digit_at(i) && count < kMaxDigits) {
            n.digits = n.digits * 10 + static_cast<std::uint64_t>(in[i] - '0');
            ++i;
            ++count;
        }
        n.frac = static_cast<std::uint8_t>(count - n.width);
    }
    return count == 0 ? 0 : i - pos;
}

// Writes a numeral at `at` of `out` and moves `at` past it; false when it does
// not fit.
inline bool write_numeral(std::span<std::uint8_t> out, std::size_t& at, const Numeral& n)
{
    const std::size_t count = std::size_t{n.width} + n.frac;
    const std::size_t length = count + (n.sign ? 1 : 0) + (n.frac ? 1 : 0);
    if (length > out.size() - at)
        return false;
    if (n.sign)
        out[at++] = n.sign == 1 ? '-' : '+';
    std::array<std::uint8_t, kMaxDigits> text{};
    std::uint64_t rest = n.digits;
    for (std::size_t i = count; i-- > 0;) {
        text[i] = static_cast<std::uint8_t>('0' + rest % 10);
        rest /= 10;
    }
    at = static_cast<std::size_t>(std::copy_n(text.begin(), n.width, out.begin() + static_cast<std::ptrdiff_t>(at)) - out.begin());
    if (n.frac) {
        out[at++] = '.';
        at = static_cast<std::size_t>(std::copy_n(text.begin() + n.width, n.frac, out.begin() + static_cast<std::ptrdiff_t>(at)) - out.begin());
    }
    return true;
}

// Marks in `keep` the digits of `in` from `begin` to `end` that are no
// numbers and stay in the text: those of words of six or more hexadecimal
// digits with a letter among them (not digits, one 'e' and more digits, which
// is a number with an exponent), and those of runs of 32 or more letters,
// digits, '+' and '/' with four or more letters.
inline void mark_kept_digits(std::span<const std::uint8_t> in, std::size_t begin, std::size_t end, std::vector<std::uint8_t>& keep)
{
    const auto fill = [&](std::size_t from, std::size_t to) {
        std::fill(keep.begin() + static_cast<std::ptrdiff_t>(from), keep.begin() + static_cast<std::ptrdiff_t>(to), std::uint8_t{1});
    };
    for (std::size_t i = begin; i < end;) {
        if (!(is_letter(in[i]) || is_digit(in[i]))) {
            ++i;
            continue;
        }
        std::size_t to = i, letters = 0, hex_letters = 0, exponents = 0;
        while (to < end && (is_letter(in[to]) || is_digit(in[to]))) {
            letters += is_letter(in[to]);
            hex_letters += is_hex_letter(in[to]);
            exponents += in[to] == 'e' || in[to] == 'E';
            ++to;
        }
        const bool exponent = letters == 1 && exponents == 1 && is_digit(in[i]);
        if (to - i >= 6 && letters > 0 && letters == hex_letters && !exponent)
            fill(i, to);
        i = to;
    }
    const auto in_run = [](std::uint8_t c) { return is_letter(c) || is_digit(c) || c == '+' || c == '/'; };
    for (std::size_t i = begin; i < end;) {
        if (!in_run(in[i])) {
            ++i;
            continue;
        }
        std::size_t to = i, letters = 0;
        while (to < end && in_run(in[to]))
            letters += is_letter(in[to++]);
        if (to - i >= 32 && letters >= 4)
            fill(i, to);
        i = to;
    }
}

// A byte value the input does not use, to stand for a numeral in the
// skeleton: a printable one if there is one, so that the skeleton of a text
// is text; -1 when the input uses them all.
inline int free_byte(std::span<const std::uint8_t> in)
{
    std::array<bool, 256> used{};
    for (const std::uint8_t c : in)
        used[c] = true;
    for (const char c : {'~', '`', '^', '|', '@', '$', '#'})
        if (!used[static_cast<std::uint8_t>(c)])
            return c;
    for (int c = 0x7F; c > 0; --c)
        if (!used[static_cast<std::size_t>(c)] && !(c >= 0x20 && c < 0x7F) && c != '\n' && c != '\r' && c != '\t')
            return c;
    for (int c = 255; c >= 0x80; --c)
        if (!used[static_cast<std::size_t>(c)])
            return c;
    return -1;
}

constexpr std::uint64_t magnitude(std::int64_t x) { return x < 0 ? 0 - static_cast<std::uint64_t>(x) : static_cast<std::uint64_t>(x); }

constexpr int bit_length(std::uint64_t x) { return static_cast<int>(std::bit_width(x)); }

// Values and the steps between them stay below kLimit and twice kLimit in
// size, so sums of up to seven of them fit 64 bits; a prediction beyond kLimit
// becomes the nearest value below it.
constexpr std::int64_t clamp_value(std::int64_t x) { return x >= kLimit ? kLimit - 1 : x <= -kLimit ? -(kLimit - 1) : x; }

// A value with `from` digits after the point, as one with `to` digits
// (rounded to the nearest, halves away from zero; the nearest value below
// kLimit when it would pass it).
inline std::int64_t rescale(std::int64_t value, int from, int to)
{
    if (from == to)
        return value;
    if (to > from) {
        const std::int64_t unit = kPow10[static_cast<std::size_t>(to - from)];
        const std::int64_t most = (kLimit - 1) / unit;
        return value > most ? kLimit - 1 : value < -most ? -(kLimit - 1) : value * unit;
    }
    const std::int64_t unit = kPow10[static_cast<std::size_t>(from - to)];
    const std::int64_t half = unit / 2;
    return value >= 0 ? (value + half) / unit : -((-value + half) / unit);
}

// Values on a hidden grid: whole multiples of 1/den written with `frac`
// digits after the point; a value's step is that multiple. Only values below
// 2048 in size are put on a grid, so that 64 bits hold every product.
inline bool grid_range(std::int64_t value, int frac)
{
    return magnitude(value) < (static_cast<std::uint64_t>(kPow10[static_cast<std::size_t>(frac)]) << 11);
}

inline std::int64_t to_step(std::int64_t value, std::uint32_t den, int frac)
{
    const auto unit = static_cast<std::uint64_t>(kPow10[static_cast<std::size_t>(frac)]);
    const std::uint64_t q = (magnitude(value) * den + unit / 2) / unit;
    return value < 0 ? -static_cast<std::int64_t>(q) : static_cast<std::int64_t>(q);
}

// The value of a step below 2^32 in size, rounded half to even, as printing a
// binary fraction does.
inline std::int64_t from_step(std::int64_t step, std::uint32_t den, int frac)
{
    const std::uint64_t t = magnitude(step) * static_cast<std::uint64_t>(kPow10[static_cast<std::size_t>(frac)]);
    std::uint64_t q = t / den;
    const std::uint64_t r = t % den;
    if (2 * r > den || (2 * r == den && (q & 1)))
        ++q;
    return step < 0 ? -static_cast<std::int64_t>(q) : static_cast<std::int64_t>(q);
}

inline bool on_grid(std::int64_t value, std::uint32_t den, int frac)
{
    return grid_range(value, frac) && from_step(to_step(value, den, frac), den, frac) == value;
}

inline constexpr int kLanes = 4;
inline constexpr int kBack = 12;   // numerals back that serve as predictions
inline constexpr int kDrift = 3;   // of them, also with the distance they had last time
inline constexpr int kGrid = 3;    // from the same lane a row back: as it was, in the plane, in the block
inline constexpr int kPredictors = 2 * kLanes + kBack + kDrift + kGrid + 1;
inline constexpr int kGridAt = 2 * kLanes + kBack + kDrift;
inline constexpr int kZero = kPredictors - 1;  // the prediction 0
inline constexpr int kSources = 5;             // the exact guesses
inline constexpr std::size_t kMaxRings = 64;
inline constexpr std::size_t kMaxLaneSlots = std::size_t{1} << 14, kMaxFollowSlots = std::size_t{1} << 20;

struct Lane {
    std::uint32_t check = 0;
    bool used = false;
    std::uint8_t frac = 0;
    std::uint8_t pad = 0;        // digits before the point when zeros fill them up; 255: no digit before the point
    std::uint8_t plus = 0;
    std::uint8_t sign = 0;       // sign of the last distance: 0 none yet, 1 above, 2 below
    std::uint8_t frac_same = 3;  // the last two "digits after the point as before" answers
    std::uint8_t fallback = 0;   // how the last numeral no guess named was coded: 1 distance, 2 rank
    std::array<std::uint8_t, kSources> hits{};  // the last three answers of each exact guess
    std::int32_t ring = -1;      // its history, once it has been used often
    std::uint32_t uses = 0;
    std::int64_t last = 0;
    std::int64_t delta = 0;
    std::array<std::int64_t, kDrift> drift{};
    std::uint16_t low = 0;       // the lowest of its scores
    std::array<std::uint16_t, kPredictors> score{};  // 64 times the bit length of each prediction's latest misses
};

// The history of one lane, searched for a row length: a distance back at
// which the lane repeats its changes, as the values of a grid written row by
// row do; for a second one, the length of a layer of rows; and for a hidden
// grid of its values.
struct Ring {
    static constexpr std::size_t kSize = std::size_t{1} << 15;
    static constexpr std::size_t kMaxRow = 8192;
    static constexpr std::size_t kWindow = 512;
    static constexpr std::size_t kSpan = 2 * kMaxRow + kWindow + 2;  // the newest values a search looks at
    std::vector<std::int64_t> value;
    std::vector<std::uint8_t> frac;
    std::size_t count = 0;
    std::size_t next_search = 64;
    std::size_t row = 0, layer = 0;
    std::uint32_t den = 0;  // the hidden grid of the lane's values, 0: none found
    std::uint8_t den_frac = 0;
    std::uint16_t step_score = 6 * 64;  // 64 times the bit length of the latest distances in steps

    Ring() : value(kSize), frac(kSize) {}

    void push(std::int64_t v, int f)
    {
        value[count & (kSize - 1)] = v;
        frac[count & (kSize - 1)] = static_cast<std::uint8_t>(f);
        ++count;
    }

    // The value `back` >= 1 numerals ago, with `to` digits after the point.
    std::int64_t at(std::size_t back, int to) const
    {
        const std::size_t i = (count - back) & (kSize - 1);
        return rescale(value[i], frac[i], to);
    }

    void search()
    {
        next_search = count < 65536 ? count * 2 : count + 65536;
        const int f = frac[(count - 1) & (kSize - 1)];
        const std::size_t span = std::min(count, kSpan);
        std::vector<std::uint64_t> v(span);  // v[0] is the newest; sums of them wrap around
        for (std::size_t i = 0; i < span; ++i)
            v[i] = static_cast<std::uint64_t>(at(i + 1, f));
        // The coarsest grid that nearly all of the newest values lie on.
        den = 0;
        den_frac = static_cast<std::uint8_t>(f);
        if (f >= 3 && f <= 9) {
            const std::size_t probe = std::min<std::size_t>(span, 512);
            for (int n = 6; n <= 20 && den == 0; ++n)
                for (const std::uint32_t d : {(std::uint32_t{1} << n) - 1, std::uint32_t{1} << n}) {
                    if (static_cast<std::int64_t>(d) * 4 > kPow10[static_cast<std::size_t>(f)])
                        break;
                    std::size_t fit = 0;
                    for (std::size_t i = 0; i < probe; ++i) {
                        fit += on_grid(static_cast<std::int64_t>(v[i]), d, f);
                        if (i == 15 && fit < 15)
                            break;  // not this grid
                    }
                    if (fit * 64 >= probe * 63) {
                        den = d;
                        break;
                    }
                }
        }
        const auto bits = [](std::uint64_t x) { return static_cast<std::uint64_t>(bit_length(magnitude(static_cast<std::int64_t>(x)))); };
        // Costs are sums of bit lengths over the newest numerals, compared as
        // averages times 256. A distance is given up as soon as its sum passes
        // the best one's.
        const std::size_t w0 = std::min(kWindow, span > 2 ? span - 2 : 0);
        row = layer = 0;
        if (w0 < 32)
            return;
        std::uint64_t last = 0, line = 0;
        for (std::size_t i = 0; i < w0; ++i) {
            last += bits(v[i] - v[i + 1]);
            line += bits(v[i] - 2 * v[i + 1] + v[i + 2]);
        }
        std::uint64_t best = std::min(last, line) * 256 / w0;
        best = best > 64 ? best - 64 : 0;  // a row must gain a quarter of a bit
        const std::size_t limit = std::min(kMaxRow, span / 2);
        // The sum over the newest `w` values of the bit lengths of
        // a[j] - a[j + back], or a part of it that passes `bound`.
        const auto cost = [&bits](const std::vector<std::uint64_t>& a, std::size_t back, std::size_t w, std::uint64_t bound) {
            std::uint64_t sum = 0;
            const std::uint64_t* x = a.data();
            const std::uint64_t* y = a.data() + back;
            std::size_t i = 0;
            for (; i + 8 <= w && sum <= bound; i += 8)
                for (std::size_t j = i; j < i + 8; ++j)
                    sum += bits(x[j] - y[j]);
            for (; i < w && sum <= bound; ++i)
                sum += bits(x[i] - y[i]);
            return sum;
        };
        std::vector<std::uint64_t> steps(span - 1);  // each value less the one before it
        for (std::size_t i = 0; i + 1 < span; ++i)
            steps[i] = v[i] - v[i + 1];
        for (std::size_t r = 2; r <= limit; ++r) {
            const std::size_t w = std::min(kWindow, span - r - 1);
            if (w < 32)
                break;
            const std::uint64_t sum = cost(steps, r, w, best * w / 256);
            if (sum * 256 / w < best) {
                best = sum * 256 / w;
                row = r;
            }
        }
        if (row == 0)
            return;
        best = best > 64 ? best - 64 : 0;
        // The steps less those a row back; a layer is looked for among them.
        std::vector<std::uint64_t> bends(steps.size() - row);
        for (std::size_t i = 0; i < bends.size(); ++i)
            bends[i] = steps[i] - steps[i + row];
        for (std::size_t l = row + 1; l <= limit; ++l) {
            if (span < l + row + 2)
                break;
            const std::size_t w = std::min(kWindow, span - l - row - 1);
            if (w < 32)
                break;
            const std::uint64_t sum = cost(bends, l, w, best * w / 256);
            if (sum * 256 / w < best) {
                best = sum * 256 / w;
                layer = l;
            }
        }
    }
};

// The numeral that followed some numerals last time.
struct Follower {
    std::uint32_t check = 0;
    bool used = false;
    std::uint8_t frac = 0;
    std::uint8_t written = 0;  // digits before the point, and 32 for a plus sign
    std::int64_t value = 0;
};

// Marks the place of the latest use of every distinct value, to rank values
// by how lately they were used (a binary indexed tree of the marks).
struct Marks {
    std::vector<std::uint32_t> tree;
    std::uint32_t total = 0;
    int top = 0;

    void resize(std::size_t n)
    {
        tree.assign(n + 1, 0);
        top = bit_length(n);
    }
    void set(std::size_t pos)
    {
        ++total;
        for (std::size_t i = pos + 1; i < tree.size(); i += i & (~i + 1))
            ++tree[i];
    }
    void clear(std::size_t pos)
    {
        --total;
        for (std::size_t i = pos + 1; i < tree.size(); i += i & (~i + 1))
            --tree[i];
    }
    std::uint32_t upto(std::size_t pos) const  // marks at places 0..pos
    {
        std::uint32_t sum = 0;
        for (std::size_t i = pos + 1; i > 0; i -= i & (~i + 1))
            sum += tree[i];
        return sum;
    }
    std::size_t find(std::uint32_t k) const  // place of the k-th mark, k from 1 to total
    {
        std::size_t pos = 0;
        for (int b = top; b >= 0; --b) {
            const std::size_t next = pos + (std::size_t{1} << b);
            if (next < tree.size() && tree[next] < k) {
                pos = next;
                k -= tree[next];
            }
        }
        return pos;
    }
};

inline std::uint64_t hash_bytes(const std::uint8_t* p, std::size_t n, std::uint64_t seed)
{
    std::uint64_t h = 1469598103934665603ULL ^ (seed * 0x9E3779B97F4A7C15ULL);
    for (std::size_t i = 0; i < n; ++i)
        h = (h ^ p[i]) * 1099511628211ULL;
    h ^= h >> 29;
    h *= 0xBF58476D1CE4E5B9ULL;
    h ^= h >> 32;
    return h;
}

inline std::uint64_t hash_value(std::int64_t value, int frac, std::uint64_t seed)
{
    std::uint64_t h = (static_cast<std::uint64_t>(value) + 0x9E3779B97F4A7C15ULL * (seed + 1)) * 0xBF58476D1CE4E5B9ULL;
    h ^= h >> 31;
    h = (h + static_cast<std::uint64_t>(frac)) * 0x94D049BB133111EBULL;
    h ^= h >> 29;
    return h;
}

// How a numeral was written, as the model keeps it: digits before the point,
// and 32 for a plus sign.
constexpr std::uint8_t written(int width, int sign_char) { return static_cast<std::uint8_t>(width | (sign_char == 2 ? 32 : 0)); }

// The state of the coding of up to `numerals` numerals.
struct Model {
    // Slots of the adaptive bits.
    static constexpr std::size_t kFracSame = 0;                           // 4 lane states x lane found
    static constexpr std::size_t kFracTree = kFracSame + 8;               // a tree of 32
    static constexpr std::size_t kIsBest = kFracTree + 32;                // 16 classes x agreement x 8 lane histories
    static constexpr std::size_t kIsGuess = kIsBest + 256;                // kSources x 8 lane histories x agreement
    static constexpr std::size_t kIsRun = kIsGuess + kSources * 16;       // 16 run lengths x 4 misses x agreement
    static constexpr std::size_t kSign = kIsRun + 128;                    // 3 lane states x 2
    static constexpr std::size_t kSizeTree = kSign + 6;                   // 16 classes, trees of 64
    static constexpr std::size_t kTopBits = kSizeTree + 16 * 64;          // 64 bit lengths x 2 bits x bit before
    static constexpr std::size_t kByRank = kTopBits + 256;                // 3 lane states
    static constexpr std::size_t kRankTree = kByRank + 3;                 // a tree of 32
    static constexpr std::size_t kRankTop = kRankTree + 32;               // 32 bit lengths
    static constexpr std::size_t kMinusZero = kRankTop + 32;              // 1
    static constexpr std::size_t kPlus = kMinusZero + 1;                  // 4
    static constexpr std::size_t kWidthSame = kPlus + 4;                  // 5
    static constexpr std::size_t kWidthTree = kWidthSame + 5;             // a tree of 32
    static constexpr std::size_t kOnGrid = kWidthTree + 32;               // 1
    static constexpr std::size_t kStepSizeTree = kOnGrid + 1;             // 16 classes, trees of 64
    static constexpr std::size_t kSlots = kStepSizeTree + 16 * 64;
    static constexpr std::uint32_t kCounterLimit = 30;

    Counters bits{kSlots, kCounterLimit};
    std::array<std::vector<Lane>, kLanes> table;
    std::vector<Follower> after1, after2;
    std::vector<std::uint32_t> after4;  // place + 1 of the numeral that followed four numerals, by their hash
    std::uint64_t lane_mask = 0;        // each lane table has this many slots, less one
    std::uint64_t follow_mask = 0;      // so have the three tables of followers
    std::vector<std::unique_ptr<Ring>> rings;
    std::array<std::uint16_t, kPredictors> global_score{};
    std::array<std::int64_t, kBack> back_value{};
    std::array<std::uint8_t, kBack> back_frac{};
    int seen = 0;  // numerals before, up to kBack
    std::uint8_t last_frac = 0;
    std::size_t run_at = 0;  // place + 1 of the numeral the followed run offers next; 0: none
    std::size_t found = 0;   // place + 1 of the numeral that followed the last four numerals the time before
    int run_length = 0;      // numerals the run named in a row
    int run_misses = 0;      // numerals it has missed since

    // Every numeral so far, and the latest place of each distinct value.
    std::vector<std::int64_t> all_value;
    std::vector<std::uint8_t> all_frac;
    std::vector<std::uint8_t> all_written;
    std::vector<std::uint32_t> latest;  // open addressing: place + 1 of the latest use, by the hash of the value
    Marks marks;

    explicit Model(std::size_t numerals)
    {
        std::size_t lanes = 256;
        while (lanes < numerals / 4 && lanes < kMaxLaneSlots)
            lanes *= 2;
        lane_mask = lanes - 1;
        for (auto& t : table)
            t.resize(lanes);
        std::size_t follow = 1024;
        while (follow < numerals * 2 && follow < kMaxFollowSlots)
            follow *= 2;
        follow_mask = follow - 1;
        after1.resize(follow);
        after2.resize(follow);
        after4.assign(follow, 0);
        global_score.fill(24 * 64);
        global_score[kZero] = 20 * 64;
        all_value.reserve(numerals);
        all_frac.reserve(numerals);
        all_written.reserve(numerals);
        std::size_t slots = 1024;
        while (slots < numerals * 2)
            slots *= 2;
        latest.assign(slots, 0);
        marks.resize(numerals);
    }

    // Slot of a value in `latest`: the one that holds it, or the free one
    // where it would go.
    std::size_t find_latest(std::int64_t value, int frac) const
    {
        const std::size_t mask = latest.size() - 1;
        std::size_t at = static_cast<std::size_t>(hash_value(value, frac, 7)) & mask;
        while (latest[at] != 0) {
            const std::size_t place = latest[at] - 1;
            if (all_value[place] == value && all_frac[place] == frac)
                break;
            at = (at + 1) & mask;
        }
        return at;
    }

    template <class Coder>
    int bit(Coder& c, std::size_t slot, int value)
    {
        const int b = c.bit(value, std::clamp(bits.p(slot), 1, kProbabilityOne - 1));
        bits.update(slot, b);
        return b;
    }

    // A number of `n` bits through a binary tree of 2^n slots at `base`.
    template <class Coder>
    std::uint32_t tree(Coder& c, std::size_t base, int n, std::uint32_t v)
    {
        std::size_t node = 1;
        for (int i = n - 1; i >= 0; --i)
            node = node << 1 | static_cast<std::size_t>(bit(c, base + node, static_cast<int>((v >> i) & 1)));
        return static_cast<std::uint32_t>(node - (std::size_t{1} << n));
    }

    // `n` bits as they are.
    template <class Coder>
    std::uint64_t plain(Coder& c, std::uint64_t v, int n)
    {
        std::uint64_t value = 0;
        for (int i = n - 1; i >= 0; --i)
            value = value << 1 | static_cast<std::uint64_t>(c.bit(static_cast<int>((v >> i) & 1), kProbabilityOne / 2));
        return value;
    }
};

// Where a numeral stands in the skeleton: decides its lanes.
struct Place {
    std::size_t line_start = 0;      // first byte of the line
    std::size_t first_mark = 0;      // the line's first mark
    std::size_t prev_end = 0;        // one past the mark before, or the line start
    std::size_t mark = 0;
    std::uint32_t index = 0;         // marks before this one in the line
    std::uint32_t before = 256;      // the byte in front of the mark; 256 at the start of a line
    std::uint32_t before_count = 0;  // how many times that byte stood in the line before
};

inline void lane_keys(std::span<const std::uint8_t> skeleton, const Place& at, std::array<std::uint64_t, kLanes>& keys)
{
    const std::uint8_t* s = skeleton.data();
    const std::size_t head = std::min<std::size_t>(at.first_mark - at.line_start, 12);
    const std::size_t tail = std::min<std::size_t>(at.mark - at.prev_end, 16);
    const std::uint64_t where = (static_cast<std::uint64_t>(at.before) << 20) | std::min<std::uint32_t>(at.before_count, 0xFFFFF);
    keys[0] = hash_bytes(s + at.line_start, head, 0x1000000000ULL + where);
    keys[1] = hash_bytes(s, 0, 0x2000000000ULL + where);
    keys[2] = hash_bytes(s + at.mark - tail, tail, 0x3000000000ULL + (at.index == 0 ? 1 : 0));
    keys[3] = hash_bytes(s, 0, 0x4000000000ULL + at.before);
}

// Codes the numeral `n` at `at` (encoding) or reads it into `n` (decoding),
// and teaches the model; false when what is read is no numeral.
template <class Coder>
bool code_numeral(Model& m, Coder& c, std::span<const std::uint8_t> skeleton, const Place& at, Numeral& n)
{
    constexpr bool kEncodes = Coder::kEncodes;
    std::array<std::uint64_t, kLanes> keys;
    lane_keys(skeleton, at, keys);
    std::array<Lane*, kLanes> lane;
    Lane* first = nullptr;  // the lane whose best prediction has been closest
    for (std::size_t k = 0; k < kLanes; ++k) {
        Lane& slot = m.table[k][keys[k] & m.lane_mask];
        lane[k] = slot.used && slot.check == static_cast<std::uint32_t>(keys[k] >> 32) ? &slot : nullptr;
    }
    for (const std::size_t k : {std::size_t{0}, std::size_t{2}, std::size_t{1}, std::size_t{3}})
        if (lane[k] && (!first || lane[k]->low < first->low))
            first = lane[k];
    const int frac_guess = first ? first->frac : m.last_frac;

    // Predictions, all with `frac_guess` digits after the point.
    std::array<std::int64_t, kPredictors> guess{};
    std::array<bool, kPredictors> have{};
    for (std::size_t k = 0; k < kLanes; ++k)
        if (lane[k]) {
            const std::int64_t base = rescale(lane[k]->last, lane[k]->frac, frac_guess);
            guess[k] = base;
            guess[kLanes + k] = clamp_value(base + rescale(lane[k]->delta, lane[k]->frac, frac_guess));
            have[k] = have[kLanes + k] = true;
        }
    for (std::size_t j = 0; j < kBack && j < static_cast<std::size_t>(m.seen); ++j) {
        const std::int64_t back = rescale(m.back_value[j], m.back_frac[j], frac_guess);
        guess[2 * kLanes + j] = back;
        have[2 * kLanes + j] = true;
        if (first && j < kDrift) {
            guess[2 * kLanes + kBack + j] = clamp_value(back + rescale(first->drift[j], first->frac, frac_guess));
            have[2 * kLanes + kBack + j] = true;
        }
    }
    Ring* ring = lane[1] && lane[1]->ring >= 0 ? m.rings[static_cast<std::size_t>(lane[1]->ring)].get() : nullptr;
    if (ring && ring->row && ring->count > ring->row + 1) {
        const std::size_t r = ring->row, l = ring->layer;
        const std::int64_t plane = ring->at(1, frac_guess) + ring->at(r, frac_guess) - ring->at(r + 1, frac_guess);
        guess[kGridAt] = ring->at(r, frac_guess);
        guess[kGridAt + 1] = clamp_value(plane);
        have[kGridAt] = have[kGridAt + 1] = true;
        if (l && ring->count > l + r + 1) {
            const std::int64_t layer =
                ring->at(l, frac_guess) - ring->at(l + 1, frac_guess) - ring->at(l + r, frac_guess) + ring->at(l + r + 1, frac_guess);
            guess[kGridAt + 2] = clamp_value(plane + layer);
            have[kGridAt + 2] = true;
        }
    }
    guess[kZero] = 0;
    have[kZero] = true;

    // The predictions that did best in these lanes lately.
    std::array<std::uint32_t, kPredictors> total{};
    std::uint32_t lanes_found = 0;
    for (std::size_t k = 0; k < kLanes; ++k)
        if (lane[k]) {
            ++lanes_found;
            for (std::size_t j = 0; j < kPredictors; ++j)
                total[j] += lane[k]->score[j];
        }
    if (lanes_found == 0) {
        lanes_found = 1;
        for (std::size_t j = 0; j < kPredictors; ++j)
            total[j] = m.global_score[j];
    }
    int best = -1, second = -1;
    for (int j = 0; j < kPredictors; ++j) {
        if (!have[static_cast<std::size_t>(j)])
            continue;
        if (best < 0 || total[static_cast<std::size_t>(j)] < total[static_cast<std::size_t>(best)]) {
            second = best;
            best = j;
        } else if (second < 0 || total[static_cast<std::size_t>(j)] < total[static_cast<std::size_t>(second)]) {
            second = j;
        }
    }
    const auto ubest = static_cast<std::size_t>(best);
    // The second prediction should offer another value.
    if (second >= 0 && guess[static_cast<std::size_t>(second)] == guess[ubest]) {
        int other = -1;
        for (int j = 0; j < kPredictors; ++j) {
            const auto uj = static_cast<std::size_t>(j);
            if (have[uj] && guess[uj] != guess[ubest] && (other < 0 || total[uj] < total[static_cast<std::size_t>(other)]))
                other = j;
        }
        second = other;
    }
    // On a hidden grid the predictions move to its nearest value.
    const bool stepped = ring && ring->den != 0 && ring->den_frac == frac_guess;
    if (stepped) {
        if (grid_range(guess[ubest], frac_guess))
            guess[ubest] = from_step(to_step(guess[ubest], ring->den, frac_guess), ring->den, frac_guess);
        if (second >= 0) {
            std::int64_t& g = guess[static_cast<std::size_t>(second)];
            if (grid_range(g, frac_guess))
                g = from_step(to_step(g, ring->den, frac_guess), ring->den, frac_guess);
            if (g == guess[ubest])
                second = -1;
        }
    }
    const int expected = static_cast<int>(total[ubest] / lanes_found / 64);
    const auto cls = static_cast<std::size_t>(expected < 12 ? expected : 12 + std::min(3, (expected - 12) / 6));

    // Exact guesses: the next numeral of the earlier run being followed, what
    // followed the two numerals before, the best prediction, what followed
    // the one before, the second prediction.
    const std::uint64_t key1 = m.seen >= 1 ? hash_value(m.back_value[0], m.back_frac[0], 1) : 0;
    const std::uint64_t key2 = m.seen >= 2 ? hash_value(m.back_value[1], m.back_frac[1], 2) ^ (key1 * 0x9E3779B97F4A7C15ULL) : 0;
    Follower& follow1 = m.after1[key1 & m.follow_mask];
    Follower& follow2 = m.after2[key2 & m.follow_mask];
    std::array<std::int64_t, kSources> exact_value{};
    std::array<int, kSources> exact_frac{};
    std::array<int, kSources> exact_written{-1, -1, -1, -1, -1};  // how the offered numeral was written, when it stood somewhere
    std::array<bool, kSources> exact_have{};
    const std::size_t now = m.all_value.size();
    // A run that has just missed gives way to one the last four numerals point at.
    if (m.found != 0 && (m.run_at == 0 || (m.run_misses > 0 && m.found != m.run_at))) {
        m.run_at = m.found;
        m.run_length = 0;
        m.run_misses = 0;
    }
    if (m.run_at != 0 && m.run_at - 1 < now) {
        exact_value[0] = m.all_value[m.run_at - 1];
        exact_frac[0] = m.all_frac[m.run_at - 1];
        exact_written[0] = m.all_written[m.run_at - 1];
        exact_have[0] = true;
    }
    if (m.seen >= 2 && follow2.used && follow2.check == static_cast<std::uint32_t>(key2 >> 32)) {
        exact_value[1] = follow2.value;
        exact_frac[1] = follow2.frac;
        exact_written[1] = follow2.written;
        exact_have[1] = true;
    }
    exact_value[2] = guess[ubest];
    exact_frac[2] = frac_guess;
    exact_have[2] = true;
    if (m.seen >= 1 && follow1.used && follow1.check == static_cast<std::uint32_t>(key1 >> 32)) {
        exact_value[3] = follow1.value;
        exact_frac[3] = follow1.frac;
        exact_written[3] = follow1.written;
        exact_have[3] = true;
    }
    if (second >= 0) {
        exact_value[4] = guess[static_cast<std::size_t>(second)];
        exact_frac[4] = frac_guess;
        exact_have[4] = true;
    }
    std::array<bool, kSources> agreed{}, asked{};
    for (std::size_t a = 0; a < kSources; ++a) {
        if (!exact_have[a])
            continue;
        asked[a] = true;
        for (std::size_t b = 0; b < kSources; ++b)
            if (b != a && exact_have[b] && exact_value[b] == exact_value[a] && exact_frac[b] == exact_frac[a]) {
                agreed[a] = true;
                if (b < a)
                    asked[a] = false;  // the same value was offered already
            }
    }

    std::int64_t value = n.sign == 1 ? -static_cast<std::int64_t>(n.digits) : static_cast<std::int64_t>(n.digits);
    int frac = n.frac;
    int hit = -1;
    for (std::size_t a = 0; a < kSources && hit < 0; ++a) {
        if (!asked[a])
            continue;
        const int is = kEncodes && exact_value[a] == value && exact_frac[a] == frac ? 1 : 0;
        const std::size_t history = first ? first->hits[a] : 0;
        const auto run_state = static_cast<std::size_t>(std::min(m.run_length, 15) * 4 + std::min(m.run_misses, 3));
        const std::size_t slot = a == 0   ? Model::kIsRun + run_state * 2 + agreed[a]
                                 : a == 2 ? Model::kIsBest + (cls * 2 + agreed[a]) * 8 + history
                                          : Model::kIsGuess + (a * 8 + history) * 2 + agreed[a];
        if (m.bit(c, slot, is))
            hit = static_cast<int>(a);
    }
    int coded_by = 0;  // 1 distance, 2 rank
    int like = -1;     // how the same numeral was written where it was found
    if (hit >= 0) {
        value = exact_value[static_cast<std::size_t>(hit)];
        frac = exact_frac[static_cast<std::size_t>(hit)];
        like = exact_written[static_cast<std::size_t>(hit)];
    } else {
        // No guess named it: its rank among the values used lately, or its
        // distance from the best prediction, whichever looks shorter.
        std::uint32_t rank = 0;
        std::size_t rank_place = 0;
        bool known = false;
        std::int64_t distance = 0;
        if (kEncodes) {
            const std::size_t slot = m.find_latest(value, frac);
            known = m.latest[slot] != 0;
            if (known) {
                rank_place = m.latest[slot] - 1;
                rank = m.marks.total - m.marks.upto(rank_place);
            }
            distance = value - rescale(guess[ubest], frac_guess, frac);
            const int rank_cost = bit_length(std::uint64_t{rank} + 1) + 3;
            const int distance_cost = bit_length(magnitude(distance)) + 3 + (frac == frac_guess ? 0 : 4);
            known = known && rank_cost < distance_cost;
        }
        known = m.bit(c, Model::kByRank + (first ? first->fallback : 0), known ? 1 : 0) != 0;
        if (known) {
            coded_by = 2;
            const int bits = static_cast<int>(m.tree(c, Model::kRankTree, 5, static_cast<std::uint32_t>(bit_length(std::uint64_t{rank} + 1))));
            if (bits == 0)
                return false;
            std::uint32_t rest = 0;
            if (bits > 1) {
                const int low = bits - 2;  // bits under the modelled one
                const std::size_t slot = Model::kRankTop + static_cast<std::size_t>(bits);
                rest = static_cast<std::uint32_t>(m.bit(c, slot, static_cast<int>(((rank + 1) >> low) & 1)));
                if (low > 0)
                    rest = (rest << low) | static_cast<std::uint32_t>(m.plain(c, (rank + 1) & ((std::uint32_t{1} << low) - 1), low));
            }
            rank = ((std::uint32_t{1} << (bits - 1)) | rest) - 1;
            if (!kEncodes) {
                if (rank >= m.marks.total)
                    return false;
                rank_place = m.marks.find(m.marks.total - rank);
                value = m.all_value[rank_place];
                frac = m.all_frac[rank_place];
            }
            like = m.all_written[rank_place];
        } else {
            coded_by = 1;
            const std::size_t frac_state = first ? first->frac_same : 3;
            if (m.bit(c, Model::kFracSame + frac_state * 2 + (first ? 1 : 0), frac == frac_guess ? 0 : 1) == 0)
                frac = frac_guess;
            else
                frac = static_cast<int>(m.tree(c, Model::kFracTree, 5, static_cast<std::uint32_t>(frac)));
            if (frac > kMaxDigits)
                return false;
            std::int64_t from = rescale(guess[ubest], frac_guess, frac);
            // On a hidden grid the distance is counted in its steps, when the
            // value lies on it.
            bool in_steps = false;
            if (stepped && frac == frac_guess && grid_range(from, frac)) {
                in_steps = m.bit(c, Model::kOnGrid, kEncodes && on_grid(value, ring->den, frac) ? 0 : 1) == 0;
                if (in_steps) {
                    from = to_step(from, ring->den, frac);
                    if (kEncodes)
                        distance = to_step(value, ring->den, frac) - from;
                }
            }
            const std::size_t sign_slot = Model::kSign + static_cast<std::size_t>(first ? first->sign : 0) * 2 + (in_steps || cls > 2 ? 1 : 0);
            const int below = m.bit(c, sign_slot, distance < 0 ? 1 : 0);
            std::uint64_t size = magnitude(distance);
            const std::size_t size_tree =
                in_steps ? Model::kStepSizeTree + static_cast<std::size_t>(std::min(15, ring->step_score / 64)) * 64 : Model::kSizeTree + cls * 64;
            const int bits = static_cast<int>(m.tree(c, size_tree, 6, static_cast<std::uint32_t>(bit_length(size))));
            // The bits under the leading one: two through the model, the rest
            // as they are.
            std::uint64_t rest = 0;
            int left = bits - 1;
            for (std::size_t t = 0; t < 2 && left > 0; ++t) {
                --left;
                const std::size_t slot = Model::kTopBits + (static_cast<std::size_t>(bits) * 2 + t) * 2 + (t == 0 ? 0 : rest & 1);
                rest = rest << 1 | static_cast<std::uint64_t>(m.bit(c, slot, static_cast<int>((size >> left) & 1)));
            }
            if (left > 0)
                rest = rest << left | m.plain(c, size & ((std::uint64_t{1} << left) - 1), left);
            size = bits > 0 ? (std::uint64_t{1} << (bits - 1)) | rest : 0;
            // A value read must be one a numeral can have.
            if (size >= static_cast<std::uint64_t>(kLimit) * 2)
                return false;
            const std::int64_t moved = from + (below ? -static_cast<std::int64_t>(size) : static_cast<std::int64_t>(size));
            if (in_steps) {
                if (magnitude(moved) >= (std::uint64_t{1} << 32))
                    return false;
                value = from_step(moved, ring->den, frac);
            } else {
                value = moved;
            }
            if (magnitude(value) >= static_cast<std::uint64_t>(kLimit))
                return false;
        }
    }

    // How it is written: sign character and digits before the point.
    const std::uint64_t digits = magnitude(value);
    int sign_char = value < 0 ? 1 : 0;
    if (value == 0)
        sign_char = m.bit(c, Model::kMinusZero, n.sign == 1 ? 1 : 0) ? 1 : 0;
    if (sign_char == 0) {
        const auto plus_state = static_cast<std::size_t>(like >= 0 ? 2 + (like >> 5) : first ? first->plus : 0);
        sign_char = m.bit(c, Model::kPlus + plus_state, n.sign == 2 ? 1 : 0) ? 2 : 0;
    }
    const std::uint64_t whole = digits / static_cast<std::uint64_t>(kPow10[static_cast<std::size_t>(frac)]);
    int natural = 1;
    while (natural < kMaxDigits && whole >= static_cast<std::uint64_t>(kPow10[static_cast<std::size_t>(natural)]))
        ++natural;
    const int pad = first ? first->pad : 0;
    int width_guess = pad == 255 ? (whole == 0 && frac > 0 ? 0 : natural) : std::max(natural, pad);
    std::size_t width_state = pad == 0 ? 0 : pad == 255 ? 1 : 2;
    const int lane_width_guess = width_guess;
    if (like >= 0) {  // the same value: most likely written the same way
        width_guess = like & 31;
        width_state = width_guess == natural ? 3 : 4;
    }
    int width = n.width;
    if (m.bit(c, Model::kWidthSame + width_state, width == width_guess ? 0 : 1) == 0)
        width = width_guess;
    else
        width = static_cast<int>(m.tree(c, Model::kWidthTree, 5, static_cast<std::uint32_t>(width)));
    // Digits before the point: as many as the value has, or more, or none
    // before a point when the value is below 1.
    if (width + frac > kMaxDigits || (width < natural && !(width == 0 && whole == 0 && frac > 0)))
        return false;
    n.sign = static_cast<std::uint8_t>(sign_char);
    n.width = static_cast<std::uint8_t>(width);
    n.frac = static_cast<std::uint8_t>(frac);
    n.digits = digits;

    if (stepped && frac == frac_guess && grid_range(guess[ubest], frac) && on_grid(value, ring->den, frac)) {
        const std::int64_t steps = to_step(value, ring->den, frac) - to_step(guess[ubest], ring->den, frac);
        const auto far = static_cast<std::uint16_t>(64 * bit_length(magnitude(steps)));
        ring->step_score = static_cast<std::uint16_t>(ring->step_score - (ring->step_score >> 2) + (far >> 2));
    }
    // Teach the lanes how far each prediction was. A prediction that was not
    // there keeps its scores: `keep` is all ones for it.
    std::array<std::uint16_t, kPredictors> cost, keep;
    if (frac == frac_guess) {
        for (std::size_t j = 0; j < kPredictors; ++j)
            cost[j] = static_cast<std::uint16_t>(64 * bit_length(magnitude(value - guess[j])));
    } else {
        const int wide = std::max(frac, frac_guess);
        const std::int64_t value_wide = rescale(value, frac, wide);
        for (std::size_t j = 0; j < kPredictors; ++j)
            cost[j] = static_cast<std::uint16_t>(64 * bit_length(magnitude(value_wide - rescale(guess[j], frac_guess, wide))));
    }
    for (std::size_t j = 0; j < kPredictors; ++j)
        keep[j] = have[j] ? 0 : 0xFFFF;
    const auto learn = [&](std::array<std::uint16_t, kPredictors>& score, int rate) {
        std::uint16_t low = 0xFFFF;
        for (std::size_t j = 0; j < kPredictors; ++j) {
            const std::uint16_t old = score[j];
            const auto next = static_cast<std::uint16_t>(old - (old >> rate) + (cost[j] >> rate));
            score[j] = static_cast<std::uint16_t>((old & keep[j]) | (next & static_cast<std::uint16_t>(~keep[j])));
            low = std::min(low, score[j]);
        }
        return low;
    };
    const std::uint16_t global_low = learn(m.global_score, 5);
    const int new_pad = width == lane_width_guess ? pad : width == 0 ? 255 : width > natural ? width : 0;
    for (std::size_t k = 0; k < kLanes; ++k) {
        Lane& slot = m.table[k][keys[k] & m.lane_mask];
        if (!lane[k]) {
            slot = Lane{};
            slot.used = true;
            slot.check = static_cast<std::uint32_t>(keys[k] >> 32);
            slot.score = m.global_score;
            slot.low = global_low;
        } else {
            slot.delta = value - rescale(slot.last, slot.frac, frac);
            slot.low = learn(slot.score, 2);
            slot.frac_same = static_cast<std::uint8_t>(((slot.frac_same << 1) | (slot.frac == frac ? 1 : 0)) & 3);
        }
        for (std::size_t a = 0; a < kSources; ++a)
            if (exact_have[a])
                slot.hits[a] = static_cast<std::uint8_t>(((slot.hits[a] << 1) | (exact_value[a] == value && exact_frac[a] == frac ? 1 : 0)) & 7);
        if (coded_by == 1) {
            const std::int64_t miss = value - rescale(guess[ubest], frac_guess, frac);
            if (miss != 0)
                slot.sign = miss < 0 ? 2 : 1;
        }
        if (coded_by)
            slot.fallback = static_cast<std::uint8_t>(coded_by);
        slot.last = value;
        slot.frac = static_cast<std::uint8_t>(frac);
        for (std::size_t j = 0; j < kDrift; ++j)
            slot.drift[j] = j < static_cast<std::size_t>(m.seen) ? value - rescale(m.back_value[j], m.back_frac[j], frac) : 0;
        slot.pad = static_cast<std::uint8_t>(new_pad);
        slot.plus = sign_char == 2 ? 1 : 0;
        if (k == 1) {
            if (++slot.uses == 32 && slot.ring < 0 && m.rings.size() < kMaxRings) {
                slot.ring = static_cast<std::int32_t>(m.rings.size());
                m.rings.push_back(std::make_unique<Ring>());
            }
            if (slot.ring >= 0) {
                Ring& r = *m.rings[static_cast<std::size_t>(slot.ring)];
                r.push(value, frac);
                if (r.count >= r.next_search)
                    r.search();
            }
        }
    }
    // What follows the numerals before, and the list of values used lately.
    const std::uint8_t how = written(width, sign_char);
    if (m.seen >= 1)
        follow1 = Follower{static_cast<std::uint32_t>(key1 >> 32), true, static_cast<std::uint8_t>(frac), how, value};
    if (m.seen >= 2)
        follow2 = Follower{static_cast<std::uint32_t>(key2 >> 32), true, static_cast<std::uint8_t>(frac), how, value};
    // The run followed moves on; four misses in a row end it.
    if (exact_have[0]) {
        if (exact_value[0] == value && exact_frac[0] == frac) {
            ++m.run_length;
            m.run_misses = 0;
        } else {
            m.run_length = 0;
            ++m.run_misses;
        }
        ++m.run_at;
        if (m.run_misses >= 4)
            m.run_at = 0;
    } else {
        m.run_at = 0;
    }
    const std::size_t place = now;
    const std::size_t slot = m.find_latest(value, frac);
    if (m.latest[slot] != 0)
        m.marks.clear(m.latest[slot] - 1);
    m.all_value.push_back(value);
    m.all_frac.push_back(static_cast<std::uint8_t>(frac));
    m.all_written.push_back(how);
    m.latest[slot] = static_cast<std::uint32_t>(place + 1);
    m.marks.set(place);
    for (std::size_t j = kBack - 1; j > 0; --j) {
        m.back_value[j] = m.back_value[j - 1];
        m.back_frac[j] = m.back_frac[j - 1];
    }
    m.back_value[0] = value;
    m.back_frac[0] = static_cast<std::uint8_t>(frac);
    if (m.seen < kBack)
        ++m.seen;
    m.last_frac = static_cast<std::uint8_t>(frac);
    if (m.seen >= 4) {
        std::uint64_t key4 = 0;
        for (std::size_t j = 0; j < 4; ++j)
            key4 = (key4 ^ hash_value(m.back_value[j], m.back_frac[j], 40 + j)) * 0x9E3779B97F4A7C15ULL;
        std::uint32_t& entry = m.after4[(key4 >> 20) & m.follow_mask];
        m.found = entry;  // where the same four numerals stood last time
        entry = static_cast<std::uint32_t>(place + 2);
    }
    return true;
}

// Walks the skeleton and calls `at_mark(place)` for every mark, until it
// returns false; false when it did.
template <class F>
bool walk(std::span<const std::uint8_t> skeleton, std::uint8_t mark, F&& at_mark)
{
    Place at;
    bool line_has_mark = false;
    std::array<std::uint32_t, 256> count{}, stamp{};
    std::uint32_t line = 1;
    for (std::size_t i = 0; i < skeleton.size(); ++i) {
        const std::uint8_t ch = skeleton[i];
        if (ch == mark) {
            at.mark = i;
            if (!line_has_mark) {
                at.first_mark = i;
                line_has_mark = true;
            }
            if (i == at.line_start) {
                at.before = 256;
                at.before_count = 0;
            } else {
                const std::uint8_t b = skeleton[i - 1];
                at.before = b;
                at.before_count = stamp[b] == line ? count[b] : 0;
            }
            if (!at_mark(at))
                return false;
            at.prev_end = i + 1;
            ++at.index;
        }
        if (ch == '\n') {
            at.line_start = at.prev_end = i + 1;
            at.index = 0;
            line_has_mark = false;
            ++line;
        } else {
            if (stamp[ch] != line) {
                stamp[ch] = line;
                count[ch] = 0;
            }
            ++count[ch];
        }
    }
    return true;
}

}  // namespace number_detail

// An input with its numerals taken out.
struct NumberTransform {
    std::vector<std::uint8_t> skeleton;        // the input with the mark in place of every numeral taken
    std::uint8_t mark = 0;
    std::uint64_t numerals = 0;                // 0: none taken
    std::vector<std::uint8_t> code;            // the range code of the numerals
    std::vector<std::uint64_t> member_starts;  // those of the input, moved into the skeleton
};

// Takes the numerals out of `data` (see the top of this file) and codes them;
// none when `data` uses every byte value or holds few numerals. A numeral is
// not taken across one of `member_starts` (the starts of files joined into
// `data`, in order), and none from a joined file of few digits.
inline NumberTransform transform_numbers(std::span<const std::uint8_t> data, const std::vector<std::uint64_t>& member_starts)
{
    using namespace number_detail;
    NumberTransform out;
    const int mark = free_byte(data);
    if (mark < 0 || data.size() < kMinNumerals)
        return out;
    // The joined files, each taken as a whole or not at all.
    std::vector<std::size_t> bounds{0};
    for (const std::uint64_t s : member_starts)
        if (s > bounds.back() && s < data.size())
            bounds.push_back(static_cast<std::size_t>(s));
    bounds.push_back(data.size());
    std::vector<std::uint8_t> keep(data.size(), 0);
    std::vector<Numeral> numerals;
    out.skeleton.reserve(data.size());
    for (std::size_t b = 0; b + 1 < bounds.size(); ++b) {
        const std::size_t begin = bounds[b], end = bounds[b + 1];
        while (out.member_starts.size() < member_starts.size() && member_starts[out.member_starts.size()] <= begin)
            out.member_starts.push_back(out.skeleton.size());
        const std::span<const std::uint8_t> member = data.subspan(begin, end - begin);
        const auto digits = static_cast<std::size_t>(std::count_if(member.begin(), member.end(), is_digit));
        if (digits * kMinDigitShare < member.size()) {
            out.skeleton.insert(out.skeleton.end(), member.begin(), member.end());
            continue;
        }
        mark_kept_digits(data, begin, end, keep);
        for (std::size_t i = begin; i < end;) {
            Numeral n;
            const std::uint8_t ch = data[i];
            const std::size_t length = (is_digit(ch) && !keep[i]) || ch == '-' || ch == '+' || ch == '.' ? read_numeral(data, keep, i, end, n) : 0;
            if (length) {
                numerals.push_back(n);
                out.skeleton.push_back(static_cast<std::uint8_t>(mark));
                i += length;
            } else {
                out.skeleton.push_back(ch);
                ++i;
            }
        }
    }
    while (out.member_starts.size() < member_starts.size())
        out.member_starts.push_back(out.skeleton.size());
    if (numerals.size() < kMinNumerals)
        return out;
    RangeEncoder coder;
    std::unique_ptr<Model> model;
    std::size_t next = 0;
    const bool coded = walk(std::span<const std::uint8_t>(out.skeleton), static_cast<std::uint8_t>(mark), [&](const Place& at) {
        if (next % kModelNumerals == 0) {
            model.reset();  // before the next one takes its memory
            model = std::make_unique<Model>(std::min(numerals.size() - next, kModelNumerals));
        }
        return code_numeral(*model, coder, std::span<const std::uint8_t>(out.skeleton), at, numerals[next++]);
    });
    if (!coded)
        return out;  // never for numerals read from a text
    out.mark = static_cast<std::uint8_t>(mark);
    out.numerals = numerals.size();
    out.code = coder.finish();
    return out;
}

// Appends the table of the numerals of `t` to `out`.
inline void write_number_table(std::vector<std::uint8_t>& out, const NumberTransform& t)
{
    write_varint(out, t.skeleton.size());
    out.push_back(t.mark);
    write_varint(out, t.numerals);
    write_varint(out, t.code.size());
    out.insert(out.end(), t.code.begin(), t.code.end());
}

// The table of the numerals of an input, as read.
struct NumberTable {
    std::uint64_t skeleton_size = 0;
    std::uint64_t numerals = 0;
    std::uint8_t mark = 0;
    std::span<const std::uint8_t> code;
};

// Reads the table at `at` of an input of `output_size` bytes and moves `at`
// past it; false when it is not a valid one. A numeral is at least as long as
// its mark and at most kMaxDigits + 2 bytes.
inline bool read_number_table(std::span<const std::uint8_t> packed, std::size_t& at, std::size_t output_size, NumberTable& t)
{
    std::uint64_t code_size = 0;
    if (!read_varint(packed, at, t.skeleton_size) || t.skeleton_size == 0 || t.skeleton_size > output_size || at >= packed.size())
        return false;
    t.mark = packed[at++];
    if (!read_varint(packed, at, t.numerals) || t.numerals == 0 || t.numerals > t.skeleton_size ||
        output_size - t.skeleton_size > t.numerals * (number_detail::kMaxDigits + 1) || !read_varint(packed, at, code_size) ||
        code_size > packed.size() - at)
        return false;
    t.code = packed.subspan(at, static_cast<std::size_t>(code_size));
    at += static_cast<std::size_t>(code_size);
    return true;
}

// Writes into `output` the input whose skeleton and table of numerals are
// given; false when they do not fit it.
inline bool restore_numbers(const NumberTable& t, std::span<const std::uint8_t> skeleton, std::span<std::uint8_t> output)
{
    using namespace number_detail;
    if (static_cast<std::uint64_t>(std::count(skeleton.begin(), skeleton.end(), t.mark)) != t.numerals)
        return false;
    RangeDecoder coder(t.code);
    std::unique_ptr<Model> model;
    std::size_t next = 0, copied = 0, out = 0;
    const auto numerals = static_cast<std::size_t>(t.numerals);
    const bool walked = walk(skeleton, t.mark, [&](const Place& at) {
        const std::size_t plain = at.mark - copied;
        if (plain > output.size() - out)
            return false;
        std::copy_n(skeleton.begin() + static_cast<std::ptrdiff_t>(copied), plain, output.begin() + static_cast<std::ptrdiff_t>(out));
        out += plain;
        copied = at.mark + 1;
        if (next % kModelNumerals == 0) {
            model.reset();  // before the next one takes its memory
            model = std::make_unique<Model>(std::min(numerals - next, kModelNumerals));
        }
        ++next;
        Numeral n;
        return code_numeral(*model, coder, skeleton, at, n) && write_numeral(output, out, n);
    });
    if (!walked || coder.overrun() != 0 || skeleton.size() - copied != output.size() - out)
        return false;
    std::copy(skeleton.begin() + static_cast<std::ptrdiff_t>(copied), skeleton.end(), output.begin() + static_cast<std::ptrdiff_t>(out));
    return true;
}

}  // namespace flz::detail
