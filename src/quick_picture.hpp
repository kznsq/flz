// A quick coder for pictures: rows of samples of up to 16 bits, 1 to 4
// channels. It packs nearly as well as the adaptive coder of
// image_coding.hpp and unpacks some ten times as fast, as nothing is learned
// while unpacking: what the encoder found out about the picture stands at
// the start of the code.
//
// The channels of a pixel are coded one after the other, green first where
// there are three or more. Each sample is predicted as a weighted sum of its
// neighbours (left, above, above left, above right, two to the left, two
// above) and, after the first channel, of the first channel's samples here
// and around, after the second of the second's too. The weights are whole
// numbers of 1/4096, one set per channel, fitted by least squares to the
// picture; in the first row, which has none above, the neighbours above are
// taken to be the one to the left.
//
// A mosaic, the samples of a camera's sensor behind its colour filter, is
// coded likewise: its cells of two by two samples repeat, so a sample's own
// neighbours are those two columns and two rows away, and the other colours'
// samples around it take the part of the other channels. Each of the four
// places in a cell has weights and tables of its own.
//
// How far a sample is from its prediction is coded as a token: the distances
// 0, -1, 1, -2, ... 7, -8 are the tokens 0 to 15, longer ones share a token
// with those of the same bit length and the same bit below the leading one,
// and the bits left follow as they are. A token is coded by an asymmetric
// numeral system with 12-bit frequencies, in one of kContexts tables per
// channel chosen by the tokens of the samples around.
//
// Code: a varint with the size of the head and the head: the weights of
// every channel and the tables, through the range coder of model.hpp with
// adaptive bits; a varint with the number of 16-bit words of the tokens'
// code, its first state (4 bytes) and the words; then the plain bits, least
// significant first. All in whole numbers.
#pragma once

#include <algorithm>
#include <array>
#include <bit>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <span>
#include <type_traits>
#include <vector>

#include "code_filter.hpp"
#include "model.hpp"
#include "page_memory.hpp"

namespace flz::detail {

// The picture a quick code holds.
struct QuickLayout {
    std::uint32_t width = 0, height = 0;  // in pixels
    int channels = 1;                     // 1 to 4; in a mosaic 2, two neighbouring columns
    int bits = 8;                         // of a sample, 2 to 16
    bool mosaic = false;
    // An X-Trans mosaic: its 6 by 6 colours row by row (0 red, 1 green, 2
    // blue), a row's samples taken six at a time as the channels of a pixel.
    const std::uint8_t* pattern = nullptr;
};

namespace quick_detail {

inline constexpr int kWeightBits = 12;
inline constexpr std::int32_t kOne = 1 << kWeightBits;
inline constexpr std::int32_t kMostWeight = 1 << 15;  // the sizes of a channel's weights together: keeps the sums in 32 bits
inline constexpr int kFrequencyBits = 12;
inline constexpr std::uint32_t kFrequencies = std::uint32_t{1} << kFrequencyBits;
inline constexpr int kWholeTokens = 16;
inline constexpr int kTokens = kWholeTokens + 2 * 13;  // distances of up to 17 bits
inline constexpr int kContexts = 16;
inline constexpr std::uint32_t kStateFloor = std::uint32_t{1} << 16;
inline constexpr int kMostTaps = 15;


// The table of a token's neighbourhood, by the weighted sum of the tokens
// around (0 to 6 times the highest token): the boundaries between contexts
// grow by about half, and above 92, where tokens stand for bit lengths, by one bit.
inline constexpr std::array<std::uint8_t, 6 * kTokens> kContextOf = [] {
    constexpr std::array<int, kContexts - 1> from = {1, 2, 4, 7, 12, 19, 29, 42, 58, 76, 92, 104, 116, 130, 146};
    std::array<std::uint8_t, 6 * kTokens> c{};
    for (std::size_t s = 0; s < c.size(); ++s)
        for (const int f : from)
            c[s] = static_cast<std::uint8_t>(c[s] + (static_cast<int>(s) >= f ? 1 : 0));
    return c;
}();

// What the two kinds of pictures have of their own. kStep samples make a
// pixel; kSets sets of weights and of tables there are, set_at says which one
// the sample coded k-th of a pixel in row y takes. The neighbours of a sample
// form groups of one colour each, the first its own; left_of is the one of a
// group that the others are counted from.
template <int kChannels>
struct Picture {
    static constexpr int kStep = kChannels, kSets = kChannels, kTableSets = kSets;
    static constexpr bool kOneKind = false;
    static constexpr int table_of(int set) { return set; }

    static constexpr int kind_of(int k) { return std::min(k, 2); }
    static constexpr int set_at(std::size_t, int k) { return k; }
    static constexpr int kind_of_set(int set) { return kind_of(set); }
    // The channel coded k-th.
    static constexpr int channel_at(int k) { return kChannels >= 3 && k < 2 ? 1 - k : k; }
    static constexpr int taps(int kind) { return kind == 0 ? 6 : kind == 1 ? 11 : 15; }
    static constexpr int group_of(int tap) { return tap < 6 ? 0 : tap < 11 ? 1 : 2; }
    static constexpr int left_of(int group) { return group == 0 ? 0 : group == 1 ? 7 : 12; }
    // The plane through the neighbours to the left and above, and the first
    // channel's distance from its own.
    static constexpr std::array<int, kMostTaps> kPlane = {1, 1, -1, 0, 0, 0, 1, -1, -1, 1, 0, 0, 0, 0, 0};

    // The samples around the one coded k-th of a pixel, from the rows `l`
    // (the pixel's own), `a` (above) and `b` (two above) at the pixel. In the
    // first row the ones above are those to the left.
    template <int kKind, bool kFirstRow>
    static void gather(const std::int16_t* l, const std::int16_t* a, const std::int16_t* b, int k, int, std::int32_t* g)
    {
        const int c = channel_at(k);
        if constexpr (kFirstRow)
            a = b = l - kChannels;
        constexpr int right = kFirstRow ? 0 : kChannels, left = kFirstRow ? 0 : -kChannels;
        g[0] = l[c - kChannels];
        g[1] = a[c];
        g[2] = a[c + left];
        g[3] = a[c + right];
        g[4] = l[c - 2 * kChannels];
        g[5] = b[c];
        if constexpr (kKind >= 1) {
            constexpr int f = channel_at(0);
            g[6] = l[f];
            g[7] = l[f - kChannels];
            g[8] = a[f];
            g[9] = a[f + left];
            g[10] = a[f + right];
        }
        if constexpr (kKind >= 2) {
            constexpr int s = channel_at(1);
            g[11] = l[s];
            g[12] = l[s - kChannels];
            g[13] = a[s];
            g[14] = a[s + left];
        }
    }

    // The weighted sum of the tokens around the sample at `i`.
    template <int kKind>
    static int around(const std::uint8_t* l, const std::uint8_t* a, const std::uint8_t*, int i, int k)
    {
        int sum = (4 * l[i - kChannels] + 3 * a[i] + 2 * a[i - kChannels] + 2 * a[i + kChannels] + l[i - 2 * kChannels]) / 2;
        if constexpr (kKind >= 1)
            sum = (2 * sum + 6 * l[i - channel_at(k) + channel_at(k - 1)]) / 3;
        return sum;
    }

    // The rows above row y.
    static const std::int16_t* above(const std::int16_t*, const std::int16_t* a, std::size_t) { return a; }
    static const std::int16_t* above2(const std::int16_t*, const std::int16_t* a, const std::int16_t* b, std::size_t y) { return y == 1 ? a : b; }
};

struct Mosaic {
    static constexpr int kStep = 2, kSets = 4, kTableSets = kSets;
    static constexpr bool kOneKind = true;
    static constexpr int table_of(int set) { return set; }

    static constexpr int kind_of(int) { return 0; }
    static constexpr int set_at(std::size_t y, int k) { return static_cast<int>(y & 1) * 2 + k; }
    static constexpr int kind_of_set(int) { return 0; }
    static constexpr int channel_at(int k) { return k; }
    static constexpr int taps(int) { return 14; }
    static constexpr int group_of(int tap) { return tap < 5 ? 0 : tap < 9 ? 1 : tap < 12 ? 2 : 3; }
    static constexpr int left_of(int group) { return group == 0 ? 0 : group == 1 ? 6 : group == 2 ? 10 : 12; }
    static constexpr std::array<int, kMostTaps> kPlane = {1, 1, -1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0};

    // The own colour's samples to the left, above, above left, above right
    // and two to the left; the neighbours in the row and two rows above it;
    // those above in the column; those above in the columns beside.
    template <int kKind, bool kFirstRow>
    static void gather(const std::int16_t* l, const std::int16_t* a, const std::int16_t* b, int k, int, std::int32_t* g)
    {
        l += k;
        a += k;
        b += k;
        g[0] = l[-2];
        g[1] = b[0];
        g[2] = b[-2];
        g[3] = b[2];
        g[4] = l[-4];
        g[5] = l[-1];
        g[6] = l[-3];
        g[7] = b[-1];
        g[8] = b[1];
        g[9] = a[0];
        g[10] = a[-2];
        g[11] = a[2];
        g[12] = a[-1];
        g[13] = a[1];
    }

    template <int kKind>
    static int around(const std::uint8_t* l, const std::uint8_t* a, const std::uint8_t* b, int i, int)
    {
        return (4 * l[i - 2] + 3 * b[i] + 2 * l[i - 1] + 2 * a[i] + b[i + 2]) / 2;
    }

    // Where there is no row above of the same colours, the samples of this
    // row two and more to the left stand in.
    static const std::int16_t* above(const std::int16_t* l, const std::int16_t* a, std::size_t y) { return y == 0 ? l - 4 : a; }
    static const std::int16_t* above2(const std::int16_t* l, const std::int16_t*, const std::int16_t* b, std::size_t y) { return y < 2 ? l - 4 : b; }
};

// An X-Trans mosaic: its colours repeat every 6 rows and 6 columns, and each
// of the 36 places has weights of its own. A sample's neighbours are the 6
// nearest of its own colour and the 4 nearest of each other colour among
// those already coded in its row and the two above, at most 6 columns away
// (green: red, then blue; red and blue: green, then the third); the
// tables go by colour: red, blue, a green with a green beside it in its row,
// another green.
struct XTrans {
    static constexpr int kStep = 6, kSets = 36, kTableSets = 4;
    static constexpr bool kOneKind = true;
    struct Place {
        std::array<std::int8_t, 14> row{}, dx{};
        int table = 0;
    };
    using Places = std::array<Place, 36>;
    // The places of the pattern being coded on this thread.
    static inline thread_local const Places* places = nullptr;

    static constexpr int kind_of(int) { return 0; }
    static int set_at(std::size_t y, int k) { return static_cast<int>(y % 6) * 6 + k; }
    static constexpr int kind_of_set(int) { return 0; }
    static constexpr int channel_at(int k) { return k; }
    static constexpr int taps(int) { return 14; }
    static constexpr int group_of(int tap) { return tap < 6 ? 0 : tap < 10 ? 1 : 2; }
    static constexpr int left_of(int group) { return group == 0 ? 0 : group == 1 ? 6 : 10; }
    static constexpr std::array<int, kMostTaps> kPlane = {1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0};
    static int table_of(int set) { return (*places)[static_cast<std::size_t>(set)].table; }

    static Places places_of(const std::uint8_t* colours)
    {
        const auto colour = [&](int y, int x) { return static_cast<int>(colours[static_cast<std::size_t>(((y % 6 + 6) % 6) * 6 + (x % 6 + 6) % 6)]); };
        Places out;
        for (int py = 0; py < 6; ++py)
            for (int px = 0; px < 6; ++px) {
                std::array<std::vector<std::pair<int, std::pair<int, int>>>, 3> near;
                for (int dy = 0; dy <= 2; ++dy)
                    for (int dx = -6; dx <= 6; ++dx)
                        if (dy > 0 || dx < 0)
                            near[static_cast<std::size_t>(colour(py - dy, px + dx))].push_back({dy * dy + dx * dx, {dy, dx}});
                for (auto& list : near)
                    std::stable_sort(list.begin(), list.end(), [](const auto& a, const auto& b) { return a.first < b.first; });
                const int c = colour(py, px);
                Place& place = out[static_cast<std::size_t>(py * 6 + px)];
                int tap = 0;
                const auto take = [&](int of, int count) {
                    const auto& list = near[static_cast<std::size_t>(of)];
                    for (int i = 0; i < count; ++i, ++tap) {
                        const auto [dy, dx] = list.empty() ? std::pair{0, -1} : list[std::min<std::size_t>(static_cast<std::size_t>(i), list.size() - 1)].second;
                        place.row[static_cast<std::size_t>(tap)] = static_cast<std::int8_t>(dy);
                        place.dx[static_cast<std::size_t>(tap)] = static_cast<std::int8_t>(dx);
                    }
                };
                take(c, 6);
                take(c == 1 ? 0 : 1, 4);
                take(c == 1 ? 2 : 2 - c, 4);
                place.table = c == 0 ? 0 : c == 2 ? 1 : colour(py, px - 1) == 1 || colour(py, px + 1) == 1 ? 2 : 3;
            }
        return out;
    }

    template <int kKind, bool kFirstRow>
    static void gather(const std::int16_t* l, const std::int16_t* a, const std::int16_t* b, int k, int set, std::int32_t* g)
    {
        const Place& p = (*places)[static_cast<std::size_t>(set)];
        const std::int16_t* rows[3] = {l + k, a + k, b + k};
        for (std::size_t i = 0; i < 14; ++i)
            g[i] = rows[static_cast<std::size_t>(p.row[i])][p.dx[i]];
    }

    template <int kKind>
    static int around(const std::uint8_t* l, const std::uint8_t* a, const std::uint8_t*, int i, int)
    {
        return (4 * l[i - 1] + 3 * a[i] + 2 * l[i - 2] + 2 * a[i - 1] + a[i + 1]) / 2;
    }

    // In the first rows, the samples of this row two pixels and more to the
    // left stand in for the rows above.
    static const std::int16_t* above(const std::int16_t* l, const std::int16_t* a, std::size_t y) { return y == 0 ? l - 12 : a; }
    static const std::int16_t* above2(const std::int16_t* l, const std::int16_t* a, const std::int16_t* b, std::size_t y)
    {
        return y == 0 ? l - 12 : y == 1 ? a : b;
    }
};

template <class Shape, int kKind>
inline std::int32_t weigh(const std::int16_t* w, const std::int32_t* g)
{
    std::int32_t sum = kOne / 2;
    for (int i = 0; i < Shape::taps(kKind); ++i)
        sum += w[i] * g[i];
    return sum >> kWeightBits;
}

// A number to 31 bits: m times 2^e.
struct Number {
    std::int64_t m = 0;
    int e = 0;
};
inline Number number(std::int64_t m, int e = 0)
{
    if (m == 0)
        return {};
    const int over = std::bit_width(m < 0 ? 0 - static_cast<std::uint64_t>(m) : static_cast<std::uint64_t>(m)) - 31;
    return {over >= 0 ? m / (std::int64_t{1} << over) : m * (std::int64_t{1} << -over), e + over};
}
inline Number operator*(Number x, Number y) { return number(x.m * y.m, x.e + y.e); }
inline Number operator/(Number x, Number y) { return number(x.m * (std::int64_t{1} << 31) / y.m, x.e - y.e - 31); }
inline Number operator-(Number x, Number y)
{
    if (y.m == 0 || (x.m != 0 && x.e - y.e > 31))
        return x;
    if (x.m == 0 || y.e - x.e > 31)
        return {-y.m, y.e};
    return x.e >= y.e ? number(x.m * (std::int64_t{1} << (x.e - y.e)) - y.m, y.e) : number(x.m - y.m * (std::int64_t{1} << (y.e - x.e)), x.e);
}

// Solves the `count` equations whose symmetric matrix has `a` on and above
// its diagonal, for the neighbours but those of left_of, whose weights make
// each group's add up (see fit): the weights, in 1/4096. False when they
// come out too large.
template <class Shape>
bool solve(std::array<std::array<std::int64_t, kMostTaps>, kMostTaps>& a, std::array<std::int64_t, kMostTaps>& b, int count, std::int16_t* w)
{
    const auto n = static_cast<std::size_t>(count);
    std::array<std::array<Number, kMostTaps>, kMostTaps> m;
    std::array<Number, kMostTaps> r, x;
    Number trace;
    for (std::size_t i = 0; i < n; ++i) {
        for (std::size_t j = i; j < n; ++j)
            m[i][j] = m[j][i] = number(a[i][j]);
        r[i] = number(b[i]);
        trace = trace - number(-a[i][i]);
    }
    // A little more on the diagonal keeps equations that say nearly the same apart.
    const Number ridge = number(trace.m / count, trace.e - 23);
    // It also gives the equations left out (all 0) a solution: 0.
    for (std::size_t i = 0; i < n; ++i)
        m[i][i] = m[i][i] - number(-ridge.m, ridge.e) - number(-1);
    for (std::size_t i = 0; i < n; ++i) {
        if (m[i][i].m <= 0)
            return false;
        for (std::size_t j = i + 1; j < n; ++j) {
            const Number f = m[j][i] / m[i][i];
            for (std::size_t k = i; k < n; ++k)
                m[j][k] = m[j][k] - f * m[i][k];
            r[j] = r[j] - f * r[i];
        }
    }
    for (std::size_t i = n; i-- > 0;) {
        Number s = r[i];
        for (std::size_t k = i + 1; k < n; ++k)
            s = s - m[i][k] * x[k];
        x[i] = s / m[i][i];
        const int e = x[i].e + kWeightBits;
        // x has 31 bits: above 2^15 in 1/4096 is too large, under half is 0.
        if (x[i].m != 0 && e > -16)
            return false;
        const std::int64_t v = x[i].m == 0 || e < -32 ? 0 : (x[i].m + (std::int64_t{1} << (-e - 1))) >> -e;
        w[i] = static_cast<std::int16_t>(std::clamp<std::int64_t>(v, -32767, 32767));
    }
    std::int32_t sizes = 0;
    for (int group = 0; group <= Shape::group_of(count - 1); ++group) {
        std::int32_t left = group == 0 ? kOne : 0;
        const auto own = static_cast<std::size_t>(Shape::left_of(group));
        for (std::size_t i = 0; i < n; ++i)
            if (Shape::group_of(static_cast<int>(i)) == group && i != own) {
                left -= w[i];
                sizes += std::abs(static_cast<std::int32_t>(w[i]));
            }
        if (std::abs(left) > kMostWeight - 1)
            return false;
        w[own] = static_cast<std::int16_t>(left);
        sizes += std::abs(left);
    }
    return sizes <= kMostWeight;
}

using Weights = std::vector<std::array<std::int16_t, 16>>;

// What the encoder found out: the weights and, per table, the frequencies
// of the tokens (all 0 where the table is never used).
struct Head {
    Weights weights{};
    std::vector<std::array<std::uint16_t, kTokens>> tables;
};

// Codes the head; false when a decoded one is not valid.
template <class Shape, class Coder>
bool code_head(Coder& coder, Head& head)
{
    Counters bits(16 * 32 + 16 * 16, 60);
    const auto bit = [&](std::size_t slot, int b) {
        const int coded = coder.bit(b, std::clamp(bits.p(slot), 1, kProbabilityOne - 1));
        bits.update(slot, coded);
        return coded;
    };
    // A number of up to 15 bits: how many bits it has through the tree
    // `tree`, of 16 leaves, then those below the leading one as they are.
    const auto number_in = [&](std::size_t tree, std::uint32_t v, int& width) {
        const auto have = static_cast<std::uint32_t>(std::bit_width(v));
        std::size_t node = 1;
        for (int i = 3; i >= 0; --i)
            node = node << 1 | static_cast<std::size_t>(bit(tree * 16 + node, static_cast<int>((have >> i) & 1)));
        width = static_cast<int>(node - 16);
        if (width < 2)
            return static_cast<std::uint32_t>(width);
        return std::uint32_t{1} << (width - 1) | coder.plain(v, width - 1);
    };
    int width = 0;
    head.weights.resize(static_cast<std::size_t>(Shape::kSets));
    for (int set = 0; set < Shape::kSets; ++set) {
        std::int32_t sizes = 0;
        for (int i = 0; i < Shape::taps(Shape::kind_of_set(set)); ++i) {
            std::int16_t& w = head.weights[static_cast<std::size_t>(set)][static_cast<std::size_t>(i)];
            const auto size = static_cast<std::int32_t>(number_in(32 + static_cast<std::size_t>(i), static_cast<std::uint32_t>(std::abs(static_cast<std::int32_t>(w))), width));
            const bool below = size != 0 && coder.plain(w < 0 ? 1 : 0, 1) != 0;
            w = static_cast<std::int16_t>(below ? -size : size);
            sizes += size;
        }
        if (sizes > kMostWeight)
            return false;
    }
    head.tables.resize(static_cast<std::size_t>(Shape::kTableSets * kContexts));
    // The bit length of a frequency is coded knowing that of the same token
    // in the table before and that of the token before in this one.
    std::array<std::uint8_t, kTokens> before{};
    for (std::array<std::uint16_t, kTokens>& table : head.tables) {
        std::uint32_t sum = 0;
        int last = 0;
        for (std::size_t t = 0; t < table.size(); ++t) {
            const std::size_t tree = static_cast<std::size_t>(before[t]) * 2 + (last != 0 ? 1 : 0);
            table[t] = static_cast<std::uint16_t>(number_in(tree, table[t], width));
            before[t] = static_cast<std::uint8_t>(width);
            last = width;
            sum += table[t];
        }
        if (sum != 0 && sum != kFrequencies)
            return false;
    }
    return true;
}

// Frequencies for tokens that come `count` times: they add up to kFrequencies, with
// 1 or more for every token that comes at all.
inline std::array<std::uint16_t, kTokens> frequencies_of(const std::array<std::uint32_t, kTokens>& count)
{
    std::array<std::uint16_t, kTokens> f{};
    std::uint64_t total = 0;
    for (const std::uint32_t n : count)
        total += n;
    if (total == 0)
        return f;
    std::int64_t left = kFrequencies;
    for (std::size_t t = 0; t < f.size(); ++t)
        if (count[t] != 0) {
            f[t] = static_cast<std::uint16_t>(std::max<std::uint64_t>((std::uint64_t{count[t]} * kFrequencies + total / 2) / total, 1));
            left -= f[t];
        }
    // What is left over or missing goes to or comes from the largest.
    while (left != 0) {
        std::uint16_t& most = *std::max_element(f.begin(), f.end());
        const std::int64_t step = left > 0 ? left : std::max<std::int64_t>(left, -std::int64_t{most} / 8 - (most > 1 ? 1 : 0));
        most = static_cast<std::uint16_t>(most + step);
        left -= step;
    }
    return f;
}

// Three rows of samples, counted from the middle of their range, with three
// pixels before and one after each, and three rows of tokens likewise.
struct Rows {
    Rows(std::size_t width, int channels)
        : samples((width + 4) * static_cast<std::size_t>(channels) * 3, 0), tokens((width + 4) * static_cast<std::size_t>(channels) * 3, 0),
          stride((width + 4) * static_cast<std::size_t>(channels)), before(3 * static_cast<std::size_t>(channels))
    {
    }
    std::int16_t* row(std::size_t y) { return samples.data() + y % 3 * stride + before; }
    std::uint8_t* token_row(std::size_t y) { return tokens.data() + y % 3 * stride + before; }

    std::vector<std::int16_t> samples;
    std::vector<std::uint8_t> tokens;
    std::size_t stride, before;
};

// The pixels before row y: copies of the pixel above the first one, in the
// last row of the same colours.
template <class Shape>
void start_row(Rows& rows, std::size_t y)
{
    constexpr std::size_t kBack = std::is_same_v<Shape, Mosaic> ? 2 : 1;
    std::int16_t* l = rows.row(y);
    const std::int16_t* a = rows.row(y + 3 - kBack);
    for (int i = 0; i < Shape::kStep; ++i)
        l[i - Shape::kStep] = l[i - 2 * Shape::kStep] = l[i - 3 * Shape::kStep] = y < kBack ? std::int16_t{0} : a[i];
}
// The pixel after a row: a copy of its last one.
template <class Shape>
void end_row(std::int16_t* l, std::size_t samples)
{
    for (std::size_t i = 0; i < static_cast<std::size_t>(Shape::kStep); ++i)
        l[samples + i] = l[samples + i - static_cast<std::size_t>(Shape::kStep)];
}

// Calls f<kind>(k) for the samples of a pixel in the order they are coded.
template <class Shape, class F>
inline void each_sample(F&& f)
{
    if constexpr (Shape::kOneKind) {
        for (int k = 0; k < Shape::kStep; ++k)
            f.template operator()<0>(k);
    } else {
        f.template operator()<0>(0);
        if constexpr (Shape::kStep > 1)
            f.template operator()<1>(1);
        for (int k = 2; k < Shape::kStep; ++k)
            f.template operator()<2>(k);
    }
}

// Fits the weights to the picture that `read` gives a row of at a time.
template <class Shape, class Read>
void fit(const QuickLayout& layout, Read&& read, Weights& weights)
{
    using Matrix = std::array<std::array<std::int64_t, kMostTaps>, kMostTaps>;
    using Vector = std::array<std::int64_t, kMostTaps>;
    std::array<Matrix, Shape::kSets> a{};
    std::array<Vector, Shape::kSets> b{};
    weights.assign(static_cast<std::size_t>(Shape::kSets), {});
    // Every step-th pixel, so that the sums of at most 2^17 products of 34
    // bits and a weight of 10 bits fit.
    const std::uint64_t pixels = std::uint64_t{layout.width} * layout.height;
    const std::uint64_t step = std::max<std::uint64_t>((pixels + (std::uint64_t{1} << 17) - 1) >> 17, 2);
    const int fine = std::max(layout.bits - 10, 0);
    Rows rows(layout.width, Shape::kStep);
    const std::size_t width = layout.width;
    for (std::size_t y = 0; y < layout.height; ++y) {
        start_row<Shape>(rows, y);
        std::int16_t* l = rows.row(y);
        read(y, l);
        end_row<Shape>(l, width * static_cast<std::size_t>(Shape::kStep));
        if (y == 0 && layout.height > 1)
            continue;
        const std::int16_t *up = Shape::above(l, rows.row(y + 2), y), *up2 = Shape::above2(l, up, rows.row(y + 1), y);
        const auto pixel = [&]<bool kFirstRow>(std::size_t x) {
            const std::size_t at = x * static_cast<std::size_t>(Shape::kStep);
            each_sample<Shape>([&]<int kKind>(int k) {
                constexpr int kTaps = Shape::taps(kKind);
                std::array<std::int32_t, kMostTaps> g;
                Shape::template gather<kKind, kFirstRow>(l + at, up + at, up2 + at, k, Shape::set_at(y, k), g.data());
                // Pixels on edges count less: they miss by much whatever the weights.
                const std::int32_t texture = std::abs(g[0] - g[2]) + std::abs(g[1] - g[2]) + std::abs(g[1] - g[3]);
                const std::int64_t counts = 4096 / (4 + (texture >> fine));
                // Fitted are the distances from one sample of each group: the
                // weights of the own colour's samples add up to one, those of
                // another's to nothing, whatever the picture's brightness. The
                // samples counted from take what the others leave.
                const std::int64_t target = l[at + static_cast<std::size_t>(Shape::channel_at(k))] - g[0];
                std::array<std::int32_t, 4> from{};
                for (int i = 0; i < kTaps; ++i)
                    if (Shape::left_of(Shape::group_of(i)) == i)
                        from[static_cast<std::size_t>(Shape::group_of(i))] = g[static_cast<std::size_t>(i)];
                for (int i = 0; i < kTaps; ++i)
                    g[static_cast<std::size_t>(i)] -= from[static_cast<std::size_t>(Shape::group_of(i))];
                const auto set = static_cast<std::size_t>(Shape::set_at(y, k));
                Matrix& m = a[set];
                Vector& v = b[set];
                for (std::size_t i = 0; i < static_cast<std::size_t>(kTaps); ++i) {
                    const std::int64_t d = counts * g[i];
                    v[i] += d * target;
                    for (std::size_t j = i; j < static_cast<std::size_t>(kTaps); ++j)
                        m[i][j] += d * g[j];
                }
            });
        };
        for (std::size_t x = static_cast<std::size_t>(y * 7 % step); x < width; x += static_cast<std::size_t>(step))
            if (y == 0)
                pixel.template operator()<true>(x);
            else
                pixel.template operator()<false>(x);
    }
    for (std::size_t set = 0; set < static_cast<std::size_t>(Shape::kSets); ++set) {
        std::int16_t* w = weights[set].data();
        const int count = Shape::taps(Shape::kind_of_set(static_cast<int>(set)));
        if (!solve<Shape>(a[set], b[set], count, w)) {
            weights[set] = {};
            for (int i = 0; i < count; ++i)
                w[i] = static_cast<std::int16_t>(Shape::kPlane[static_cast<std::size_t>(i)] * kOne);
        }
    }
}

template <class Shape, class Read>
std::vector<std::uint8_t> encode(const QuickLayout& layout, Read&& read)
{
    Head head;
    fit<Shape>(layout, read, head.weights);
    const std::size_t width = layout.width, samples = width * static_cast<std::size_t>(Shape::kStep);
    const std::int32_t half = std::int32_t{1} << (layout.bits - 1);
    // The tokens with their tables, and the plain bits.
    std::vector<std::uint8_t> tokens, contexts, plain;
    tokens.reserve(samples * layout.height);
    contexts.reserve(samples * layout.height);
    std::vector<std::array<std::uint32_t, kTokens>> counts(static_cast<std::size_t>(Shape::kTableSets * kContexts));
    std::uint64_t waiting = 0;
    int waits = 0;
    Rows rows(width, Shape::kStep);
    for (std::size_t y = 0; y < layout.height; ++y) {
        start_row<Shape>(rows, y);
        std::int16_t* l = rows.row(y);
        read(y, l);
        end_row<Shape>(l, samples);
        const std::int16_t *up = Shape::above(l, rows.row(y + 2), y), *up2 = Shape::above2(l, up, rows.row(y + 1), y);
        std::uint8_t* tl = rows.token_row(y);
        const std::uint8_t *ta = rows.token_row(y + 2), *tb = rows.token_row(y + 1);
        const auto row = [&]<bool kFirstRow>() {
            for (std::size_t at = 0; at < samples; at += static_cast<std::size_t>(Shape::kStep))
                each_sample<Shape>([&]<int kKind>(int k) {
                    std::array<std::int32_t, kMostTaps> g;
                    const int set = Shape::set_at(y, k);
                    Shape::template gather<kKind, kFirstRow>(l + at, up + at, up2 + at, k, set, g.data());
                    const std::int32_t p = std::clamp(weigh<Shape, kKind>(head.weights[static_cast<std::size_t>(set)].data(), g.data()), -half, half - 1);
                    const int i = static_cast<int>(at) + Shape::channel_at(k);
                    const std::int32_t d = l[i] - p;
                    const std::uint32_t u = d < 0 ? static_cast<std::uint32_t>(-d) * 2 - 1 : static_cast<std::uint32_t>(d) * 2;
                    std::uint32_t token = u;
                    if (u >= kWholeTokens) {
                        const int below = std::bit_width(u) - 2;
                        token = static_cast<std::uint32_t>(kWholeTokens + (below - 3) * 2) + ((u >> below) & 1);
                        waiting |= static_cast<std::uint64_t>(u & ((std::uint32_t{1} << below) - 1)) << waits;
                        waits += below;
                        for (; waits >= 8; waits -= 8, waiting >>= 8)
                            plain.push_back(static_cast<std::uint8_t>(waiting));
                    }
                    const std::size_t context = static_cast<std::size_t>(Shape::table_of(set) * kContexts) +
                                                kContextOf[static_cast<std::size_t>(Shape::template around<kKind>(tl, ta, tb, i, k))];
                    tl[i] = static_cast<std::uint8_t>(token);
                    tokens.push_back(static_cast<std::uint8_t>(token));
                    contexts.push_back(static_cast<std::uint8_t>(context));
                    ++counts[context][token];
                });
        };
        if (y == 0)
            row.template operator()<true>();
        else
            row.template operator()<false>();
    }
    if (waits > 0)
        plain.push_back(static_cast<std::uint8_t>(waiting));
    for (const std::array<std::uint32_t, kTokens>& count : counts)
        head.tables.push_back(frequencies_of(count));
    std::vector<std::array<std::uint16_t, kTokens>> starts(head.tables.size());
    for (std::size_t c = 0; c < starts.size(); ++c)
        for (std::size_t t = 1; t < starts[c].size(); ++t)
            starts[c][t] = static_cast<std::uint16_t>(starts[c][t - 1] + head.tables[c][t - 1]);
    // The tokens from the last to the first, so that they come out from the first.
    std::uint32_t state = kStateFloor;
    std::vector<std::uint16_t> words;
    for (std::size_t i = tokens.size(); i-- > 0;) {
        const std::uint32_t f = head.tables[contexts[i]][tokens[i]];
        if (state >= static_cast<std::uint64_t>(f) << (32 - kFrequencyBits)) {
            words.push_back(static_cast<std::uint16_t>(state));
            state >>= 16;
        }
        state = (state / f << kFrequencyBits) + state % f + starts[contexts[i]][tokens[i]];
    }
    RangeEncoder coder;
    (void)code_head<Shape>(coder, head);
    const std::vector<std::uint8_t> first = coder.finish();
    std::vector<std::uint8_t> out;
    out.reserve(first.size() + 2 * words.size() + plain.size() + 16);
    write_varint(out, first.size());
    out.insert(out.end(), first.begin(), first.end());
    write_varint(out, words.size());
    for (int i = 0; i < 32; i += 8)
        out.push_back(static_cast<std::uint8_t>(state >> i));
    for (std::size_t i = words.size(); i-- > 0;) {
        out.push_back(static_cast<std::uint8_t>(words[i]));
        out.push_back(static_cast<std::uint8_t>(words[i] >> 8));
    }
    out.insert(out.end(), plain.begin(), plain.end());
    return out;
}

// Bytes read from the front. Before a row that may need more than are left,
// what is left moves to a buffer with zeros after it.
class Source {
public:
    explicit Source(std::span<const std::uint8_t> data) : at_(data.data()), end_(data.data() + data.size()) {}
    void need(std::size_t bytes)
    {
        if (static_cast<std::size_t>(end_ - at_) >= bytes)
            return;
        std::vector<std::uint8_t> last(at_, end_);
        const std::size_t left = last.size();
        last.resize(bytes, 0);
        last_.swap(last);
        at_ = last_.data();
        end_ = at_ + left;
    }
    const std::uint8_t* at() const { return at_; }
    // Moves on to `to`; false past the end of the data.
    bool move(const std::uint8_t* to)
    {
        if (to > end_)
            return false;
        at_ = to;
        return true;
    }
    bool done() const { return at_ == end_; }

private:
    const std::uint8_t *at_, *end_;
    std::vector<std::uint8_t> last_;
};

template <class Shape, class Write>
bool decode(std::span<const std::uint8_t> code, const QuickLayout& layout, Write&& write)
{
    std::size_t at = 0;
    std::uint64_t head_size = 0, words = 0;
    if (!read_varint(code, at, head_size) || head_size > code.size() - at)
        return false;
    Head head;
    {
        RangeDecoder coder(code.subspan(at, static_cast<std::size_t>(head_size)));
        if (!code_head<Shape>(coder, head) || coder.overrun() != 0)
            return false;
    }
    at += static_cast<std::size_t>(head_size);
    if (!read_varint(code, at, words) || code.size() - at < 4 || words > (code.size() - at - 4) / 2)
        return false;
    std::uint32_t state = 0;
    for (int i = 0; i < 32; i += 8)
        state |= std::uint32_t{code[at++]} << i;
    Source ans(code.subspan(at, 2 * static_cast<std::size_t>(words))), bits(code.subspan(at + 2 * static_cast<std::size_t>(words)));
    // Per table and value of the state's low bits: the token (6 bits), its
    // frequency less 1 (12) and the value's place among the token's (12). A
    // table never used reads as if every token were 0.
    PageVector<std::uint32_t> lookup(head.tables.size() << kFrequencyBits);
    for (std::size_t c = 0; c < head.tables.size(); ++c) {
        std::uint32_t* entry = &lookup[c << kFrequencyBits];
        std::uint32_t filled = 0;
        for (std::uint32_t t = 0; t < kTokens; ++t)
            for (std::uint32_t i = 0; i < head.tables[c][t]; ++i)
                entry[filled++] = t | (std::uint32_t{head.tables[c][t]} - 1) << 6 | i << 18;
        for (; filled < kFrequencies; ++filled)
            entry[filled] = (kFrequencies - 1) << 6 | filled << 18;
    }
    const std::size_t width = layout.width, samples = width * static_cast<std::size_t>(Shape::kStep);
    const std::int32_t half = std::int32_t{1} << (layout.bits - 1);
    Rows rows(width, Shape::kStep);
    std::uint64_t buffer = 0;
    int held = 0;
    for (std::size_t y = 0; y < layout.height; ++y) {
        start_row<Shape>(rows, y);
        std::int16_t* l = rows.row(y);
        const std::int16_t *up = Shape::above(l, rows.row(y + 2), y), *up2 = Shape::above2(l, up, rows.row(y + 1), y);
        std::uint8_t* tl = rows.token_row(y);
        const std::uint8_t *ta = rows.token_row(y + 2), *tb = rows.token_row(y + 1);
        // A sample takes a word and 15 plain bits at most.
        ans.need(2 * samples);
        bits.need(2 * samples + 8);
        const std::uint8_t *word = ans.at(), *next = bits.at();
        const auto row = [&]<bool kFirstRow>() {
            for (std::size_t pixel = 0; pixel < samples; pixel += static_cast<std::size_t>(Shape::kStep))
                each_sample<Shape>([&]<int kKind>(int k) {
                    std::array<std::int32_t, kMostTaps> g;
                    const int set = Shape::set_at(y, k);
                    Shape::template gather<kKind, kFirstRow>(l + pixel, up + pixel, up2 + pixel, k, set, g.data());
                    const std::int32_t p = std::clamp(weigh<Shape, kKind>(head.weights[static_cast<std::size_t>(set)].data(), g.data()), -half, half - 1);
                    const int i = static_cast<int>(pixel) + Shape::channel_at(k);
                    const std::size_t context = static_cast<std::size_t>(Shape::table_of(set) * kContexts) +
                                                kContextOf[static_cast<std::size_t>(Shape::template around<kKind>(tl, ta, tb, i, k))];
                    const std::uint32_t e = lookup[(context << kFrequencyBits) + (state & (kFrequencies - 1))];
                    state = (((e >> 6) & (kFrequencies - 1)) + 1) * (state >> kFrequencyBits) + (e >> 18);
                    if (state < kStateFloor) {
                        state = state << 16 | std::uint32_t{word[0]} | std::uint32_t{word[1]} << 8;
                        word += 2;
                    }
                    std::uint32_t u = e & 63;
                    tl[i] = static_cast<std::uint8_t>(u);
                    if (u >= kWholeTokens) {
                        const int below = static_cast<int>(u - kWholeTokens) / 2 + 3;
                        if (held < below) {
                            for (int n = 0; n < 4; ++n, held += 8)
                                buffer |= std::uint64_t{*next++} << held;
                        }
                        u = (2 | (u & 1)) << below | (static_cast<std::uint32_t>(buffer) & ((std::uint32_t{1} << below) - 1));
                        buffer >>= below;
                        held -= below;
                    }
                    const std::int32_t d = (u & 1) != 0 ? -static_cast<std::int32_t>((u + 1) >> 1) : static_cast<std::int32_t>(u >> 1);
                    l[i] = static_cast<std::int16_t>(std::clamp(p + d, -half, half - 1));
                });
        };
        if (y == 0)
            row.template operator()<true>();
        else
            row.template operator()<false>();
        end_row<Shape>(l, samples);
        // Whole bytes read ahead go back.
        next -= held / 8;
        held %= 8;
        buffer &= (std::uint64_t{1} << held) - 1;
        if (!ans.move(word) || !bits.move(next))
            return false;
        write(y, static_cast<const std::int16_t*>(l));
    }
    return state == kStateFloor && buffer == 0 && ans.done() && bits.done();
}

}  // namespace quick_detail

// Whether the quick coder takes a picture of this layout.
inline bool quick_takes(const QuickLayout& layout)
{
    if (layout.pattern != nullptr)
        return layout.width > 0 && layout.height > 0 && !layout.mosaic && layout.channels == 6 && layout.bits >= 2 && layout.bits <= 16;
    return layout.width > 0 && layout.height > 0 && layout.channels >= 1 && layout.channels <= 4 && layout.bits >= 2 && layout.bits <= 16 &&
           (!layout.mosaic || layout.channels == 2);
}

// The quick code of a picture; `read(y, row)` writes the samples of row y,
// less half their range each, at `row`, and may be asked for a row again.
template <class Read>
std::vector<std::uint8_t> encode_quick(const QuickLayout& layout, Read&& read)
{
    using namespace quick_detail;
    if (layout.pattern != nullptr) {
        const XTrans::Places places = XTrans::places_of(layout.pattern);
        XTrans::places = &places;
        std::vector<std::uint8_t> code = encode<XTrans>(layout, read);
        XTrans::places = nullptr;
        return code;
    }
    if (layout.mosaic)
        return encode<Mosaic>(layout, read);
    switch (layout.channels) {
    case 1:
        return encode<Picture<1>>(layout, read);
    case 2:
        return encode<Picture<2>>(layout, read);
    case 3:
        return encode<Picture<3>>(layout, read);
    default:
        return encode<Picture<4>>(layout, read);
    }
}

// Decodes a quick code: `write(y, row)` is given the samples of every row in
// turn, less half their range each. False when the code does not fit the
// layout.
template <class Write>
bool decode_quick(std::span<const std::uint8_t> code, const QuickLayout& layout, Write&& write)
{
    if (!quick_takes(layout))
        return false;
    using namespace quick_detail;
    if (layout.pattern != nullptr) {
        const XTrans::Places places = XTrans::places_of(layout.pattern);
        XTrans::places = &places;
        const bool good = decode<XTrans>(code, layout, write);
        XTrans::places = nullptr;
        return good;
    }
    if (layout.mosaic)
        return decode<Mosaic>(code, layout, write);
    switch (layout.channels) {
    case 1:
        return decode<Picture<1>>(code, layout, write);
    case 2:
        return decode<Picture<2>>(code, layout, write);
    case 3:
        return decode<Picture<3>>(code, layout, write);
    default:
        return decode<Picture<4>>(code, layout, write);
    }
}

}  // namespace flz::detail
