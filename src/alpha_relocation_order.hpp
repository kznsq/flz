// The order of the relocation table (.rel.dyn) of ECOFF programs for Alpha
// processors.
//
// The linker makes a list of all relocated words, an empty entry first, and
// sorts it by symbol with Version 7's quicksort, which is not stable. The list
// goes from object file to object file: the object's words of .rdata, then of
// .data, then of .sdata, each by address. Every section is in the order of the
// object files, too, so the list is told by the places among the .rdata words
// where runs of words of the other sections stand. Unpacking puts the list
// together and sorts it; packing has to look for the runs (class Search).
#pragma once

#include <algorithm>
#include <array>
#include <bit>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <span>
#include <utility>
#include <vector>

namespace flz::detail {
namespace relocation_order_detail {

using Bytes = std::vector<std::uint8_t>;
using Indexes = std::vector<std::uint32_t>;
constexpr std::uint32_t kNone = ~std::uint32_t{0};

// The kinds of sections a relocated word lies in; words of any other section
// count as kSmall.
enum Part : std::uint8_t { kConstants, kUnwind, kData, kSmall, kParts };  // .rdata, .xdata, .data, .sdata

// A relocated word. `section` and `target` number the sections of the program
// from 1: where the word lies and where its content points to (0: nowhere).
// Only the search for the runs uses content and target.
struct Word {
    std::uint64_t place = 0, content = 0;
    std::uint32_t symbol = 0;
    Part part = kSmall;
    std::uint8_t section = 0, target = 0;
    bool strings = false;  // the target is .rconst, whose pointers go up from object to object nearly without exception
};

struct OrderStreams {
    Bytes& runs;    // for every table how it is coded, then part and length of every run
    Bytes& places;  // where the runs stand
    Bytes& fixes;   // corrections of tables whose list was not found
};

struct Key {
    std::uint32_t symbol, id;
};

// One pass over [first, last) with the pivot in the middle: smaller ones before
// it, greater ones after it, the equal ones around it. Returns the first and
// the last of the equal ones.
inline std::pair<Key*, Key*> part_range(Key* first, Key* last)
{
    Key *high = first + (last - first) / 2, *low = high, *i = first, *j = last - 1;
    const auto rotate = [](Key* x, Key* y, Key* z) {
        const Key t = *x;
        *x = *z;
        *z = *y;
        *y = t;
    };
    for (;;) {
        if (i < low) {
            if (i->symbol == low->symbol) {
                std::swap(*i, *--low);
                continue;
            }
            if (i->symbol < low->symbol) {
                ++i;
                continue;
            }
        }
        bool swapped = false;
        while (j > high) {
            if (high->symbol == j->symbol) {
                std::swap(*++high, *j);
                continue;
            }
            if (high->symbol > j->symbol) {
                if (i == low) {
                    rotate(i, ++high, j);
                    i = ++low;
                    continue;
                }
                std::swap(*i, *j);
                --j;
                ++i;
                swapped = true;
                break;
            }
            --j;
        }
        if (swapped)
            continue;
        if (i == low)
            return {low, high};
        --low;
        rotate(j, low, i);
        j = --high;
    }
}

// The passes may look at this many entries in all; no real table comes near it.
inline std::uint64_t sort_limit(std::size_t n) { return 400 * std::uint64_t{n} + 100000; }

// The linker's sort; false when it takes too long.
inline bool sort_list(std::vector<Key>& list)
{
    std::vector<std::pair<Key*, Key*>> todo{{list.data(), list.data() + list.size()}};
    std::uint64_t left = sort_limit(list.size());
    while (!todo.empty()) {
        const auto [l, r] = todo.back();
        todo.pop_back();
        if (r - l < 2)
            continue;
        const std::uint64_t size = static_cast<std::uint64_t>(r - l);
        if (size > left)
            return false;
        left -= size;
        const auto m = part_range(l, r);
        todo.push_back({m.second + 1, r});
        todo.push_back({l, m.first});
    }
    return true;
}

// Atoms [a, b) of a part, before word r of .rdata.
struct Run {
    Part part;
    std::uint32_t a, b, r;
};

// The words of every part by address, and where a new object file can begin:
// its share of a section starts at a multiple of 16. The words between two such
// borders are an atom.
struct Shape {
    std::array<Indexes, kParts> words, borders;
    explicit Shape(std::span<const Word> w)
    {
        Indexes by_place(w.size());
        for (std::uint32_t i = 0; i < w.size(); ++i)
            by_place[i] = i;
        std::sort(by_place.begin(), by_place.end(), [&](std::uint32_t x, std::uint32_t y) { return w[x].place != w[y].place ? w[x].place < w[y].place : x < y; });
        for (const std::uint32_t i : by_place)
            words[w[i].part].push_back(i);
        for (std::size_t p = 0; p < kParts; ++p) {
            const Indexes& s = words[p];
            for (std::uint32_t i = 0; i < s.size(); ++i)
                if (i == 0 || (w[s[i]].place & ~std::uint64_t{15}) >= w[s[i - 1]].place + 8)
                    borders[p].push_back(i);
            borders[p].push_back(static_cast<std::uint32_t>(s.size()));
        }
    }
    std::uint32_t constants() const { return static_cast<std::uint32_t>(words[kConstants].size()); }
    std::uint32_t atoms(std::size_t p) const { return static_cast<std::uint32_t>(borders[p].size() - 1); }
    // The list the runs tell, `put` called for every word.
    template <class Put> void list(const std::vector<Run>& runs, const Put& put) const
    {
        const Indexes& c = words[kConstants];
        std::uint32_t r = 0;
        for (const Run& x : runs) {
            while (r < x.r)
                put(c[r++]);
            for (std::uint32_t j = borders[x.part][x.a]; j < borders[x.part][x.b]; ++j)
                put(words[x.part][j]);
        }
        while (r < c.size())
            put(c[r++]);
    }
};

constexpr int kOne = 1024;  // scores, logarithms and weights are whole numbers of 1/1024

// About kOne * log2(x), x > 0.
inline int log_of(std::uint64_t x)
{
    const int k = std::bit_width(x) - 1;
    return k * kOne + static_cast<int>((k >= 10 ? x >> (k - 10) : x << (10 - k)) - kOne);
}
// About kOne * 2^(-x / kOne).
inline int power_of(int x) { return (2 * kOne - x % kOne) >> (1 + x / kOne); }

// Looks for the runs that make the sort of the list give the real table. A
// score tells how near a try is: entries the sort puts right, those of the
// first passes counting most, less a price for every run and for runs far from
// where their pointers want them. Annealing with random small changes climbs
// it, from several starts.
class Search {
public:
    // `table`: the words in the order of the real table. `effort` scales the
    // most work; 100 is about 25 seconds for the largest tables (50,000 words),
    // some seconds for small ones, and only where the list is not found before.
    Search(std::span<const Word> table, std::uint32_t effort)
        : w(table), n(static_cast<std::uint32_t>(table.size())), shape(table), limit(std::uint64_t{effort} * (40'000'000 + std::uint64_t{1400} * table.size()))
    {
        list.resize(n + std::size_t{1});
        place.resize(n);
        trust.assign(n + std::size_t{1}, 0);
        split.resize(n);
        rank.assign(n, kNone);
        atom_of.assign(n, 0);
        low_hint.assign(n, 0);
        high_hint.assign(n, shape.constants());
        for (std::uint32_t x = kOne, d = 0; d < kDepths; ++d, x = x * 4 / 5)
            weight[d] = std::max<int>(static_cast<int>(x), kOne / 10);
        logs.resize(n + std::size_t{3});
        for (std::uint32_t i = 1; i < logs.size(); ++i)
            logs[i] = log_of(i);
        for (std::uint32_t i = 0; i < shape.constants(); ++i)
            rank[shape.words[kConstants][i]] = i;
        for (std::size_t p = kUnwind; p < kParts; ++p)
            for (std::uint32_t a = 0; a < shape.atoms(p); ++a)
                for (std::uint32_t j = shape.borders[p][a]; j < shape.borders[p][a + 1]; ++j)
                    atom_of[shape.words[p][j]] = a;
        border.assign(shape.constants() + std::size_t{1}, 0);
        for (const std::uint32_t b : shape.borders[kConstants])
            border[b] = 1;
        border[0] = 1;
        for (std::uint32_t i = 0; i <= shape.constants(); ++i)
            if (border[i])
                starts.push_back(i);
        first_unwind = std::min<std::uint32_t>(shape.words[kUnwind].size() == 1 ? 1 : 4, shape.constants());
    }

    // The best runs found; `whole` says whether they give the table exactly.
    std::vector<Run> run(bool& whole)
    {
        for (const Part p : {kData, kSmall})
            point(p, {});
        std::int64_t top = kLow;
        for (const int fresh : {2, 4, 8, 16})
            for (const int pointers : {kOne, kOne * 3 / 10}) {
                if (!going())
                    break;
                const std::vector<Run> t = runs_of(paths(fresh * kOne, pointers, false, 0));
                if (const std::int64_t v = value(t); v > top || done)
                    top = v, best = t;
                if (done)
                    break;
            }
        if (going())
            anneal();
        whole = done;
        return best;
    }

private:
    using Runs = std::vector<Run>;
    static constexpr std::size_t kDepths = 400;
    static constexpr std::int64_t kLow = -(std::int64_t{1} << 60);
    static constexpr std::int64_t kRunPrice = kOne;
    struct Pivot {
        std::uint64_t range = ~std::uint64_t{0};
        std::uint32_t symbol = 0;
        std::int64_t good = 0;
    };
    struct Chain {
        Runs runs;
        std::int64_t value = kLow;
        std::vector<Pivot> pivots = std::vector<Pivot>(1024);
        std::size_t pivot_count = 0;
        std::uint32_t rounds = 0;
    };
    using Places = std::array<Indexes, kParts>;  // for every atom of every part

    std::span<const Word> w;
    std::uint32_t n;
    Shape shape;
    std::uint64_t limit, work = 0;
    bool done = false;
    std::vector<Key> list;
    Indexes place, rank, atom_of, starts;
    std::vector<std::uint8_t> border;
    std::uint32_t first_unwind = 0;
    std::array<int, kDepths> weight{};
    std::vector<int> logs;
    std::vector<std::pair<std::uint32_t, std::uint32_t>> split;
    Indexes low_hint, high_hint;
    std::vector<int> trust;
    std::vector<Pivot> pivots = std::vector<Pivot>(1024);
    std::size_t pivot_count = 0;
    bool use_pivots = true, flat = false;
    std::uint32_t levels = kNone;
    std::uint32_t same = 0, forced = 0;
    Runs best;
    std::int64_t now = 0;
    std::uint64_t seed = 88172645463325252u;

    bool going() const { return !done && work < limit; }
    std::uint64_t draw(std::uint64_t k)
    {
        seed ^= seed << 13;
        seed ^= seed >> 7;
        seed ^= seed << 17;
        return seed % k;
    }
    int lg(std::uint32_t x) const { return logs[x]; }  // x: 1 to n + 2

    // The places among the .rdata words (and those of another part with known
    // runs) with the fewest pointers into the same section on the wrong side of
    // the entry's own: from `first` to `second`; {1, 0} when nothing is known.
    void point(Part part, const Runs& others)
    {
        struct At {
            std::uint32_t id, r;
        };
        std::vector<At> all;
        std::uint32_t c = 0;
        const auto up_to = [&](std::uint32_t e) {
            for (; c < e; ++c)
                all.push_back({shape.words[kConstants][c], c + 1});
        };
        for (const Run& x : others) {
            if (x.part == part || x.part == kUnwind)
                continue;
            up_to(x.r);
            for (std::uint32_t j = shape.borders[x.part][x.a]; j < shape.borders[x.part][x.b]; ++j)
                all.push_back({shape.words[x.part][j], x.r});
        }
        up_to(shape.constants());
        for (const std::uint32_t id : shape.words[part]) {
            const Word& d = w[id];
            std::int64_t wrong = 0, low = 0;
            bool seen = false;
            std::uint32_t lo = 0, hi = 0;
            for (std::size_t i = 0; i < all.size(); ++i) {
                const Word& r = w[all[i].id];
                const std::int64_t was = wrong;
                if (d.target == r.section && d.target != 0)
                    wrong += r.place > d.content ? 1 : -1;
                else if (r.target == d.target && d.target != 0 && d.target != d.section)
                    wrong += r.content > d.content ? 1 : r.content < d.content ? -1 : 0;
                else if (r.target == d.section)
                    wrong += r.content > d.place ? 1 : -1;
                seen |= wrong != was;
                if (wrong < low)
                    low = wrong, lo = hi = all[i].r;
                else if (wrong == low)
                    hi = i + 1 < all.size() ? all[i + 1].r - (w[all[i + 1].id].part == kConstants) : shape.constants();
            }
            split[id] = seen ? std::pair{lo, hi} : std::pair{1u, 0u};
        }
        work += std::uint64_t{all.size()} * shape.words[part].size() / 2;
    }
    // The price of an entry standing before word r.
    int far(std::uint32_t id, std::uint32_t r) const
    {
        const auto [lo, hi] = split[id];
        if (lo > hi)
            return 0;
        const bool sharp = w[id].strings;
        if (r < lo)
            return (kOne * 3 / 2 + lg(1 + lo - r) * 7 / 10) * (sharp ? 10 : 4) / 10;
        const std::uint32_t top = sharp ? lo : hi;
        return r > top + 6 ? lg((r - top) / 6) / (sharp ? 2 : 4) : 0;
    }
    std::int64_t price(const Run& x) const
    {
        if (x.part == kUnwind)
            return kRunPrice;
        const std::uint32_t b = shape.borders[x.part][x.a], e = shape.borders[x.part][x.b], step = std::max<std::uint32_t>(1, (e - b) / 8);
        std::int64_t sum = 0, k = 0;
        for (std::uint32_t j = b; j < e; j += step, ++k)
            sum += far(shape.words[x.part][j], x.r);
        return kRunPrice + sum / k * std::min(4 * kOne, kOne + lg(e - b) / 2) / (2 * kOne);
    }

    void fill(const Runs& runs)
    {
        list[0] = {0, kNone};
        std::uint32_t at = 0;
        shape.list(runs, [&](std::uint32_t id) {
            place[id] = at;
            list[++at] = {w[id].symbol, id};
        });
        work += n / 2;
    }
    std::uint32_t at_of(const Key* x) const { return static_cast<std::uint32_t>(x - list.data()); }
    // kOne for an entry in its real place, less for one that stood near the
    // right one in the list.
    int credit(const Key* x) const
    {
        const std::uint32_t at = at_of(x);
        if (at == 0 || x->id == kNone)
            return at == 0 && x->id == kNone ? kOne : 0;
        if (x->id == at - 1)
            return kOne;
        const std::uint32_t a = place[x->id], b = place[at - 1], d = a > b ? a - b : b - a;
        return d >= 1023 ? 0 : (10 * kOne - lg(d + 1)) * 3 / 100;
    }
    std::int64_t group(const Key* l, const Key* h) const
    {
        std::int64_t g = 0;
        for (; l <= h; ++l)
            g += credit(l);
        return g;
    }
    // The score of the table, of the first `levels` of the sort only. Known
    // pivots are used even when others stand in the middle.
    std::int64_t score()
    {
        struct Job {
            Key *l, *r;
            std::uint32_t depth;
        };
        std::vector<Job> todo{{list.data(), list.data() + list.size(), 0}};
        std::int64_t sum = 0;
        std::uint64_t left = sort_limit(list.size());
        same = forced = 0;
        while (!todo.empty()) {
            const auto [l, r, depth] = todo.back();
            todo.pop_back();
            const std::int64_t size = r - l;
            if (size <= 0 || depth >= levels)
                continue;
            const int by = flat ? kOne : weight[std::min<std::size_t>(depth, kDepths - 1)];
            if (size == 1) {
                const int c = credit(l);
                same += c == kOne;
                sum += std::int64_t{c} * by / kOne;
                continue;
            }
            work += static_cast<std::uint64_t>(size);
            if (static_cast<std::uint64_t>(size) > left)
                return kLow;
            left -= static_cast<std::uint64_t>(size);
            if (use_pivots && size >= 24)
                if (const Pivot& k = pivot(range_of(l, r)); k.range != ~std::uint64_t{0} && l[size / 2].symbol != k.symbol)
                    if (const std::int64_t z = nearest(l, size, k.symbol); z >= 0) {
                        std::swap(l[size / 2], l[z]);
                        ++forced;
                        sum -= std::int64_t{2 * kOne + 2 * lg(static_cast<std::uint32_t>(z > size / 2 ? z - size / 2 : size / 2 - z))} * by / kOne;
                    }
            const auto m = part_range(l, r);
            std::int64_t g = 0;
            for (const Key* x = m.first; x <= m.second; ++x) {
                const int c = credit(x);
                g += c;
                same += c == kOne;
            }
            sum += g * by / kOne;
            todo.push_back({m.second + 1, r, depth + 1});
            todo.push_back({l, m.first, depth + 1});
        }
        return sum;
    }
    std::int64_t value(const Runs& runs)
    {
        fill(runs);
        std::int64_t v = score();
        if (v == kLow)
            return v;
        if (same == n + 1 && forced == 0 && levels == kNone) {
            done = true;
            best = runs;
        }
        if (!flat)
            for (const Run& x : runs)
                v -= price(x);
        return v;
    }
    // How many entries are right without the help of known pivots.
    std::uint32_t right(const Runs& runs)
    {
        use_pivots = false;
        value(runs);
        use_pivots = true;
        return same;
    }

    static std::uint64_t mix(std::uint64_t x) { return (x * 0x9E3779B97F4A7C15u) >> 32; }
    std::uint64_t range_of(const Key* l, const Key* r) const { return std::uint64_t{at_of(l)} << 32 | at_of(r); }
    Pivot& pivot(std::uint64_t range)
    {
        std::size_t i = static_cast<std::size_t>(mix(range)) & (pivots.size() - 1);
        while (pivots[i].range != ~std::uint64_t{0} && pivots[i].range != range)
            i = (i + 1) & (pivots.size() - 1);
        return pivots[i];
    }
    void remember(std::uint64_t range, std::uint32_t symbol, std::int64_t good)
    {
        Pivot& k = pivot(range);
        if (k.range == range) {
            if (good > k.good || k.symbol == symbol)
                k.symbol = symbol, k.good = std::max(k.good, good);
            return;
        }
        k = {range, symbol, good};
        if (++pivot_count * 2 <= pivots.size())
            return;
        std::vector<Pivot> old(pivots.size() * 2);
        old.swap(pivots);
        for (const Pivot& x : old)
            if (x.range != ~std::uint64_t{0})
                pivot(x.range) = x;
    }
    static std::int64_t nearest(const Key* l, std::int64_t size, std::uint32_t symbol)
    {
        for (std::int64_t d = 0, m = size / 2; d <= m; ++d) {
            if (l[m - d].symbol == symbol)
                return m - d;
            if (m + d < size && l[m + d].symbol == symbol)
                return m + d;
        }
        return -1;
    }
    // Parts [l, r) by the symbol near its middle whose group comes out best
    // (with `look` more levels where that says little) and returns how much
    // more is right than half of the group.
    std::int64_t probe(Key* l, Key* r, int look, std::size_t most, std::uint32_t& symbol, std::pair<Key*, Key*>& m)
    {
        const std::int64_t size = r - l;
        const std::vector<Key> keep(l, r);
        std::vector<Key> chosen;
        std::int64_t top = -1;
        Indexes tried;
        std::pair<Key*, Key*> top_m{l, l};
        const auto attempt = [&](std::int64_t z) {
            const std::uint32_t s = keep[static_cast<std::size_t>(z)].symbol;
            if (std::find(tried.begin(), tried.end(), s) != tried.end())
                return;
            tried.push_back(s);
            work += static_cast<std::uint64_t>(size);
            std::copy(keep.begin(), keep.end(), l);
            std::swap(l[z], l[size / 2]);
            const auto g = part_range(l, r);
            const std::vector<Key> parted(l, r);
            const std::int64_t count = g.second - g.first + 1;
            std::int64_t q = std::max<std::int64_t>(0, group(g.first, g.second) - count * kOne / 2);
            if (look > 0 && (q < count * kOne * 6 / 10 || q < 4 * kOne)) {
                std::uint32_t s2;
                std::pair<Key*, Key*> m2;
                if (g.first - l >= 24)
                    q += probe(l, g.first, look - 1, 5, s2, m2);
                if (r - g.second - 1 >= 24)
                    q += probe(g.second + 1, r, look - 1, 5, s2, m2);
            }
            if (q > top + (tried.size() > 1 ? kOne / 2 : 0))
                top = q, symbol = s, top_m = g, chosen = parted;
        };
        attempt(size / 2);
        if (const Pivot k = pivot(range_of(l, r)); k.range != ~std::uint64_t{0} && k.symbol != tried[0])
            if (const std::int64_t z = nearest(keep.data(), size, k.symbol); z >= 0)
                attempt(z);
        for (std::int64_t d = 1; d < 400 && tried.size() < most && (top < 4 * kOne || top < (top_m.second - top_m.first + 1) * kOne * 6 / 10); ++d)
            for (const std::int64_t z : {size / 2 - d, size / 2 + d})
                if (z >= 0 && z < size)
                    attempt(z);
        std::copy(chosen.begin(), chosen.end(), l);
        m = top_m;
        return top;
    }
    // Finds the pivots for the sort of the best runs, and from the groups that
    // come out well where the real table wants every entry: between which
    // .rdata words of its symbol.
    void learn()
    {
        fill(best);
        std::fill(trust.begin(), trust.end(), 0);
        struct Job {
            Key *l, *r;
        };
        std::vector<Job> todo{{list.data(), list.data() + list.size()}};
        while (!todo.empty()) {
            const auto [l, r] = todo.back();
            todo.pop_back();
            if (r - l < 24)
                continue;
            const std::uint64_t range = range_of(l, r);
            std::uint32_t symbol = 0;
            std::pair<Key*, Key*> m{l, l};
            const std::int64_t good = probe(l, r, 1, 16, symbol, m);
            if (good < 4 * kOne)
                continue;
            remember(range, symbol, good);
            const int q = static_cast<int>(group(m.first, m.second) / (m.second - m.first + 1));
            for (const Key* x = m.first; x <= m.second; ++x)
                trust[at_of(x)] = q;
            todo.push_back({l, m.first});
            todo.push_back({m.second + 1, r});
        }
        Indexes real(n, kNone);
        for (std::uint32_t at = 1; at <= n; ++at)
            if (trust[at] > kOne * 3 / 10 && list[at].id != kNone && w[list[at].id].symbol == w[at - 1].symbol)
                real[place[list[at].id]] = at - 1;
        // The groups of the table lie one after the other: the first entry of
        // the group stands for its symbol.
        if (first_of.empty()) {
            first_of.resize(n);
            for (std::uint32_t i = 0; i < n; ++i)
                first_of[i] = i > 0 && w[i].symbol == w[i - 1].symbol ? first_of[i - 1] : i;
        }
        std::fill(low_hint.begin(), low_hint.end(), 0);
        std::fill(high_hint.begin(), high_hint.end(), shape.constants());
        Indexes last(n, 0);
        for (std::uint32_t x = 0; x < n; ++x)
            if (const std::uint32_t e = real[x]; e != kNone) {
                if (rank[e] != kNone)
                    last[first_of[e]] = rank[e] + 1;
                else
                    low_hint[e] = last[first_of[e]];
            }
        std::fill(last.begin(), last.end(), shape.constants());
        for (std::uint32_t x = n; x-- > 0;)
            if (const std::uint32_t e = real[x]; e != kNone) {
                if (rank[e] != kNone)
                    last[first_of[e]] = rank[e];
                else
                    high_hint[e] = last[first_of[e]];
            }
    }
    Indexes first_of;

    // What the real table says of an entry before word r of .rdata, as a price.
    int hinted(std::uint32_t id, std::uint32_t r) const
    {
        const std::uint32_t lo = low_hint[id], hi = high_hint[id];
        const int t = trust[id + 1];
        if (lo > hi || t == 0)
            return 0;
        return r < lo ? lg(1 + lo - r) * t / kOne * t / kOne : r > hi ? lg(1 + r - hi) * t / kOne * t / kOne : 0;
    }
    // The cheapest places for the atoms of a part: cost(entry, place) for its
    // entries, `fresh` for a new run.
    template <class Cost> Indexes path(Part part, std::int64_t fresh, const Cost& cost)
    {
        const std::uint32_t atoms = shape.atoms(part);
        const std::size_t m = starts.size();
        Indexes out(atoms);
        if (atoms == 0)
            return out;
        work += std::uint64_t{atoms} * m * 3;
        std::vector<std::int64_t> total(m, 0), next(m);
        std::vector<bool> stay(atoms * m), low(atoms * m);
        for (std::uint32_t t = 0; t < atoms; ++t) {
            std::int64_t least = std::int64_t{1} << 60;
            const std::uint32_t b = shape.borders[part][t], e = shape.borders[part][t + 1];
            for (std::size_t i = 0; i < m; ++i) {
                if (total[i] < least)
                    least = total[i], low[t * m + i] = true;
                std::int64_t c = 0;
                for (std::uint32_t j = b; j < e; ++j)
                    c += cost(shape.words[part][j], starts[i], t);
                const bool keep = t == 0 || total[i] <= least + fresh;
                stay[t * m + i] = keep;
                next[i] = c + (keep ? total[i] : least + fresh);
            }
            total.swap(next);
        }
        std::size_t at = static_cast<std::size_t>(std::min_element(total.begin(), total.end()) - total.begin());
        for (std::uint32_t t = atoms; t-- > 0;) {
            out[t] = starts[at];
            if (!stay[t * m + at])
                while (!low[t * m + at])
                    --at;
        }
        return out;
    }
    // Places for all atoms: .data first, then the small sections beside it.
    // With hints: what learn() found counts, too, and places like those of the
    // best runs are a little cheaper; `noise` makes the choice among equal
    // places random.
    Places paths(std::int64_t fresh, int pointers, bool hints, int noise)
    {
        Places p;
        Places old;
        if (hints)
            old = places_of(best);
        std::vector<std::uint8_t> used(shape.constants() + std::size_t{1}, 0);
        std::vector<int> rough(used.size(), 0);
        if (noise > 0)
            for (int& x : rough)
                x = static_cast<int>(draw(static_cast<std::uint64_t>(noise)));
        for (const Part part : {kData, kSmall}) {
            if (part == kSmall) {
                for (const std::uint32_t r : p[kData])
                    used[r] = 1;
                point(kSmall, runs_of(p));
            }
            p[part] = path(part, fresh, [&](std::uint32_t id, std::uint32_t r, std::uint32_t t) {
                int c = far(id, r) * pointers / kOne + rough[r];
                if (hints)
                    c += hinted(id, r) - (noise == 0 && old[part][t] == r ? kOne * 3 / 10 : 0);
                return part == kSmall && used[r] != 0 ? c - noise - kOne / 5 : c;
            });
        }
        return p;
    }
    Runs runs_of(const Places& p) const
    {
        Runs runs;
        if (!shape.words[kUnwind].empty())
            runs.push_back({kUnwind, 0, shape.atoms(kUnwind), unwind_at()});
        for (const Part part : {kData, kSmall})
            for (std::uint32_t t = 0; t < p[part].size(); ++t) {
                if (t > 0 && p[part][t] == p[part][t - 1])
                    ++runs.back().b;
                else
                    runs.push_back({part, t, t + 1, p[part][t]});
            }
        std::stable_sort(runs.begin(), runs.end(), [](const Run& a, const Run& b) { return a.r < b.r; });
        return runs;
    }
    std::uint32_t unwind_at() const
    {
        for (const Run& x : best)
            if (x.part == kUnwind)
                return x.r;
        return first_unwind;
    }
    Places places_of(const Runs& runs) const
    {
        Places p;
        for (const Part part : {kData, kSmall})
            p[part].resize(shape.atoms(part));
        for (const Run& x : runs)
            if (x.part != kUnwind)
                std::fill(p[x.part].begin() + x.a, p[x.part].begin() + x.b, x.r);
        return p;
    }

    static void tidy(Runs& runs)
    {
        Runs out;
        for (const Run& x : runs) {
            if (x.a == x.b)
                continue;
            if (!out.empty() && out.back().part == x.part && out.back().r == x.r && out.back().b == x.a)
                out.back().b = x.b;
            else
                out.push_back(x);
        }
        runs.swap(out);
    }
    // The runs [x, y) taken out and put before word r, first or last among
    // other runs there; false when it does not fit.
    static bool move(const Runs& runs, std::size_t x, std::size_t y, std::uint32_t r, bool late, Runs& out)
    {
        std::array<bool, kParts> in{};
        for (std::size_t i = x; i < y; ++i)
            in[runs[i].part] = true;
        std::size_t lo = x, hi = y;
        while (lo > 0 && !in[runs[lo - 1].part])
            --lo;
        while (hi < runs.size() && !in[runs[hi].part])
            ++hi;
        if ((lo > 0 && runs[lo - 1].r > r) || (hi < runs.size() && runs[hi].r < r))
            return false;
        out.clear();
        bool placed = false;
        const auto place_now = [&] {
            for (std::size_t k = x; k < y; ++k)
                out.push_back(runs[k]), out.back().r = r;
            placed = true;
        };
        for (std::size_t i = 0; i < runs.size(); ++i) {
            if (i >= x && i < y)
                continue;
            if (!placed && i >= lo && (i >= hi || runs[i].r > r || (!late && runs[i].r == r)))
                place_now();
            out.push_back(runs[i]);
        }
        if (!placed)
            place_now();
        for (std::size_t i = 1; i < out.size(); ++i)
            if (out[i].r < out[i - 1].r)
                return false;
        tidy(out);
        return true;
    }
    // `steps` borders further, kNone outside.
    std::uint32_t step(std::uint32_t r, std::int64_t steps) const
    {
        const std::int64_t i = (std::upper_bound(starts.begin(), starts.end(), r) - starts.begin()) - 1 + steps;
        return i < 0 || i >= static_cast<std::int64_t>(starts.size()) ? kNone : starts[static_cast<std::size_t>(i)];
    }
    std::int64_t either(std::uint64_t k)
    {
        const std::int64_t d = 1 + static_cast<std::int64_t>(draw(k));
        return draw(2) != 0 ? d : -d;
    }
    // Whether the pointers or the real table want the atoms before and after c
    // in other places.
    bool differ(Part part, std::uint32_t c) const
    {
        const std::uint32_t j = shape.borders[part][c], a = shape.words[part][j - 1], b = shape.words[part][j];
        return (split[a] != split[b] && w[a].target == w[b].target) || (low_hint[a] != low_hint[b] && w[a].symbol == w[b].symbol && trust[a + 1] > kOne / 2);
    }

    // Moves a run and shifts the borders of the runs passed on the way, so that
    // as many entries as before stand before every place.
    bool chain(const Runs& runs, std::size_t i, std::uint32_t r, Runs& out)
    {
        const Run u = runs[i];
        const std::int64_t m = shape.borders[u.part][u.b] - shape.borders[u.part][u.a];
        if (r == u.r || !move(runs, i, i + 1, r, draw(2) != 0, out))
            return false;
        const std::uint32_t lo = std::min(r, u.r), hi = std::max(r, u.r);
        for (std::size_t p = 0; p < out.size(); ++p) {
            if (out[p].part == u.part || out[p].part == kUnwind || out[p].r <= lo || out[p].r > hi)
                continue;
            std::size_t q = p;
            while (q > 0 && out[q - 1].part != out[p].part)
                --q;
            if (q-- == 0)
                return false;
            const Indexes& c = shape.borders[out[p].part];
            const std::int64_t b = std::int64_t{c[out[p].a]} + (r > u.r ? m : -m);
            if (b < c[out[q].a] || b > c[out[p].b])
                return false;
            const auto at = std::lower_bound(c.begin(), c.end(), static_cast<std::uint32_t>(b));
            if (*at != static_cast<std::uint32_t>(b))
                return false;
            out[q].b = out[p].a = static_cast<std::uint32_t>(at - c.begin());
        }
        tidy(out);
        return true;
    }
    bool change(const Runs& from, Runs& out)
    {
        if (draw(8) != 0)
            return change_once(from, out);
        Runs t;
        return change_once(from, t) && change_once(t, out);
    }
    // One random change; false when it does not fit.
    bool change_once(const Runs& from, Runs& out)
    {
        if (from.empty())
            return false;
        Runs t = from;
        std::size_t i = static_cast<std::size_t>(draw(t.size()));
        if (t[i].part == kUnwind) {
            if (draw(3) != 0)
                return false;
            const std::uint32_t r = draw(8) != 0 ? step(t[i].r, 1 + static_cast<std::int64_t>(draw(20))) : first_unwind;
            return r != kNone && move(t, i, i + 1, r, draw(2) != 0, out);
        }
        const std::uint64_t kind = draw(10);
        std::size_t e = i + 1;
        if (kind == 0 && e < t.size() && t[e].part != kUnwind && t[e].part != t[i].part) {  // neighbours change places
            std::swap(t[i], t[e]);
            std::swap(t[i].r, t[e].r);
            std::array<std::uint32_t, kParts> last{};
            for (const Run& x : t) {
                if (x.a < last[x.part])
                    return false;
                last[x.part] = x.b;
            }
            tidy(t);
            out.swap(t);
            return true;
        }
        if (kind == 1) {  // together with the next run of the part
            std::size_t j = e;
            while (j < t.size() && t[j].part != t[i].part)
                ++j;
            if (j < t.size()) {
                if (draw(2) != 0) {
                    t[i].b = t[j].b;
                    t.erase(t.begin() + static_cast<std::ptrdiff_t>(j));
                } else {
                    t[j].a = t[i].a;
                    t.erase(t.begin() + static_cast<std::ptrdiff_t>(i));
                    i = j - 1;
                }
                e = i + 1;
            }
        } else if (kind == 3) {  // the border to the next run of the part moves
            std::size_t j = e;
            while (j < t.size() && t[j].part != t[i].part)
                ++j;
            if (j == t.size())
                return false;
            const std::int64_t c = std::int64_t{t[j].a} + either(draw(3) != 0 ? 3 : 12);
            if (c < t[i].a || c > t[j].b)
                return false;
            t[i].b = t[j].a = static_cast<std::uint32_t>(c);
            tidy(t);
            out.swap(t);
            return true;
        } else if (kind == 4 && draw(2) != 0) {  // between two atoms of a run of another part
            const std::size_t j = static_cast<std::size_t>(draw(t.size()));
            if (t[j].part == t[i].part || t[j].part == kUnwind || t[j].b - t[j].a < 2)
                return false;
            Run z = t[i], h = t[j];
            h.b = t[j].a = t[j].a + 1 + static_cast<std::uint32_t>(draw(t[j].b - t[j].a - 1));
            z.r = h.r;
            t.insert(t.begin() + static_cast<std::ptrdiff_t>(j), {h, z});
            t.erase(t.begin() + static_cast<std::ptrdiff_t>(i < j ? i : i + 2));
            std::array<std::uint32_t, kParts> last{};
            for (const Run& x : t) {
                if (x.a < last[x.part])
                    return false;
                last[x.part] = x.b;
            }
            tidy(t);
            out.swap(t);
            return true;
        } else if (kind == 2) {  // together with other runs at its place
            while (e < t.size() && t[e].r == t[i].r && t[e].part != kUnwind)
                ++e;
        } else if (kind < 6 && t[i].b - t[i].a > 1) {  // a part of it only
            const auto cut = [&] { return t[i].a + 1 + static_cast<std::uint32_t>(draw(t[i].b - t[i].a - 1)); };
            std::uint32_t c = cut();
            if (draw(4) != 0)
                for (int k = 0; k < 12 && !differ(t[i].part, c); ++k)
                    c = cut();
            Run z = t[i];
            z.a = c;
            t[i].b = c;
            t.insert(t.begin() + static_cast<std::ptrdiff_t>(e), z);
            if (draw(2) != 0)
                i = e;
            e = i + 1;
        }
        const Run u = t[i];
        const std::uint32_t b = shape.borders[u.part][u.a], id = shape.words[u.part][b + draw(shape.borders[u.part][u.b] - b)];
        std::uint32_t r = kNone;
        const std::uint64_t how = draw(12);
        const auto within = [&](std::uint32_t lo, std::uint32_t hi) {
            const std::uint32_t z = lo + static_cast<std::uint32_t>(draw(hi - lo + 1));
            return step(z, hi - lo > 40 ? 0 : static_cast<std::int64_t>(draw(5)) - 2);
        };
        if (how < 4)
            r = step(u.r, either(draw(3) != 0 ? 3 : 12));
        else if (how < 6 && low_hint[id] <= high_hint[id] && trust[id + 1] > kOne * 3 / 10)
            r = within(low_hint[id], high_hint[id]);
        else if (how < 8 && split[id].first <= split[id].second)
            r = within(split[id].first, split[id].second);
        else if (how == 8)
            r = step(t[draw(t.size())].r, 0);
        else if (how < 11) {  // beside an entry next to it in the real table
            const std::int64_t z = std::int64_t{id} + either(8);
            if (z < 0 || z >= std::int64_t{n})
                return false;
            const std::uint32_t o = static_cast<std::uint32_t>(z);
            if (w[o].symbol != w[id].symbol)
                return false;
            if (rank[o] != kNone)
                r = step(rank[o], static_cast<std::int64_t>(draw(5)) - 2);
            else {
                for (const Run& x : t)
                    if (x.part == w[o].part && x.a <= atom_of[o] && atom_of[o] < x.b)
                        r = step(x.r, 0);
            }
        } else
            r = step(u.r, static_cast<std::int64_t>(draw(200)) - 100);
        if (r == kNone)
            return false;
        return e == i + 1 && draw(6) == 0 ? chain(t, i, r, out) : move(t, i, e, r, draw(2) != 0, out);
    }

    void load(const Chain& c)
    {
        best = c.runs;
        pivots = c.pivots;
        pivot_count = c.pivot_count;
    }
    void save(Chain& c)
    {
        c.runs = best;
        c.pivots = pivots;
        c.pivot_count = pivot_count;
    }
    // Runs along the hints instead of the best ones, all at once or run by run.
    void follow_hints()
    {
        learn();
        now = value(best);
        const bool large = std::uint64_t{shape.atoms(kData)} * starts.size() > 2'000'000;
        const std::uint64_t only = draw(6);
        for (std::uint64_t k = 0; k < 6; ++k) {
            if (!going())
                return;
            if (large && k != only)
                continue;
            const Places p = paths(kOne * std::array{3, 6, 12}[k / 2] / 2, k % 2 != 0 ? kOne : kOne * 3 / 10, true, 0);
            Runs t = runs_of(p);
            std::int64_t v = value(t);
            if (done)
                return;
            if (v > now) {
                best = t;
                now = v;
                continue;
            }
            for (const Part part : {kData, kSmall})
                for (std::uint32_t a = 0; a < shape.atoms(part) && going();) {
                    Places cur = places_of(best);
                    const Indexes& c = cur[part];
                    if (c[a] == p[part][a]) {
                        ++a;
                        continue;
                    }
                    std::uint32_t b = a + 1;
                    while (b < c.size() && p[part][b] == p[part][a] && c[b] == c[a])
                        ++b;
                    if ((a == 0 || c[a - 1] <= p[part][a]) && (b == c.size() || p[part][a] <= c[b])) {
                        std::fill(cur[part].begin() + a, cur[part].begin() + b, p[part][a]);
                        t = runs_of(cur);
                        v = value(t);
                        if (done)
                            return;
                        if (v > now)
                            best = t, now = v;
                    }
                    a = b;
                }
        }
    }
    // As many levels of the sort as put `share` percent of all entries in their places.
    std::uint32_t levels_for(std::uint32_t share)
    {
        if (share >= 100)
            return kNone;
        fill(best);
        struct Job {
            Key *l, *r;
            std::uint32_t depth;
        };
        std::vector<Job> todo{{list.data(), list.data() + list.size(), 0}};
        std::array<std::uint32_t, 64> count{};
        while (!todo.empty()) {
            const auto [l, r, depth] = todo.back();
            todo.pop_back();
            if (r - l < 2 || depth >= count.size())
                continue;
            if (const Pivot& k = pivot(range_of(l, r)); k.range != ~std::uint64_t{0})
                if (const std::int64_t z = nearest(l, r - l, k.symbol); z >= 0)
                    std::swap(l[(r - l) / 2], l[z]);
            work += static_cast<std::uint64_t>(r - l);
            const auto m = part_range(l, r);
            count[depth] += static_cast<std::uint32_t>(m.second - m.first + 1);
            todo.push_back({l, m.first, depth + 1});
            todo.push_back({m.second + 1, r, depth + 1});
        }
        std::uint64_t sum = 0;
        for (std::uint32_t d = 0; d < count.size(); ++d)
            if ((sum += count[d]) * 100 >= std::uint64_t{share} * n)
                return d + 1;
        return kNone;
    }
    // One cooling from the best runs of the chain; the first levels of the sort
    // alone change more smoothly with the runs.
    void cool(Chain& c, std::uint32_t share)
    {
        load(c);
        learn();
        levels = levels_for(share);
        Runs cur = best, t;
        std::int64_t v = value(cur);
        if (done)
            return;
        c.value = v;
        std::uint32_t taken = 0;
        const std::uint32_t moves = std::max<std::uint32_t>(2000, 60 * static_cast<std::uint32_t>(cur.size())) * (1 + c.rounds / 4);
        const std::int64_t hot = (c.rounds % 2 != 0 ? 6 : 18) * kOne;
        ++c.rounds;
        for (std::uint32_t k = 0; k < moves && going(); ++k) {
            if (!change(cur, t))
                continue;
            const std::int64_t x = value(t);
            if (done)
                return;
            const std::int64_t heat = hot * power_of(static_cast<int>(std::uint64_t{k} * 4426 / moves)) / kOne;  // down to a twentieth
            if (x < v && std::int64_t{30 * kOne - log_of(draw(1u << 30) + 1)} * heat / kOne * 710 / kOne < v - x)
                continue;
            cur = t;
            v = x;
            if (forced > 0 && levels == kNone && same > n - n / 10) {
                right(cur);
                if (done)
                    return;
            }
            if (v > c.value)
                c.value = v, c.runs = cur;
            if (++taken % 100 == 0) {
                best = cur;
                learn();
                v = value(cur);
                if (done)
                    return;
            }
        }
        levels = kNone;
        best = c.runs;
        follow_hints();
        if (done)
            return;
        right(best);
        if (done)
            return;
        c.value = now;
        save(c);
    }
    struct Step {
        Part part;
        std::uint32_t a, b, r;
        bool late;
        std::int64_t value;
    };
    static bool put(Runs t, const Step& s, Runs& out)
    {
        std::size_t i = 0;
        while (i < t.size() && !(t[i].part == s.part && t[i].a <= s.a && s.b <= t[i].b))
            ++i;
        if (i == t.size() || s.a >= s.b)
            return false;
        const Run u = t[i];
        Runs cut;
        if (u.a < s.a)
            cut.push_back({u.part, u.a, s.a, u.r});
        const std::size_t at = i + cut.size();
        cut.push_back({u.part, s.a, s.b, u.r});
        if (s.b < u.b)
            cut.push_back({u.part, s.b, u.b, u.r});
        t.erase(t.begin() + static_cast<std::ptrdiff_t>(i));
        t.insert(t.begin() + static_cast<std::ptrdiff_t>(i), cut.begin(), cut.end());
        return move(t, at, at + 1, s.r, s.late, out);
    }
    // The last steps to the whole list: all small changes and pairs of the
    // least harmful ones, by the number of entries right.
    void polish()
    {
        flat = true;
        std::int64_t v = value(best);
        Runs t, t2;
        while (going()) {
            const Runs runs = best;
            std::vector<Step> steps;
            const auto add = [&](Part p, std::uint32_t a, std::uint32_t b, std::uint32_t r) {
                if (r != kNone)
                    for (const bool late : {false, true})
                        steps.push_back({p, a, b, r, late, 0});
            };
            for (std::size_t i = 0; i < runs.size(); ++i) {
                const Run u = runs[i];
                for (int k = 0; k <= 12; ++k) {
                    add(u.part, u.a, u.b, step(u.r, k));
                    if (k > 0)
                        add(u.part, u.a, u.b, step(u.r, -k));
                }
                std::size_t p = i, x = i + 1;
                while (p > 0 && runs[p - 1].part != u.part)
                    --p;
                while (x < runs.size() && runs[x].part != u.part)
                    ++x;
                for (std::uint32_t c = u.a + 1; c < u.b; ++c)
                    if (c <= u.a + 4 || c + 4 >= u.b || differ(u.part, c)) {
                        if (p > 0)
                            add(u.part, u.a, c, runs[p - 1].r);
                        if (x < runs.size())
                            add(u.part, c, u.b, runs[x].r);
                    }
            }
            std::int64_t top = v;
            Runs chosen;
            std::vector<Step> kept;
            for (Step& s : steps) {
                if (!going())
                    break;
                if (!put(runs, s, t))
                    continue;
                s.value = value(t);
                if (done)
                    break;
                if (s.value > top)
                    top = s.value, chosen = t;
                kept.push_back(s);
            }
            if (chosen.empty() && going()) {
                std::stable_sort(kept.begin(), kept.end(), [](const Step& p, const Step& q) { return p.value > q.value; });
                if (kept.size() > 90)
                    kept.resize(90);
                for (std::size_t i = 0; i < kept.size(); ++i)
                    for (std::size_t j = 0; j < i && going(); ++j) {
                        if (!put(runs, kept[i], t) || !put(t, kept[j], t2))
                            continue;
                        const std::int64_t z = value(t2);
                        if (!done && z > top)
                            top = z, chosen = t2;
                    }
            }
            if (done || chosen.empty())
                break;
            best = chosen;
            v = top;
            if (right(best), done)
                break;
        }
        flat = false;
    }
    void anneal()
    {
        Chain top;
        save(top);
        std::uint32_t most = 0;
        Runs most_runs = best;
        const auto keep = [&](const Runs& r) {
            if (const std::uint32_t k = right(r); k > most)
                most = k, most_runs = r;
        };
        while (going()) {
            const std::int64_t before = top.value;
            Chain again = top;
            for (const std::uint32_t share : {30u, 60u, 100u})
                if (going()) {
                    cool(again, share);
                    if (done)
                        return;
                }
            if (again.value > top.value)
                top = again;
            if (going()) {
                cool(top, 100);
                if (done)
                    return;
            }
            keep(top.runs);
            if (done)
                return;
            load(top);
            const std::uint32_t good = right(best);
            const bool rising = top.value > before + std::abs(before) / 200;
            if (good > n - n / 100 || (!rising && good > n - n / 10)) {
                polish();
                if (done)
                    return;
                keep(best);
                learn();
                top.value = value(best);
                save(top);
                if (done)
                    return;
            }
            if (rising)
                continue;
            for (int j = 0; j < 2 && going(); ++j) {  // other starts
                best.clear();
                pivots.assign(1024, {});
                pivot_count = 0;
                const std::int64_t fresh = std::int64_t{2 * kOne} << draw(4);
                const int pointers = draw(2) != 0 ? kOne : kOne * 3 / 10;
                Chain c;
                best = runs_of(paths(fresh, pointers, false, draw(2) != 0 ? kOne / 2 : 3 * kOne));
                save(c);
                for (const std::uint32_t share : {30u, 60u, 100u, 100u})
                    if (going()) {
                        cool(c, share);
                        if (done)
                            return;
                        if (share == 60 && c.value < top.value * 6 / 10)
                            break;
                    }
                if (c.value > top.value)
                    top = c;
            }
        }
        keep(top.runs);
        if (!done)
            best = most_runs;
    }
};

// How a table is coded.
enum class Way : std::uint8_t { kWhole, kFixed, kByPlace };  // the runs give it; they do with corrections; words by address with corrections

inline void put_number(Bytes& out, std::uint32_t v)
{
    for (; v >= 128; v >>= 7)
        out.push_back(static_cast<std::uint8_t>(v | 128));
    out.push_back(static_cast<std::uint8_t>(v));
}

// The entries of a group not yet used, in the order foreseen.
class Unused {
public:
    explicit Unused(std::uint32_t n) : tree(n + std::size_t{1}), left(n)
    {
        for (std::uint32_t i = 1; i <= n; ++i)
            tree[i] = i & (0 - i);
    }
    std::uint32_t count() const { return left; }
    std::uint32_t before(std::uint32_t i) const
    {
        std::uint32_t s = 0;
        for (; i > 0; i &= i - 1)
            s += tree[i];
        return s;
    }
    // Position of the k-th one left; it is used from now on.
    std::uint32_t take(std::uint32_t k)
    {
        std::uint32_t at = 0;
        for (std::uint32_t bit = std::bit_floor(static_cast<std::uint32_t>(tree.size() - 1)); bit > 0; bit /= 2)
            if (at + bit < tree.size() && tree[at + bit] <= k)
                at += bit, k -= tree[at];
        for (std::uint32_t i = at + 1; i < tree.size(); i += i & (0 - i))
            --tree[i];
        --left;
        return at;
    }

private:
    Indexes tree;
    std::uint32_t left;
};

// Unpacks the order of one table after the other, in the order they were packed.
class OrderJoiner {
public:
    OrderJoiner(std::span<const std::uint8_t> runs, std::span<const std::uint8_t> places, std::span<const std::uint8_t> fixes) : in{runs, places, fixes} {}

    // `words`: the relocated words of a program by address, no two at the same
    // one (content and target are not used). `order`: their numbers in the
    // order of the table; `listed`: in the order of the linker's list, by
    // address where that was not found. False when the streams do not fit.
    bool join(std::span<const Word> words, Indexes& order, Indexes& listed)
    {
        const std::uint32_t n = static_cast<std::uint32_t>(words.size());
        order.clear();
        listed.clear();
        listed.reserve(n);
        if (n == 0)
            return true;
        std::uint32_t way = 0;
        if (!byte(0, way) || way > 2)
            return false;
        std::vector<Key> list;
        list.reserve(n + std::size_t{1});
        list.push_back({0, kNone});
        const auto put = [&](std::uint32_t id) {
            list.push_back({words[id].symbol, id});
            listed.push_back(id);
        };
        if (static_cast<Way>(way) == Way::kByPlace) {
            for (std::uint32_t i = 0; i < n; ++i)
                put(i);
            std::stable_sort(list.begin(), list.end(), [](const Key& a, const Key& b) { return a.symbol < b.symbol; });
        } else {
            const Shape shape(words);
            std::vector<Run> runs;
            if (!read_runs(shape, runs))
                return false;
            shape.list(runs, put);
            if (!sort_list(list))
                return false;
        }
        const auto empty = std::find_if(list.begin(), list.end(), [](const Key& k) { return k.id == kNone; });
        list.erase(empty);
        order.reserve(n);
        if (static_cast<Way>(way) == Way::kWhole) {
            for (const Key& k : list)
                order.push_back(k.id);
            return true;
        }
        for (std::uint32_t b = 0; b < n;) {
            std::uint32_t e = b + 1;
            while (e < n && list[e].symbol == list[b].symbol)
                ++e;
            Unused unused(e - b);
            for (std::uint32_t i = b; i < e; ++i) {
                std::uint32_t k = 0;
                if (unused.count() > 1 && (!number(2, k) || k >= unused.count()))
                    return false;
                order.push_back(list[b + unused.take(k)].id);
            }
            b = e;
        }
        return true;
    }
    // Whether all streams are used up.
    bool at_end() const
    {
        for (std::size_t s = 0; s < in.size(); ++s)
            if (at[s] != in[s].size())
                return false;
        return true;
    }

private:
    std::array<std::span<const std::uint8_t>, 3> in;
    std::array<std::size_t, 3> at{};
    bool byte(std::size_t s, std::uint32_t& v)
    {
        if (at[s] >= in[s].size())
            return false;
        v = in[s][at[s]++];
        return true;
    }
    bool number(std::size_t s, std::uint32_t& v)
    {
        v = 0;
        for (std::uint32_t shift = 0; shift < 32; shift += 7) {
            std::uint32_t b = 0;
            if (!byte(s, b))
                return false;
            v |= (b & 127) << shift;
            if (b < 128)
                return true;
        }
        return false;
    }
    bool read_runs(const Shape& shape, std::vector<Run>& runs)
    {
        std::array<std::uint32_t, kParts> used{};
        std::uint32_t r = 0;
        const Indexes& starts = shape.borders[kConstants];
        const auto left = [&] {
            for (std::size_t p = kUnwind; p < kParts; ++p)
                if (used[p] < shape.atoms(p))
                    return true;
            return false;
        };
        while (left()) {
            std::uint32_t p = 0, length = 0, place = 0;
            if (!byte(0, p) || p == kConstants || p >= kParts || !number(0, length) || !number(1, place))
                return false;
            const std::uint32_t rest = shape.atoms(p) - used[p];
            if (length > rest || rest == 0)
                return false;
            if (length == 0)
                length = rest;
            if (p == kUnwind) {
                if (place > shape.constants() - r)
                    return false;
                r += place;
            } else {
                const std::size_t i = static_cast<std::size_t>(std::lower_bound(starts.begin(), starts.end(), r) - starts.begin()) + place;
                if (i >= starts.size())
                    return false;
                r = starts[i];
            }
            runs.push_back({static_cast<Part>(p), used[p], used[p] + length, r});
            used[p] += length;
        }
        return true;
    }
};

// Packs the order of one table. `table`: its words in their order, from the
// first with a symbol on. False when it is not sorted by symbol or two words
// lie at the same place: such a table needs another form, nothing is written
// then.
inline bool split_order(std::span<const Word> table, OrderStreams out, std::uint32_t effort)
{
    const std::uint32_t n = static_cast<std::uint32_t>(table.size());
    if (n == 0)
        return true;
    if (table.size() >= kNone / 2)
        return false;
    Indexes number_of(n), by_place(n);
    for (std::uint32_t i = 0; i < n; ++i)
        by_place[i] = i;
    std::sort(by_place.begin(), by_place.end(), [&](std::uint32_t a, std::uint32_t b) { return table[a].place < table[b].place; });
    for (std::uint32_t i = 0; i < n; ++i) {
        if (table[i].symbol == 0 || (i > 0 && (table[i].symbol < table[i - 1].symbol || table[by_place[i]].place == table[by_place[i - 1]].place)))
            return false;
        number_of[by_place[i]] = i;
    }
    bool whole = false;
    const Shape shape(table);
    std::vector<Run> runs;
    // The search compares every word outside of .rdata with all others: too
    // much for tables far larger than those of real programs.
    const bool searched = (std::uint64_t{n} - shape.constants()) * n < std::uint64_t{1} << 31;
    if (searched) {
        Search search(table, effort);
        runs = search.run(whole);
    }
    Bytes said, places;
    std::array<std::uint32_t, kParts> used{};
    std::uint32_t r = 0;
    const Indexes& starts = shape.borders[kConstants];
    const auto border_of = [&](std::uint32_t x) { return static_cast<std::uint32_t>(std::lower_bound(starts.begin(), starts.end(), x) - starts.begin()); };
    for (const Run& x : runs) {
        said.push_back(x.part);
        used[x.part] = x.b;
        put_number(said, x.b == shape.atoms(x.part) ? 0 : x.b - x.a);
        put_number(places, x.part == kUnwind ? x.r - r : border_of(x.r) - border_of(r));
        r = x.r;
    }
    if (whole) {
        out.runs.push_back(static_cast<std::uint8_t>(Way::kWhole));
        out.runs.insert(out.runs.end(), said.begin(), said.end());
        out.places.insert(out.places.end(), places.begin(), places.end());
        return true;
    }
    // Corrections: for every entry its number among the entries of its symbol
    // not yet used, in the order foreseen.
    Bytes fixes;
    std::uint64_t cheapest = ~std::uint64_t{0};
    Way way = Way::kByPlace;
    for (const Way t : {Way::kFixed, Way::kByPlace}) {
        std::vector<Key> list{{0, kNone}};
        const auto put = [&](std::uint32_t id) { list.push_back({table[id].symbol, id}); };
        if (t == Way::kFixed) {
            if (!searched)
                continue;
            shape.list(runs, put);
            if (!sort_list(list))
                continue;
        } else {
            for (const std::uint32_t i : by_place)
                put(i);
            std::stable_sort(list.begin(), list.end(), [](const Key& a, const Key& b) { return a.symbol < b.symbol; });
        }
        list.erase(std::find_if(list.begin(), list.end(), [](const Key& k) { return k.id == kNone; }));
        Indexes foreseen(n);
        for (std::uint32_t i = 0; i < n; ++i)
            foreseen[list[i].id] = i;
        Bytes f;
        std::uint64_t cost = 0;
        for (std::uint32_t b = 0; b < n;) {
            std::uint32_t e = b + 1;
            while (e < n && table[e].symbol == table[b].symbol)
                ++e;
            Unused unused(e - b);
            for (std::uint32_t i = b; i < e; ++i) {
                const std::uint32_t k = unused.before(foreseen[i] - b);
                if (unused.count() > 1)
                    put_number(f, k), cost += static_cast<std::uint64_t>(log_of(k + 1));
                unused.take(k);
            }
            b = e;
        }
        if (cost < cheapest)
            cheapest = cost, way = t, fixes.swap(f);
    }
    out.runs.push_back(static_cast<std::uint8_t>(way));
    out.fixes.insert(out.fixes.end(), fixes.begin(), fixes.end());
    if (way == Way::kFixed) {
        out.runs.insert(out.runs.end(), said.begin(), said.end());
        out.places.insert(out.places.end(), places.begin(), places.end());
    }
    return true;
}

}  // namespace relocation_order_detail
}  // namespace flz::detail
