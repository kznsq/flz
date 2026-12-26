// The table of the word code (kTableVersion, word_coding.hpp): what English
// is like before a text has said anything. A frozen table holds how often
// words follow one word and two words, counted once from books in the
// public domain (word_table_data.hpp); beside the word coder and the coder
// of the tokens' bytes it is a third coder of the words of a text, the
// "voice", chosen word by word with bits that the code lends and gets back,
// as the two others are (text_mixing.hpp).
//
// The table. Its items are words in small letters and the runs of marks
// that stand between words (0x01 and at most six bytes that are not white
// space; "\x01P" for a paragraph break). Per item: its own count, as one of
// a few bands, and its case habit, the form it usually takes after a plain
// space, after another mark and after the end of a sentence. Per item b:
// the words that follow it, with their counts, and the count of the
// followers that are not kept ("others"); the same per pair of items a, b.
// Counts are kept as levels, each level standing for one whole number.
//
// The voice. The chance of a word w after the items a, b is
//   W3(w)/T3 + R3/T3 * ( W2(w)/T2 + R2/T2 * U(w)/U_all )
// with W = 4 * count - 3 (a count less a discount of three quarters, in
// quarters), T = 4 * (kept counts + others), R = T - the sum of W. The three
// terms are three ways to write the word: from the list after two items,
// from the list after one item, by its own count. Each way is a string of
// binary decisions with 16-bit chances, as the stack of text_mixing.hpp
// takes them: "is the word in this list" (the summed weights against T),
// then a search by halving over the summed weights of the list (blocks of
// 64, then the followers of a block); by its own count: which band by
// halving, then which word of the band, all words of a band alike. A word
// that several ways can write costs the sum of their chances: the way is
// taken off the stack with the chances the ways have once the word is
// known, and put back with the chances they had before. Then the case form
// (small or not; Capitalised or CAPITALS) from the word's habit and the
// text's own counts, and for a type that comes for the first time its
// class, from five counted estimates mixed by learned weights.
//
// The choice between the voice and FLZ's two coders has a prior chance
// learned by context: how much the table knows of the two items before, how
// often the text has had the word before, the place for the case form, and
// whether FLZ's own choice leans to the word coder. FLZ's two coders and
// their own choice learn every token as they would without the table, so
// the encoder can write the code without the table in the same pass.
//
// Whole numbers only: costs from the tables of logarithms of
// text_mixing.hpp, weights in fixed point. The table is read once in a
// process, when a code first needs it, and shared by every thread.
#pragma once

#include <algorithm>
#include <array>
#include <atomic>
#include <bit>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <future>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include "text_mixing.hpp"
#include "word_table_data.hpp"

namespace flz::detail::word_table {

using u8 = std::uint8_t;
using u16 = std::uint16_t;
using u32 = std::uint32_t;
using u64 = std::uint64_t;
using i64 = std::int64_t;

// The table cannot be read: the program's own copy is damaged.
struct Error : std::runtime_error {
    explicit Error(const std::string& why) : std::runtime_error("word table: " + why) {}
};

inline int bw(u64 v) { return v == 0 ? 0 : 64 - __builtin_clzll(v); }

inline constexpr u32 kIdBits = 21;  // an item number is below 2^21
inline constexpr u32 kHabits = 13 * 13 * 13;
inline constexpr u32 kNoHabit = 65535;  // an item that takes no case form
inline constexpr u32 kNoKey = 0xFFFFFFFFu;  // a token of FLZ's rare class, which has no type number

inline bool is_cap(u8 c) { return c >= 'A' && c <= 'Z'; }
inline bool is_small(u8 c) { return c >= 'a' && c <= 'z'; }
inline bool is_mark(const std::string& s) { return !s.empty() && s[0] == '\x01'; }
// A word takes a case form if it has a small letter and no capital.
inline bool takes_case(const std::string& s)
{
    if (s.empty() || s[0] == '\x01')
        return false;
    bool small = false;
    for (const char c : s) {
        if (is_cap(static_cast<u8>(c)))
            return false;
        small = small || is_small(static_cast<u8>(c));
    }
    return small;
}

// Case habits: a digit for each place (after plain space, after another
// mark, after the end of a sentence). Below 12 the usual form there is
// digit / 4 (small, Capitalised, CAPITALS) and digit % 4 how sure, as eight
// observations at that place; 12: nothing known. The habit is digit0 + 13 *
// digit1 + 169 * digit2.
inline std::array<u32, 3> digit_counts(u32 d)
{
    std::array<u32, 3> k{};
    if (d >= 12)
        return k;
    static constexpr u32 main_of[4] = {2, 5, 7, 8};
    const u32 which = d / 4, m = main_of[d % 4], other = 8 - m;
    k[which] = m;
    u32 o[2], n = 0;
    for (u32 i = 0; i < 3; ++i)
        if (i != which)
            o[n++] = i;
    k[o[0]] = other / 2 + other % 2;
    k[o[1]] = other / 2;
    return k;
}
inline std::array<u32, 9> habit_counts(u32 h)
{
    std::array<u32, 9> k{};
    for (u32 place = 0; place < 3; ++place, h /= 13) {
        const std::array<u32, 3> d = digit_counts(h % 13);
        for (u32 f = 0; f < 3; ++f)
            k[place * 3 + f] = d[f];
    }
    return k;
}

// ---- the table as it is read ----

struct Item {
    std::string s;         // a word in small letters, or 0x01 and the marks of a separator
    u32 band = 0;          // index into Store::word_counts
    u32 habit = kNoHabit;  // below kHabits, or kNoHabit
};
struct List {
    u32 a = 0, b = 0;      // the items before (a is 0 in the lists after one item)
    u32 rest = 0;          // index into the table of "others"
    u32 first = 0, n = 0;  // its followers in the arrays of the level
};
struct Level {
    std::vector<u32> counts;   // the whole numbers of the follower counts' levels, ascending
    std::vector<u32> rests;    // the whole numbers of the levels of "others", ascending
    std::vector<List> lists;   // sorted by (a, b)
    std::vector<u32> id, lev;  // followers: item number ascending within a list, index into `counts`
};
struct Store {
    std::array<u64, 9> case_rest{};  // case counts of the words outside the table
    std::vector<u32> word_counts;    // the whole numbers of the items' own counts, descending (the bands)
    std::vector<Item> items;         // items[0] is unused: item 0 means "outside the table"
    Level one, two;                  // followers after one item, after two items
    u32 size() const { return static_cast<u32>(items.size() - 1); }
};

// ---- the packed form ----
//
// "FLZK", then one binary range code: a head (form, order, case counts of
// the words outside, the levels), the items band by band (each spelling as
// the bytes it shares with the one before and the bytes that follow, which
// five hashed contexts of the bytes before predict, mixed on the logistic
// scale; its case habit), per item the items that follow it and their
// levels, and per pair of items its followers as places in the list after
// the second item. Numbers are coded as their bit length down a tree of
// adaptive bits and the bits below the leading one.
namespace packed {

struct Bit {
    u16 p = 32768;  // the chance of a 1, of 65536
    u8 n = 0;       // how many it has seen, up to its limit
};
// The pace of learning after n observations: 1 / (n + 1.5), of 65536.
inline constexpr std::array<u32, 256> kRates = [] {
    std::array<u32, 256> r{};
    for (u32 n = 0; n < 256; ++n)
        r[n] = 65536 * 2 / (2 * n + 3);
    return r;
}();
inline void learn(Bit& b, int bit, u8 limit = 255)
{
    const int target = bit ? 65535 : 0;
    b.p = static_cast<u16>(static_cast<int>(b.p) + static_cast<int>((i64{target - static_cast<int>(b.p)} * kRates[b.n]) >> 16));
    b.p = std::clamp<u16>(b.p, 24, 65535 - 24);
    if (b.n < limit)
        ++b.n;
}

// The range decoder; the writer's carry goes through a held byte, as in LZMA.
struct Reader {
    const u8* p;
    const u8* end;
    u32 range = 0xFFFFFFFFu, code = 0;
    Reader(const u8* from, const u8* to) : p(from), end(to)
    {
        next();
        for (int i = 0; i < 4; ++i)
            code = code << 8 | next();
    }
    u8 next() { return p < end ? *p++ : 0; }
    int bit(u32 p1)
    {
        const u32 bound = static_cast<u32>((u64{range} * p1) >> 16);
        int b;
        if (code < bound) {
            range = bound;
            b = 1;
        } else {
            code -= bound;
            range -= bound;
            b = 0;
        }
        while (range < (1u << 24)) {
            code = code << 8 | next();
            range <<= 8;
        }
        return b;
    }
};

// A number of up to 32 bits under a context: its bit length down a tree of
// adaptive bits, then up to five bits under the leading one with adaptive
// bits of their own, the rest one adaptive bit per place.
struct Num {
    static constexpr std::size_t kTop = 5;
    struct Model {
        Bit length[64];
        Bit top[33][1 << kTop];
    };
    std::vector<Model> m;
    Bit low[33][32];
    explicit Num(std::size_t contexts) : m(contexts) {}
    u32 read(Reader& rc, std::size_t ctx)
    {
        Model& t = m[ctx];
        u32 node = 1;
        for (int k = 5; k >= 0; --k) {
            Bit& b = t.length[node];
            const int bit = rc.bit(b.p);
            learn(b, bit);
            node = node << 1 | static_cast<u32>(bit);
        }
        const u32 len = node - 64;
        if (len <= 1)
            return len;
        if (len > 32)
            throw Error("damaged: a number of more than 32 bits");
        u32 out = 1, tnode = 1;
        for (u32 k = len - 1; k-- > 0;) {
            const bool own = len - 2 - k < kTop;
            Bit& b = own ? t.top[len][tnode] : low[len][k];
            const int bit = rc.bit(b.p);
            learn(b, bit);
            out = out << 1 | static_cast<u32>(bit);
            if (own)
                tnode = tnode << 1 | static_cast<u32>(bit);
        }
        return out;
    }
};

// The squash table of lpaq1 (Matt Mahoney, public domain), whole numbers.
inline constexpr int kSquashKnots[33] = {1,    2,    3,    6,    10,   16,   27,   45,   73,   120,  194,  310,  488,  747,  1101, 1546, 2047,
                                         2549, 2994, 3348, 3607, 3785, 3901, 3975, 4022, 4050, 4068, 4079, 4085, 4089, 4092, 4093, 4094};
struct Squash {
    int sq[4096]{};  // squash(x - 2048)
    int st[4096]{};  // stretch(p)
    constexpr Squash()
    {
        const int* t = kSquashKnots;
        for (int x = -2048; x < 2048; ++x) {
            const int w = x & 127, i = (x >> 7) + 16;
            sq[x + 2048] = (t[i] * (128 - w) + t[i + 1] * w + 64) >> 7;
        }
        int pi = 0;
        for (int x = -2047; x <= 2047; ++x) {
            const int v = sq[x + 2048];
            for (int i = pi; i <= v; ++i)
                st[i] = x;
            pi = v + 1;
        }
        for (int i = pi; i < 4096; ++i)
            st[i] = 2047;
    }
};
inline constexpr Squash kSquash{};

// The bytes of the spellings: five hashed contexts of the bytes before, mixed on the logistic scale.
struct Letters {
    static constexpr std::size_t kInputs = 5;
    struct Slot {
        u16 p = 32768;
        u8 n = 0, check = 0;
    };
    std::vector<Slot> slots;
    std::size_t mask;
    std::vector<std::array<int, kInputs + 1>> weights;
    explicit Letters(u32 items) : slots(std::size_t{1} << std::clamp(bw(items) + 3, 18, 23)), mask(slots.size() - 1), weights(256 * 3)
    {
        for (auto& w : weights)
            w.fill(1 << 14);
    }
    u8 read(Reader& rc, const std::array<u64, kInputs>& h, std::size_t which)
    {
        const Squash& q = kSquash;
        u32 node = 1;
        for (int k = 7; k >= 0; --k) {
            std::array<Slot*, kInputs> s;
            std::array<int, kInputs + 1> x;
            for (std::size_t i = 0; i < kInputs; ++i) {
                const u64 z = (h[i] + node) * 0x9E3779B97F4A7C15ULL;
                Slot& sl = slots[(z >> 24) & mask];
                const u8 check = static_cast<u8>(z >> 56);
                if (sl.check != check && sl.n != 0) {
                    sl.p = 32768;
                    sl.n = 0;
                }
                sl.check = check;
                s[i] = &sl;
                x[i] = q.st[sl.p >> 4];
            }
            x[kInputs] = 256;
            std::array<int, kInputs + 1>& w = weights[which * 256 + node];
            i64 dot = 0;
            for (std::size_t i = 0; i <= kInputs; ++i)
                dot += i64{w[i]} * x[i];
            const int p12 = q.sq[std::clamp<i64>(dot >> 16, -2047, 2047) + 2048];
            const u32 p16 = std::clamp<u32>(static_cast<u32>(p12) << 4, 32, 65536 - 32);
            const int bit = rc.bit(p16);
            const int miss = (bit << 12) - p12;
            for (std::size_t i = 0; i <= kInputs; ++i)
                w[i] += (x[i] * miss * 3) >> 14;
            for (std::size_t i = 0; i < kInputs; ++i) {
                Slot& sl = *s[i];
                const int target = bit ? 65535 : 0;
                sl.p = static_cast<u16>(static_cast<int>(sl.p) + static_cast<int>((i64{target - static_cast<int>(sl.p)} * kRates[sl.n]) >> 16));
                if (sl.n < 60)
                    ++sl.n;
            }
            node = node << 1 | static_cast<u32>(bit);
        }
        return static_cast<u8>(node);
    }
};

inline std::size_t item_ctx(const Store& s, u32 a)  // 0..31: how common an item is, marks apart
{
    if (a == 0)
        return 0;
    return is_mark(s.items[a].s) ? 22 + static_cast<std::size_t>(std::min(bw(a), 9)) : 1 + static_cast<std::size_t>(std::min(bw(a), 20));
}

// Reads the packed form into `s`: the head and the levels; the items (bands,
// spellings, case habits); the children of every item (its followers, and
// the items b for which "after a, b" has a list); the lists after two items,
// their followers as places in the list after the second item, the
// commonest first.
class Unpacker {
public:
    Unpacker(Reader& r, Store& st) : rc_(r), s_(st) {}

    void run()
    {
        Num plain(24);
        if (num(plain, 0) != 1)
            throw Error("not of form 1");
        if (num(plain, 0) != 0)
            throw Error("exact case counts, not case habits");
        order_ = num(plain, 0);
        if (order_ > 2)
            throw Error("damaged: order");
        for (u64& c : s_.case_rest) {
            const u32 lo = num(plain, 23), hi = num(plain, 23);
            c = u64{hi} << 32 | lo;
        }
        table(plain, s_.word_counts, true);
        table(plain, s_.one.counts, false);
        table(plain, s_.one.rests, false);
        table(plain, s_.two.counts, false);
        table(plain, s_.two.rests, false);
        if (s_.word_counts.empty() || s_.one.counts.empty() || s_.one.rests.empty() || s_.two.counts.empty() || s_.two.rests.empty())
            throw Error("damaged: an empty table of levels");
        for (const std::vector<u32>* t : {&s_.one.counts, &s_.two.counts})
            if (t->front() == 0)
                throw Error("damaged: a follower count of zero");
        const u32 v = num(plain, 0);
        if (v == 0 || v >= (1u << kIdBits) - 1)
            throw Error("damaged: number of items");
        s_.items.resize(std::size_t{v} + 1);
        read_items(v);
        read_one(v);
        places();
        read_two(v);
    }

private:
    u32 num(Num& n, std::size_t ctx) { return n.read(rc_, ctx); }

    void table(Num& n, std::vector<u32>& t, bool falling)
    {
        const u32 size = num(n, 0);
        if (size > 4096)
            throw Error("damaged: a table of levels");
        t.resize(size);
        u32 last = 0;
        std::size_t ctx = 1;
        for (u32 k = 0; k < size; ++k) {
            const u32 got = num(n, ctx);
            t[k] = k == 0 ? got : falling ? last - got - 1 : last + got + 1;
            last = t[k];
            ctx = 2 + static_cast<std::size_t>(std::min(bw(got), 20));
        }
    }

    void read_items(u32 v)
    {
        Num band_size(32), lcp_n(64), len_n(64), habit_n(44 + 2 * 13 * 3);
        Letters letters(v);
        u32 id = 1;
        std::string before;
        u32 lcp_before = 0;
        for (u32 band = 0; band < s_.word_counts.size(); ++band) {
            const u32 n = num(band_size, static_cast<std::size_t>(std::min(bw(band), 31)));
            for (u32 k = 0; k < n; ++k, ++id) {
                if (id > v)
                    throw Error("damaged: too many items");
                Item& it = s_.items[id];
                it.band = band;
                const u32 lcp = num(lcp_n, static_cast<std::size_t>(std::min<u32>(lcp_before, 15)) * 2 + (k == 0 ? 1 : 0) + (before.empty() || before[0] != '\x01' ? 0 : 32));
                if (lcp > before.size())
                    throw Error("damaged: spelling");
                const u32 more = num(len_n, static_cast<std::size_t>(std::min<u32>(lcp, 15)) + (lcp > 0 && before[0] == '\x01' ? 16 : 0));
                if (lcp + more > 64)
                    throw Error("damaged: a spelling too long");
                it.s.assign(before, 0, lcp);
                for (u32 j = 0; j < more; ++j) {
                    const std::size_t at = lcp + j;
                    const u8 c1 = at >= 1 ? static_cast<u8>(it.s[at - 1]) : 0, c2 = at >= 2 ? static_cast<u8>(it.s[at - 2]) : 0;
                    const u8 c3 = at >= 3 ? static_cast<u8>(it.s[at - 3]) : 0, c4 = at >= 4 ? static_cast<u8>(it.s[at - 4]) : 0;
                    const u8 above = j == 0 && at < before.size() ? static_cast<u8>(before[at]) : 0;  // the byte this one must come after
                    const std::size_t where = at == 0 ? 0 : j == 0 ? 1 : 2;
                    const std::array<u64, Letters::kInputs> h{
                        (u64{1} << 40) + (u64{c1} << 8),
                        (u64{2} << 40) + (u64{c1} << 8 | u64{c2} << 16),
                        (u64{3} << 40) + (u64{c1} << 8 | u64{c2} << 16 | u64{c3} << 24),
                        (u64{4} << 40) + (u64{c1} << 8 | u64{c2} << 16 | u64{c3} << 24 | u64{c4} << 32) + (u64{std::min<std::size_t>(at, 7)} << 44),
                        (u64{5} << 40) + (u64{above} << 8 | u64{c1} << 16) + (u64{where} << 44) + (u64{std::min<u32>(more - j, 3)} << 48)};
                    it.s.push_back(static_cast<char>(letters.read(rc_, h, where)));
                }
                if (takes_case(it.s)) {
                    u32 got = 0, mul = 1, last = 0;
                    for (std::size_t place = 0; place < 3; ++place, mul *= 13) {
                        const std::size_t ctx = place == 0 ? static_cast<std::size_t>(std::min(bw(id), 21)) + (it.s.size() <= 3 ? 22 : 0)
                                                           : 44 + (place - 1) * 13 * 3 + last * 3 + static_cast<std::size_t>(std::min(bw(id) / 8, 2));
                        last = num(habit_n, ctx);
                        if (last > 12)
                            throw Error("damaged: habit");
                        got += last * mul;
                    }
                    it.habit = got;
                }
                lcp_before = lcp;
                before = it.s;
            }
        }
        if (id != v + 1)
            throw Error("damaged: items");
    }

    void read_one(u32 v)
    {
        child_first_.assign(std::size_t{v} + 2, 0);
        one_of_.assign(std::size_t{v} + 1, ~0u);
        Num count_n(32), gap_n(16 * 23), kind_n(32 * 23), rest_n(34);
        std::vector<std::pair<u32, u32>> kids;
        for (u32 a = 0; a <= v; ++a) {
            child_first_[a] = static_cast<u32>(child_id_.size());
            const std::size_t ca = item_ctx(s_, a);
            const u32 n = num(count_n, ca);
            if (n > v + 1)
                throw Error("damaged: children");
            kids.assign(n, {0, 0});
            u32 next = 0;  // the smallest item number the next child may have
            for (u32 k = 0; k < n; ++k) {
                const u32 gap = num(gap_n, static_cast<std::size_t>(std::min(bw(n - k), 15)) * 23 + static_cast<std::size_t>(bw(next)));
                kids[k].first = next + gap;
                if (gap > v || kids[k].first > v)
                    throw Error("damaged: child");
                next = kids[k].first + 1;
            }
            u64 kept = 0;
            u32 real = 0;
            for (u32 k = 0; k < n; ++k) {
                const u32 b = kids[k].first;
                if (b == 0 || is_mark(s_.items[b].s))
                    kids[k].second = 0;
                else
                    kids[k].second = num(kind_n, ca * 23 + static_cast<std::size_t>(bw(b)));
                if (kids[k].second != 0) {
                    if (kids[k].second > s_.one.counts.size())
                        throw Error("damaged: level");
                    kept += s_.one.counts[kids[k].second - 1];
                    ++real;
                }
            }
            if (real != 0) {
                const u32 rest = num(rest_n, static_cast<std::size_t>(std::min(bw(kept), 33)));
                if (rest >= s_.one.rests.size())
                    throw Error("damaged: others");
                List li;
                li.b = a;
                li.rest = rest;
                li.first = static_cast<u32>(s_.one.id.size());
                li.n = real;
                for (u32 k = 0; k < n; ++k)
                    if (kids[k].second != 0) {
                        s_.one.id.push_back(kids[k].first);
                        s_.one.lev.push_back(kids[k].second - 1);
                    }
                s_.one.lists.push_back(li);
                one_of_[a] = static_cast<u32>(s_.one.lists.size() - 1);
            }
            for (u32 k = 0; k < n; ++k) {
                child_id_.push_back(kids[k].first);
                child_kind_.push_back(kids[k].second);
            }
        }
        child_first_[std::size_t{v} + 1] = static_cast<u32>(child_id_.size());
    }

    // The places of the followers of each list after one item, the commonest first (order 2).
    void places()
    {
        if (order_ != 2)
            return;
        at_place_.resize(s_.one.id.size());
        std::vector<u32> start;
        const std::size_t levels = s_.one.counts.size();
        for (const List& li : s_.one.lists) {
            start.assign(levels + 1, 0);
            for (u32 k = 0; k < li.n; ++k)
                ++start[levels - 1 - s_.one.lev[li.first + k]];
            u32 sum = 0;
            for (u32& x : start) {
                const u32 c = x;
                x = sum;
                sum += c;
            }
            for (u32 k = 0; k < li.n; ++k) {
                const u32 p = start[levels - 1 - s_.one.lev[li.first + k]]++;
                at_place_[li.first + p] = k;
            }
        }
    }

    void read_two(u32 v)
    {
        Num n_n(64), gap_n(8 * 23 * 4), raw_gap_n(16 * 23), lev_n(40 * 4), rest_n(64);
        std::vector<Bit> has(32 * 23), raw_bit(4);
        std::vector<std::pair<u32, u32>> e;  // (place or item number, level)
        for (u32 a = 0; a <= v; ++a) {
            for (u32 c = child_first_[a]; c < child_first_[a + 1]; ++c) {
                const u32 b = child_id_[c], kind = child_kind_[c];
                const u32 parent = kind == 0 ? 0 : s_.one.counts[kind - 1];  // the count of b after a
                int there = 1;
                if (kind != 0) {
                    Bit& hb = has[static_cast<std::size_t>(std::min(bw(parent), 31)) * 23 + static_cast<std::size_t>(bw(b))];
                    there = rc_.bit(hb.p);
                    learn(hb, there);
                }
                if (!there)
                    continue;
                const List* fol = one_of_[b] == ~0u ? nullptr : &s_.one.lists[one_of_[b]];
                List li;
                const std::size_t pc = kind == 0 ? 0 : 1 + static_cast<std::size_t>(std::min(bw(parent), 30));
                li.n = num(n_n, pc) + 1;
                int raw = order_ == 0 || fol == nullptr;
                if (order_ != 0 && fol != nullptr) {
                    raw = rc_.bit(raw_bit[0].p);
                    learn(raw_bit[0], raw);
                }
                const u32 universe = raw ? v + 1 : fol->n;
                if (li.n == 0 || li.n > universe)
                    throw Error("damaged: more followers than there can be");
                e.assign(li.n, {0, 0});
                u32 next = raw ? 1 : 0;
                for (u32 k = 0; k < li.n; ++k) {
                    u32 gap;
                    if (raw)
                        gap = num(raw_gap_n, static_cast<std::size_t>(std::min(bw(li.n - k), 15)) * 23 + static_cast<std::size_t>(bw(next)));
                    else
                        gap = num(gap_n, (static_cast<std::size_t>(std::min(bw(li.n - k), 7)) * 23 + static_cast<std::size_t>(bw(universe - next))) * 4 +
                                             static_cast<std::size_t>(std::min(bw(next), 3)));
                    if (gap >= universe)
                        throw Error("damaged: follower");
                    e[k].first = next + gap;
                    if (e[k].first >= universe)
                        throw Error("damaged: follower");
                    next = e[k].first + 1;
                }
                u64 kept = 0;
                for (u32 k = 0; k < li.n; ++k) {
                    std::size_t ctx;
                    if (raw) {
                        ctx = 36 + static_cast<std::size_t>(std::min(bw(li.n), 3));
                    } else {
                        const u32 k1 = order_ == 2 ? at_place_[fol->first + e[k].first] : e[k].first;
                        const u32 after_b = s_.one.counts[s_.one.lev[fol->first + k1]];  // the count of the follower after b alone
                        const u64 expect = kind == 0 ? after_b : u64{parent} * after_b / std::max<u64>(1, sum_one(*fol));
                        ctx = kind == 0 ? 26 + static_cast<std::size_t>(std::min(bw(expect) / 3, 9)) : static_cast<std::size_t>(std::min(bw(expect), 25));
                    }
                    e[k].second = num(lev_n, ctx * 4 + static_cast<std::size_t>(std::min(bw(li.n), 3)));
                    if (e[k].second >= s_.two.counts.size())
                        throw Error("damaged: level");
                    kept += s_.two.counts[e[k].second];
                }
                {
                    std::size_t ctx;
                    if (kind != 0) {
                        const u64 left = parent > kept ? parent - kept : 0;
                        ctx = static_cast<std::size_t>(std::min(bw(left), 31));
                    } else {
                        ctx = 32 + static_cast<std::size_t>(std::min(bw(kept), 31));
                    }
                    li.rest = num(rest_n, ctx);
                    if (li.rest >= s_.two.rests.size())
                        throw Error("damaged: others");
                }
                li.a = a;
                li.b = b;
                li.first = static_cast<u32>(s_.two.id.size());
                if (!raw)
                    for (u32 k = 0; k < li.n; ++k) {
                        const u32 k1 = order_ == 2 ? at_place_[fol->first + e[k].first] : e[k].first;
                        e[k].first = s_.one.id[fol->first + k1];
                    }
                if (!raw && order_ == 2)
                    std::sort(e.begin(), e.end());
                for (u32 k = 0; k < li.n; ++k) {
                    s_.two.id.push_back(e[k].first);
                    s_.two.lev.push_back(e[k].second);
                }
                s_.two.lists.push_back(li);
            }
        }
    }

    // The total of a list after one item (kept counts and others), remembered per list.
    u64 sum_one(const List& li)
    {
        const std::size_t at = static_cast<std::size_t>(&li - s_.one.lists.data());
        if (sums_.size() < s_.one.lists.size())
            sums_.resize(s_.one.lists.size(), 0);
        if (sums_[at] == 0) {
            u64 t = s_.one.rests[li.rest];
            for (u32 k = 0; k < li.n; ++k)
                t += s_.one.counts[s_.one.lev[li.first + k]];
            sums_[at] = t;
        }
        return sums_[at];
    }

    Reader& rc_;
    Store& s_;
    u32 order_ = 2;
    std::vector<u32> child_first_, child_id_, child_kind_;  // kind: count level + 1, or 0 for "only a context"
    std::vector<u32> one_of_;                               // the list after one item, per item
    std::vector<u32> at_place_;                             // per place in a list after one item, the follower there
    std::vector<u64> sums_;
};

}  // namespace packed

// ---- whole-number costs ----

// log2(x) with 16 fractional bits, x >= 1, from the cost table of text_mixing.hpp.
inline i64 lg(u64 x)
{
    const int n = bw(x);  // x in [2^(n-1), 2^n)
    const u32 m = n >= 17 ? static_cast<u32>(x >> (n - 17)) : static_cast<u32>(x << (17 - n));  // in [65536, 131072)
    return (i64{n} << 16) - mixing_detail::Costs::get().of(m >> 1);
}
inline i64 chance_cost(u32 chance) { return (i64{16} << 16) - lg(chance); }  // -log2(chance / 65536), chance 1..65535
inline constexpr i64 kNever = i64{1} << 40;                                   // the cost of what cannot be written

// One decision of the voice: the chance of "left" from two summed weights;
// nothing to decide when one side is empty. `code(left, chance)` writes or
// reads it (chance of left, of 65536) and returns what was coded.
template <class Code> inline bool decide(bool left, u64 left_weight, u64 both, Code& code)
{
    if (left_weight == 0 || left_weight == both) {
        const bool forced = left_weight != 0;
        if (Code::kWrites && left != forced)
            throw std::logic_error("word table: a decision without a chance");
        return forced;
    }
    u32 chance;
    if (both < (u64{1} << 47))
        chance = static_cast<u32>((left_weight << 16) / both);
    else
        chance = static_cast<u32>(left_weight / (both >> 16));
    chance = std::clamp<u32>(chance, 1, 65535);
    return code(left, chance);
}

// Takers of decisions: one that only adds up their cost; one that keeps them
// for the stack (a decision is its chance times two plus the bit, as
// text_mixing.hpp keeps them) and adds up their cost; one that reads them.
struct CostOnly {
    static constexpr bool kWrites = true;
    i64 cost = 0;
    bool operator()(bool left, u32 chance)
    {
        cost += chance_cost(left ? chance : 65536 - chance);
        return left;
    }
};
struct Keep {
    static constexpr bool kWrites = true;
    std::vector<mixing_detail::Decision>& to;
    i64 cost = 0;
    bool operator()(bool left, u32 chance)
    {
        to.push_back(chance << 1 | (left ? 1u : 0u));
        cost += chance_cost(left ? chance : 65536 - chance);
        return left;
    }
};
struct Take {
    static constexpr bool kWrites = false;
    mixing_detail::Stack& from;
    bool operator()(bool, u32 chance) { return from.pop(chance) != 0; }
};

// ---- the table in plain arrays ----

struct View {
    u32 n = 0;      // followers
    u32 total = 0;  // T: four times (kept counts and others)
    u32 sum = 0;    // the sum of the weights W = 4 * count - 3
    u32 at = 0;     // where its followers start
    u32 level = 0;  // 1 after one item, 2 after two
};
inline constexpr u32 kBlock = 64;  // followers searched by halving over blocks, then inside the block

struct Plain {
    u32 v = 0;
    std::vector<u32> band_first, band_words, band_rep;  // per band: its first item, its first word (marks come first), the count
    std::vector<u64> band_cum;                          // the summed counts of the words of the bands before
    std::vector<u32> off1, tot1;                        // per item: where its list after one item starts; its total T (0: none)
    std::vector<u32> id1, cum1;                         // followers: item number, and the summed weights up to and with it
    std::vector<u32> ctx_first;                         // per first item: its range of lists after two items
    std::vector<u32> ctx_b, ctx_off, ctx_tot;
    std::vector<u32> id2, cum2;
    std::vector<u16> habit;  // per item (kNoHabit: takes no case)
    std::array<u64, 9> case_all{};

    // From the table as read; its followers' item numbers are taken over.
    explicit Plain(Store& s) : v(s.size())
    {
        const u32 bands = static_cast<u32>(s.word_counts.size());
        band_first.assign(bands + 1, v + 1);
        band_words.assign(bands + 1, v + 1);
        band_rep = s.word_counts;
        for (u32 id = v; id >= 1; --id) {
            const u32 b = s.items[id].band;
            if (b >= bands)
                throw Error("damaged: band");
            band_first[b] = id;
            if (!is_mark(s.items[id].s))
                band_words[b] = id;
        }
        for (u32 b = bands; b-- > 0;) {
            band_first[b] = std::min(band_first[b], band_first[b + 1]);
            band_words[b] = std::min(band_words[b], band_first[b + 1]);
        }
        band_cum.assign(bands + 1, 0);
        for (u32 b = 0; b < bands; ++b)
            band_cum[b + 1] = band_cum[b] + u64{band_first[b + 1] - band_words[b]} * band_rep[b];
        habit.assign(std::size_t{v} + 1, static_cast<u16>(kNoHabit));
        case_all = s.case_rest;
        for (u32 id = 1; id <= v; ++id) {
            habit[id] = static_cast<u16>(s.items[id].habit);
            if (takes_case(s.items[id].s) && s.items[id].habit != kNoHabit) {
                const std::array<u32, 9> cs = habit_counts(s.items[id].habit);
                for (std::size_t k = 0; k < 9; ++k)
                    case_all[k] += cs[k];
            }
        }
        off1.assign(std::size_t{v} + 2, 0);
        tot1.assign(std::size_t{v} + 1, 0);
        id1 = std::move(s.one.id);
        cum1.resize(id1.size());
        {
            std::size_t l = 0;
            for (u32 a = 0; a <= v; ++a) {
                off1[a] = l < s.one.lists.size() ? s.one.lists[l].first : static_cast<u32>(id1.size());
                if (l < s.one.lists.size() && s.one.lists[l].b == a) {
                    const List& li = s.one.lists[l];
                    u64 sum = 0, counts = s.one.rests[li.rest];
                    for (u32 k = 0; k < li.n; ++k) {
                        const u32 c = s.one.counts[s.one.lev[li.first + k]];
                        sum += 4 * u64{c} - 3;
                        counts += c;
                        cum1[li.first + k] = static_cast<u32>(sum);
                    }
                    if (4 * counts > 0xFFFFFFFFull)
                        throw Error("a total is too large");
                    tot1[a] = static_cast<u32>(4 * counts);
                    ++l;
                }
            }
            off1[std::size_t{v} + 1] = static_cast<u32>(id1.size());
        }
        ctx_first.assign(std::size_t{v} + 2, 0);
        id2 = std::move(s.two.id);
        cum2.resize(id2.size());
        {
            std::size_t l = 0;
            for (u32 a = 0; a <= v; ++a) {
                ctx_first[a] = static_cast<u32>(l);
                while (l < s.two.lists.size() && s.two.lists[l].a == a) {
                    const List& li = s.two.lists[l];
                    u64 sum = 0, counts = s.two.rests[li.rest];
                    for (u32 k = 0; k < li.n; ++k) {
                        const u32 c = s.two.counts[s.two.lev[li.first + k]];
                        sum += 4 * u64{c} - 3;
                        counts += c;
                        cum2[li.first + k] = static_cast<u32>(sum);
                    }
                    if (4 * counts > 0xFFFFFFFFull)
                        throw Error("a total is too large");
                    ctx_b.push_back(li.b);
                    ctx_off.push_back(li.first);
                    ctx_tot.push_back(static_cast<u32>(4 * counts));
                    ++l;
                }
            }
            ctx_first[std::size_t{v} + 1] = static_cast<u32>(l);
            ctx_off.push_back(static_cast<u32>(id2.size()));
        }
    }
    u64 bytes() const
    {
        const auto b = [](const auto& x) { return u64(x.size()) * sizeof(x[0]); };
        return b(band_first) + b(band_words) + b(band_rep) + b(band_cum) + b(off1) + b(tot1) + b(id1) + b(cum1) + b(ctx_first) + b(ctx_b) + b(ctx_off) + b(ctx_tot) + b(id2) +
               b(cum2) + b(habit);
    }

    bool one(u32 b, View& w) const
    {
        if (b > v || tot1[b] == 0)
            return false;
        w.at = off1[b];
        w.n = off1[b + 1] - off1[b];
        w.total = tot1[b];
        w.sum = cum1[w.at + w.n - 1];
        w.level = 1;
        return true;
    }
    bool two(u32 a, u32 b, View& w) const
    {
        if (a > v)
            return false;
        const u32* from = ctx_b.data() + ctx_first[a];
        const u32* to = ctx_b.data() + ctx_first[a + 1];
        const u32* it = std::lower_bound(from, to, b);
        if (it == to || *it != b)
            return false;
        const std::size_t c = static_cast<std::size_t>(it - ctx_b.data());
        w.at = ctx_off[c];
        w.n = ctx_off[c + 1] - ctx_off[c];
        w.total = ctx_tot[c];
        w.sum = cum2[w.at + w.n - 1];
        w.level = 2;
        return true;
    }
    const u32* ids(const View& w) const { return (w.level == 1 ? id1.data() : id2.data()) + w.at; }
    const u32* cums(const View& w) const { return (w.level == 1 ? cum1.data() : cum2.data()) + w.at; }
    // Where the word is in the list, if it is.
    bool locate(const View& w, u32 word, u32& pos) const
    {
        const u32* from = ids(w);
        const u32* it = std::lower_bound(from, from + w.n, word);
        if (it == from + w.n || *it != word)
            return false;
        pos = static_cast<u32>(it - from);
        return true;
    }
    u32 id_at(const View& w, u32 pos) const { return ids(w)[pos]; }
    u32 weight_at(const View& w, u32 pos) const { return cums(w)[pos] - (pos == 0 ? 0 : cums(w)[pos - 1]); }
    // The search for the place `pos` (known to a writer; a reader gets it from the decisions).
    template <class Code> u32 walk(const View& w, u32 pos, Code& code) const
    {
        const u32* cum = cums(w);
        const auto upto = [&](u32 k) -> u64 { return k == 0 ? 0 : cum[k - 1]; };  // the summed weights of the first k followers
        u32 lo = 0, hi = (w.n + kBlock - 1) / kBlock;
        while (hi - lo > 1) {
            const u32 mid = (lo + hi) / 2;
            const u64 base = upto(lo * kBlock);
            if (decide(pos < mid * kBlock, upto(mid * kBlock) - base, upto(std::min(hi * kBlock, w.n)) - base, code))
                hi = mid;
            else
                lo = mid;
        }
        u32 l = lo * kBlock, h = std::min(l + kBlock, w.n);
        while (h - l > 1) {
            const u32 mid = (l + h) / 2;
            if (decide(pos < mid, upto(mid) - upto(l), upto(h) - upto(l), code))
                h = mid;
            else
                l = mid;
        }
        return l;
    }

    // The band of an item (bands are few).
    u32 band_of(u32 id) const
    {
        u32 b = 0;
        while (band_first[b + 1] <= id)
            ++b;
        return b;
    }
    bool has_own(u32 word) const { return word != 0 && word <= v && word >= band_words[band_of(word)]; }
    // By the own count: which band, then which word of the band. Returns the word.
    template <class Code> u32 walk_own(u32 word, Code& code) const
    {
        const u32 bands = static_cast<u32>(band_rep.size());
        const u32 band = word == 0 ? 0 : band_of(word);
        u32 lo = 0, hi = bands;
        while (hi - lo > 1) {
            const u32 mid = (lo + hi) / 2;
            if (decide(band < mid, band_cum[mid] - band_cum[lo], band_cum[hi] - band_cum[lo], code))
                hi = mid;
            else
                lo = mid;
        }
        u32 l = band_words[lo], h = band_first[lo + 1];
        while (h - l > 1) {
            const u32 mid = (l + h) / 2;
            if (decide(word < mid, mid - l, h - l, code))
                h = mid;
            else
                l = mid;
        }
        return l;
    }
};

// The lists that the items before a word give: after both, after the second.
struct Lists {
    View w3, w2;
    bool h3 = false, h2 = false;
    Lists() = default;
    Lists(const Plain& t, u32 a, u32 b) : h3(t.two(a, b, w3)), h2(t.one(b, w2)) {}
};

// What a word costs through each of the three ways (after two items, after one, by its own count), and all ways together.
struct Asked {
    std::array<i64, 3> way{kNever, kNever, kNever};
    i64 sum = kNever;
};
inline u32 list_chance(const View& w) { return std::clamp<u32>(static_cast<u32>((u64{w.sum} << 16) / w.total), 1, 65535); }

inline Asked ask(const Plain& t, const Lists& lists, u32 word)
{
    Asked r;
    const View &w3 = lists.w3, &w2 = lists.w2;
    const bool h3 = lists.h3, h2 = lists.h2;
    i64 before = 0;
    if (h3) {
        const u32 q = list_chance(w3);
        u32 pos;
        if (word != 0 && t.locate(w3, word, pos)) {
            CostOnly k;
            t.walk(w3, pos, k);
            r.way[0] = chance_cost(q) + k.cost;
        }
        before += chance_cost(65536 - q);
    }
    if (h2) {
        const u32 q = list_chance(w2);
        u32 pos;
        if (word != 0 && t.locate(w2, word, pos)) {
            CostOnly k;
            t.walk(w2, pos, k);
            r.way[1] = before + chance_cost(q) + k.cost;
        }
        before += chance_cost(65536 - q);
    }
    if (t.has_own(word)) {
        CostOnly k;
        t.walk_own(word, k);
        r.way[2] = before + k.cost;
    }
    i64 low = kNever;
    for (const i64 x : r.way)
        low = std::min(low, x);
    if (low == kNever)
        return r;
    u64 all = 0;
    for (const i64 x : r.way)
        if (x != kNever)
            all += mixing_detail::Costs::get().chance(x - low);
    r.sum = low + (i64{30} << 16) - lg(all);
    return r;
}

// The word written or read through one way: "is it in the list after two
// items", "in the list after one item", then the search. A writer gives the
// way and the word; a reader gets both from the decisions.
template <class Code> inline std::pair<int, u32> code_word(const Plain& t, const Lists& lists, int way, u32 word, Code& code)
{
    if (lists.h3) {
        const View& w = lists.w3;
        if (decide(way == 0, w.sum, w.total, code)) {
            u32 pos = 0;
            if (Code::kWrites && !t.locate(w, word, pos))
                throw std::logic_error("word table: the word is not in the list of its way");
            pos = t.walk(w, pos, code);
            return {0, Code::kWrites ? word : t.id_at(w, pos)};
        }
    }
    if (lists.h2) {
        const View& w = lists.w2;
        if (decide(way == 1, w.sum, w.total, code)) {
            u32 pos = 0;
            if (Code::kWrites && !t.locate(w, word, pos))
                throw std::logic_error("word table: the word is not in the list of its way");
            pos = t.walk(w, pos, code);
            return {1, Code::kWrites ? word : t.id_at(w, pos)};
        }
    }
    return {2, t.walk_own(word, code)};
}

// Which way the word takes, by the chances once the word is known: two
// decisions, each a chance of 65536, or 0 (that branch cannot be) or 65536
// (it is certain), where nothing is coded.
inline void way_posterior(const Asked& q, u32& p0, u32& p1)
{
    i64 low = kNever;
    for (const i64 x : q.way)
        low = std::min(low, x);
    u64 a[3];
    for (int k = 0; k < 3; ++k)
        a[k] = q.way[static_cast<std::size_t>(k)] == kNever ? 0 : mixing_detail::Costs::get().chance(q.way[static_cast<std::size_t>(k)] - low);
    const u64 all = a[0] + a[1] + a[2];
    p0 = a[0] == 0 ? 0 : a[0] == all ? 65536 : std::clamp<u32>(static_cast<u32>((a[0] << 16) / all), 1, 65535);
    p1 = a[1] == 0 ? 0 : a[2] == 0 ? 65536 : std::clamp<u32>(static_cast<u32>((a[1] << 16) / (a[1] + a[2])), 1, 65535);
}

// The case form: the share of each form at each place over all words of the
// table, the word's habit, and once the text has had the word, the text's
// own counts, which weigh more.
struct CaseModel {
    u64 prior32[3][3];  // 2^32 * (2 g + 1) / (2 G + 3)
    explicit CaseModel(const Plain& t)
    {
        for (int c = 0; c < 3; ++c) {
            const u64 g = t.case_all[static_cast<std::size_t>(c * 3)] + t.case_all[static_cast<std::size_t>(c * 3 + 1)] + t.case_all[static_cast<std::size_t>(c * 3 + 2)];
            for (int f = 0; f < 3; ++f) {
                const u64 num = 2 * t.case_all[static_cast<std::size_t>(c * 3 + f)] + 1, den = 2 * g + 3;
                const int sh = std::max(0, bw(num) - 31);
                prior32[c][f] = ((num >> sh) << 32) / std::max<u64>(1, den >> sh);
            }
        }
    }
    template <class Code> int code(const std::array<u32, 9>& k, const std::array<u32, 9>& text, int cond, int form, Code& code) const
    {
        const std::size_t c = static_cast<std::size_t>(cond * 3);
        const u64 den = u64{k[c]} + k[c + 1] + k[c + 2] + 2, tn = u64{text[c]} + text[c + 1] + text[c + 2];
        u64 p[3];
        for (std::size_t f = 0; f < 3; ++f) {
            const u64 own = ((u64{k[c + f]} << 32) + 2 * prior32[cond][f]) / den;  // 2^32 * num / den
            if (tn > 0 && den > 8)
                p[f] = (8 * own + ((4 * u64{text[c + f]}) << 32)) / (8 + 4 * tn);
            else
                p[f] = (own * den + ((4 * u64{text[c + f]}) << 32)) / (den + 4 * tn);
            p[f] = std::max<u64>(p[f], 1);
        }
        if (decide(form == 0, p[0], p[0] + p[1] + p[2], code))
            return 0;
        return decide(form == 1, p[1], p[1] + p[2], code) ? 1 : 2;
    }
};

// The class of a type that comes for the first time: five counted estimates
// (by how common the word is in the table, by its last two letters, by the
// class of the word before, by its signature, by signature and commonness),
// each leaning on the counts of all, mixed with learned weights; the class
// found by halving. A class tree of the word code has at most as many
// classes as the coder of the tokens' bytes can say (text_mixing.hpp).
struct ClassModel {
    static constexpr std::size_t kClasses = std::size_t{1} << mixing_detail::kClassBits, kEst = 5;
    static constexpr std::array<std::size_t, kEst> kSize{22, 1024, kClasses, 64, 64 * 22};
    std::vector<u32> icg = std::vector<u32>(kClasses, 0);
    u32 ing = 0;
    std::array<std::vector<u32>, kEst> icc, inc;
    std::array<u64, kEst> iew;  // of 2^30
    std::vector<u64> sums = std::vector<u64>(kClasses + 1, 0);

    ClassModel()
    {
        for (std::size_t e = 0; e < kEst; ++e) {
            icc[e].assign(kSize[e] * kClasses, 0);
            inc[e].assign(kSize[e], 0);
        }
        iew.fill((u64{1} << 30) / kEst);
    }
    // The class `cls` of `classes` (at most kClasses), written or read.
    template <class Code> std::size_t code(const std::array<std::size_t, kEst>& at, std::size_t cls, std::size_t classes, Code& code)
    {
        std::array<u64, kEst> w16;
        for (std::size_t e = 0; e < kEst; ++e)
            w16[e] = iew[e] >> 14;
        const u64 gden = u64{50} * ing + kClasses;
        for (std::size_t c = 0; c < classes; ++c) {
            const u64 pg32 = ((u64{50} * icg[c] + 1) << 32) / gden;
            u64 p = 0;
            for (std::size_t e = 0; e < kEst; ++e) {
                const u64 est = ((u64{icc[e][at[e] * kClasses + c]} << 32) + 2 * pg32) / (u64{inc[e][at[e]]} + 2);
                p += w16[e] * est;
            }
            sums[c + 1] = sums[c] + std::max<u64>(1, p >> 8);
        }
        std::size_t lo = 0, hi = classes;
        while (hi - lo > 1) {
            const std::size_t mid = (lo + hi) / 2;
            if (decide(cls < mid, sums[mid] - sums[lo], sums[hi] - sums[lo], code))
                hi = mid;
            else
                lo = mid;
        }
        return lo;
    }
    void learn(const std::array<std::size_t, kEst>& at, std::size_t c)
    {
        const u64 gden = u64{50} * ing + kClasses;
        const u64 pg32 = ((u64{50} * icg[c] + 1) << 32) / gden;
        std::array<u64, kEst> part;
        u64 all = 0;
        for (std::size_t e = 0; e < kEst; ++e) {
            const u64 est = ((u64{icc[e][at[e] * kClasses + c]} << 32) + 2 * pg32) / (u64{inc[e][at[e]]} + 2);
            part[e] = (iew[e] >> 14) * est;
            all += part[e];
        }
        for (std::size_t e = 0; e < kEst; ++e) {
            const i64 target = static_cast<i64>((part[e] << 14) / std::max<u64>(1, all >> 16));  // of 2^30
            iew[e] = static_cast<u64>(static_cast<i64>(iew[e]) + (target - static_cast<i64>(iew[e])) / 100);
            icc[e][at[e] * kClasses + c] += 1;
            inc[e][at[e]] += 1;
        }
        icg[c] += 1;
        ing += 1;
    }
    static std::size_t bytes() { return (22 + 1024 + kClasses + 64 + 64 * 22) * (kClasses + 1) * sizeof(u32); }
};

// ---- the table, read ----

inline u32 fnv1a(const u8* bytes, std::size_t size)
{
    u32 h = 2166136261u;
    for (std::size_t i = 0; i < size; ++i)
        h = (h ^ bytes[i]) * 16777619u;
    return h;
}

// What the voice asks: the table in plain arrays, the spellings and where
// each is, which words take a case form, and the signature of every word
// (the commonest of the 63 commonest items that it follows more than by
// chance).
class Table {
public:
    explicit Table(const std::vector<u8>& d) : hash_(fnv1a(d.data(), d.size())), plain_(unpack(d)), cases_(plain_)
    {
        cased_.assign(std::size_t{plain_.v} + 1, 0);
        index_.assign(std::bit_ceil(std::size_t{plain_.v} * 2 + 2), 0);
        for (u32 id = 1; id <= plain_.v; ++id) {
            cased_[id] = takes_case(spelling_[id]) && plain_.habit[id] != kNoHabit;
            std::size_t at = slot(spelling_[id]);
            while (index_[at] != 0)
                at = (at + 1) & (index_.size() - 1);
            index_[at] = id;
        }
        signatures();
    }

    u32 hash() const { return hash_; }
    u32 items() const { return plain_.v; }
    const Plain& plain() const { return plain_; }
    const CaseModel& cases() const { return cases_; }
    const std::string& spelling(u32 id) const { return spelling_[id]; }
    bool cased(u32 id) const { return cased_[id] != 0; }
    u8 signature(u32 id) const { return signature_[id]; }
    // The item of a word or a separator; 0 where the table has none.
    u32 find(const std::string& s) const
    {
        for (std::size_t at = slot(s);; at = (at + 1) & (index_.size() - 1))
            if (index_[at] == 0 || spelling_[index_[at]] == s)
                return index_[at];
    }

private:
    Plain unpack(const std::vector<u8>& d)
    {
        if (d.size() < 9 || std::memcmp(d.data(), "FLZK", 4) != 0)
            throw Error("not a packed table");
        packed::Reader r(d.data() + 4, d.data() + d.size());
        Store s;
        packed::Unpacker(r, s).run();
        Plain plain(s);
        spelling_.resize(s.items.size());
        for (std::size_t id = 1; id < s.items.size(); ++id)
            spelling_[id] = std::move(s.items[id].s);
        return plain;
    }
    // Where the search for a spelling starts in the index.
    std::size_t slot(const std::string& s) const
    {
        u64 h = 0xcbf29ce484222325ull;
        for (const char c : s)
            h = (h ^ static_cast<u8>(c)) * 0x100000001b3ull;
        return static_cast<std::size_t>(h >> 20) & (index_.size() - 1);
    }
    // The signature with whole numbers: count^2 / total compared by cross multiplication.
    void signatures()
    {
        const Plain& t = plain_;
        signature_.assign(std::size_t{t.v} + 1, 0);
        std::vector<u64> best_n2(std::size_t{t.v} + 1, 0), best_tot(std::size_t{t.v} + 1, 1);
        for (u32 b = 1; b <= std::min<u32>(63, t.v); ++b) {
            View w;
            if (!t.one(b, w))
                continue;
            const u64 total = w.total / 4;
            for (u32 k = 0; k < w.n; ++k) {
                const u64 n = (u64{t.weight_at(w, k)} + 3) / 4;
                if (n < 2)
                    continue;
                const u32 id = t.id_at(w, k);
                if (static_cast<unsigned __int128>(n * n) * best_tot[id] > static_cast<unsigned __int128>(best_n2[id]) * total) {
                    best_n2[id] = n * n;
                    best_tot[id] = total;
                    signature_[id] = static_cast<u8>(b);
                }
            }
        }
    }

    u32 hash_;
    std::vector<std::string> spelling_;
    Plain plain_;
    CaseModel cases_;
    std::vector<u8> cased_, signature_;
    std::vector<u32> index_;  // the items by their spellings, open addressing; 0: an empty slot
};

// Whether the table of the program has been read.
inline std::atomic<bool>& table_read()
{
    static std::atomic<bool> read{false};
    return read;
}
// The table of the program, read when it is first asked for, once in a
// process; every thread shares it and none changes it.
inline const Table& table()
{
    static const Table t = [] {
        std::vector<u8> d(kBytes);
        for (std::size_t i = 0; i < kBytes; ++i)
            d[i] = static_cast<u8>(kPacked[i / 8] >> (8 * (i % 8)));
        if (fnv1a(d.data(), d.size()) != kHash)
            throw Error("its bytes do not have their hash");
        return Table(d);
    }();
    table_read().store(true, std::memory_order_release);
    return t;
}

// Reads the table on a thread of its own, unless it is read already, while
// the caller makes its other tables; table() waits for it. The future waits
// too when it is destroyed.
inline std::future<void> read_ahead()
{
    if (table_read().load(std::memory_order_acquire))
        return {};
    return std::async(std::launch::async, [] { table(); });
}

// ---- the voice while a text is coded ----

// The item of a separator (empty for plain white space) and what kind of
// place follows it (0 after plain space, 1 after another mark, 2 after the
// end of a sentence or a paragraph).
inline std::string separator_item(const std::string& s, int& cond)
{
    std::string core;
    int line_breaks = 0;
    bool end = false;
    for (const char c : s) {
        if (c == '\n')
            ++line_breaks;
        if (c == ' ' || c == '\n' || c == '\r' || c == '\t')
            continue;
        if (c == '.' || c == '!' || c == '?')
            end = true;
        if (core.size() < 6)
            core.push_back(c);
    }
    if (core.empty()) {
        if (line_breaks >= 2) {
            cond = 2;
            return std::string("\x01P");
        }
        cond = 0;
        return std::string();
    }
    cond = (end || line_breaks >= 2) ? 2 : 1;
    return std::string("\x01") + core;
}

// What the voice says of a word token once it is known.
struct Said {
    bool can = false;    // the voice can write it
    i64 cost = kNever;   // the word (all ways by bits back), its case form and, the first time, its class
    u32 p0 = 0, p1 = 0;  // the chances of the ways once the word is known (way_posterior)
};

// The voice's state, the same at both ends: the two items before, the
// separators since the last word, what it keeps of each type of the text
// (its item, how often the text has had it, the text's own case counts),
// and the class estimates. Types are known by FLZ's own type numbers, the
// same at both ends; tokens of FLZ's rare class, which have none, by their
// text. The items and the place of the next word are found from the
// separators before it is known (`begin_word`); they are taken over when the
// word is not empty (`end_word`), as an empty word leaves everything as it was.
class Voice {
public:
    explicit Voice(const Table& k) : k_(k) {}

    // After a separator token of type `key` (kNoKey: of the rare class).
    void separator(u32 key, const std::string& text)
    {
        pending_ += text;
        pending_key_ = pending_count_ == 0 ? key : kNoKey;
        ++pending_count_;
    }
    // Before a word token: the items before it and its place, from what is known.
    void begin_word()
    {
        a_next_ = a_;
        b_next_ = b_;
        cond_next_ = cond_;
        fresh_line_ = false;
        if (pending_count_ != 0) {
            Mark mark;
            if (pending_key_ != kNoKey) {
                if (pending_key_ >= marks_.size())
                    marks_.resize(std::size_t{pending_key_} + 1);
                Mark& m = marks_[pending_key_];
                if (!m.known)
                    m = mark_of(pending_);
                mark = m;
            } else {
                mark = mark_of(pending_);
            }
            cond_next_ = mark.cond;
            if (mark.some) {
                a_next_ = b_;
                b_next_ = mark.item;
                fresh_line_ = true;
            }
        }
        lists_ = Lists(k_.plain(), a_next_, b_next_);
        level_ = lists_.h3 ? (lists_.w3.total >= 32 ? 3 : 2) : lists_.h2 ? 1 : 0;
        u32 before_class = 5;
        if (!fresh_line_ && has_before_) {
            const u32 had = before_rare_ != nullptr ? before_rare_->count : kept_[before_key_].count;
            before_class = had <= 1 ? 0 : had <= 4 ? 1 : had <= 16 ? 2 : had <= 128 ? 3 : 4;
        }
        context_ = (static_cast<std::size_t>(level_) * 6 + before_class) * 3 + static_cast<std::size_t>(cond_next_);
    }
    // The context of the choice before the word (begin_word first), without FLZ's lean.
    std::size_t context() const { return context_; }
    static constexpr std::size_t kContexts = 4 * 6 * 3;

    const std::string& spelling(u32 id) const { return k_.spelling(id); }

    // Writing (before end_word): whether the voice can write the word token
    // `text` of type `key`, case form `form`, class `cls` of `classes`; its
    // cost; the decisions of every way that holds it into `out` (`way_from[w]`
    // to `way_from[w + 1]`), then those of its case form and class (`tail` to the end).
    Said write(u32 key, const std::string& text, int form, std::size_t cls, std::size_t classes, std::vector<mixing_detail::Decision>& out,
               std::array<u32, 4>& way_from, u32& tail)
    {
        Said r;
        Known& kn = known(key, text);
        const u32 id = item(kn, text);
        if (id == 0 || (!k_.cased(id) && form != 0))
            return r;
        const Plain& t = k_.plain();
        std::array<i64, 3> ways{kNever, kNever, kNever};
        u32 pos = 0;
        const bool in3 = lists_.h3 && t.locate(lists_.w3, id, pos), in2 = lists_.h2 && t.locate(lists_.w2, id, pos), own = t.has_own(id);
        const std::array<bool, 3> holds{in3, in2, own};
        for (int way = 0; way < 3; ++way) {
            way_from[static_cast<std::size_t>(way)] = static_cast<u32>(out.size());
            if (holds[static_cast<std::size_t>(way)]) {
                Keep kw{out};
                code_word(t, lists_, way, id, kw);
                ways[static_cast<std::size_t>(way)] = kw.cost;
            }
        }
        way_from[3] = tail = static_cast<u32>(out.size());
        if (!in3 && !in2 && !own)
            return r;
        Asked q;
        q.way = ways;
        q.sum = all_ways(ways);
        way_posterior(q, r.p0, r.p1);
        Keep kt{out};
        if (k_.cased(id))
            k_.cases().code(habit_counts(t.habit[id]), kn.cases, cond_next_, form, kt);
        if (kn.count == 0)
            classes_.code(class_at(text, id), cls, classes, kt);
        r.can = true;
        r.cost = q.sum + kt.cost;
        return r;
    }
    // Reading (before end_word): the word and its way, off the stack.
    struct Word {
        u32 id = 0;
        int way = 2, form = 0;
    };
    Word read_word(mixing_detail::Stack& stack)
    {
        Take take{stack};
        Word w;
        const auto [way, id] = code_word(k_.plain(), lists_, -1, 0, take);
        w.way = way;
        w.id = id;
        return w;
    }
    // Reading, next: the case form of the word `id` the voice read; `first`:
    // its type comes for the first time, else it is of type `key`.
    int read_form(u32 key, bool first, u32 id, mixing_detail::Stack& stack)
    {
        if (!k_.cased(id))
            return 0;
        Take take{stack};
        static constexpr std::array<u32, 9> kNone{};
        return k_.cases().code(habit_counts(k_.plain().habit[id]), first ? kNone : known(key, k_.spelling(id)).cases, cond_next_, 0, take);
    }
    // Reading: the class of a word the voice read whose type comes for the first time.
    std::size_t read_class(u32 id, mixing_detail::Stack& stack, std::size_t classes)
    {
        Take take{stack};
        return classes_.code(class_at(k_.spelling(id), id), 0, classes, take);
    }
    // What the voice says of the token that came (before end_word), without its decisions.
    Said said(u32 key, const std::string& text, int form, std::size_t cls, std::size_t classes)
    {
        Said r;
        Known& kn = known(key, text);
        const u32 id = item(kn, text);
        if (id == 0 || (!k_.cased(id) && form != 0))
            return r;
        const Plain& t = k_.plain();
        const Asked q = ask(t, lists_, id);
        if (q.sum == kNever)
            return r;
        way_posterior(q, r.p0, r.p1);
        CostOnly kt;
        if (k_.cased(id))
            k_.cases().code(habit_counts(t.habit[id]), kn.cases, cond_next_, form, kt);
        if (kn.count == 0)
            classes_.code(class_at(text, id), cls, classes, kt);
        r.can = true;
        r.cost = q.sum + kt.cost;
        return r;
    }
    // After a word token of type `key`: the text learns it (a word that is empty changes nothing).
    void end_word(u32 key, const std::string& text, int form, std::size_t cls)
    {
        if (text.empty())
            return;
        a_ = a_next_;
        b_ = b_next_;
        cond_ = cond_next_;
        pending_.clear();
        pending_count_ = 0;
        Known& kn = known(key, text);
        const u32 id = item(kn, text);
        if (kn.count == 0)
            classes_.learn(class_at(text, id), std::min(cls, ClassModel::kClasses - 1));
        ++kn.count;
        if (id != 0 && k_.cased(id))
            ++kn.cases[static_cast<std::size_t>(cond_ * 3 + form)];
        prev_class_ = static_cast<u32>(std::min(cls, ClassModel::kClasses - 1));
        a_ = b_;
        b_ = id;
        has_before_ = true;
        before_key_ = key;
        before_rare_ = key == kNoKey ? &kn : nullptr;
        cond_ = 0;
    }

private:
    static constexpr u32 kUnknown = 0xFFFFFFFFu;
    // What the voice keeps of a type of words of the text.
    struct Known {
        u32 item = kUnknown;         // its item, once looked up; 0: the table has none
        u32 count = 0;               // how often the text has had it
        std::array<u32, 9> cases{};  // the text's own case counts, by place and form
    };
    // What a run of separators says: its item, whether it has one, and the place after it.
    struct Mark {
        u32 item = 0;
        int cond = 0;
        bool some = false, known = false;
    };

    Known& known(u32 key, const std::string& text)
    {
        if (key == kNoKey)
            return rare_[text];
        if (key >= kept_.size())
            kept_.resize(std::size_t{key} + 1);
        return kept_[key];
    }
    // The item of a word; 0 where the table has no such word.
    u32 item(Known& kn, const std::string& text) const
    {
        if (kn.item == kUnknown) {
            const u32 id = text.empty() ? 0 : k_.find(text);
            kn.item = id != 0 && !is_mark(k_.spelling(id)) ? id : 0;
        }
        return kn.item;
    }
    Mark mark_of(const std::string& separators) const
    {
        Mark m;
        const std::string s = separator_item(separators, m.cond);
        m.some = !s.empty();
        m.item = m.some ? k_.find(s) : 0;
        m.known = true;
        return m;
    }
    // All ways together, by bits back.
    static i64 all_ways(const std::array<i64, 3>& ways)
    {
        i64 low = kNever;
        for (const i64 x : ways)
            low = std::min(low, x);
        if (low == kNever)
            return kNever;
        u64 all = 0;
        for (const i64 x : ways)
            if (x != kNever)
                all += mixing_detail::Costs::get().chance(x - low);
        return low + (i64{30} << 16) - lg(all);
    }
    std::array<std::size_t, ClassModel::kEst> class_at(const std::string& text, u32 id) const
    {
        const std::size_t rank = id == 0 ? 21 : static_cast<std::size_t>(std::min(20, bw(id) - 1));
        const std::size_t suffix = text.size() >= 2 ? (std::size_t{static_cast<u8>(text[text.size() - 1])} * 31 + static_cast<u8>(text[text.size() - 2])) & 1023
                                                    : static_cast<u8>(text[0]) & 1023;
        const std::size_t sig = k_.signature(id);
        return {rank, suffix, prev_class_, sig, sig * 22 + rank};
    }

    const Table& k_;
    std::vector<Known> kept_;                      // by FLZ's type number
    std::unordered_map<std::string, Known> rare_;  // tokens of FLZ's rare class, by their text
    std::vector<Mark> marks_;                      // by FLZ's type number of a separator, once seen alone
    ClassModel classes_;
    u32 a_ = 0, b_ = 0;
    int cond_ = 2;
    std::string pending_;  // the separators since the last word
    u32 pending_count_ = 0, pending_key_ = kNoKey;
    bool has_before_ = false;  // the word before: its type
    u32 before_key_ = kNoKey;
    const Known* before_rare_ = nullptr;
    u32 prev_class_ = 0;
    // the coming word, from begin_word
    u32 a_next_ = 0, b_next_ = 0;
    Lists lists_;
    int cond_next_ = 2, level_ = 0;
    bool fresh_line_ = false;
    std::size_t context_ = 0;
};

// The choice between the voice and FLZ's two coders: the prior chance of the
// voice by context, learned from the share it had once each token was known.
// A token costs -log2(wk pk + (1 - wk) pf), pf being what FLZ's two coders
// give it together: pw times the word coder's chance plus 1 - pw times that
// of the coder of the bytes.
class Choice {
public:
    Choice() : weights_(Voice::kContexts * 2) {}

    // The prior chance of the voice, of 65536, in `context` (Voice::context);
    // `words_lean`: FLZ's own choice gives the word coder more than half.
    u32 prior(std::size_t context, bool words_lean)
    {
        at_ = context * 2 + (words_lean ? 1 : 0);
        return std::clamp<u32>(static_cast<u32>(weights_[at_].n >> 14), 1, 65535);
    }
    // Once the token is known (prior first): the chance of the voice after
    // the token, of 65536 (0 where the voice cannot write it); the weight
    // learns. `voice`: its cost (kNever: it cannot write the token); `pw`:
    // FLZ's choice before the token; `words`, `bytes`: what FLZ's two coders paid.
    u32 posterior(i64 voice, u32 pw, i64 words, i64 bytes)
    {
        const mixing_detail::Costs& costs = mixing_detail::Costs::get();
        Weight& w = weights_[at_];
        const u64 wk = std::clamp<u64>(static_cast<u64>(w.n) >> 14, 1, 65535);
        u32 post = 0;
        i64 rk = 0;
        if (voice != kNever) {
            const i64 low2 = std::min(words, bytes);
            const u64 mixf = u64{pw} * costs.chance(words - low2) + u64{65536 - pw} * costs.chance(bytes - low2);
            const i64 flz = low2 + (i64{46} << 16) - lg(std::max<u64>(mixf, 1));
            const i64 low = std::min(flz, voice);
            const u64 u = (65536 - wk) * costs.chance(flz - low), v = wk * costs.chance(voice - low);
            post = static_cast<u32>(std::clamp<u64>((v >> 4 << 16) / std::max<u64>((u + v) >> 4, 1), 1, 65535));
            rk = static_cast<i64>(((v >> 16) << 30) / std::max<u64>((u + v) >> 16, 1));
        }
        const i64 pace = std::min<i64>(i64{w.count} + 8, 250);
        ++w.count;
        w.n = std::clamp<i64>(w.n + (rk - w.n) / pace, kLeast, kMost);
        return post;
    }

private:
    static constexpr i64 kLeast = 536871, kMost = 644245094;  // 0.0005 and 0.6 of 2^30
    struct Weight {
        i64 n = 75161927;  // 0.07 of 2^30
        u32 count = 0;
    };
    std::vector<Weight> weights_;
    std::size_t at_ = 0;
};

}  // namespace flz::detail::word_table
