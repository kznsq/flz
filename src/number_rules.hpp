// Numbers of a text that follow from the numbers before them. A text that a
// program wrote from a table says the same thing of every row: an area in two
// units, a density that is one count over an area, shares that add up to a
// hundred. Where a number stands in such a text, the same rule gave it the
// last time, and the rule gives most of its digits now.
//
// A place is named by the four words before a number, and again by the
// seven. For a place that comes again, the rules are kept that gave its
// number from the last kPast numbers of the text: a fixed multiple of one of
// them; a quotient of two; a share in per cent, or the rest of it to 100; a
// product of two over a third; a sum; a difference; what a run of numbers
// leaves of a fixed total; and a whole with sixtieths and sixtieths of these,
// as degrees and hours are written. A rule is told by where its numbers
// stood, by their places or by how many numbers back. Each rule has a rate of
// how often it held. Before a number, the rules of its place say the digits
// that they give, the likeliest first, and a number that no rule gives has
// an estimate: the multiple that it usually is of the nearest related number.
//
// Nothing is known beforehand, and nothing is written: an unpacker finds the
// same rules from the same text. All values are doubles computed in whole
// numbers (soft_double.hpp), logarithms are whole numbers of 2^-16, and the
// places lie in a table of fixed size, so every machine says the same.
#pragma once

#include <algorithm>
#include <array>
#include <bit>
#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

#include "soft_double.hpp"

namespace flz::detail::number_rules {

using Real = SoftDouble;

inline constexpr std::size_t kApartBack = 8;  // and that it may be a fixed distance from
inline constexpr std::size_t kPast = 28;       // numbers back that a rule may take
inline constexpr std::size_t kFar = 6000;      // bytes back that they may stand
inline constexpr std::size_t kLongest = 32;    // bytes of a numeral that is followed
inline constexpr int kMostDigits = 12;         // of a number that rules take
inline constexpr std::size_t kMostRules = 64, kKeptRules = 40, kNears = 8;  // of a place
inline constexpr std::int32_t kSearches = 200;  // for new rules, per place
inline constexpr std::int32_t kOne = 65536;     // of a rate
inline constexpr std::int32_t kFirstRate = 19661;  // 0.3
inline constexpr std::int64_t kLogTen = 217706;    // the binary logarithm of 10, times 2^16
inline constexpr std::int64_t kWidest = std::int64_t{1} << 40;  // of a spread

// a < b.
inline bool less(Real a, Real b)
{
    const Real d = a - b;
    return d.minus() && !d.zero();
}
inline Real power_of_ten(int k)
{
    static const std::array<Real, 19> table = [] {
        std::array<Real, 19> t;
        std::int64_t v = 1;
        for (std::size_t i = 0; i < t.size(); ++i) {
            t[i] = Real(v);
            if (i + 1 < t.size())
                v *= 10;
        }
        return t;
    }();
    return table[static_cast<std::size_t>(std::clamp(k, 0, 18))];
}
// num / den, of small whole numbers.
inline Real part(std::int64_t num, std::int64_t den) { return Real(num) / Real(den); }

// The binary logarithm of `v`, 1 or more, times 2^16.
constexpr std::int64_t binary_logarithm(std::uint64_t v)
{
    const int whole = static_cast<int>(std::bit_width(v)) - 1;
    std::uint64_t m = whole >= 31 ? v >> (whole - 31) : v << (31 - whole);
    std::int64_t fraction = 0;
    for (int k = 0; k < 16; ++k) {
        m = m * m >> 31;
        fraction <<= 1;
        if (m >> 32 != 0) {
            m >>= 1;
            fraction |= 1;
        }
    }
    return std::int64_t{whole} * 65536 + fraction;
}
constexpr std::uint64_t square_root(std::uint64_t v)
{
    std::uint64_t r = 0;
    for (std::uint64_t bit = std::uint64_t{1} << 31; bit != 0; bit >>= 1)
        if ((r + bit) * (r + bit) <= v)
            r += bit;
    return r;
}
// 2 to the power x / 2^16.
inline Real two_to(std::int64_t x)
{
    // The roots of two, 2^(2^k / 2^16), with 30 fractional bits.
    static const std::array<std::uint64_t, 16> roots = [] {
        std::array<std::uint64_t, 16> r{};
        std::uint64_t v = std::uint64_t{2} << 30;
        for (std::size_t k = r.size(); k-- > 0;)
            r[k] = v = square_root(v << 30);
        return r;
    }();
    const std::int64_t whole = x >= 0 ? x / 65536 : -((-x + 65535) / 65536), rest = x - whole * 65536;
    std::uint64_t m = std::uint64_t{1} << 30;
    for (std::size_t k = 0; k < roots.size(); ++k)
        if ((rest >> k & 1) != 0)
            m = m * roots[k] >> 30;
    return Real(static_cast<std::int64_t>(m)).scaled(static_cast<int>(std::clamp<std::int64_t>(whole, -900, 900)) - 30);
}

// A number of the text.
struct Number {
    Real v;                   // its value
    std::uint64_t whole = 0;  // its digits as one number
    int decimals = 0;         // how many of them stand after the point
    std::int64_t logarithm = 0;  // the binary logarithm of the value, times 2^16; of 0, 0
    std::uint64_t key = 0;    // its place
    std::size_t at = 0;       // where it stands in the text
    // Half a unit of its last digit, where it has a point.
    Real e() const { return decimals == 0 ? Real() : Real(5) / power_of_ten(decimals + 1); }
};

enum Op : std::uint8_t { kTimes, kQuotient, kShare, kRest, kProduct, kSum, kDifference, kLeft, kSixty, kApart };

struct Rule {
    Op op = kTimes;
    std::array<std::uint8_t, 3> back{};  // how many numbers back its numbers stood
    std::array<std::uint64_t, 3> key{};  // and at which places; 0: wherever
    Real lo, hi;                         // of kTimes the multiple, of kLeft the total
    std::int32_t rate = kFirstRate, held = 0, failed = 0;
};
// What a rule gives: the value, and how far off the number may be.
struct Told {
    Real v, e;
    bool known = false;
};
// What a number usually is as a multiple of one before it: the middle and the
// spread of the logarithm of the multiple.
struct Near {
    std::uint64_t key = 0;
    std::uint8_t back = 0;
    std::int32_t count = 0;
    std::int64_t middle = 0, spread = 0;
};
struct Place {
    std::uint64_t key = 0;
    std::int32_t seen = 0, searched = 0, decimals = 0, strength = 0;
    std::vector<Rule> rules;
    std::vector<Near> near;
    // Of the last whole number here: how far it was from each of the numbers before it, and where these stood.
    std::array<std::int64_t, kApartBack> apart{};
    std::array<std::uint64_t, kApartBack> apart_key{};
};

class Rules {
public:
    // A table of 2^bits places; 0: nothing is followed.
    // With `apart`, a number may also be a fixed distance from one before it.
    explicit Rules(int bits, bool apart = false) : shift_(64 - bits), apart_(apart), places_(bits != 0 ? std::size_t{1} << bits : 0) {}
    // The bits of the table for a text of `size` bytes, and the most bytes that the table takes.
    static int table_bits(std::size_t size) { return std::clamp(static_cast<int>(std::bit_width(size)) - 12, 8, 14); }
    static std::uint64_t bytes(int bits) { return bits != 0 ? (sizeof(Place) + kMostRules * sizeof(Rule) + kNears * sizeof(Near)) << bits : 0; }

    // What the text goes on with: a byte (0: the number ends) and a class of trust below 32; -1: nothing is said.
    struct Says {
        int byte = 0, trust = -1;
    };
    // Before a byte; `starts`: a word may start with it.
    std::array<Says, 2> says(bool starts)
    {
        std::array<Says, 2> out{};
        if (places_.empty() || long_numeral_)
            return out;
        if (starts && typed_.empty() && !prepared_)
            prepare();
        if (typed_.empty() && !starts)
            return out;
        std::size_t k = 0;
        for (const Guess& g : guesses_) {
            if (g.text.compare(0, typed_.size(), typed_) != 0)
                continue;
            const std::size_t n = typed_.size();
            const int c = n < g.text.size() ? static_cast<unsigned char>(g.text[n]) : 0;
            if (k == 1 && out[0].byte == c)
                continue;
            const int where = n < g.sure ? 0 : n == g.sure ? 1 : n + 1 >= g.text.size() ? 3 : 2;
            out[k] = {c, (g.rate > 58982 ? 3 : g.rate > 45875 ? 2 : g.rate > 26214 ? 1 : 0) * 8 + where * 2 + (n == 0 ? 1 : 0)};
            if (++k == 2)
                break;
        }
        return out;
    }
    // How sure the rules are of the token that comes, a word or a separator: 0 to 2.
    int sure(bool word)
    {
        if (places_.empty() || long_numeral_)
            return 0;
        if (typed_.empty()) {
            if (!word)
                return 0;
            if (!prepared_)
                prepare();
        }
        for (const Guess& g : guesses_)
            if (g.text.compare(0, typed_.size(), typed_) == 0)
                return typed_.size() >= g.text.size() ? 0 : g.rate > 58982 && g.sure > typed_.size() ? 2 : g.rate > 45875 ? 1 : 0;
        return 0;
    }
    // Whether a number is being written, or may start at a place that came before.
    bool active(bool starts) const { return !places_.empty() && (!typed_.empty() || (starts && known_)); }
    // Four contexts for the byte that comes: the place with the number so far, and the digits it is about.
    std::array<std::uint64_t, 4> contexts() const
    {
        std::uint64_t t = 1;
        for (const char c : typed_)
            t = (t ^ static_cast<std::uint8_t>(c)) * 0x100000001B3ULL;
        const std::size_t n = typed_.size();
        std::uint64_t e = 0;
        if (!about_.empty()) {
            const auto at = [&](std::size_t k) -> std::uint64_t { return k < about_.size() ? static_cast<std::uint8_t>(about_[k]) : 1; };
            // Where the number and the estimate part: one above, one below, or far; and whether just now.
            std::size_t k = 0;
            while (k < std::min(n, about_.size()) && typed_[k] == about_[k])
                ++k;
            std::uint64_t way = 0;
            if (k < n) {
                way = k < about_.size() ? (typed_[k] == about_[k] + 1 ? 1 : typed_[k] + 1 == about_[k] ? 2 : 3) : 3;
                if (k + 1 < n)
                    way += 3;
            }
            e = ((((at(n) * 256 + at(n + 1)) * 256 + (n == 0 ? at(2) : 0)) * 16 + way) * 16 + std::min<std::size_t>(n, 7)) * 64 + std::min<std::size_t>(about_.size(), 7) * 8 + spread_ + 1;
        }
        return {key_ ^ t * 0x9E3779B97F4A7C15ULL, e * 3 + 1, (key_ + e) * 0xD6E8FEB86659FD93ULL + 1, ((last_[0] * 31 + (typed_.empty() ? 0 : 1)) ^ t) * 0x9FB21C651E98DF25ULL};
    }
    // After every byte of the text.
    void follow(std::uint8_t c)
    {
        if (places_.empty())
            return;
        ++at_;
        const bool digit = c >= '0' && c <= '9', letter = (c | 32) >= 'a' && (c | 32) <= 'z';
        if (digit && word_ == 0) {
            if (typed_.empty() && !prepared_)
                prepare();
            add(c);
            prepared_ = false;
            return;
        }
        if (!typed_.empty()) {
            const char l = typed_.back();
            const bool pointed = typed_.find('.') != std::string::npos;
            if ((c == '.' && !pointed && l != ',') || (c == ',' && l != ',' && l != '.' && !pointed && since_comma() <= 3)) {
                add(c);
                return;
            }
            finish();
        }
        prepared_ = false;
        if (letter || digit) {
            word_ = (word_ ^ (c | 32u)) * 0x100000001B3ULL + 7;
        } else if (word_ != 0) {
            push(word_);
            word_ = 0;
        }
    }

private:
    struct Guess {
        std::string text;
        std::size_t sure = 0;  // digits that the rule gives whatever the last digits of its numbers stood for
        std::int32_t rate = 0;
        std::int64_t worth = 0;
    };

    void add(std::uint8_t c)
    {
        if (typed_.size() < kLongest)
            typed_ += static_cast<char>(c);
        else
            long_numeral_ = true;
    }
    std::size_t since_comma() const
    {
        const std::size_t p = typed_.rfind(',');
        return p == std::string::npos ? typed_.size() : typed_.size() - p - 1;
    }
    void push(std::uint64_t w) { last_ = {w, last_[0], last_[1], last_[2], last_[3], last_[4], last_[5]}; }

    // The place of `key`, if the table has it.
    Place* find_place(std::uint64_t key)
    {
        Place* const p = &places_[static_cast<std::size_t>((key * 0x9E3779B97F4A7C15ULL) >> shift_) & ~std::size_t{1}];
        for (Place* q : {p, p + 1})
            if (q->seen != 0 && q->key == key)
                return q;
        return nullptr;
    }
    // The same, taken into the table where it is not there: in place of the
    // weaker of the two that lie there, once that one was not asked for a few times.
    Place* claim_place(std::uint64_t key)
    {
        if (Place* const found = find_place(key))
            return found;
        Place* const p = &places_[static_cast<std::size_t>((key * 0x9E3779B97F4A7C15ULL) >> shift_) & ~std::size_t{1}];
        Place* const weaker = p[1].seen == 0 || (p[0].seen != 0 && p[1].strength < p[0].strength) ? p + 1 : p;
        if (weaker->seen != 0 && weaker->strength > 0) {
            --weaker->strength;
            return nullptr;
        }
        *weaker = Place{};
        weaker->key = key;
        return weaker;
    }

    // The digits of `v` with `decimals` of them after the point; nothing for what has no such digits.
    std::string write(Real v, int decimals) const
    {
        const auto whole = (v * power_of_ten(decimals)).nearest();
        std::string t;
        if (!whole || *whole < 0)
            return t;
        auto n = static_cast<std::uint64_t>(*whole);
        for (int k = 0; k < decimals; ++k) {
            t += static_cast<char>('0' + n % 10);
            n /= 10;
        }
        if (decimals > 0)
            t += '.';
        int k = 0;
        do {
            if (k == 3 && commas_) {
                t += ',';
                k = 0;
            }
            t += static_cast<char>('0' + n % 10);
            n /= 10;
            ++k;
        } while (n > 0);
        std::reverse(t.begin(), t.end());
        return t;
    }
    // The number `back` numbers back, if it is not too far.
    const Number* past(std::size_t back) const
    {
        if (back == 0 || back > past_.size() || back > kPast)
            return nullptr;
        const Number& n = past_[past_.size() - back];
        return at_ - n.at < kFar ? &n : nullptr;
    }
    // The number that a rule means: `back` numbers back, at the place `key` (0: at any), or the nearest one at that place.
    const Number* find(std::size_t back, std::uint64_t key) const
    {
        if (const Number* n = past(back); n != nullptr && (n->key == key || key == 0))
            return n;
        if (key == 0)
            return nullptr;
        for (std::size_t b = 1; b <= kPast; ++b)
            if (const Number* n = past(b); n != nullptr && n->key == key)
                return n;
        return nullptr;
    }
    // The sum and the count of the numbers with `decimals` digits after the
    // point, back to the one at the place `key`; with no key, of the run of
    // such numbers, whole numbers between them passed over.
    bool run(std::uint64_t key, int decimals, Real& sum, int& count) const
    {
        sum = Real();
        count = 0;
        for (std::size_t b = 1; b <= kPast && b <= past_.size(); ++b) {
            const Number& n = past_[past_.size() - b];
            if (at_ - n.at >= kFar)
                return false;
            if (key == 0 && n.decimals != decimals && n.decimals != 0)
                break;
            if (n.decimals == decimals) {
                sum = sum + n.v;
                ++count;
            }
            if (key != 0 && n.key == key)
                return n.decimals == decimals;
        }
        return key == 0 && count >= 2;
    }
    static Told apply(Op op, const Number& a, const Number& b, const Number* c)
    {
        switch (op) {
        case kQuotient: {
            if (!less(b.e(), b.v))
                return {};
            const Real v = a.v / b.v;
            return {v, (a.v.zero() ? Real() : v * a.e() / a.v) + v * b.e() / b.v, true};
        }
        case kShare:
        case kRest: {
            if (!less(b.e(), b.v))
                return {};
            const Real v = Real(100) * a.v / b.v, e = Real(100) * a.e() / b.v + v * b.e() / b.v;
            return {op == kShare ? v : Real(100) - v, e, true};
        }
        case kProduct: {
            if (!less(c->e(), c->v))
                return {};
            const Real v = a.v * b.v / c->v;
            return {v, a.e() * b.v / c->v + b.e() * a.v / c->v + v * c->e() / c->v, true};
        }
        case kSixty:
            if (!less(b.v, Real(60)) || !less(c->v, Real(60)))
                return {};
            return {a.v + b.v / Real(60) + c->v / Real(3600), part(6, 36000) + c->e() / Real(3600), true};
        case kSum:
            return {a.v + b.v, a.e() + b.e(), true};
        case kDifference:
            return {a.v - b.v, a.e() + b.e(), true};
        default:
            return {};
        }
    }
    Told tell(const Rule& r, int decimals) const
    {
        if (r.op == kLeft) {
            Real sum;
            int count = 0;
            if (!run(r.key[0], decimals, sum, count))
                return {};
            // Every number of the run was rounded: half a unit, and a root of their count more.
            const Real slack = Real(static_cast<std::int64_t>(128 + square_root(static_cast<std::uint64_t>(count) << 16))).scaled(-8);
            return {(r.lo + r.hi).scaled(-1) - sum, Real(5) / power_of_ten(decimals + 1) * slack, true};
        }
        const Number* const a = find(r.back[0], r.key[0]);
        if (a == nullptr)
            return {};
        if (r.op == kTimes)
            return {a->v * (r.lo + r.hi).scaled(-1), a->v * (r.hi - r.lo).scaled(-1) + a->e() * r.hi, true};
        if (r.op == kApart)
            return {a->v + r.lo, Real(), true};
        const Number* const b = find(r.back[1], r.key[1]);
        if (b == nullptr)
            return {};
        const Number* c = nullptr;
        if ((r.op == kProduct || r.op == kSixty) && (c = find(r.back[2], r.key[2])) == nullptr)
            return {};
        return apply(r.op, *a, *b, c);
    }

    // Before a word may start: the place, what its rules give, best first, and the estimate.
    void prepare()
    {
        prepared_ = true;
        guesses_.clear();
        about_.clear();
        known_ = false;
        key_ = (last_[0] * 31 + last_[1]) * 0x9E3779B97F4A7C15ULL ^ (last_[2] * 31 + last_[3]) * 0xD6E8FEB86659FD93ULL;
        long_ = key_;
        for (std::size_t k = 4; k < 7; ++k)
            long_ = (long_ ^ last_[k]) * 0x9FB21C651E98DF25ULL;
        long_ ^= long_ >> 31;
        for (const std::uint64_t key : {long_, key_}) {
            const Place* const p = find_place(key);
            if (p == nullptr)
                continue;
            known_ = true;
            if (p->seen < (key == long_ ? 3 : 1))
                continue;
            if (about_.empty())
                estimate(*p);
            for (const Rule& r : p->rules) {
                if (r.held < 1)
                    continue;
                const Told t = tell(r, p->decimals);
                if (!t.known || (t.v.minus() && !t.v.zero()) || less(power_of_ten(12), t.v))
                    continue;
                Guess g;
                g.rate = r.rate;
                g.text = write(t.v, p->decimals);
                if (g.text.empty())
                    continue;
                // What the rule is worth: the digits that it settles, by its rate.
                const Real unit = Real(1) / power_of_ten(p->decimals), span = (less(t.v, unit) ? unit : t.v) / (t.e.scaled(1) + unit) + Real(1);
                const auto ratio = span.scaled(8).nearest();
                const std::int64_t digits = ratio ? std::max<std::int64_t>(0, (binary_logarithm(static_cast<std::uint64_t>(std::max<std::int64_t>(*ratio, 256))) - 8 * 65536) * 19728 / 65536) : 15 * 65536;
                g.worth = r.rate * digits / kOne - (kOne - r.rate);
                const Real low = t.v - t.e;
                const std::string a = write(low.minus() ? Real() : low, p->decimals), b = write(t.v + t.e, p->decimals);
                if (!a.empty() && a.size() == b.size())
                    while (g.sure < a.size() && a[g.sure] == b[g.sure])
                        ++g.sure;
                guesses_.push_back(std::move(g));
            }
        }
        std::stable_sort(guesses_.begin(), guesses_.end(), [](const Guess& a, const Guess& b) { return a.worth > b.worth; });
        if (guesses_.size() > 6)
            guesses_.resize(6);
    }
    // The estimate of the number at `p`: the usual multiple of the related number whose multiples lie closest together.
    void estimate(const Place& p)
    {
        const Near* best = nullptr;
        const Number* of = nullptr;
        const auto width = [](const Near& w) { return std::min(w.spread, kWidest) / 1024 * (std::min(w.count, 1000) + 2); };
        for (const Near& w : p.near) {
            if (w.count < 2 || (best != nullptr && width(w) * std::min(best->count, 1000) >= width(*best) * std::min(w.count, 1000)))
                continue;
            if (const Number* a = find(w.back, w.key); a != nullptr && !a->v.zero()) {
                best = &w;
                of = a;
            }
        }
        if (best == nullptr)
            return;
        const Real v = of->v * two_to(best->middle);
        if (!less(v, power_of_ten(11)))
            return;
        about_ = write(v, p.decimals);
        // By the spread: under 0.003, 0.01, 0.03, 0.08, 0.2, 0.5 and 1 of a natural logarithm, or above.
        constexpr std::array<std::int64_t, 7> kSteps{284, 945, 2836, 7564, 18910, 47274, 94548};
        spread_ = 0;
        for (const std::int64_t step : kSteps)
            spread_ += best->spread >= step * step ? 1 : 0;
    }

    // After the last byte of a numeral.
    void finish()
    {
        const bool long_numeral = long_numeral_;
        long_numeral_ = false;
        while (!typed_.empty() && (typed_.back() == ',' || typed_.back() == '.'))
            typed_.pop_back();
        Number n;
        n.key = key_;
        n.at = at_;
        bool point = false;
        int digits = 0;
        for (const char c : typed_) {
            if (c == '.') {
                point = true;
            } else if (c != ',') {
                if (digits < kMostDigits)
                    n.whole = n.whole * 10 + static_cast<std::uint64_t>(c - '0');
                ++digits;
                n.decimals += point ? 1 : 0;
            }
        }
        if (typed_.find(',') != std::string::npos)
            commas_ = true;
        else if (!point && n.whole >= 1000 && (n.whole < 1700 || n.whole > 2100))
            commas_ = false;
        if (!long_numeral && digits <= kMostDigits) {
            n.v = Real(static_cast<std::int64_t>(n.whole)) / power_of_ten(n.decimals);
            n.logarithm = n.whole == 0 ? 0 : binary_logarithm(n.whole) - n.decimals * kLogTen;
            learn(n, long_);
            learn(n, n.key);
            past_.push_back(n);
            if (past_.size() > 4096)
                past_.erase(past_.begin(), past_.begin() + 2048);
        }
        typed_.clear();
        guesses_.clear();
        about_.clear();
        known_ = false;
        push(35);
    }
    // The number `n` came at the place `key`: its rules are held to it, and new ones are looked for.
    void learn(const Number& n, std::uint64_t key)
    {
        Place* const p = claim_place(key);
        if (p == nullptr)
            return;
        const Real half = Real(50005) / power_of_ten(n.decimals + 5);  // half a unit of the last digit, and a little
        ++p->seen;
        p->strength = std::min(p->seen, 8);
        if (!(p->decimals != n.decimals && p->seen > 1 && n.whole == 0))
            p->decimals = n.decimals;
        if (p->seen == 1)
            return;
        if (n.whole != 0) {
            for (Near& w : p->near)
                if (const Number* a = find(w.back, w.key); a != nullptr && a->whole != 0) {
                    const std::int64_t d = n.logarithm - a->logarithm - w.middle, pace = std::min(++w.count, 40);
                    w.count = std::min(w.count, 1 << 20);
                    w.middle += d / pace;
                    w.spread += (std::min(d * d, kWidest) - w.spread) / (w.count == 2 ? 1 : pace);
                }
            for (std::size_t b = 1; b <= 12 && p->near.size() < kNears; ++b) {
                const Number* const a = past(b);
                if (a == nullptr)
                    break;
                if (a->whole == 0 || std::any_of(p->near.begin(), p->near.end(), [&](const Near& w) { return w.key == a->key; }))
                    continue;
                p->near.push_back({a->key, static_cast<std::uint8_t>(b), 1, n.logarithm - a->logarithm, std::int64_t{94548} * 94548});
            }
        }
        bool told = false;
        for (Rule& r : p->rules) {
            const Told t = tell(r, n.decimals);
            if (!t.known)
                continue;
            const bool ok = !less(t.e + half, (t.v - n.v).size());
            r.rate += ((ok ? kOne : 0) - r.rate) / 8;
            if (ok) {
                ++r.held;
                told = told || (r.held > 2 && r.rate > kOne / 2 && less(t.e + half, n.v * part(2, 100)));
            } else {
                ++r.failed;
            }
            // The multiple or the total, narrowed by every number that the rule holds for.
            if (r.op == kTimes) {
                const Number* const a = find(r.back[0], r.key[0]);
                if ((a->v + a->e()).zero())
                    continue;
                const Real lo = (n.v - half) / (a->v + a->e()), hi = less(a->e(), a->v) ? (n.v + half) / (a->v - a->e()) : r.hi;
                if (ok) {
                    r.lo = less(r.lo, lo) ? lo : r.lo;
                    r.hi = less(hi, r.hi) ? hi : r.hi;
                    if (less(r.hi, r.lo))
                        std::swap(r.lo, r.hi);
                } else if (r.rate < 22938) {
                    r.lo = lo;
                    r.hi = hi;
                }
            } else if (r.op == kApart) {
                if (!ok)
                    r.lo = n.v - find(r.back[0], r.key[0])->v;
            } else if (r.op == kLeft) {
                Real sum;
                int count = 0;
                run(r.key[0], n.decimals, sum, count);
                const Real lo = n.v + sum - half, hi = n.v + sum + half;
                if (ok) {
                    r.lo = r.lo + (lo - r.lo).scaled(-4);
                    r.hi = r.hi + (hi - r.hi).scaled(-4);
                } else if (r.rate < 22938) {
                    r.lo = lo;
                    r.hi = hi;
                }
            }
        }
        if (apart_ && n.decimals == 0 && n.whole != 0 && n.whole < std::uint64_t{1} << 40)
            keep_apart(*p, n);
        std::erase_if(p->rules, [](const Rule& r) { return r.failed >= 2 && r.rate < 13107; });
        if (p->rules.size() > kKeptRules + (kMostRules - kKeptRules) / 2) {
            std::stable_sort(p->rules.begin(), p->rules.end(), [](const Rule& a, const Rule& b) { return a.rate > b.rate; });
            p->rules.resize(kKeptRules);
        }
        if (told || n.whole == 0 || p->searched > kSearches)
            return;
        ++p->searched;
        search(*p, n, half);
    }
    // Where the number is as far from one before it as the last time, that is a rule.
    void keep_apart(Place& p, const Number& n) const
    {
        for (std::size_t b = 1; b <= kApartBack; ++b) {
            const Number* const a = past(b);
            const bool whole = a != nullptr && a->decimals == 0 && a->whole != 0 && a->whole < std::uint64_t{1} << 40;
            const std::int64_t d = whole ? static_cast<std::int64_t>(n.whole) - static_cast<std::int64_t>(a->whole) : 0;
            if (whole && p.apart_key[b - 1] == a->key && p.apart[b - 1] == d && d != 0 && p.rules.size() < kMostRules &&
                std::none_of(p.rules.begin(), p.rules.end(), [&](const Rule& r) { return r.op == kApart && r.key[0] == a->key && r.back[0] == b; })) {
                Rule r;
                r.op = kApart;
                r.back = {static_cast<std::uint8_t>(b)};
                r.key = {a->key};
                r.lo = n.v - a->v;
                p.rules.push_back(r);
            }
            p.apart_key[b - 1] = whole ? a->key : 0;
            p.apart[b - 1] = d;
        }
    }
    // Looks among the numbers before `n` for rules that give it, and adds them to `p`.
    void search(Place& p, const Number& n, Real half) const
    {
        const auto add = [&](const Rule& r) {
            if (p.rules.size() >= kMostRules)
                return;
            for (const Rule& q : p.rules)
                if (q.op == r.op && q.key == r.key && q.back == r.back)
                    return;
            p.rules.push_back(r);
        };
        std::array<const Number*, kPast + 1> a{};
        std::size_t m = 0;
        for (std::size_t b = 1; b <= kPast; ++b) {
            if ((a[b] = past(b)) == nullptr)
                break;
            m = b;
        }
        const auto back = [](std::size_t i) { return static_cast<std::uint8_t>(i); };
        const auto made = [](Op op, std::array<std::uint8_t, 3> from, std::array<std::uint64_t, 3> key) {
            Rule r;
            r.op = op;
            r.back = from;
            r.key = key;
            return r;
        };
        const auto fits = [&](const Told& t, Real most) { return t.known && !less(t.e + half, (t.v - n.v).size()) && !less(most * n.v, t.e + half); };
        // Whether a value with the logarithm `log` may lie within `slack` of the number's.
        const auto near = [&](std::int64_t value, std::int64_t slack) { return value - n.logarithm <= slack && n.logarithm - value <= slack; };
        constexpr std::int64_t kTenth = 10100, kFiftieth = 2000, kHundredth = 1020;  // the logarithms of 1.1, 1.02 and 1.01 and a little
        const Real tenth = part(1, 10), fiftieth = part(2, 100), hundredth = part(1, 100), fifth = part(2, 10);
        for (std::size_t i = 1; i <= m; ++i)
            if (less(a[i]->e(), a[i]->v)) {
                const Real lo = (n.v - half) / (a[i]->v + a[i]->e()), hi = (n.v + half) / (a[i]->v - a[i]->e());
                if (less(hi - lo, hi * fifth)) {
                    if (i <= 3)
                        add({kTimes, {back(i)}, {0}, lo, hi});
                    add({kTimes, {back(i)}, {a[i]->key}, lo, hi});
                }
            }
        if (n.decimals > 0) {
            Real sum;
            int count = 0;
            if (run(0, n.decimals, sum, count) && less(n.v + sum, Real(1000)))
                add({kLeft, {}, {}, n.v + sum - half, n.v + sum + half});
            for (std::size_t i = 2; i <= m; ++i)
                if (a[i]->decimals == n.decimals && run(a[i]->key, n.decimals, sum, count) && count >= 2 && less(n.v + sum, Real(1000)))
                    add({kLeft, {back(i)}, {a[i]->key}, n.v + sum - half, n.v + sum + half});
        }
        if (n.decimals >= 3)
            for (std::size_t i = 3; i <= m; ++i)
                if (a[i]->decimals == 0 && a[i - 1]->decimals == 0 && fits(apply(kSixty, *a[i], *a[i - 1], a[i - 2]), hundredth))
                    add(made(kSixty, {back(i), back(i - 1), back(i - 2)}, {}));
        if (less(n.v, Real(3)) && n.decimals < 2)
            return;
        constexpr std::int64_t kLogHundred = 2 * kLogTen;
        for (std::size_t i = 1; i <= m; ++i)
            for (std::size_t j = 1; j <= m; ++j) {
                if (i == j)
                    continue;
                const Number &x = *a[i], &y = *a[j];
                const std::array<std::uint8_t, 3> at{back(i), back(j)};
                const std::array<std::uint64_t, 3> key{x.key, y.key};
                if (!less(x.v, Real(10)) && y.whole != 0) {
                    const std::int64_t ratio = x.logarithm - y.logarithm;
                    if (near(ratio, kTenth) && fits(apply(kQuotient, x, y, nullptr), tenth)) {
                        add(made(kQuotient, at, key));
                        add(made(kQuotient, at, {}));
                    }
                    if (near(ratio + kLogHundred, kFiftieth) && fits(apply(kShare, x, y, nullptr), fiftieth)) {
                        add(made(kShare, at, key));
                        add(made(kShare, at, {}));
                    }
                    if (ratio <= 64 && fits(apply(kRest, x, y, nullptr), fiftieth)) {
                        add(made(kRest, at, key));
                        add(made(kRest, at, {}));
                    }
                }
                if (!less(n.v, Real(100))) {
                    // A sum or a difference near the number has its larger part near it or below, or above.
                    if (i < j && std::max(x.logarithm, y.logarithm) <= n.logarithm + kHundredth && fits(apply(kSum, x, y, nullptr), hundredth))
                        add(made(kSum, at, key));
                    if (x.logarithm >= n.logarithm - kHundredth && fits(apply(kDifference, x, y, nullptr), hundredth))
                        add(made(kDifference, at, key));
                }
                if (i < j && !less(x.v, Real(10)) && !less(y.v, Real(10)))
                    for (std::size_t k = 1; k <= m; ++k) {
                        const Number& z = *a[k];
                        if (k == i || k == j || z.whole == 0 || !near(x.logarithm + y.logarithm - z.logarithm, kHundredth) || less(z.v, Real(100)) || !fits(apply(kProduct, x, y, &z), hundredth))
                            continue;
                        add(made(kProduct, {at[0], at[1], back(k)}, {key[0], key[1], z.key}));
                        add(made(kProduct, {at[0], at[1], back(k)}, {}));
                    }
            }
    }

    int shift_;
    bool apart_;
    std::vector<Place> places_;
    std::vector<Number> past_;
    std::vector<Guess> guesses_;
    std::string typed_;                 // the numeral so far
    std::uint64_t word_ = 0, key_ = 0, long_ = 0;  // the word so far, hashed; the place by four words and by seven
    std::array<std::uint64_t, 7> last_{};          // the words before, a number counting as one word
    std::size_t at_ = 0;
    std::string about_;                 // the estimate's digits
    std::uint64_t spread_ = 0;          // how close such estimates came, in eight steps
    bool known_ = false;                // the place came before
    bool commas_ = true, prepared_ = false, long_numeral_ = false;
};

}  // namespace flz::detail::number_rules
