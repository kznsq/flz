// Text of PDF documents taken out of its drawing operators. A PDF draws text
// with operators whose operands are strings, and arrays of strings and
// numbers: [(Mo\273e)-334(z)-1(ap)-27(omnieli.)]TJ draws one line of a novel,
// with a word space (-334, in thousandths of the font size) and small moves
// between pairs of letters. A text coder sees its words cut into pieces, the
// letters beyond ASCII as escapes and numbers between them. Here each such
// operand (a literal) leaves the input, and its text goes whole into a text
// of its own: the letters as bytes, a space for every word space, a line
// feed after every literal. What is left of the input (the rest) and the text
// are packed like any other input, so that the text reaches the word coder;
// the numbers, and the places where a string ends inside a word, are coded
// by a small model that knows the font and the letters on both sides.
//
// Literals. An operand is taken when it is an array of strings and numbers
// before the TJ operator, or a string before Tj, ' or ", written exactly as
// the rules below write it again from its text and numbers:
//   * a string: its bytes as they are, except bytes below 32 and 127, written
//     \ddd (three octal digits); bytes from 128 written \ddd with the flag
//     kOctalHigh, else as they are; '(', ')' and '\' written \( \) \\, or
//     with kOctalParens \050 \051 \134. It is not empty and holds no line
//     feed; in an array with kSpaces it holds no space either;
//   * a number: an optional minus sign, digits without leading zeros (a
//     single 0 before a point), optionally a point and 1 to kMaxFraction
//     digits; at most kMaxDigits digits; no minus sign before a zero value;
//   * an array: '[', its items with nothing between them, ']', with at least
//     one string.
// The encoder chooses the flags by what most strings of the document show.
// Other operands stay in the rest, and so does a literal that runs across
// the start of a joined file or is followed by the mark.
//
// The text: per literal the bytes of its strings in order; in an array with
// kSpaces, a space between two strings where the only number between them is
// kSpaceLimit or less (a word space); then a line feed. The rest: the input
// with each literal replaced by the mark, a byte value the encoder chooses
// (the rarest of the input), and every byte of the input equal to the mark
// written twice. As no literal is followed by the mark, a mark followed by
// another is a byte of the input, and a lone mark a literal.
//
// The code: per literal in order, whether it is an array; for an array, how
// many numbers stand before its first string (and those numbers); between
// each two bytes of its text inside one string or two (not beside a space it
// holds for a word space), whether a string ends there, and if so how many
// numbers stand between the two strings (and those numbers); the number of
// each word space; how many numbers stand after the last string (and those).
// A number is its value (its digits as one whole number, with its sign) and
// its count of digits after the point. Each decision is a bit of an adaptive
// binary range coder (model.hpp) whose probability mixes three counters,
// found by hashing contexts: the font (the name before the latest Tf
// operator before the literal), the bytes on both sides, the latest small
// move and word space of the line; a number is first guessed to be the one
// that came last in the same place. All integer arithmetic.
//
// Table, after a code region table whose one region, of kind kPdfText, covers
// the whole input: a flags byte (kSpaces, kOctalHigh, kOctalParens), the mark
// byte, a varint with the size of the rest, a varint with the size of the
// text, a varint with the number of literals, a varint with the size of the
// code and the code. Then a varint with the size of the packed stream of the
// rest, that stream, and the packed stream of the text to the end, each with
// its own byte 0; neither holds the table of a transform of the whole input,
// though either may hold that of numbers, samples or words.
#pragma once

#include <algorithm>
#include <array>
#include <bit>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <memory>
#include <span>
#include <string_view>
#include <vector>

#include "code_filter.hpp"
#include "model.hpp"

namespace flz::detail {

inline constexpr std::uint8_t kPdfTextSpaces = 1;       // word spaces are spaces of the text
inline constexpr std::uint8_t kPdfTextOctalHigh = 2;    // bytes from 128 are written \ddd
inline constexpr std::uint8_t kPdfTextOctalParens = 4;  // '(', ')' and '\' are written \050 \051 \134

namespace pdf_text_detail {

inline constexpr std::size_t kMinLiterals = 64;    // fewer are not taken
inline constexpr std::size_t kMaxLiteral = 65536;  // bytes of a literal as written
inline constexpr std::int64_t kSpaceLimit = -150;  // a lone number at or below it between strings is a word space
inline constexpr int kMaxDigits = 15;
inline constexpr int kMaxFraction = 6;
inline constexpr std::size_t kMaxEdge = 8;  // numbers before the first string or after the last

constexpr std::uint64_t mix(std::uint64_t x)
{
    x ^= x >> 33;
    x *= 0xff51afd7ed558ccdULL;
    x ^= x >> 33;
    x *= 0xc4ceb9fe1a85ec53ULL;
    x ^= x >> 33;
    return x;
}
constexpr std::uint64_t hash(std::uint64_t a, std::uint64_t b) { return mix(a * 0x9E3779B97F4A7C15ULL + b + 0x632BE59BD9B4E019ULL); }
constexpr std::uint64_t hash(std::uint64_t a, std::uint64_t b, std::uint64_t c) { return hash(hash(a, b), c); }
constexpr std::uint64_t hash(std::uint64_t a, std::uint64_t b, std::uint64_t c, std::uint64_t d) { return hash(hash(a, b, c), d); }

constexpr bool is_white(std::uint8_t c) { return c == ' ' || c == '\n' || c == '\r' || c == '\t' || c == '\f' || c == 0; }
constexpr bool is_delimiter(std::uint8_t c)
{
    return is_white(c) || c == '(' || c == ')' || c == '<' || c == '>' || c == '[' || c == ']' || c == '{' || c == '}' || c == '/' || c == '%';
}
constexpr bool is_digit(std::uint8_t c) { return c >= '0' && c <= '9'; }

struct Number {
    std::int64_t value = 0;
    int fraction = 0;  // digits after the point
};

// One gap between two strings of an array.
struct Gap {
    std::size_t at = 0;  // in the text: where the next string starts, or the space that stands for a word space
    bool space = false;
    std::vector<Number> numbers;
};

struct Literal {
    bool array = false;
    std::uint64_t font = 0;
    std::vector<std::uint8_t> text;  // as the text holds it, without the line feed
    std::vector<Number> lead, trail;
    std::vector<Gap> gaps;
};

// What the strings of a document show, for the choice of the flags.
struct Habits {
    std::size_t high_raw = 0, high_octal = 0, paren_backslash = 0, paren_octal = 0;
    std::size_t array_strings = 0, with_space = 0;
};

// Reads the string at `i` (an opening parenthesis) up to its closing one,
// within `end` and kMaxLiteral: its bytes into `out`, and what its escapes
// show into `habits`. 0 when it is no string: unbalanced, nested, too long,
// or with an escape no flag writes (\n, \t and the like, a line continuation,
// octal digits other than three).
inline std::size_t read_string(std::span<const std::uint8_t> d, std::size_t i, std::size_t end, std::vector<std::uint8_t>& out, Habits& habits)
{
    out.clear();
    const std::size_t limit = std::min(end, i + kMaxLiteral);
    for (std::size_t k = i + 1; k < limit; ++k) {
        const std::uint8_t c = d[k];
        if (c == ')')
            return k + 1 - i;
        if (c == '(' || c == '\n' || c == '\r')
            return 0;
        if (c != '\\') {
            if (c >= 128)
                ++habits.high_raw;
            out.push_back(c);
            continue;
        }
        if (k + 1 >= limit)
            return 0;
        const std::uint8_t e = d[k + 1];
        if (e == '(' || e == ')' || e == '\\') {
            ++habits.paren_backslash;
            out.push_back(e);
            ++k;
            continue;
        }
        if (k + 3 >= limit || e < '0' || e > '3' || d[k + 2] < '0' || d[k + 2] > '7' || d[k + 3] < '0' || d[k + 3] > '7')
            return 0;
        const auto v = static_cast<std::uint8_t>((e - '0') * 64 + (d[k + 2] - '0') * 8 + (d[k + 3] - '0'));
        if (v >= 128)
            ++habits.high_octal;
        else if (v == '(' || v == ')' || v == '\\')
            ++habits.paren_octal;
        out.push_back(v);
        k += 3;
    }
    return 0;
}

// Reads the number at `i`, within `end`, in the form the rules write; 0 when
// there is none in that form.
inline std::size_t read_number(std::span<const std::uint8_t> d, std::size_t i, std::size_t end, Number& n)
{
    std::size_t k = i;
    const bool minus = k < end && d[k] == '-';
    if (minus)
        ++k;
    const std::size_t first = k;
    std::int64_t v = 0;
    int digits = 0;
    while (k < end && is_digit(d[k]) && digits <= kMaxDigits) {
        v = v * 10 + (d[k] - '0');
        ++digits;
        ++k;
    }
    if (k == first || (k - first > 1 && d[first] == '0'))
        return 0;
    n.fraction = 0;
    if (k < end && d[k] == '.') {
        ++k;
        while (k < end && is_digit(d[k]) && digits <= kMaxDigits) {
            v = v * 10 + (d[k] - '0');
            ++digits;
            ++n.fraction;
            ++k;
        }
        if (n.fraction == 0 || n.fraction > kMaxFraction)
            return 0;
    }
    if (digits > kMaxDigits || (minus && v == 0))
        return 0;
    n.value = minus ? -v : v;
    return k - i;
}

inline void write_number(std::vector<std::uint8_t>& out, const Number& n)
{
    if (n.value < 0)
        out.push_back('-');
    std::uint64_t v = n.value < 0 ? static_cast<std::uint64_t>(-n.value) : static_cast<std::uint64_t>(n.value);
    std::array<std::uint8_t, 24> digits{};
    int count = 0;
    do {
        digits[static_cast<std::size_t>(count++)] = static_cast<std::uint8_t>('0' + v % 10);
        v /= 10;
    } while (v != 0);
    while (count <= n.fraction)
        digits[static_cast<std::size_t>(count++)] = '0';
    for (int k = count - 1; k >= 0; --k) {
        if (k == n.fraction - 1)
            out.push_back('.');
        out.push_back(digits[static_cast<std::size_t>(k)]);
    }
}

inline void write_string(std::vector<std::uint8_t>& out, std::span<const std::uint8_t> s, std::uint8_t flags)
{
    out.push_back('(');
    for (const std::uint8_t c : s) {
        const bool octal = c < 32 || c == 127 || (c >= 128 && (flags & kPdfTextOctalHigh) != 0) ||
                           ((c == '(' || c == ')' || c == '\\') && (flags & kPdfTextOctalParens) != 0);
        if (octal) {
            out.push_back('\\');
            out.push_back(static_cast<std::uint8_t>('0' + (c >> 6)));
            out.push_back(static_cast<std::uint8_t>('0' + ((c >> 3) & 7)));
            out.push_back(static_cast<std::uint8_t>('0' + (c & 7)));
        } else {
            if (c == '(' || c == ')' || c == '\\')
                out.push_back('\\');
            out.push_back(c);
        }
    }
    out.push_back(')');
}

// Writes `l` as the rules do.
inline void write_literal(std::vector<std::uint8_t>& out, const Literal& l, std::uint8_t flags)
{
    if (!l.array) {
        write_string(out, l.text, flags);
        return;
    }
    out.push_back('[');
    for (const Number& n : l.lead)
        write_number(out, n);
    std::size_t from = 0;
    for (const Gap& g : l.gaps) {
        write_string(out, std::span(l.text).subspan(from, g.at - from), flags);
        for (const Number& n : g.numbers)
            write_number(out, n);
        from = g.space ? g.at + 1 : g.at;
    }
    write_string(out, std::span(l.text).subspan(from), flags);
    for (const Number& n : l.trail)
        write_number(out, n);
    out.push_back(']');
}

// The operator after a literal that ends before `k`: true when, after white
// space, `TJ` follows an array or `Tj`, ' or " a string.
inline bool operator_follows(std::span<const std::uint8_t> d, std::size_t k, std::size_t end, bool array)
{
    while (k < end && is_white(d[k]))
        ++k;
    if (k >= end)
        return false;
    if (array)
        return k + 1 < end && d[k] == 'T' && d[k + 1] == 'J';
    return d[k] == '\'' || d[k] == '"' || (k + 1 < end && d[k] == 'T' && d[k + 1] == 'j');
}

// Reads the literal at `i` ('[' or '(') into `l`, within `end`, its
// strings' habits into `habits`; its length as written, or 0 when it is none
// (`flags` decide the text's spaces).
inline std::size_t read_literal(std::span<const std::uint8_t> d, std::size_t i, std::size_t end, std::uint8_t flags, Literal& l, Habits& habits,
                                std::vector<std::uint8_t>& piece)
{
    l.text.clear();
    l.lead.clear();
    l.trail.clear();
    l.gaps.clear();
    if (d[i] == '(') {
        const std::size_t n = read_string(d, i, end, piece, habits);
        if (n == 0 || piece.empty() || std::find(piece.begin(), piece.end(), '\n') != piece.end() || !operator_follows(d, i + n, end, false))
            return 0;
        l.array = false;
        l.text = piece;
        return n;
    }
    l.array = true;
    const std::size_t limit = std::min(end, i + kMaxLiteral);
    std::size_t k = i + 1;
    bool strings = false;
    std::vector<Number> numbers;
    while (k < limit && d[k] != ']') {
        if (d[k] == '(') {
            const std::size_t n = read_string(d, k, limit, piece, habits);
            if (n == 0 || piece.empty() || std::find(piece.begin(), piece.end(), '\n') != piece.end())
                return 0;
            ++habits.array_strings;
            const bool space = std::find(piece.begin(), piece.end(), ' ') != piece.end();
            habits.with_space += space ? 1 : 0;
            if (space && (flags & kPdfTextSpaces) != 0)
                return 0;
            if (!strings) {
                l.lead = numbers;
            } else {
                Gap g;
                g.space = (flags & kPdfTextSpaces) != 0 && numbers.size() == 1 && numbers[0].fraction == 0 && numbers[0].value <= kSpaceLimit;
                g.at = l.text.size();
                if (g.space)
                    l.text.push_back(' ');
                g.numbers = numbers;
                l.gaps.push_back(std::move(g));
            }
            numbers.clear();
            strings = true;
            l.text.insert(l.text.end(), piece.begin(), piece.end());
            k += n;
            continue;
        }
        Number num;
        const std::size_t n = read_number(d, k, limit, num);
        if (n == 0 || numbers.size() >= (strings ? std::size_t{64} : kMaxEdge))
            return 0;
        numbers.push_back(num);
        k += n;
    }
    if (k >= limit || !strings || numbers.size() > kMaxEdge || !operator_follows(d, k + 1, end, true))
        return 0;
    l.trail = numbers;
    return k + 1 - i;
}

// The font in use where the bytes fed so far end: the name before the
// latest Tf operator.
class FontTracker {
public:
    std::uint64_t font() const { return font_; }
    void feed(std::uint8_t c)
    {
        if (in_name_) {
            if (is_delimiter(c)) {
                in_name_ = false;
                last_name_ = name_;
            } else {
                name_ = hash(name_, c);
            }
        }
        if (c == '/') {
            in_name_ = true;
            name_ = 1;
        }
        if (c == 'f' && before_ == 'T' && is_white(before2_))
            font_ = last_name_;
        before2_ = before_;
        before_ = c;
    }

private:
    bool in_name_ = false;
    std::uint64_t name_ = 0, last_name_ = 0, font_ = 0;
    std::uint8_t before_ = ' ', before2_ = ' ';
};

// Kinds of decisions, which choose the mixer's weights.
enum Decision : std::size_t {
    kIsArray, kEdgeMore, kBoundary, kCountOne, kCountZero, kCountMore, kFracSame, kFracTree, kSame, kSame2, kNear, kNearSign, kNearStep,
    kZero, kSign, kWidth, kMantissa, kDecisions
};
// Kinds of numbers, which keep apart their statistics.
enum NumberKind : std::uint64_t { kLeadNumber = 1, kTrailNumber, kMoveNumber, kSpaceNumber };

class Model {
public:
    explicit Model(std::size_t text_size)
    {
        int bits = 12;
        while (bits < 22 && (std::size_t{1} << bits) < text_size * 2)
            ++bits;
        counters_ = std::make_unique<Counters>(std::size_t{1} << bits, 255);
        mask_ = (std::size_t{1} << bits) - 1;
        last_.assign(std::size_t{1} << std::clamp(bits - 4, 12, 18), Recent{});
    }

    template <class Coder>
    int bit(Coder& c, Decision d, std::uint64_t c1, std::uint64_t c2, std::uint64_t c3, std::uint64_t node, int value)
    {
        std::array<std::size_t, 3> at{};
        const std::array<std::uint64_t, 3> ctx{c1, c2, c3};
        std::array<int, 3> p{};
        for (std::size_t k = 0; k < 3; ++k) {
            at[k] = static_cast<std::size_t>(hash(ctx[k], d, node, k)) & mask_;
            p[k] = std::clamp(counters_->p(at[k]), 1, kProbabilityOne - 1);
        }
        const int b = c.bit(value, mixer_.p(d, p));
        mixer_.update(b);
        for (const std::size_t a : at)
            counters_->update(a, b);
        return b;
    }

    // Codes `n` (filled in when decoding) in its contexts; false for a
    // number no encoder writes.
    template <class Coder>
    bool number(Coder& c, NumberKind kind, std::uint64_t c1, std::uint64_t c2, std::uint64_t c3, Number& n, std::int64_t given1 = kNone,
                std::int64_t given2 = kNone)
    {
        constexpr bool kEncodes = Coder::kEncodes;
        const std::uint64_t k1 = hash(c1, kind), k2 = hash(c2, kind), k3 = hash(c3, kind);
        int& last_fraction = fraction_[static_cast<std::size_t>(kind)];
        if (!bit(c, kFracSame, k1, k2, kind, 0, kEncodes ? n.fraction == last_fraction : 0)) {
            std::uint64_t node = 1;
            for (int i = 2; i >= 0; --i)
                node = node * 2 + static_cast<std::uint64_t>(bit(c, kFracTree, k1, kind, k3, node, kEncodes ? (n.fraction >> i) & 1 : 0));
            const int f = static_cast<int>(node - 8);
            if (f > kMaxFraction || f == last_fraction)
                return false;
            n.fraction = f;
        } else {
            n.fraction = last_fraction;
        }
        last_fraction = n.fraction;
        // The guesses: the last value in the first context, the value before
        // it there that was another one.
        Recent& recent = last_[static_cast<std::size_t>(k1) & (last_.size() - 1)];
        const std::int64_t guess1 = given1 != kNone ? given1 : recent.last, guess3 = given1 != kNone ? given2 : recent.other;
        bool known = false;
        if (guess1 != kNone && bit(c, kSame, k1, k2, k3, 0, kEncodes ? n.value == guess1 : 0)) {
            n.value = guess1;
            known = true;
        } else if (guess3 != kNone && guess3 != guess1 && bit(c, kSame2, k1, k2, k3, static_cast<std::uint64_t>(guess3 - guess1) & 15, kEncodes ? n.value == guess3 : 0)) {
            n.value = guess3;
            known = true;
        }
        // Near the first guess: within kNearest of it (a move rounded the
        // other way, a word space of a line set a little wider).
        if (!known && guess1 != kNone) {
            const std::int64_t away = kEncodes ? n.value - guess1 : 0;
            const bool near = kEncodes && away != 0 && away >= -kNearest && away <= kNearest && n.value != guess3;
            if (bit(c, kNear, k1, k2, k3, 0, near ? 1 : 0)) {
                const int down = bit(c, kNearSign, k1, k2, k3, 0, kEncodes ? away < 0 : 0);
                std::int64_t step = 1;
                while (step < kNearest && bit(c, kNearStep, k1, k2, k3, static_cast<std::uint64_t>(step * 2 + down), kEncodes ? step < (away < 0 ? -away : away) : 0))
                    ++step;
                n.value = guess1 + (down ? -step : step);
                if (n.value == guess3 && guess3 != guess1)
                    return false;
                known = true;
            }
        }
        if (!known) {
            const std::uint64_t magnitude = n.value < 0 ? static_cast<std::uint64_t>(-n.value) : static_cast<std::uint64_t>(n.value);
            if (bit(c, kZero, k1, k2, k3, 0, kEncodes ? magnitude == 0 : 0)) {
                n.value = 0;
            } else {
                const int negative = bit(c, kSign, k1, k2, k3, 0, kEncodes ? n.value < 0 : 0);
                const int width = kEncodes ? static_cast<int>(std::bit_width(magnitude)) : 0;
                int w = 1;
                while (bit(c, kWidth, k1, k2, k3, static_cast<std::uint64_t>(w), kEncodes ? w < width : 0) != 0)
                    if (++w > 50)
                        return false;
                std::uint64_t m = 1;
                for (int i = w - 2; i >= 0; --i) {
                    const std::uint64_t node = static_cast<std::uint64_t>(w) << 56 | m;
                    m = m * 2 + static_cast<std::uint64_t>(bit(c, kMantissa, k1, k2, k3, node, kEncodes ? static_cast<int>((magnitude >> i) & 1) : 0));
                }
                if (m == 0 || m >= std::uint64_t{1000000000000000})
                    return false;
                n.value = negative ? -static_cast<std::int64_t>(m) : static_cast<std::int64_t>(m);
            }
        }
        if (n.value != recent.last) {
            recent.other = recent.last;
            recent.last = n.value;
        }
        return true;
    }

    static constexpr std::int64_t kNone = std::numeric_limits<std::int64_t>::min();
    std::int64_t last_space = 0;
    std::uint64_t last_type = 0;

private:
    static constexpr std::int64_t kNearest = 4;
    std::unique_ptr<Counters> counters_;
    std::size_t mask_ = 0;
    Mixer<3> mixer_{kDecisions};
    struct Recent {
        std::int64_t last = kNone, other = kNone;
    };
    std::vector<Recent> last_;
    std::array<int, 8> fraction_{};
};

// One bit of how many numbers stand at an edge of an array: whether there is
// one more than `count`.
template <class Coder>
int bit_more(Model& m, Coder& c, std::uint64_t font, std::uint64_t which, std::uint8_t beside, std::size_t count, bool more)
{
    return m.bit(c, kEdgeMore, hash(font, which), hash(which, beside), hash(font, which, beside), count, more ? 1 : 0);
}

// Codes how many numbers stand at an edge of an array (`which`: 0 before the
// first string, 1 after the last), and the numbers.
template <class Coder>
bool code_edge(Model& m, Coder& c, std::uint64_t font, std::uint64_t which, std::uint8_t beside, std::vector<Number>& numbers)
{
    constexpr bool kEncodes = Coder::kEncodes;
    std::size_t count = 0;
    while (bit_more(m, c, font, which, beside, count, kEncodes ? count < numbers.size() : false))
        if (++count > kMaxEdge)
            return false;
    if (!kEncodes)
        numbers.assign(count, Number{});
    for (Number& n : numbers)
        if (!m.number(c, which == 0 ? kLeadNumber : kTrailNumber, hash(font, which), hash(which, beside), hash(font, which, beside), n))
            return false;
    return true;
}

// Codes literal `l`, whose text and font are known; when decoding, fills in
// whether it is an array, its gaps and its numbers. False for a code no
// encoder writes.
template <class Coder>
bool code_literal(Model& m, Coder& c, Literal& l, std::uint8_t flags)
{
    constexpr bool kEncodes = Coder::kEncodes;
    const std::uint64_t font = l.font;
    l.array = m.bit(c, kIsArray, hash(font, m.last_type), m.last_type, font, 0, kEncodes ? l.array : 0) != 0;
    m.last_type = l.array ? 1 : 2;
    if (!l.array)
        return true;
    const std::vector<std::uint8_t>& t = l.text;
    if (t.empty())
        return false;
    if (!code_edge(m, c, font, 0, t.front(), l.lead))
        return false;
    const bool spaces = (flags & kPdfTextSpaces) != 0;
    std::size_t next_gap = 0;
    if (!kEncodes)
        l.gaps.clear();
    std::int64_t small = 0, line_space = Model::kNone, line_other = Model::kNone;
    std::uint64_t since = 0, run = 0, run_before = 0;
    for (std::size_t p = 1; p < t.size(); ++p) {
        const std::uint8_t a = t[p - 1], b = t[p];
        if (spaces && b == ' ') {
            if (p + 1 >= t.size() || t[p + 1] == ' ')
                return false;
            Gap g;
            if (kEncodes) {
                g = l.gaps[next_gap++];
            } else {
                g.at = p;
                g.space = true;
                g.numbers.assign(1, Number{});
            }
            // Spaces of a justified line take one or two values next to each
            // other, as the rounding falls: the guesses are the line's last
            // space and its other value, in contexts of how long the value
            // has held.
            const bool first = line_space == Model::kNone;
            const std::uint64_t held = std::min<std::uint64_t>(run, 7) << 3 | std::min<std::uint64_t>(run_before, 7);
            if (!m.number(c, kSpaceNumber, first ? hash(font, 1) : hash(font, held), first ? hash(font, static_cast<std::uint64_t>(m.last_space)) : held,
                          first ? 3 : hash(held, static_cast<std::uint64_t>(line_space - line_other)), g.numbers[0], first ? m.last_space : line_space,
                          first ? Model::kNone : line_other) ||
                g.numbers[0].value > kSpaceLimit || g.numbers[0].fraction != 0)
                return false;
            const std::int64_t v = g.numbers[0].value;
            if (first || v == line_space) {
                ++run;
            } else {
                run_before = run;
                run = 1;
                line_other = line_space;
            }
            line_space = m.last_space = v;
            if (!kEncodes)
                l.gaps.push_back(std::move(g));
            since = 0;
            continue;
        }
        if (spaces && a == ' ')
            continue;
        ++since;
        const bool here = kEncodes && next_gap < l.gaps.size() && !l.gaps[next_gap].space && l.gaps[next_gap].at == p;
        const std::uint64_t pair = static_cast<std::uint64_t>(a) << 8 | b;
        if (!m.bit(c, kBoundary, hash(font, pair), pair, hash(font, pair, static_cast<std::uint64_t>(small), std::min<std::uint64_t>(since, 7)), 0,
                   here ? 1 : 0))
            continue;
        Gap g;
        if (kEncodes) {
            g = l.gaps[next_gap++];
        } else {
            g.at = p;
        }
        std::size_t count = 1;
        const std::uint64_t cc1 = hash(font, pair), cc3 = hash(font, static_cast<std::uint64_t>(small));
        if (!m.bit(c, kCountOne, cc1, pair, cc3, 0, kEncodes ? g.numbers.size() == 1 : 0)) {
            if (m.bit(c, kCountZero, cc1, pair, cc3, 0, kEncodes ? g.numbers.empty() : 0)) {
                count = 0;
            } else {
                count = 2;
                while (m.bit(c, kCountMore, cc1, pair, cc3, count, kEncodes ? count < g.numbers.size() : 0))
                    if (++count > 64)
                        return false;
            }
        }
        if (!kEncodes)
            g.numbers.assign(count, Number{});
        for (Number& n : g.numbers) {
            if (!m.number(c, kMoveNumber, hash(font, pair), pair, hash(font, static_cast<std::uint64_t>(small)), n))
                return false;
            if (n.fraction == 0 && n.value >= -2 && n.value <= 2)
                small = n.value;
        }
        if (!kEncodes)
            l.gaps.push_back(std::move(g));
        since = 0;
    }
    if (kEncodes && next_gap != l.gaps.size())
        return false;
    return code_edge(m, c, font, 1, t.back(), l.trail);
}

}  // namespace pdf_text_detail

// An input with the text of its drawing operators taken out.
struct PdfTextTransform {
    std::vector<std::uint8_t> rest;            // the input with the mark in place of every literal, and marks of the input doubled
    std::vector<std::uint8_t> text;            // the literals' text, a line each
    std::vector<std::uint8_t> code;            // the range code of their numbers and gaps
    std::uint64_t literals = 0;                // 0: none taken
    std::uint8_t flags = 0, mark = 0;
    std::vector<std::uint64_t> member_starts;  // those of the input, moved into the rest
};

// Takes the literals out of `data`, a PDF document or what holds one (see
// the top of this file), and codes their numbers; none when there are fewer
// than kMinLiterals. No literal is taken across one of `member_starts` (the
// starts of files joined into `data`, in order).
inline PdfTextTransform transform_pdf_text(std::span<const std::uint8_t> data, const std::vector<std::uint64_t>& member_starts)
{
    using namespace pdf_text_detail;
    PdfTextTransform out;
    constexpr std::string_view kPdf = "%PDF-";
    const auto found = std::search(data.begin(), data.end(), kPdf.begin(), kPdf.end());
    if (found == data.end())
        return out;
    const auto start = static_cast<std::size_t>(found - data.begin());
    // The flags: what most strings show.
    Habits habits;
    {
        Literal l;
        std::vector<std::uint8_t> piece;
        for (std::size_t i = start; i < data.size(); ++i)
            if (data[i] == '[' || data[i] == '(') {
                const std::size_t n = read_literal(data, i, data.size(), 0, l, habits, piece);
                i += n > 0 ? n - 1 : 0;
            }
    }
    std::uint8_t flags = 0;
    if (habits.high_octal >= habits.high_raw)
        flags |= kPdfTextOctalHigh;
    if (habits.paren_octal > habits.paren_backslash)
        flags |= kPdfTextOctalParens;
    if (habits.with_space * 100 <= habits.array_strings)
        flags |= kPdfTextSpaces;
    // The mark: the rarest byte value.
    std::array<std::uint64_t, 256> counts{};
    for (const std::uint8_t c : data)
        ++counts[c];
    const auto mark = static_cast<std::uint8_t>(std::min_element(counts.begin(), counts.end()) - counts.begin());

    std::vector<Literal> literals;
    FontTracker fonts;
    std::size_t next_start = 0;
    while (next_start < member_starts.size() && member_starts[next_start] == 0) {
        out.member_starts.push_back(0);
        ++next_start;
    }
    Literal l;
    std::vector<std::uint8_t> piece;
    Habits ignored;
    out.rest.reserve(data.size());
    out.text.reserve(data.size() / 4);
    for (std::size_t i = 0; i < data.size();) {
        while (next_start < member_starts.size() && member_starts[next_start] <= i) {
            out.member_starts.push_back(out.rest.size());
            ++next_start;
        }
        const std::uint8_t c = data[i];
        if (i >= start && (c == '[' || c == '(')) {
            const std::size_t n = read_literal(data, i, data.size(), flags, l, ignored, piece);
            const bool across = next_start < member_starts.size() && member_starts[next_start] < i + n;
            if (n != 0 && !across && i + n < data.size() && data[i + n] != mark) {
                std::vector<std::uint8_t> again;
                write_literal(again, l, flags);
                if (again.size() == n && std::equal(again.begin(), again.end(), data.begin() + static_cast<std::ptrdiff_t>(i))) {
                    l.font = fonts.font();
                    out.text.insert(out.text.end(), l.text.begin(), l.text.end());
                    out.text.push_back('\n');
                    literals.push_back(l);
                    out.rest.push_back(mark);
                    i += n;
                    continue;
                }
            }
        }
        out.rest.push_back(c);
        if (c == mark)
            out.rest.push_back(c);
        fonts.feed(c);
        ++i;
    }
    while (out.member_starts.size() < member_starts.size())
        out.member_starts.push_back(out.rest.size());
    if (literals.size() < kMinLiterals)
        return PdfTextTransform{};
    Model model(out.text.size());
    RangeEncoder coder;
    for (Literal& lit : literals)
        if (!code_literal(model, coder, lit, flags))
            return PdfTextTransform{};  // never for literals read from the input
    out.code = coder.finish();
    out.literals = literals.size();
    out.flags = flags;
    out.mark = mark;
    return out;
}

// Appends the table of `t` to `out`.
inline void write_pdf_text_table(std::vector<std::uint8_t>& out, const PdfTextTransform& t)
{
    out.push_back(t.flags);
    out.push_back(t.mark);
    write_varint(out, t.rest.size());
    write_varint(out, t.text.size());
    write_varint(out, t.literals);
    write_varint(out, t.code.size());
    out.insert(out.end(), t.code.begin(), t.code.end());
}

// The table of an input whose text was taken out, as read.
struct PdfTextTable {
    std::uint8_t flags = 0, mark = 0;
    std::uint64_t rest_size = 0, text_size = 0, literals = 0;
    std::span<const std::uint8_t> code;
};

// Reads the table at `at` of an input of `output_size` bytes and moves `at`
// past it; false when it is not a valid one. Every literal takes at least
// three bytes of the input and one line of the text, and every byte of the
// rest stands for at most one of the input.
inline bool read_pdf_text_table(std::span<const std::uint8_t> packed, std::size_t& at, std::size_t output_size, PdfTextTable& t)
{
    std::uint64_t code_size = 0;
    if (packed.size() - at < 2)
        return false;
    t.flags = packed[at++];
    t.mark = packed[at++];
    if ((t.flags & ~(kPdfTextSpaces | kPdfTextOctalHigh | kPdfTextOctalParens)) != 0 || !read_varint(packed, at, t.rest_size) ||
        t.rest_size == 0 || t.rest_size > 2 * static_cast<std::uint64_t>(output_size) || !read_varint(packed, at, t.text_size) ||
        t.text_size == 0 || t.text_size > output_size || !read_varint(packed, at, t.literals) ||
        t.literals < pdf_text_detail::kMinLiterals || t.literals > t.text_size || t.literals > t.rest_size ||
        t.literals * 3 > output_size || !read_varint(packed, at, code_size) || code_size > packed.size() - at)
        return false;
    t.code = packed.subspan(at, static_cast<std::size_t>(code_size));
    at += static_cast<std::size_t>(code_size);
    return true;
}

// Writes into `output` the input whose rest, text and table are given; false
// when they do not fit it.
inline bool restore_pdf_text(const PdfTextTable& t, std::span<const std::uint8_t> rest, std::span<const std::uint8_t> text,
                             std::span<std::uint8_t> output)
{
    using namespace pdf_text_detail;
    Model model(text.size());
    RangeDecoder coder(t.code);
    FontTracker fonts;
    Literal l;
    std::vector<std::uint8_t> written;
    std::size_t out = 0, line = 0;
    std::uint64_t literals = 0;
    for (std::size_t i = 0; i < rest.size();) {
        const std::uint8_t c = rest[i];
        if (c == t.mark && (i + 1 >= rest.size() || rest[i + 1] != t.mark)) {
            if (++literals > t.literals || line >= text.size())
                return false;
            const auto end = std::find(text.begin() + static_cast<std::ptrdiff_t>(line), text.end(), '\n');
            if (end == text.end())
                return false;
            l.text.assign(text.begin() + static_cast<std::ptrdiff_t>(line), end);
            line = static_cast<std::size_t>(end - text.begin()) + 1;
            l.font = fonts.font();
            if (l.text.empty() || !code_literal(model, coder, l, t.flags))
                return false;
            written.clear();
            write_literal(written, l, t.flags);
            if (written.size() > output.size() - out)
                return false;
            std::copy(written.begin(), written.end(), output.begin() + static_cast<std::ptrdiff_t>(out));
            out += written.size();
            ++i;
            continue;
        }
        if (out >= output.size())
            return false;
        output[out++] = c;
        fonts.feed(c);
        i += c == t.mark ? 2 : 1;
    }
    return literals == t.literals && line == text.size() && out == output.size() && coder.overrun() == 0;
}

}  // namespace flz::detail
