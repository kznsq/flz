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
// The code of numbers that follow from the lines (flag kPdfTextFollowed). A
// typesetting program's numbers all follow from its letters' own widths, its
// kerns and how much it stretched each line (pdf_spacing.hpp), and most of
// these can be read or guessed, so that the numbers are computed and only
// what does not hold is told. The rest is unpacked before the literals are
// put back, so the encoder and the decoder alike read from it, wherever a
// document starts (%PDF-), the widths of its fonts, and at every literal the
// font, its size and the place on the page. The decisions of an array are
// those above, except that:
//   * a font, where it first comes, says whether its spaces are known: their
//     natural width, what the end of a sentence adds, and whether spaces
//     after punctuation differ; a letter, where it first comes in a font, how
//     much wider it is than the document's /Widths say; a pair of letters,
//     at its first kern, the kern to a part of a thousandth. The encoder
//     finds these facts from the lines (FactFinder);
//   * the first space of a line is guessed by how much the line would be
//     stretched if it were as an earlier literal on the same line, ended
//     where the next literal starts, ended where most lines end, or were not
//     stretched; a further space by what the numbers so far say of the
//     stretch; whether a string ends between two letters, and the number
//     there, by how far the two positions are apart. A dot of a dotted line
//     repeats the space before the one before it;
//   * numbers that did not follow from their line are guesses where they were
//     met: a space between the same two letters (those of formulas), a kern
//     of the same pair in another font, the number before an array's first
//     string after the same letter;
//   * a number that no guess names is coded much as it is without this.
// Whether each guess holds is a bit. Its probability mixes the votes of eight
// contexts and one of how far the difference is from where the number would
// change, against how well it is known.
// Arrays of more than one number in a gap, decimals and jumps are followed no
// further: the line starts anew after them. The encoder codes the numbers
// both ways and keeps the smaller code.
//
// The places in the rest (flag kPdfTextMoves). Where a program draws every
// string on its own and moves from one to the next, the rest is mostly the
// numbers of these moves. Where they follow from the letters' widths and the
// dots of a printer (pdf_moves.hpp), they are taken out of the rest, and a
// code of their own puts them back before the literals are.
//
// Table, after a code region table whose one region, of kind kPdfText, covers
// the whole input: a flags byte (kPdfTextSpaces, kPdfTextOctalHigh,
// kPdfTextOctalParens, kPdfTextFollowed, kPdfTextJoined, kPdfTextMoves), the
// mark byte, a varint with the size of the rest, a varint with the size of the text, a
// varint with the number of literals, a varint with the size of the code and
// the code; with kPdfTextMoves, a varint with the size of the rest without
// the places, a varint with the size of the code of these and that code.
// Then a varint with the size of the packed stream of the
// rest, that stream, and the packed stream of the text to the end, each with
// its own byte 0; neither holds the table of a transform of the whole input,
// though either may hold that of numbers, samples or words. With
// kPdfTextJoined the first stream is the last and holds the rest and then the
// text: where the words of a document stand elsewhere in the input too, as in
// an archive with its source, one coder reads both.
#pragma once

#include <algorithm>
#include <array>
#include <bit>
#include <cstddef>
#include <cstdint>
#include <future>
#include <limits>
#include <memory>
#include <optional>
#include <span>
#include <string_view>
#include <utility>
#include <vector>

#include "code_filter.hpp"
#include "decision_coding.hpp"
#include "model.hpp"
#include "pdf_moves.hpp"
#include "pdf_spacing.hpp"

namespace flz::detail {

inline constexpr std::uint8_t kPdfTextSpaces = 1;       // word spaces are spaces of the text
inline constexpr std::uint8_t kPdfTextOctalHigh = 2;    // bytes from 128 are written \ddd
inline constexpr std::uint8_t kPdfTextOctalParens = 4;  // '(', ')' and '\' are written \050 \051 \134
inline constexpr std::uint8_t kPdfTextFollowed = 8;     // the numbers follow from the letters' widths and the lines' ends
inline constexpr std::uint8_t kPdfTextJoined = 16;      // the text is packed at the end of the rest, in one stream
inline constexpr std::uint8_t kPdfTextMoves = 32;       // the places that the strings are moved to are taken out of the rest

namespace pdf_text_detail {

inline constexpr std::size_t kMinLiterals = 64;    // fewer are not taken
inline constexpr std::size_t kMaxLiteral = 65536;  // bytes of a literal as written
inline constexpr std::int64_t kSpaceLimit = -150;  // a lone number at or below it between strings is a word space
inline constexpr int kMaxDigits = 15;
inline constexpr int kMaxFraction = 6;
inline constexpr std::size_t kMaxEdge = 8;  // numbers before the first string or after the last

using pdf_spacing::hash;
using pdf_spacing::is_delimiter;
using pdf_spacing::is_digit;
using pdf_spacing::is_white;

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
enum NumberKind : std::uint64_t { kLeadNumber = 1, kTrailNumber, kMoveNumber, kSpaceNumber, kFactNumber };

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

// Where a literal stands on its page.
struct LiteralPlace {
    std::uint64_t font = 0;
    std::int64_t size = 0, x = 0, y = 0;
    std::uint32_t block = 0;
    // The next literal of the text block stands on the same line, `advance`
    // to the right, both in thousandths of a point.
    bool goes_on = false;
    std::int64_t advance = 0;
};

// The place of the literal whose mark stands at rest[i], `before` having been
// fed all bytes of its page up to there. What follows it is read up to the
// next mark, for the move to the next literal.
inline LiteralPlace place_literal(const pdf_spacing::PlaceTracker& before, std::span<const std::uint8_t> rest, std::size_t i, std::uint8_t mark)
{
    constexpr std::size_t kAhead = 96;
    LiteralPlace p{before.font(), before.size(), before.x(), before.y(), before.block(), false, 0};
    pdf_spacing::PlaceTracker after = before;
    const std::size_t end = std::min(rest.size(), i + 1 + kAhead);
    for (std::size_t k = i + 1; k < end; ++k) {
        if (rest[k] == mark) {
            p.goes_on = after.block() == p.block && after.y() == p.y && after.x() > p.x;
            p.advance = after.x() - p.x;
            break;
        }
        after.feed(rest[k]);
    }
    return p;
}

// What the encoder found out about a font from all its lines, and the
// decoder is told where the font, a letter or a pair of letters first comes.
struct FontFacts {
    bool spaces_known = false;
    pdf_spacing::SpaceWidths spaces;
    std::array<std::int32_t, 256> error{};  // how much wider than the document says each letter is
    std::vector<std::pair<std::int64_t, std::int32_t>> kerns;   // by the pair of letters, sorted

    static const std::int32_t* of(const std::vector<std::pair<std::int64_t, std::int32_t>>& facts, std::int64_t what)
    {
        const auto k = std::lower_bound(facts.begin(), facts.end(), what, [](const auto& a, std::int64_t b) { return a.first < b; });
        return k != facts.end() && k->first == what ? &k->second : nullptr;
    }
};

// Codes the numbers of literals as they follow from the letters' widths and
// from where the lines end (pdf_spacing.hpp). Each number is first guessed;
// where no guess holds, Model codes it as it does without them.
class FollowingModel {
public:
    explicit FollowingModel(std::size_t text_size)
    {
        int bits = 12;
        while (bits < 22 && (std::size_t{1} << bits) < text_size * 2)
            ++bits;
        counters_ = std::make_unique<Counters>(std::size_t{1} << bits, 255);
        mask_ = (std::size_t{1} << bits) - 1;
        kerns_.resize(kKernSlots);
        refiner_.set_up(kQuestions);
    }

    // A document starts, whose fonts have `widths`: nothing of the one before
    // holds in it.
    void start_document(std::vector<pdf_spacing::FontWidths> widths)
    {
        widths_ = std::move(widths);
        fonts_.clear();
        edges_.clear();
        before_.fill(Before{});
        document_ = pdf_spacing::mix(std::uint64_t{clock_} + 1);  // another one once there was an array to learn from
    }

    // Codes literal `l` at `place`, as code_literal does; `facts`, of its
    // font, only when encoding.
    template <class Coder>
    bool literal(Model& m, Coder& c, Literal& l, std::uint8_t flags, const LiteralPlace& place, const FontFacts* facts);

private:
    // Kinds of decisions, which choose the mixers' weights; those of the
    // first space of a line, one for each kind of guess, come after them.
    enum Question : std::size_t {
        kSpaceIs = 0,
        kSpaceIsNext,
        kDots,       // three
        kGap = 5,    // eight
        kMove = 13,
        kMoveUp,
        kKernIs,
        kKernIsNext,
        kHasFact,
        kPairSpace,
        kPairSpaceFirst,
        kPairKern,
        kLeadMore,
        kPairLead,
        kLeadIsSpace,
        kFirstSpace,
        kQuestions = kFirstSpace + 8
    };
    // Guesses of a line's stretch: that of the literal before it on the same
    // line, in the same font or another; what brings the pen to the next
    // literal of the line, with a space before it or not; none; what brings
    // the line's end to where others ended.
    enum Guess : std::size_t { kSameFont, kOtherFont, kToNext, kToNextClose, kNatural, kEdge, kNone = 15 };

    struct Font {
        std::uint64_t name = 0;
        pdf_spacing::SpaceWidths spaces;
        const pdf_spacing::FontWidths* widths = nullptr;
        std::array<std::int32_t, 256> error{};
        std::int64_t dots = 0;  // the space before the latest dot of a dotted line
        std::uint64_t dot_steps = 0;  // how the spaces before the latest dots differed, two bits each
        std::uint64_t misses = 0;  // of the latest guesses of a space, a bit each
    };
    struct Kern {
        std::uint64_t key = 0;  // of the document, the font and the pair of letters
        std::int64_t width = 0;
    };
    struct Edge {
        std::int64_t at = 0;  // from the left, in 1,024ths of a thousandth of a point
        std::uint32_t lines = 0, last = 0;
    };
    // A number met before beside the same letters, which did not follow from
    // its line, and how often in a row it came again.
    struct Learned {
        std::uint64_t key = 0;
        std::int64_t value = 0;
        std::uint32_t held = 0;
    };
    // A literal before, the stretch of its line known.
    struct Before {
        bool known = false;
        std::uint32_t block = 0;
        std::int64_t y = 0, size = 0, low = 0, high = 0;
        std::uint64_t font = 0;
    };
    static constexpr std::size_t kContexts = 8, kAspects = 16;
    using Contexts = std::array<std::uint64_t, kContexts>;
    static constexpr std::int32_t kUntold = std::numeric_limits<std::int32_t>::min();
    static constexpr std::size_t kKernSlots = 8192, kEdges = 24, kEdgesTried = 4;
    static constexpr std::int64_t kLargest = 30000;  // of a number that a line is followed across
    static constexpr std::int64_t kLongest = std::int64_t{1} << 38;  // of a line, in parts of kUnit

    // Whether `value`, a decision of kind `question`: each context votes, and
    // `expected`, what is known of it beforehand, on the logistic scale; two
    // mixings of the votes, one that goes by `aspect` (below kAspects) too,
    // are averaged and then refined by what came true after such a sum.
    template <class Coder>
    int bit(Coder& c, std::size_t question, const Contexts& contexts, int value, std::uint64_t aspect = 0, std::int64_t expected = 0)
    {
        std::array<std::size_t, kContexts> at{};
        std::array<int, kContexts + 1> p{};
        for (std::size_t k = 0; k < kContexts; ++k) {
            at[k] = static_cast<std::size_t>(hash(contexts[k], question, k)) & mask_;
            p[k] = std::clamp(counters_->p(at[k]), 1, kProbabilityOne - 1);
        }
        p[kContexts] = std::clamp(word_detail::squash16(static_cast<int>(std::clamp<std::int64_t>(expected, -2047, 2047))) >> 4, 1, kProbabilityOne - 1);
        const int d = (stretch(mixer_.p(question, p)) + stretch(by_aspect_.p(question * kAspects + static_cast<std::size_t>(aspect), p))) / 2;
        const int mixed = word_detail::squash16(d), refined = refiner_.refine(d, question);
        const int b = c.bit(value, std::clamp((mixed + refined) >> 5, 1, kProbabilityOne - 1));
        mixer_.update(b);
        by_aspect_.update(b);
        refiner_.learn(b);
        for (const std::size_t a : at)
            counters_->update(a, b);
        return b;
    }

    // The size of a length in steps of a quarter octave, and its sign.
    static std::uint64_t scale(std::int64_t length)
    {
        const auto m = static_cast<std::uint64_t>(length < 0 ? -length : length);
        const auto w = static_cast<std::uint64_t>(std::bit_width(m));
        return (w < 3 ? m : w * 4 + ((m >> (w - 3)) & 3)) << 1 | (length < 0 ? 1 : 0);
    }
    // How likely a difference known to `spread` lies within `room`, on the
    // logistic scale.
    static std::int64_t likely(std::int64_t room, std::int64_t spread) { return std::clamp<std::int64_t>(room * 1024 / (spread + 12), -2047, 2047); }
    // How often a spread reaches across the room up to where a number changes.
    static std::uint64_t reach(std::int64_t room, std::int64_t spread)
    {
        return static_cast<std::uint64_t>(std::clamp<std::int64_t>(room * 8 / (spread + 4), -20, 40) + 20);
    }

    // A fact of the document's fonts, in contexts of what it is about.
    template <class Coder>
    bool fact(Model& m, Coder& c, std::uint64_t what, std::uint64_t about, std::int64_t least, std::int64_t most, std::int64_t& value)
    {
        Number n;
        if constexpr (Coder::kEncodes)
            n.value = value;
        if (!m.number(c, kFactNumber, hash(what, about), what, hash(what, 1), n) || n.fraction != 0 || n.value < least || n.value > most)
            return false;
        value = n.value;
        return true;
    }

    // The numbers before the first string of an array, which starts with
    // `first`.
    template <class Coder>
    bool lead(Model& m, Coder& c, const Font& f, const Before* on_line, const LiteralPlace& place, std::uint8_t first, std::vector<Number>& numbers);

    template <class Coder>
    Font* font(Model& m, Coder& c, std::uint64_t name, const FontFacts* facts);

    Learned& learned(std::uint64_t key) { return learned_[static_cast<std::size_t>(key) & (kKernSlots - 1)]; }
    // How the number learned under `key` did: 0 for none.
    std::uint64_t state(std::uint64_t key)
    {
        const Learned& e = learned(key);
        return e.key == key ? 1 + std::min<std::uint32_t>(e.held, 6) : 0;
    }
    // Whether the number is the one learned under `key`.
    template <class Coder>
    bool is_learned(Coder& c, std::size_t question, std::uint64_t key, std::uint64_t about, std::int64_t& value)
    {
        Learned& e = learned(key);
        if (e.key != key)
            return false;
        const std::uint64_t held = std::min<std::uint32_t>(e.held, 15);
        const bool same = bit(c, question, {held, key, hash(about, held), about, hash(key, held), hash(about, static_cast<std::uint64_t>(e.value))}, Coder::kEncodes ? value == e.value : 0) != 0;
        e.held = same ? e.held + 1 : 0;
        if (same)
            value = e.value;
        return same;
    }
    void learn(std::uint64_t key, std::int64_t value)
    {
        Learned& e = learned(key);
        if (e.key != key || e.value != value)
            e = Learned{key, value, 0};
    }
    // The slot of the kern of `key`, a font and a pair, and whether it has it.
    Kern& kern(std::uint64_t key) { return kerns_[static_cast<std::size_t>(key) & (kKernSlots - 1)]; }
    bool holds(const Kern& k, std::uint64_t key) const { return k.key == (key ^ document_); }

    std::unique_ptr<Counters> counters_;
    std::size_t mask_ = 0;
    Mixer<kContexts + 1> mixer_{kQuestions}, by_aspect_{kQuestions * kAspects};
    word_detail::Refiner refiner_;
    std::vector<pdf_spacing::FontWidths> widths_;
    std::vector<Font> fonts_;
    std::vector<Kern> kerns_;
    std::vector<Learned> learned_ = std::vector<Learned>(kKernSlots);
    std::vector<Edge> edges_;
    std::array<Before, 8> before_{};  // of the latest lines
    std::size_t next_before_ = 0;
    std::uint32_t clock_ = 0;
    std::uint64_t last_font_ = 0;    // of the array before
    std::uint8_t last_letter_ = 0;   // it ended with
    std::uint64_t document_ = 0;
    std::uint64_t guesses_ = 0;  // which guesses of first spaces held lately
};

// The font called `name`, told about when it first comes; null for facts no
// encoder writes.
template <class Coder>
FollowingModel::Font* FollowingModel::font(Model& m, Coder& c, std::uint64_t name, const FontFacts* facts)
{
    using namespace pdf_spacing;
    for (Font& f : fonts_)
        if (f.name == name)
            return &f;
    if (fonts_.size() == kMaxFonts)
        fonts_.clear();
    Font& f = fonts_.emplace_back();
    f.name = name;
    f.error.fill(kUntold);
    for (const FontWidths& w : widths_)
        if (w.name == name)
            f.widths = &w;
    if (bit(c, kHasFact, {1, 1, 1, 1, 1, 1}, Coder::kEncodes ? facts->spaces_known : 0)) {
        std::int64_t plain = 0, after = 0;
        if constexpr (Coder::kEncodes) {
            plain = facts->spaces.plain;
            after = facts->spaces.after;
        }
        if (!fact(m, c, 1, 0, 0, 4000 * kUnit, plain) || !fact(m, c, 2, 0, -4000 * kUnit, 4000 * kUnit, after))
            return nullptr;
        f.spaces.plain = static_cast<std::int32_t>(plain);
        f.spaces.after = static_cast<std::int32_t>(after);
        f.spaces.factors = bit(c, kHasFact, {2, 2, 2, 2, 2, 2}, Coder::kEncodes ? facts->spaces.factors : 0) != 0;
    }
    return &f;
}

template <class Coder>
bool FollowingModel::lead(Model& m, Coder& c, const Font& f, const Before* on_line, const LiteralPlace& place, std::uint8_t first, std::vector<Number>& numbers)
{
    using namespace pdf_spacing;
    constexpr bool kEncodes = Coder::kEncodes;
    const std::uint64_t both = hash(f.name, first, last_font_, last_letter_), letters = hash(static_cast<std::uint64_t>(last_letter_) << 8 | first, 3);
    const std::uint64_t fonts = hash(f.name, last_font_, 4), where = (on_line != nullptr ? 1U : 0U) | (place.goes_on ? 2U : 0U);
    std::size_t count = 0;
    while (bit(c, kLeadMore, {hash(count, f.name), hash(count, f.name, first), hash(count, both), hash(count, letters), hash(count, fonts, where), hash(count, state(both), where)},
               kEncodes ? count < numbers.size() : 0) != 0)
        if (++count > kMaxEdge)
            return false;
    if (!kEncodes)
        numbers.assign(count, Number{});
    for (std::size_t k = 0; k < count; ++k) {
        Number& n = numbers[k];
        const bool whole = !kEncodes || n.fraction == 0;
        std::int64_t v = whole ? n.value : Model::kNone;
        if (k == 0) {
            if (is_learned(c, kPairLead, both, where, v)) {
                n = Number{v, 0};
                continue;
            }
            // The space of the line it goes on, unless no line is stretched
            // that much.
            const std::int64_t stretch = on_line != nullptr && place.size > 0 ? (on_line->low + on_line->high) / 2 * on_line->size / place.size : LinePosition::kMost + 1;
            if (stretch >= -LinePosition::kMost && stretch <= LinePosition::kMost) {
                const std::int64_t space = -rounded(f.spaces.plain + ((stretch * stretch_share(1000)) >> kProductBits));
                bool known = false;
                for (const std::int64_t away : {0, 1, -1})
                    if (const auto by = static_cast<std::uint64_t>(away); !known &&
                        bit(c, kLeadIsSpace, {hash(1, by), hash(fonts, by), hash(letters, by), hash(f.name, by), hash(both, 5), hash(state(both), by)}, v == space + away ? 1 : 0)) {
                        n = Number{space + away, 0};
                        known = true;
                    }
                if (known)
                    continue;
            }
        }
        if (!m.number(c, kLeadNumber, hash(fonts, k), hash(letters, k), hash(f.name, first, k), n))
            return false;
        if (k == 0 && n.fraction == 0)
            learn(both, n.value);
    }
    return true;
}

template <class Coder>
bool FollowingModel::literal(Model& m, Coder& c, Literal& l, std::uint8_t flags, const LiteralPlace& place, const FontFacts* facts)
{
    using namespace pdf_spacing;
    constexpr bool kEncodes = Coder::kEncodes;
    const std::uint64_t name = place.font;
    l.array = m.bit(c, kIsArray, hash(name, m.last_type), m.last_type, name, 0, kEncodes ? l.array : 0) != 0;
    m.last_type = l.array ? 1 : 2;
    if (!l.array)
        return true;
    const std::vector<std::uint8_t>& t = l.text;
    if (t.empty() || t.size() > kMaxLiteral)
        return false;
    Font* const found = font(m, c, name, facts);
    if (found == nullptr)
        return false;
    Font& f = *found;
    ++clock_;
    // What an earlier literal of the same line tells of its stretch, the
    // latest in this font if there is one.
    const Before* on_line = nullptr;
    for (std::size_t k = 1; k <= before_.size(); ++k) {
        const Before& b = before_[(next_before_ + before_.size() - k) % before_.size()];
        if (b.known && b.block == place.block && b.y == place.y && b.size > 0 && (on_line == nullptr || (b.font == name && on_line->font != name)))
            on_line = &b;
    }
    if (!lead(m, c, f, on_line, place, t.front(), l.lead))
        return false;
    const bool spaces = (flags & kPdfTextSpaces) != 0;
    const std::span<const std::uint8_t> text = t;

    // What is known of the whole line before its numbers: the letters, the
    // kerns met before, the spaces.
    std::int64_t natural = 0, wide = 0, narrow = 0, printed = 0;
    std::uint64_t space_count = 0;
    bool measured = f.widths != nullptr && place.size > 0 && place.size <= 10000000, dotted = false;
    for (std::size_t p = 0; p < t.size(); ++p) {
        const std::uint8_t a = t[p];
        if (spaces && a == ' ') {
            if (before_dot(text, p)) {
                dotted = true;
                continue;
            }
            const int factor = f.spaces.factor(text, p);
            natural += f.spaces.natural(factor);
            wide += stretch_share(factor);
            narrow += shrink_share(factor);
            ++space_count;
            continue;
        }
        if (f.error[a] == kUntold) {
            std::int64_t e = 0;
            if constexpr (kEncodes)
                e = facts->error[a];
            if (!fact(m, c, 3, a, -kUnit, kUnit, e))
                return false;
            f.error[a] = static_cast<std::int32_t>(e);
        }
        if (measured && f.widths->width[a] == FontWidths::kNone)
            measured = false;
        if (measured)
            printed += f.widths->width[a];
        natural += f.error[a];
        if (p + 1 < t.size() && !(spaces && t[p + 1] == ' ')) {
            const std::uint64_t key = hash(name, static_cast<std::uint64_t>(a) << 8 | t[p + 1]);
            if (const Kern& k = kern(key); holds(k, key))
                natural += k.width;
        }
    }
    natural += printed;
    const auto on_page = [&](std::int64_t length) { return std::clamp(length, -kLongest, kLongest) * place.size / 10000; };
    const auto in_font = [&](std::int64_t length) { return length * 10000 / place.size; };

    if (!kEncodes)
        l.gaps.clear();
    LinePosition line;
    if (!l.lead.empty())
        line.restart();
    std::size_t next_gap = 0;
    std::int64_t small = 0, line_space = Model::kNone, line_other = Model::kNone, moved = 0;
    std::uint64_t since = 0, run = 0, run_before = 0, hits = 0;
    bool strayed = false;  // a number that did not follow from the line
    for (std::size_t p = 1; p < t.size(); ++p) {
        const std::uint8_t a = t[p - 1], b = t[p];
        if (spaces && a == ' ')
            continue;
        line.add(f.error[a]);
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
            const std::int64_t value = kEncodes ? -g.numbers[0].value : 0;  // to the right
            std::int64_t v = 0;
            bool known = false;
            const auto is = [&](std::size_t question, const Contexts& contexts, std::int64_t guess, std::int64_t expected = 0, std::uint64_t aspect = 0) {
                if (-guess > kSpaceLimit || !bit(c, question, contexts, kEncodes ? value == guess : 0, aspect, expected))
                    return false;
                v = guess;
                known = true;
                return true;
            };
            const int factor = f.spaces.factor(text, p);
            const auto kind = static_cast<std::uint64_t>(factor);
            const std::int64_t width = f.spaces.natural(factor);
            const bool dot = before_dot(text, p), first_space = !dot && !line.stretch_known();
            const std::uint64_t beside = hash(name, static_cast<std::uint64_t>(a) << 8 | t[p + 1], 1), strays = dot ? 0 : state(beside);
            bool apart = false;  // a space of its own, not of the line's
            const auto is_apart = [&] {
                v = value;
                apart = known = is_learned(c, first_space ? kPairSpaceFirst : kPairSpace, beside, first_space ? 1 : 0, v);
            };
            if (strays >= 2)
                is_apart();
            if (known) {
            } else if (dot) {
                // The first space of the dots takes what is left of the line.
                if (a == '.' && f.dots != 0)
                    for (const int away : {0, 1, -1})
                        if (is(kDots + static_cast<std::size_t>(away + 1), {name, hits, 1, hash(f.dot_steps & 15, 1), hash(f.dot_steps & 0xFFF, 2), hash(f.dot_steps & 0xFFFFFF, 3)}, f.dots + away))
                            break;
            } else if (first_space) {
                struct Tried {
                    std::int64_t low = 0, high = 0;
                    std::size_t guess = 0, kind = 0;
                };
                std::array<Tried, 5 + kEdgesTried> tried{};
                std::size_t count = 0;
                const std::int64_t least = -std::int64_t{f.spaces.plain} * 32, most = std::int64_t{f.spaces.plain} * 128;  // of a stretch
                const auto offer = [&](std::size_t guess, std::int64_t low, std::int64_t high) {
                    if (low + high >= 2 * least && low + high <= 2 * most)
                        tried[count++] = {low, high, guess, std::min<std::size_t>(guess, 7)};
                };
                // The stretch that makes the line `length` long.
                const auto offer_length = [&](std::size_t guess, std::int64_t length, std::int64_t more, std::int64_t more_share) {
                    const std::int64_t left = length - natural - more, share = (left >= 0 ? wide : narrow) + more_share;
                    if (left > -(std::int64_t{1} << 36) && left < std::int64_t{1} << 36 && share > 0) {
                        const std::int64_t s = (left << kProductBits) / share, slack = (std::int64_t{160} << kProductBits) / share;
                        offer(guess, s - slack, s + slack);
                    }
                };
                if (on_line != nullptr && on_line->font == name)
                    offer(kSameFont, on_line->low, on_line->high);
                else if (on_line != nullptr && place.size > 0)
                    offer(kOtherFont, on_line->low * on_line->size / place.size, on_line->high * on_line->size / place.size);
                std::uint64_t fullness = 31;
                if (measured && !dotted) {
                    if (place.goes_on) {
                        const std::int64_t length = in_font(place.advance * kUnit);
                        offer_length(kToNext, length, f.spaces.plain, std::int64_t{1} << kStretchBits);
                        offer_length(kToNextClose, length, 0, 0);
                    } else {
                        // The ends of the most lines, the latest first among equals.
                        std::array<const Edge*, kEdgesTried> best{};
                        const auto worth = [](const Edge& e) { return std::uint64_t{e.lines} * 40 + e.last; };
                        for (const Edge& e : edges_) {
                            const Edge* in = &e;
                            for (const Edge*& have : best)
                                if (have == nullptr || worth(*in) > worth(*have))
                                    if (std::swap(in, have); in == nullptr)
                                        break;
                        }
                        for (std::size_t k = 0; k < best.size() && best[k] != nullptr; ++k) {
                            const std::size_t had = count;
                            offer_length(kEdge + k, in_font(best[k]->at - place.x * kUnit), 0, 0);
                            if (k == 0) {
                                const std::int64_t s = count > had ? (tried[had].low + tried[had].high) / 2 : most;
                                fullness = static_cast<std::uint64_t>(std::clamp<std::int64_t>(s / (std::int64_t{f.spaces.plain} * 8 + 1), -4, 16) + 4);
                                offer(kNatural, -(std::int64_t{40} << 6), std::int64_t{40} << 6);
                            }
                        }
                    }
                }
                if (std::none_of(tried.begin(), tried.begin() + static_cast<std::ptrdiff_t>(count), [](const Tried& x) { return x.guess == kNatural; }))
                    offer(kNatural, -(std::int64_t{40} << 6), std::int64_t{40} << 6);
                const std::uint8_t last = t.back();
                const std::uint64_t ending = last == '-' ? 1 : last == '.' || last == '?' || last == '!' ? 2 : last == ',' || last == ':' || last == ';' ? 3 : 0;
                const std::uint64_t many = std::min<std::uint64_t>(space_count, 8);
                std::array<std::int64_t, 5 + kEdgesTried> gone{};
                std::size_t gone_count = 0;
                for (std::size_t k = 0; k < count && !known; ++k) {
                    const std::int64_t guess = rounded(line.middle_at(width, factor, (tried[k].low + tried[k].high) / 2));
                    if (std::find(gone.begin(), gone.begin() + static_cast<std::ptrdiff_t>(gone_count), guess) != gone.begin() + static_cast<std::ptrdiff_t>(gone_count))
                        continue;
                    gone[gone_count++] = guess;
                    const std::uint64_t which = tried[k].guess;
                    if (is(kFirstSpace + tried[k].kind,
                           {hash(which, gone_count, guesses_ & 15), hash(which, fullness, ending), hash(which, guesses_ & 255),
                            hash(which, name, gone_count), hash(which, many, fullness, place.goes_on ? 1 : 0), hash(which, strays, beside)},
                           guess)) {
                        for (std::size_t o = k; o < count; ++o)
                            line.offer(tried[o].low, tried[o].high);
                        guesses_ = guesses_ << 4 | std::min<std::uint64_t>(which, 14);
                    }
                }
                if (!known)
                    guesses_ = guesses_ << 4 | kNone;
            } else {
                const std::int64_t at = line.middle_after(width, factor), spread = line.spread_after(factor);
                const std::int64_t near = rounded(at), off = at - near * kUnit, room = kHalf - (off < 0 ? -off : off);
                const std::uint64_t far = reach(room, spread), missed = f.misses & 15;
                const Contexts contexts{hash(scale(room), scale(spread)), hash(far, kind), hash(hits, missed), hash(name, kind, missed), hash(far, missed, line.guessed() ? 1 : 0), hash(strays, beside)};
                if (!is(kSpaceIs, contexts, near, likely(room, spread), missed))
                    is(kSpaceIsNext, contexts, off < 0 ? near - 1 : near + 1);
                f.misses = f.misses << 1 | (known ? 0 : 1);
                hits = known ? std::min<std::uint64_t>(hits + 1, 7) : 0;
            }
            if (!known && strays == 1)
                is_apart();
            if (known) {
                g.numbers[0] = Number{-v, 0};
            } else {
                // As without the line: the guesses are its last space and its
                // other value.
                const bool first = line_space == Model::kNone;
                const std::uint64_t held = std::min<std::uint64_t>(run, 7) << 3 | std::min<std::uint64_t>(run_before, 7);
                if (!m.number(c, kSpaceNumber, hash(name, first ? 1 : 4), first ? hash(name, static_cast<std::uint64_t>(m.last_space)) : hash(static_cast<std::uint64_t>(a) << 8 | t[p + 1], 5),
                              first ? 3 : held, g.numbers[0], first ? m.last_space : line_space, first ? Model::kNone : line_other) ||
                    g.numbers[0].value > kSpaceLimit || g.numbers[0].fraction != 0)
                    return false;
                v = -g.numbers[0].value;
                if (!dot)
                    learn(beside, v);
            }
            if (dot) {
                if (a == '.')
                    hits = known ? std::min<std::uint64_t>(hits + 1, 7) : 0;
                f.dot_steps = f.dot_steps << 2 | (v == f.dots ? 0 : v == f.dots + 1 ? 1 : v == f.dots - 1 ? 2 : 3);
                f.dots = v;
                line.restart();
            } else if (apart || v > kLargest) {
                strayed = true;
                line.restart();
            } else {
                if (first_space) {
                    const std::int64_t left = v * kUnit - width - line.middle(), one = left >= 0 ? stretch_share(factor) : shrink_share(factor);
                    line.set_stretch(((left - kHalf) << kProductBits) / one, ((left + kHalf) << kProductBits) / one);
                } else if (!known) {
                    strayed = true;
                }
                if (known || line_space == Model::kNone) {
                    line.add(width - v * kUnit);
                    line.add_space(factor);
                    line.settle();
                } else {
                    line.restart();
                }
            }
            moved += std::min(v, kLargest) * kUnit;
            if (line_space == Model::kNone || -v == line_space) {
                ++run;
            } else {
                run_before = run;
                run = 1;
                line_other = line_space;
            }
            line_space = m.last_space = -v;
            if (!kEncodes)
                l.gaps.push_back(std::move(g));
            since = 0;
            continue;
        }
        ++since;
        const std::uint64_t pair = static_cast<std::uint64_t>(a) << 8 | b, key = hash(name, pair);
        Kern& k = kern(key);
        const bool kerned = holds(k, key);
        const std::int64_t at = line.middle(), spread = line.spread(), room = kHalf - (at < 0 ? -at : at);
        const std::uint64_t far = reach(room, spread), close = room > 192 ? 0 : room > 64 ? 1 : room > 0 ? 2 : 3;
        const bool here = kEncodes && next_gap < l.gaps.size() && !l.gaps[next_gap].space && l.gaps[next_gap].at == p;
        if (!bit(c, kGap + close * 2 + (kerned ? 1 : 0),
                 {hash(scale(room), scale(spread), kerned ? 1 : 0), hash(key, 1), hash(key, far),
                  hash(key, static_cast<std::uint64_t>(small), std::min<std::uint64_t>(since, 7)), hash(far, kerned ? 1 : 0, std::min<std::uint64_t>(since, 3)), hash(pair, kerned ? 1 : 0),
                  hash(name, a, kerned ? 5 : 3), hash(name, b, kerned ? 6 : 4)},
                 here ? 1 : 0, std::min<std::uint64_t>(static_cast<std::uint64_t>(std::bit_width(static_cast<std::uint64_t>(spread))), 11), kerned ? 512 : -likely(room, spread))) {
            line.settle();
            continue;
        }
        Gap g;
        if (kEncodes) {
            g = l.gaps[next_gap++];
        } else {
            g.at = p;
        }
        std::size_t count = 1;
        const std::uint64_t small_context = hash(name, static_cast<std::uint64_t>(small));
        if (!m.bit(c, kCountOne, key, pair, small_context, 0, kEncodes ? g.numbers.size() == 1 : 0)) {
            if (m.bit(c, kCountZero, key, pair, small_context, 0, kEncodes ? g.numbers.empty() : 0)) {
                count = 0;
            } else {
                count = 2;
                while (m.bit(c, kCountMore, key, pair, small_context, count, kEncodes ? count < g.numbers.size() : 0))
                    if (++count > 64)
                        return false;
            }
        }
        if (!kEncodes)
            g.numbers.assign(count, Number{});
        bool known = false;
        if (count == 1) {
            const std::int64_t value = kEncodes && g.numbers[0].fraction == 0 ? -g.numbers[0].value : 0;  // 0 is none a guess names
            const auto is = [&](std::size_t question, const Contexts& contexts, std::int64_t guess, std::int64_t expected = 0) {
                if (guess == 0 || !bit(c, question, contexts, kEncodes ? value == guess : 0, 0, expected))
                    return;
                g.numbers[0] = Number{-guess, 0};
                known = true;
            };
            if (kerned) {
                const std::int64_t to = at + k.width, near = rounded(to), off = to - near * kUnit, left = kHalf - (off < 0 ? -off : off);
                const Contexts contexts{hash(scale(left), scale(spread)), key, hash(reach(left, spread), 1), hash(name, 1), 1, pair};
                is(kKernIs, contexts, near, likely(left, spread));
                if (!known)
                    is(kKernIsNext, contexts, off < 0 ? near - 1 : near + 1);
            }
            // The kern of the pair in the font that had it last.
            const std::uint64_t anywhere = hash(pair, 2);
            if (!known) {
                std::int64_t v = value;
                if (is_learned(c, kPairKern, anywhere, kerned ? 1 : 0, v)) {
                    g.numbers[0] = Number{-v, 0};
                    known = true;
                }
            }
            if (!known && bit(c, kMove, {hash(scale(room), kerned ? 1 : 0), key, hash(name, far), pair, kerned ? 1U : 0U, hash(far, 2)}, value == 1 || value == -1 ? 1 : 0)) {
                const std::int64_t one = bit(c, kMoveUp, {hash(scale(at), 1), hash(far, at < 0 ? 1 : 0), key, at < 0 ? 1U : 0U, 1, 2}, value == 1 ? 1 : 0) ? 1 : -1;
                g.numbers[0] = Number{-one, 0};
                known = true;
            }
        }
        if (!known)
            for (Number& n : g.numbers)
                if (!m.number(c, kMoveNumber, hash(name, 7), pair, hash(name, a, 8), n))
                    return false;
        for (const Number& n : g.numbers)
            if (n.fraction == 0 && n.value >= -2 && n.value <= 2)
                small = n.value;
        const std::int64_t v = count == 1 ? -g.numbers[0].value : 0;
        if (count == 1 && g.numbers[0].fraction == 0 && (v > 2 || v < -2))
            learn(hash(pair, 2), v);
        if (count != 1 || g.numbers[0].fraction != 0 || v > kLargest || v < -kLargest) {
            strayed = true;
            line.restart();
        } else {
            moved += v * kUnit;
            const std::int64_t off = at + k.width - v * kUnit;
            if (kerned && off >= -2 * kUnit && off <= 2 * kUnit) {
                line.add(k.width - v * kUnit);
                line.settle();
            } else if (v >= -2 && v <= 2) {
                line.add(-v * kUnit);
                line.settle();
            } else if (!kerned) {
                std::int64_t more = 0;  // of the kern beyond v
                const std::int32_t* const exact = facts != nullptr ? FontFacts::of(facts->kerns, static_cast<std::int64_t>(pair)) : nullptr;
                if (kEncodes && exact != nullptr && *exact - v * kUnit >= -2 * kUnit && *exact - v * kUnit <= 2 * kUnit)
                    more = *exact - v * kUnit;
                if (!fact(m, c, 4, hash(name, static_cast<std::uint64_t>(v)), -2 * kUnit, 2 * kUnit, more))
                    return false;
                k = Kern{key ^ document_, v * kUnit + more};
                line.add(more);
                line.settle();
            } else {
                strayed = true;
                line.restart();
            }
        }
        if (!kEncodes)
            l.gaps.push_back(std::move(g));
        since = 0;
    }
    if (kEncodes && next_gap != l.gaps.size())
        return false;
    if (!code_edge(m, c, name, 1, t.back(), l.trail))
        return false;
    last_font_ = name;
    last_letter_ = t.back();

    if (line.stretch_known() && (on_line == nullptr || !strayed)) {
        before_[next_before_] = Before{true, place.block, place.y, place.size, line.low(), line.high(), name};
        next_before_ = (next_before_ + 1) % before_.size();
    }
    if (measured && !dotted && !strayed && !place.goes_on && line.stretch_known() && line.spread() < kUnit / 4) {
        const std::int64_t end = place.x * kUnit + on_page(printed + moved + line.middle());
        // Ends within a hundredth of a point are the same.
        const auto same = std::find_if(edges_.begin(), edges_.end(), [&](const Edge& e) { return e.at - end <= 10 * kUnit && end - e.at <= 10 * kUnit; });
        if (same != edges_.end()) {
            ++same->lines;
            same->last = clock_;
            same->at += (end - same->at) / std::min<std::int64_t>(same->lines, 32);
        } else if (edges_.size() < kEdges) {
            edges_.push_back({end, 1, clock_});
        } else {
            *std::min_element(edges_.begin(), edges_.end(), [](const Edge& x, const Edge& y) { return std::uint64_t{x.lines} * 40 + x.last < std::uint64_t{y.lines} * 40 + y.last; }) = {end, 1, clock_};
        }
    }
    return true;
}

// Finds the facts of a font (FontFacts) from the lines set in it. Every
// number, and every place without one, says that the two positions of
// LinePosition are within half a thousandth there. Where a line cannot hold
// all it says at any stretch, the errors of the letters between the two
// places that contradict each other the most are moved, each by its part in
// it, just as far as makes them agree (Kaczmarz's method); a few rounds over
// the lines bring nearly all to agree. All integer arithmetic.
class FactFinder {
public:
    // `lines`: the arrays set in the font.
    FontFacts find(const std::vector<const Literal*>& lines, bool spaces)
    {
        spaces_ = spaces;
        FontFacts facts;
        lines_.clear();
        std::size_t letters = 0;
        for (const Literal* const l : lines)
            letters += l->text.size();
        // So many letters tell all there is to know.
        const std::size_t step = letters / kLetters + 1;
        for (std::size_t k = 0; k < lines.size(); k += step)
            if (lines[k]->lead.empty() && lines[k]->text.size() > 2 && lines[k]->text.size() <= kLongestLine)
                lines_.push_back(lines[k]);
        find_spaces(facts);
        find_kerns();
        error_.fill(0);
        static constexpr std::array<int, 12> kStep{16, 16, 16, 16, 12, 12, 8, 8, 6, 4, 3, 2};
        for (const int part : kStep) {
            bool agreed = true;
            for (const Literal* const l : lines_)
                agreed &= follow(*l, facts.spaces, part);
            if (agreed)
                break;
        }
        if (facts.spaces_known)
            refine_spaces(facts.spaces);
        std::array<std::size_t, 256> seen{};
        for (const Literal* const l : lines_)
            for (const std::uint8_t c : l->text)
                ++seen[c];
        for (std::size_t c = 0; c < 256; ++c)
            if (seen[c] >= kSeen)
                facts.error[c] = std::clamp((error_[c] + 8) >> 4, -1000, 1000);
        for (const Kern& k : kerns_)
            if (k.seen >= kSeen)
                facts.kerns.emplace_back(k.pair, static_cast<std::int32_t>((k.width + 8) >> 4));
        return facts;
    }

private:
    static constexpr std::size_t kLetters = 1 << 20, kSeen = 6;
    static constexpr std::size_t kLongestLine = 4096;  // letters; a longer array is not a line, and could add up to more than 64 bits hold
    static constexpr std::int64_t kFine = pdf_spacing::kUnit * 16;  // a thousandth of the font size, here
    static constexpr std::int64_t kRoom = kFine / 2 - kFine / 64;   // the positions stay a little nearer than they must

    struct Kern {
        std::uint32_t pair = 0;
        std::size_t seen = 0;
        std::int64_t width = 0;
    };

    // The plain spaces of a line and their mean, in parts of kUnit.
    std::size_t mean_space(const Literal& l, std::int64_t& mean) const
    {
        std::size_t n = 0;
        std::int64_t sum = 0;
        for (const Gap& g : l.gaps)
            if (g.space && !pdf_spacing::before_dot(l.text, g.at) && pdf_spacing::space_factor(l.text, g.at) == 1000 && g.numbers[0].value >= -kWidest) {
                sum -= g.numbers[0].value;
                ++n;
            }
        mean = n != 0 ? sum * pdf_spacing::kUnit / static_cast<std::int64_t>(n) : 0;
        return n;
    }

    // The width that most lines leave their spaces at, and what punctuation
    // adds, as makes the spaces after it follow best from the line's others.
    void find_spaces(FontFacts& facts) const
    {
        using namespace pdf_spacing;
        struct Seen {
            std::int64_t mean = 0, space = 0;
            int factor = 0;
        };
        std::vector<Seen> seen;
        std::vector<std::int64_t> means;
        for (const Literal* const line : lines_) {
            const Literal& l = *line;
            std::int64_t mean = 0;
            if (!spaces_ || mean_space(l, mean) < 2)
                continue;
            means.push_back(mean);
            for (const Gap& g : l.gaps)
                if (const int f = g.space && !before_dot(l.text, g.at) ? space_factor(l.text, g.at) : 1000; f != 1000 && seen.size() < 1000)
                    seen.push_back({mean, -g.numbers[0].value * kUnit, f});
        }
        if (means.size() < 4)
            return;
        std::sort(means.begin(), means.end());
        std::size_t first = 0, best = 0, best_first = 0;
        for (std::size_t k = 0; k < means.size(); ++k) {
            while (means[k] - means[first] > kUnit * 3 / 10)
                ++first;
            if (k + 1 - first > best) {
                best = k + 1 - first;
                best_first = first;
            }
        }
        std::int64_t usual = 0;
        for (std::size_t k = 0; k < best; ++k)
            usual += means[best_first + k];
        usual /= static_cast<std::int64_t>(best);
        // How far off spaces of the natural width `plain` leave those seen
        // after punctuation, and the least of it by what sentences add.
        std::vector<std::int64_t> added;
        const auto cost = [&](std::int64_t plain, std::int64_t& after) {
            std::int64_t sum = 0;
            added.clear();
            for (const Seen& s : seen) {
                const std::int64_t stretch = s.mean - plain, share = stretch >= 0 ? stretch_share(s.factor) : shrink_share(s.factor);
                const std::int64_t off = s.space - plain - ((stretch * share) >> kStretchBits);
                if (s.factor >= 2000)
                    added.push_back(off);
                else
                    sum += std::min(off < 0 ? -off : off, 4 * kUnit);
            }
            after = plain / 3;
            if (!added.empty()) {
                std::nth_element(added.begin(), added.begin() + static_cast<std::ptrdiff_t>(added.size() / 2), added.end());
                after = added[added.size() / 2];
                for (const std::int64_t a : added)
                    sum += std::min(a < after ? after - a : a - after, 4 * kUnit);
            }
            return sum;
        };
        facts.spaces_known = true;
        std::int64_t after = 0, least = cost(usual, after), plain = usual;
        std::int64_t same = 0;  // without anything added
        for (const Seen& s : seen)
            same += std::min(s.space < s.mean ? s.mean - s.space : s.space - s.mean, 4 * kUnit);
        if (seen.size() >= 8) {
            // Where no line has its natural width, the punctuation shows it.
            std::int64_t from = 150 * kUnit, to = 700 * kUnit, best_plain = usual, best_cost = least * 3 / 4;
            for (const std::int64_t step : {kUnit * 4, kUnit, kUnit / 8}) {
                for (std::int64_t p = from; p <= to; p += step)
                    if (std::int64_t a = 0, now = cost(p, a); now < best_cost) {
                        best_cost = now;
                        best_plain = p;
                    }
                from = best_plain - step;
                to = best_plain + step;
            }
            if (best_plain != usual) {
                plain = best_plain;
                least = cost(plain, after);
            }
        }
        facts.spaces.factors = seen.empty() || least < same;
        if (!facts.spaces.factors)
            plain = usual;
        facts.spaces.plain = static_cast<std::int32_t>(std::clamp<std::int64_t>(plain, 0, 4000 * kUnit));
        facts.spaces.after = static_cast<std::int32_t>(std::clamp<std::int64_t>(facts.spaces.factors ? after : 0, -4000 * kUnit, 4000 * kUnit));
    }

    static bool is_kern(const Gap& g) { return !g.space && g.numbers.size() == 1 && g.numbers[0].fraction == 0 && (g.numbers[0].value > 2 || g.numbers[0].value < -2); }

    // The pairs of letters with a kern, the mean of its numbers at first.
    void find_kerns()
    {
        std::vector<std::pair<std::uint32_t, std::int64_t>> all;
        for (const Literal* const l : lines_)
            for (const Gap& g : l->gaps)
                if (is_kern(g) && g.numbers[0].value >= -kWidest && g.numbers[0].value <= kWidest)
                    all.emplace_back(pair_at(*l, g.at), -g.numbers[0].value);
        std::sort(all.begin(), all.end());
        kerns_.clear();
        slot_.assign(65536, 0);
        for (std::size_t k = 0; k < all.size();) {
            std::size_t end = k;
            std::int64_t sum = 0;
            for (; end < all.size() && all[end].first == all[k].first; ++end)
                sum += all[end].second;
            // A distance between two columns or the like is no kern.
            if (all[end - 1].second - all[k].second <= 2) {
                kerns_.push_back({all[k].first, end - k, sum * kFine / static_cast<std::int64_t>(end - k)});
                slot_[all[k].first] = static_cast<std::uint32_t>(kerns_.size());
            }
            k = end;
        }
    }
    static std::uint32_t pair_at(const Literal& l, std::size_t p) { return static_cast<std::uint32_t>(l.text[p - 1]) << 8 | l.text[p]; }

    // Calls each(p, length, share) for every place p of `l` up to the first
    // number that does not follow from its line: what the place adds to the
    // difference of the positions, and to its share of the stretch.
    template <class Each>
    void steps(const Literal& l, const pdf_spacing::SpaceWidths& spaces, bool wide, const Each& each) const
    {
        using namespace pdf_spacing;
        const std::vector<std::uint8_t>& t = l.text;
        std::size_t next = 0;
        for (std::size_t p = 1; p < t.size(); ++p) {
            if (spaces_ && t[p - 1] == ' ')
                continue;
            std::int64_t length = error_[t[p - 1]], share = 0;
            const Gap* g = next < l.gaps.size() && l.gaps[next].at == p ? &l.gaps[next++] : nullptr;
            if (g != nullptr && g->space) {
                if (before_dot(t, p) || g->numbers[0].value < -kWidest)
                    return;
                const int factor = spaces.factor(t, p);
                length += (spaces.natural(factor) << 4) + g->numbers[0].value * kFine;
                share = wide ? stretch_share(factor) : shrink_share(factor);
            } else if (g != nullptr) {
                if (g->numbers.size() != 1 || g->numbers[0].fraction != 0 || g->numbers[0].value < -kWidest || g->numbers[0].value > kWidest)
                    return;
                length += g->numbers[0].value * kFine;
                if (is_kern(*g)) {
                    const std::uint32_t k = slot_[pair_at(l, p)];
                    if (k == 0)
                        return;
                    length += kerns_[k - 1].width;
                }
            }
            if (!each(p, length, share))
                return;
        }
    }

    // The bounds of the stretch of a line, by all its numbers.
    struct Stretch {
        std::int64_t low = 0, high = 0;
        bool known = false;
    };

    // The lines that are not stretched lie at one stretch, within what
    // find_spaces could tell: this is taken into the plain space.
    void refine_spaces(pdf_spacing::SpaceWidths& spaces)
    {
        constexpr std::int64_t kNear = kStretch / 4, kSame = kStretch / 32;
        std::vector<std::int64_t> middles;
        for (const Literal* const l : lines_) {
            Stretch s;
            follow(*l, spaces, 0, &s);
            const std::int64_t middle = (s.low + s.high) / 2;
            if (s.known && s.high - s.low < kNear && middle > -kNear && middle < kNear)
                middles.push_back(middle);
        }
        std::sort(middles.begin(), middles.end());
        std::size_t first = 0, best = 0, best_first = 0;
        for (std::size_t k = 0; k < middles.size(); ++k) {
            while (middles[k] - middles[first] > kSame)
                ++first;
            if (k + 1 - first > best) {
                best = k + 1 - first;
                best_first = first;
            }
        }
        if (best < 4)
            return;
        std::int64_t sum = 0;
        for (std::size_t k = 0; k < best; ++k)
            sum += middles[best_first + k];
        spaces.plain += static_cast<std::int32_t>(sum / static_cast<std::int64_t>(best) / (kStretch / pdf_spacing::kUnit));
    }

    // Follows line `l` and, where it contradicts itself, moves the errors by
    // `part` sixteenths of what makes it agree; whether it did not. With
    // `found`, the bounds of its stretch, in parts of kStretch.
    bool follow(const Literal& l, const pdf_spacing::SpaceWidths& spaces, int part, Stretch* found = nullptr)
    {
        using namespace pdf_spacing;
        std::int64_t mean = spaces.plain;
        (void)mean_space(l, mean);
        const bool wide = mean >= spaces.plain;
        // The bounds of the stretch and where each comes from; before the
        // first space, the place where the difference is the furthest off.
        struct Bound {
            std::int64_t stretch = 0, share = 0, length = 0;
            std::size_t at = 0;
        };
        Bound low, high, most, least;  // most, least: of the places since the last space
        std::int64_t length = 0, share = 0, off = 0;
        std::size_t off_at = 0;
        const auto close = [&] {
            if (share == 0)
                return;
            const std::int64_t from = ((-kRoom - least.length) << kScale) / share, to = ((kRoom - most.length) << kScale) / share;
            if (low.at == 0 || from > low.stretch)
                low = {from, share, least.length, least.at};
            if (high.at == 0 || to < high.stretch)
                high = {to, share, most.length, most.at};
        };
        steps(l, spaces, wide, [&](std::size_t p, std::int64_t more, std::int64_t more_share) {
            length += more;
            if (more_share != 0) {
                close();
                share += more_share;
                most.length = least.length = length;
                most.at = least.at = p;
            } else if (share == 0) {
                if (length > kRoom && length > (off < 0 ? -off : off)) {
                    off = length;
                    off_at = p;
                } else if (length < -kRoom && -length > (off < 0 ? -off : off)) {
                    off = length;
                    off_at = p;
                }
            } else if (length > most.length) {
                most.length = length;
                most.at = p;
            } else if (length < least.length) {
                least.length = length;
                least.at = p;
            }
            return share < std::int64_t{1} << 23;
        });
        close();
        if (found != nullptr) {
            *found = Stretch{low.stretch, high.stretch, low.at != 0 && high.at != 0};
            return true;
        }
        bool agrees = true;
        if (off_at != 0) {
            const std::int64_t over = off > 0 ? off - kRoom : off + kRoom;
            agrees = false;
            if (over < kFine && over > -kFine)
                move(l, spaces, wide, off_at, 1, 0, 0, over, part);
        }
        if (low.at != 0 && high.at != 0 && low.stretch > high.stretch) {
            agrees = false;
            // How much the difference at either place is off, times the
            // share of the other.
            const std::int64_t over = (-kRoom - low.length) * (high.share >> 8) - (kRoom - high.length) * (low.share >> 8);
            if (((low.stretch - high.stretch) * std::min(low.share, high.share)) >> kScale < kFine * 3 / 2)
                move(l, spaces, wide, high.at, low.share >> 8, low.at, high.share >> 8, over, part);
        }
        return agrees;
    }

    // Takes `over` off the sum of the errors up to place `to`, times
    // `weight`, less those up to `other`, times `other_weight`: part/16 of
    // the smallest move of all errors that does it.
    void move(const Literal& l, const pdf_spacing::SpaceWidths& spaces, bool wide, std::size_t to, std::int64_t weight, std::size_t other,
              std::int64_t other_weight, std::int64_t over, int part)
    {
        const std::size_t end = std::max(to, other);
        std::array<std::int64_t, 256> letters{};
        std::vector<std::pair<std::uint32_t, std::int64_t>> kerns;
        std::size_t next = 0;
        steps(l, spaces, wide, [&](std::size_t p, std::int64_t, std::int64_t) {
            if (p > end)
                return false;
            const std::int64_t w = (p <= to ? weight : 0) - (p <= other ? other_weight : 0);
            letters[l.text[p - 1]] += w;
            while (next < l.gaps.size() && l.gaps[next].at < p)
                ++next;
            if (next < l.gaps.size() && l.gaps[next].at == p && is_kern(l.gaps[next])) {
                const std::uint32_t k = slot_[pair_at(l, p)] - 1;
                const auto same = std::find_if(kerns.begin(), kerns.end(), [&](const auto& x) { return x.first == k; });
                if (same != kerns.end())
                    same->second += w;
                else
                    kerns.emplace_back(k, w);
            }
            return true;
        });
        std::int64_t squares = 0;
        for (const std::int64_t w : letters)
            squares += w * w;
        for (const auto& [k, w] : kerns)
            squares += w * w;
        if (squares == 0)
            return;
        const auto moved = [&](std::int64_t w) { return over * w / (squares * 16 / part); };
        for (std::size_t c = 0; c < 256; ++c)
            if (letters[c] != 0)
                error_[c] = static_cast<std::int32_t>(std::clamp<std::int64_t>(error_[c] - moved(letters[c]), -kFine, kFine));
        for (const auto& [k, w] : kerns)
            kerns_[k].width -= moved(w);
    }

    static constexpr std::int64_t kWidest = 4000;  // of a space or a kern looked at
    static constexpr int kScale = 24;              // bits below the point of a length over a share, which is a stretch
    static constexpr std::int64_t kStretch = (kFine << kScale) >> pdf_spacing::kStretchBits;  // of one thousandth

    bool spaces_ = false;
    std::vector<const Literal*> lines_;
    std::vector<Kern> kerns_;
    std::vector<std::uint32_t> slot_;  // by the pair of letters, one more than its place in kerns_; 0: no kern
    std::array<std::int32_t, 256> error_{};
};

// Follows the pages in the rest of a document: feeds its bytes, and tells
// the model where a document starts, with the fonts of the pages up to the
// next one.
class DocumentWalk {
public:
    DocumentWalk(std::span<const std::uint8_t> rest, std::uint8_t mark) : rest_(rest), mark_(mark) { find_next(0); }

    // Before the byte or mark at `i`; whether a document starts there.
    bool starts(std::size_t i) const { return i == next_; }
    std::vector<pdf_spacing::FontWidths> start(std::size_t i)
    {
        find_next(i + 1);
        place_ = pdf_spacing::PlaceTracker{};
        return pdf_spacing::read_fonts(rest_.subspan(i, next_ - i));
    }
    void feed(std::uint8_t c) { place_.feed(c); }
    LiteralPlace literal(std::size_t i) const { return place_literal(place_, rest_, i, mark_); }

private:
    void find_next(std::size_t from) { next_ = std::min(pdf_spacing::reading::as_text(rest_).find("%PDF-", from), rest_.size()); }

    std::span<const std::uint8_t> rest_;
    std::uint8_t mark_ = 0;
    std::size_t next_ = 0;
    pdf_spacing::PlaceTracker place_;
};

// The code of the numbers of `literals`, as they are.
inline std::vector<std::uint8_t> code_plain(const std::vector<Literal>& literals, std::uint8_t flags, std::size_t text_size)
{
    Model model(text_size);
    RangeEncoder coder;
    Literal l;
    for (const Literal& next : literals) {
        l = next;
        if (!code_literal(model, coder, l, flags))
            return {};  // never for literals read from the input
    }
    return coder.finish();
}

// The same, whose marks stand in `rest`, as the numbers follow from the lines
// (kPdfTextFollowed).
inline std::vector<std::uint8_t> code_followed(const std::vector<Literal>& literals, std::span<const std::uint8_t> rest, std::uint8_t mark, std::uint8_t flags,
                                               std::size_t text_size)
{
    // The places, and the lines of each font of each document.
    std::vector<LiteralPlace> places;
    struct Document {
        std::size_t first = 0;  // literal
        std::vector<pdf_spacing::FontWidths> widths;
    };
    std::vector<Document> documents;
    std::vector<std::vector<const Literal*>> lines;
    std::vector<std::uint32_t> facts_of(literals.size());
    std::vector<std::pair<std::uint64_t, std::uint32_t>> fonts;  // of the document
    places.reserve(literals.size());
    DocumentWalk walk(rest, mark);
    for (std::size_t i = 0; i < rest.size();) {
        if (walk.starts(i)) {
            Document d{places.size(), walk.start(i)};
            if (!documents.empty() && documents.back().first == d.first)
                documents.back() = std::move(d);
            else
                documents.push_back(std::move(d));
            fonts.clear();
        }
        const std::uint8_t c = rest[i];
        if (c == mark && (i + 1 >= rest.size() || rest[i + 1] != mark)) {
            places.push_back(walk.literal(i));
            const std::uint64_t name = places.back().font;
            auto f = std::find_if(fonts.begin(), fonts.end(), [&](const auto& x) { return x.first == name; });
            if (f == fonts.end()) {
                fonts.emplace_back(name, static_cast<std::uint32_t>(lines.size()));
                lines.emplace_back();
                f = fonts.end() - 1;
            }
            facts_of[places.size() - 1] = f->second;
            if (literals[places.size() - 1].array)
                lines[f->second].push_back(&literals[places.size() - 1]);
            ++i;
            continue;
        }
        walk.feed(c);
        i += c == mark ? 2 : 1;
    }
    std::vector<FontFacts> facts(lines.size());
    {
        FactFinder finder;
        for (std::size_t k = 0; k < lines.size(); ++k)
            if (!lines[k].empty())
                facts[k] = finder.find(lines[k], (flags & kPdfTextSpaces) != 0);
    }
    const auto code = [&](const std::vector<FontFacts>& told) {
        Model model(text_size);
        FollowingModel following(text_size);
        RangeEncoder coder;
        Literal l;
        std::size_t next = 0;
        for (std::size_t k = 0; k < literals.size(); ++k) {
            if (next < documents.size() && documents[next].first == k)
                following.start_document(documents[next++].widths);
            l = literals[k];
            if (!following.literal(model, coder, l, flags, places[k], &told[facts_of[k]]))
                return std::vector<std::uint8_t>{};  // never for literals read from the input
        }
        return coder.finish();
    };
    // Where the document gives the letters' own widths, the errors cost more
    // than they save.
    std::vector<FontFacts> spaces_only(facts.size());
    for (std::size_t k = 0; k < facts.size(); ++k) {
        spaces_only[k].spaces = facts[k].spaces;
        spaces_only[k].spaces_known = facts[k].spaces_known;
    }
    auto without = std::async(std::launch::async, [&] { return code(spaces_only); });
    std::vector<std::uint8_t> best = code(facts), other = without.get();
    return other.size() < best.size() ? other : best;
}

}  // namespace pdf_text_detail

// An input with the text of its drawing operators taken out.
struct PdfTextTransform {
    std::vector<std::uint8_t> rest;            // the input with the mark in place of every literal, and marks of the input doubled
    std::vector<std::uint8_t> text;            // the literals' text, a line each
    std::vector<std::uint8_t> code;            // the range code of their numbers and gaps
    std::vector<std::uint8_t> plain_code;      // the same coded as they are, where `code` follows the lines (kPdfTextFollowed)
    std::uint64_t literals = 0;                // 0: none taken
    std::uint8_t flags = 0, mark = 0;
    std::vector<std::uint64_t> member_starts;  // those of the input, moved into the rest
    std::uint64_t whole_rest = 0;              // the size of the rest with the places that kPdfTextMoves takes out of it
    std::vector<std::uint8_t> moves;           // the code of these

    // Takes the places out of the rest, as `found` has them.
    void take(PdfMoves found)
    {
        whole_rest = rest.size();
        rest = std::move(found.rest);
        moves = std::move(found.code);
        member_starts = std::move(found.member_starts);
        flags |= kPdfTextMoves;
    }
    // Takes the numbers coded as they are.
    void unfollow()
    {
        code = std::move(plain_code);
        plain_code.clear();
        flags &= static_cast<std::uint8_t>(~kPdfTextFollowed);
    }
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
    auto plain = std::async(std::launch::async, [&] { return code_plain(literals, flags, out.text.size()); });
    out.code = code_followed(literals, out.rest, mark, flags, out.text.size());
    out.plain_code = plain.get();
    out.flags = flags | kPdfTextFollowed;
    if (out.plain_code.size() <= out.code.size())
        out.unfollow();
    out.literals = literals.size();
    out.mark = mark;
    return out;
}

// Appends the table of `t` to `out`.
inline void write_pdf_text_table(std::vector<std::uint8_t>& out, const PdfTextTransform& t)
{
    out.push_back(t.flags);
    out.push_back(t.mark);
    const bool moves = (t.flags & kPdfTextMoves) != 0;
    write_varint(out, moves ? t.whole_rest : t.rest.size());
    write_varint(out, t.text.size());
    write_varint(out, t.literals);
    write_varint(out, t.code.size());
    out.insert(out.end(), t.code.begin(), t.code.end());
    if (moves) {
        write_varint(out, t.rest.size());
        write_varint(out, t.moves.size());
        out.insert(out.end(), t.moves.begin(), t.moves.end());
    }
}

// The table of an input whose text was taken out, as read.
struct PdfTextTable {
    std::uint8_t flags = 0, mark = 0;
    std::uint64_t rest_size = 0, text_size = 0, literals = 0;
    std::uint64_t packed_rest = 0;  // the size of the rest without the places taken out of it
    std::span<const std::uint8_t> code, moves;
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
    if ((t.flags & ~(kPdfTextSpaces | kPdfTextOctalHigh | kPdfTextOctalParens | kPdfTextFollowed | kPdfTextJoined | kPdfTextMoves)) != 0 || !read_varint(packed, at, t.rest_size) ||
        t.rest_size == 0 || t.rest_size > 2 * static_cast<std::uint64_t>(output_size) || !read_varint(packed, at, t.text_size) ||
        t.text_size == 0 || t.text_size > output_size || !read_varint(packed, at, t.literals) ||
        t.literals < pdf_text_detail::kMinLiterals || t.literals > t.text_size || t.literals > t.rest_size ||
        t.literals * 3 > output_size || !read_varint(packed, at, code_size) || code_size > packed.size() - at)
        return false;
    t.code = packed.subspan(at, static_cast<std::size_t>(code_size));
    at += static_cast<std::size_t>(code_size);
    t.packed_rest = t.rest_size;
    if ((t.flags & kPdfTextMoves) != 0) {
        if (!read_varint(packed, at, t.packed_rest) || t.packed_rest == 0 || t.packed_rest > t.rest_size || !read_varint(packed, at, code_size) || code_size > packed.size() - at)
            return false;
        t.moves = packed.subspan(at, static_cast<std::size_t>(code_size));
        at += static_cast<std::size_t>(code_size);
    }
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
    const bool follows = (t.flags & kPdfTextFollowed) != 0;
    std::unique_ptr<FollowingModel> following;
    std::optional<DocumentWalk> walk;
    if (follows) {
        following = std::make_unique<FollowingModel>(text.size());
        following->start_document({});
        walk.emplace(rest, t.mark);
    }
    Literal l;
    std::vector<std::uint8_t> written;
    std::size_t out = 0, line = 0;
    std::uint64_t literals = 0;
    for (std::size_t i = 0; i < rest.size();) {
        if (follows && walk->starts(i))
            following->start_document(walk->start(i));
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
            if (l.text.empty() || !(follows ? following->literal(model, coder, l, t.flags, walk->literal(i), nullptr) : code_literal(model, coder, l, t.flags)))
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
        if (follows)
            walk->feed(c);
        else
            fonts.feed(c);
        i += c == t.mark ? 2 : 1;
    }
    return literals == t.literals && line == text.size() && out == output.size() && coder.overrun() == 0;
}

}  // namespace flz::detail
