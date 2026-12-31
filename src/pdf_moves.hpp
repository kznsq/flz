// The places that the strings of a PDF document are moved to. A program that
// typesets for a printer and has its pages turned into PDF by another one
// leaves text like this:
//   (the)Tj 17.04 0 Td (tide)Tj 21.6 0 Td (w)Tj 6.24 0 Td (as)Tj
// Every word, and every piece of one with a kern in it, is a string of its
// own, and the pen is moved from one to the next by a distance in points.
// With the strings themselves taken out (pdf_text_coding.hpp), these numbers
// are most of what is left, and hardly any of them says something new:
//   * every place is a whole number of dots of the printer that the page was
//     set for, so the numerals follow from a few small integers;
//   * a move starts at the first letter of the string before, so most of it is
//     the width of that string, which the document's /Widths tell;
//   * what remains is a space or a kern. A kern is the same wherever the two
//     letters meet, and the spaces of a line are all stretched alike, by as
//     much as the line needs to end where the others do.
//
// The rule. Of a move, only that is told which does not follow. The decoder
// reads the rest and the text of the literals before it puts the places back,
// so both sides take from the rest itself the widths of the fonts, the font
// and its size, the scale of the text and every place that is not told here.
// Lengths are whole numbers throughout, places in units of 1/40960 or 1/2560
// of a point, the lengths of lines in 1024ths of a dot.
//
//   The grid. The dot in column a and row b lies at (a * dot + left,
// top - b * dot), cut to whole units. A string of a font moves the pen by the
// sum of its widths times the scale of the font at its size, cut to units.
// A move is one of three: on along the line, by k dots; on, to a row a little
// higher or lower; or to a column and a row of the page, as at the start of a
// line. A place in dots gives the operands of Td as the difference to the
// place before, and those of Tm as the place itself, both held in 24 bits and
// written with six digits. Where this misses the numerals by a few units,
// these are told too, and where it does not give them at all, the move stays
// in the rest. The encoder finds unit, dot, left, top and the scales from the
// moves: the resolution at which most of them leave whole dots, then the
// values that write the most of them exactly (Surveyor).
//
//   The spaces. The program that set the line knew the widths of its letters
// far more finely than the printer's dots, put every word at the dot nearest
// to its true place, and drew its letters on from there by whole dots. With
// the true widths, the dots of one space tell how much the line is stretched,
// each further one tells it better, and soon the rest follow (LinePosition of
// pdf_spacing.hpp). The first space is guessed from where earlier lines
// ended. The true widths of letters and kerns and the natural space of a font
// are found by the encoder from all lines together (FactFinder) and told
// where they first come up.
//
//   What does not follow this rule keeps its numbers: a document takes part
// only when most of its moves are exact, and the encoder puts everything back
// once to be sure that it is the same.
//
// The rest without the places. A move that is told loses its operands but
// keeps its operator, and a Tm keeps the scales before the place. Where a
// string is followed by "Tj", a line feed, the two operands, "Td", a line feed
// and the next string, all of this and the mark of the next string are left
// out, and the code tells after which strings.
//
// The code: a varint with the size of the head, the head, and the decisions
// to the end. The head has for every document of the rest (%PDF-) in order a
// byte: 0, nothing is taken out of it; 1, a letter takes the dots nearest to
// its width; 2, it takes the dots its width reaches into by more than a
// sixteenth. After 1 and 2 follow four varints: the units of a point; the size
// of a dot, left and top, in units with 24 bits below the point, the last two
// doubled, and plus one where they are negative. The decisions are bits of an
// adaptive binary range coder (decision_coding.hpp), whose probability mixes
// counters found by hashing contexts; those of all documents share one model.
// Block after block of text (BT to ET), they tell
//   * after each literal, whether the next is joined to it;
//   * where a font at a size comes first, how its scale differs from the usual
//     one, whether its letters are told more finely, and its natural space;
//   * line after line, where the line starts, as a row and a column or a gap
//     behind the pen; whether each further string starts a line, is on another
//     row, and stands behind a space; then the dots of the spaces and kerns,
//     each first as whether it is as guessed.
// A number is coded as one of the last two in its place or by its sign, its
// count of bits and these.
#pragma once

#include <algorithm>
#include <array>
#include <bit>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <map>
#include <numeric>
#include <span>
#include <string_view>
#include <utility>
#include <vector>

#include "code_filter.hpp"
#include "decision_coding.hpp"
#include "pdf_spacing.hpp"

namespace flz::detail {
namespace pdf_moves_detail {

using pdf_spacing::FontWidths;
using pdf_spacing::hash;
using pdf_spacing::is_delimiter;
using pdf_spacing::is_digit;
using pdf_spacing::is_white;

using Bytes = std::vector<std::uint8_t>;
using View = std::span<const std::uint8_t>;

inline constexpr std::uint8_t kNotFollowed = 0, kNearestDots = 1, kReachedDots = 2;  // what the head has of a document
inline constexpr std::int64_t kMillion = 1000000;
inline constexpr int kDotBits = 24;    // below the point of the size of a dot and of the places of the grid
inline constexpr int kScaleBits = 20;  // below the point of the scale of a font
inline constexpr std::int64_t kPart = 1024;  // parts of a dot that lengths are in
inline constexpr std::int64_t kFar = std::int64_t{1} << 31;  // units; no page reaches that far
inline constexpr std::int64_t kMostDots = 1 << 22;
inline constexpr std::size_t kMaxEvents = std::size_t{1} << 15;  // of a text block
inline constexpr std::size_t kMaxString = 4096;
inline constexpr std::size_t kMaxSizes = 256, kMaxUses = 1024;
inline constexpr std::size_t kLeastTaken = 64;  // places of a document
// What joins two strings of a line, but for the place: ends the operator that
// draws the first, and moves on to the second.
inline constexpr std::string_view kBefore = "Tj\n", kAfter = "Td\n";

// ---------------------------------------------------------------- the page

// What a move does: goes on along the line; goes on, a little higher or
// lower; starts a line at a place of its own.
struct Step {
    enum Kind : std::uint8_t { kOn, kShift, kStart };
    Kind kind = kOn;
    std::int64_t across = 0;  // dots beyond the text drawn, or from the left
    std::int64_t row = 0;     // dots from the top
    std::int64_t more_x = 0, more_y = 0;  // units beyond the place of the dot
};

// What a text block does, one operator after another.
struct Event {
    enum Kind : std::uint8_t { kFont, kMatrix, kMove, kNextLine, kLeading, kLetterSpace, kWordSpace, kText, kOther };
    Kind kind = kOther;
    bool taken = false;    // kMatrix, kMove: the place it moves to stands in the code
    bool joined = false;   // kText: reached from the text before by the usual operators, all left out
    bool plain = false;    // kText: one string drawn as it is
    bool own = false;      // kText: the string stands in the rest itself
    bool sets_leading = false;
    std::size_t at = 0;    // kMatrix, kMove: where the place stands, or belongs; kText: the mark
    std::size_t end = 0;   // kMatrix, kMove: where its operator starts
    std::int64_t a = 0, b = 0;  // operands, in millionths: the size, the scales of the matrix, or a spacing
    std::int64_t x = 0, y = 0;  // the place moved to
    std::uint64_t font = 0;
    std::size_t text = 0, length = 0;  // kText: of the string, in the text or in the strings of the block; else text: the item after a move
    Step step;                         // of a move, when encoding
};

struct Block {
    std::vector<Event> events;
    Bytes strings;
    bool page = false;  // the first of its page
};

struct Operand {
    std::int64_t value = 0;
    std::size_t at = 0;
    bool good = false;
};

// Reads the text blocks of the rest of a document.
class Reader {
public:
    Reader(View d, std::uint8_t mark) : d_(d), mark_(mark) {}

    void start(std::size_t at) { at_ = begin_ = start_ = at; }
    std::size_t begin() const { return begin_; }  // of the block read last
    std::size_t place() const { return at_; }     // where it ended

    // The next block that starts before `end`; false when there is none left,
    // or when it holds too much (`failed`).
    bool next(std::size_t end, Block& b)
    {
        b.events.clear();
        b.strings.clear();
        b.page = at_ == start_;
        const std::string_view text = pdf_spacing::reading::as_text(d_);
        for (;;) {
            const std::size_t p = text.find("BT", at_);
            if (p == std::string_view::npos || p + 2 >= end) {
                at_ = end;
                return false;
            }
            b.page = b.page || text.substr(at_, p - at_).find("endstream") != std::string_view::npos;
            at_ = begin_ = p + 2;
            if ((p == 0 || is_delimiter(d_[p - 1])) && (is_delimiter(d_[p + 2]) || d_[p + 2] == mark_))
                break;
        }
        return read(end, b);
    }
    bool failed() const { return failed_; }

private:
    bool read(std::size_t end, Block& b)
    {
        std::array<Operand, 6> operands{};
        std::size_t count = 0;
        std::uint64_t name = 0;
        const auto operand = [&](std::size_t from_last) -> const Operand& { return operands[(count - 1 - from_last) % operands.size()]; };
        std::size_t drawn = 0;  // events up to here have their operator
        while (at_ < end) {
            if (b.events.size() >= kMaxEvents) {
                failed_ = true;
                return false;
            }
            const std::uint8_t c = d_[at_];
            if (c == mark_) {
                if (at_ + 1 < end && d_[at_ + 1] == mark_) {
                    at_ += 2;
                    continue;
                }
                Event e;
                e.kind = Event::kText;
                e.at = at_++;
                b.events.push_back(e);
                continue;
            }
            if (is_white(c)) {
                ++at_;
                continue;
            }
            if (c == '(') {
                Event e;
                e.kind = Event::kText;
                e.own = true;
                e.at = at_;
                e.text = b.strings.size();
                if (!string(end, b.strings))
                    return true;
                e.length = b.strings.size() - e.text;
                b.events.push_back(e);
                continue;
            }
            if (c == '/') {
                name = 1;
                for (++at_; at_ < end && !is_delimiter(d_[at_]) && d_[at_] != mark_; ++at_)
                    name = hash(name, d_[at_]);
                continue;
            }
            if (is_digit(c) || c == '-' || c == '.') {
                operands[count++ % operands.size()] = number(end);
                continue;
            }
            if (is_delimiter(c)) {
                ++at_;
                continue;
            }
            const std::size_t from = at_;
            while (at_ < end && !is_delimiter(d_[at_]) && d_[at_] != mark_)
                ++at_;
            const std::string_view op = pdf_spacing::reading::as_text(d_).substr(from, at_ - from);
            if (op == "ET" || op == "endstream" || op == "endobj")
                return true;
            const bool shows = op == "Tj" || op == "TJ" || op == "'" || op == "\"";
            if (shows) {
                if (op == "'" || op == "\"") {
                    Event line;
                    line.kind = Event::kNextLine;
                    b.events.insert(b.events.begin() + static_cast<std::ptrdiff_t>(drawn), line);
                }
                std::size_t strings = 0;
                for (std::size_t k = drawn; k < b.events.size(); ++k)
                    strings += b.events[k].kind == Event::kText ? 1 : 0;
                for (std::size_t k = drawn; k < b.events.size(); ++k)
                    b.events[k].plain = strings == 1 && op != "TJ" && op != "\"";
            } else {
                Event e;
                bool good = count != 0;
                for (std::size_t k = 0; k < std::min(count, operands.size()); ++k)
                    good = good && operands[k].good;
                if (op == "Tf" && good) {
                    e.kind = Event::kFont;
                    e.font = name;
                    e.a = operand(0).value;
                } else if (op == "Td" || op == "TD") {
                    e.kind = Event::kMove;
                    e.sets_leading = op == "TD";
                    e.end = from;
                    if (count == 0) {
                        e.taken = true;
                        e.at = from;
                    } else if (count == 2 && good) {
                        e.at = operand(1).at;
                        e.x = operand(1).value;
                        e.y = operand(0).value;
                    } else {
                        e.kind = Event::kOther;
                    }
                } else if (op == "Tm") {
                    e.kind = Event::kMatrix;
                    e.end = from;
                    const std::size_t shift = count == 6 ? 2 : 0;
                    if ((count == 4 || count == 6) && good && operand(shift + 1).value == 0 && operand(shift + 2).value == 0) {
                        e.a = operand(shift + 3).value;
                        e.b = operand(shift).value;
                        e.taken = count == 4;
                        e.at = e.taken ? from : operand(1).at;
                        if (!e.taken) {
                            e.x = operand(1).value;
                            e.y = operand(0).value;
                        }
                    } else {
                        e.kind = Event::kOther;
                    }
                } else if (op == "T*") {
                    e.kind = Event::kNextLine;
                } else if ((op == "TL" || op == "Tc" || op == "Tw") && good) {
                    e.kind = op == "TL" ? Event::kLeading : op == "Tc" ? Event::kLetterSpace : Event::kWordSpace;
                    e.a = operand(0).value;
                }
                if (e.kind != Event::kOther || op == "Tz" || op == "Tf")
                    b.events.push_back(e);
            }
            drawn = b.events.size();
            count = 0;
        }
        return true;
    }

    Operand number(std::size_t end)
    {
        Operand o;
        o.at = at_;
        const bool minus = d_[at_] == '-';
        if (minus)
            ++at_;
        std::int64_t v = 0, scale = kMillion;
        int digits = 0;
        bool point = false, good = true;
        for (; at_ < end && (is_digit(d_[at_]) || d_[at_] == '.'); ++at_) {
            if (d_[at_] == '.') {
                good = good && !point;
                point = true;
                continue;
            }
            if (++digits > 12 || (point && scale == 1)) {
                good = false;
                continue;
            }
            v = v * 10 + (d_[at_] - '0');
            if (point)
                scale /= 10;
        }
        if (at_ < end && !is_delimiter(d_[at_]) && d_[at_] != mark_) {
            good = false;
            ++at_;
        }
        o.good = good && digits > 0 && v <= std::int64_t{1000000000000};
        o.value = o.good ? (minus ? -v * scale : v * scale) : 0;
        if (o.value > 1000000 * kMillion || o.value < -1000000 * kMillion)
            o.good = false;
        return o;
    }

    // Reads the string at the parenthesis into `out`; false when it is not
    // one of the simple kind.
    bool string(std::size_t end, Bytes& out)
    {
        const std::size_t limit = std::min(end, at_ + kMaxString);
        for (++at_; at_ < limit; ++at_) {
            std::uint8_t c = d_[at_];
            if (c == ')') {
                ++at_;
                return true;
            }
            if (c == '(')
                return false;
            if (c == '\\') {
                if (at_ + 1 >= limit)
                    return false;
                c = d_[++at_];
                if (c >= '0' && c <= '7') {
                    int v = c - '0';
                    for (int k = 0; k < 2 && at_ + 1 < limit && d_[at_ + 1] >= '0' && d_[at_ + 1] <= '7'; ++k)
                        v = v * 8 + (d_[++at_] - '0');
                    c = static_cast<std::uint8_t>(v);
                } else if (c == 'n' || c == 'r' || c == 't' || c == 'b' || c == 'f') {
                    c = c == 'n' ? 10 : c == 'r' ? 13 : c == 't' ? 9 : c == 'b' ? 8 : 12;
                }
            }
            out.push_back(c);
        }
        return false;
    }

    View d_;
    std::uint8_t mark_ = 0;
    std::size_t at_ = 0, begin_ = 0, start_ = 0;
    bool failed_ = false;
};

// ---------------------------------------------------------------- the grid

// Where a program that knows places as whole dots of a printer puts them, in
// units of its own, and how it writes them.
struct Grid {
    std::int64_t unit = 0;       // units of a point; 0: the document does not follow the rule
    std::int64_t dot = 0;        // units of a dot, with kDotBits
    std::int64_t left = 0, top = 0;  // the place of dot 0, with kDotBits; dots are counted down from the top
    struct Size {
        std::int64_t size = 0, scale = 0;  // as written; units of a thousandth of it, with kScaleBits
    };
    std::vector<Size> sizes;
    bool reached = false;  // a letter takes the dots it reaches into, not the nearest number of them

    std::int64_t across(std::int64_t dots) const { return dots * dot / (std::int64_t{1} << kDotBits); }
    std::int64_t column(std::int64_t a) const { return (a * dot + left) / (std::int64_t{1} << kDotBits); }
    std::int64_t row(std::int64_t b) const { return (top - b * dot) / (std::int64_t{1} << kDotBits); }
};

constexpr std::int64_t nearest(std::int64_t a, std::int64_t b)  // a / b, b > 0
{
    return a >= 0 ? (a + b / 2) / b : -((-a + b / 2) / b);
}

// A place as a number with 24 bits, the last rounded to even.
constexpr std::int64_t in_single(std::int64_t v)
{
    const std::uint64_t m = static_cast<std::uint64_t>(v < 0 ? -v : v);
    const int over = static_cast<int>(std::bit_width(m)) - 24;
    if (over <= 0)
        return v;
    const std::uint64_t half = std::uint64_t{1} << (over - 1), low = m & (2 * half - 1);
    std::uint64_t r = m - low;
    if (low > half || (low == half && (m >> over & 1) != 0))
        r += 2 * half;
    return v < 0 ? -static_cast<std::int64_t>(r) : static_cast<std::int64_t>(r);
}

// A numeral of six digits at most, as printf's %g writes it.
struct Numeral {
    std::array<char, 16> text{};
    std::size_t size = 0;  // 0: a value it does not write this way
    std::string_view view() const { return {text.data(), size}; }
};

// `n` / `d`; with `whole`, a value within 1/2000 of a whole number is that number.
inline Numeral write_numeral(std::int64_t n, std::int64_t d, bool whole)
{
    Numeral out;
    const bool minus = n < 0;
    std::uint64_t m = static_cast<std::uint64_t>(minus ? -n : n);
    const std::uint64_t by = static_cast<std::uint64_t>(d);
    if (by == 0 || by > std::uint64_t{1} << 40 || m / by >= 100000)
        return out;
    if (whole) {
        const std::uint64_t near = (m + by / 2) / by;
        const std::uint64_t away = near * by > m ? near * by - m : m - near * by;
        if (away * 2000 < by)
            m = near * by;
    }
    if (m == 0) {
        out.text[0] = '0';
        out.size = 1;
        return out;
    }
    // Six digits: value = digits / 10^places.
    int places = 0;
    std::uint64_t digits = 0;
    if (const std::uint64_t whole_part = m / by; whole_part != 0) {
        places = 5;
        for (std::uint64_t w = whole_part; w >= 10; w /= 10)
            --places;
    } else {
        places = 6;
        std::uint64_t up = m * 10;
        while (up < by) {
            up *= 10;
            if (++places > 9)
                return out;
        }
    }
    std::uint64_t scale = 1;
    for (int k = 0; k < places; ++k)
        scale *= 10;
    // The whole part apart, so that nothing leaves 64 bits.
    const std::uint64_t high = m / by, low = m % by;
    std::uint64_t left = low, fraction = 0;
    for (int k = 0; k < places; ++k) {
        left *= 10;
        fraction = fraction * 10 + left / by;
        left %= by;
    }
    digits = high * scale + fraction;
    if (left * 2 >= by)
        ++digits;
    if (digits == 1000000) {
        digits = 100000;
        --places;
    }
    while (places > 0 && digits % 10 == 0) {
        digits /= 10;
        --places;
    }
    std::array<char, 16> back{};
    std::size_t k = 0;
    for (int p = 0; digits != 0 || p <= places; ++p) {
        if (p == places && places > 0)
            back[k++] = '.';
        back[k++] = static_cast<char>('0' + digits % 10);
        digits /= 10;
    }
    if (minus)
        back[k++] = '-';
    while (k > 0)
        out.text[out.size++] = back[--k];
    return out;
}

// ---------------------------------------------------------------- the pen

struct Pen {
    std::int64_t x = 0, y = 0, advance = 0;  // units
    std::int64_t row = 0;                    // dots
    std::int64_t leading = 0;                // units
    std::int64_t xx = kMillion, yy = kMillion;

    void place(std::int64_t to_x, std::int64_t to_y, const Grid& g)
    {
        x = std::clamp(to_x, -kFar, kFar);
        y = std::clamp(to_y, -kFar, kFar);
        advance = 0;
        row = nearest(g.top - y * (std::int64_t{1} << kDotBits), g.dot);
    }
    std::int64_t column(const Grid& g) const { return nearest((x + advance) * (std::int64_t{1} << kDotBits) - g.left, g.dot); }
};

// Units of `v` millionths of a point.
constexpr std::int64_t units_of(std::int64_t v, std::int64_t unit) { return nearest(v * unit, kMillion); }

// The pen after a move whose operands stand in the rest.
inline void follow_given(Pen& p, const Event& e, const Grid& g)
{
    switch (e.kind) {
    case Event::kMatrix:
        p.xx = e.a;
        p.yy = e.b;
        p.place(units_of(e.x, g.unit), units_of(e.y, g.unit), g);
        break;
    case Event::kMove: {
        const std::int64_t dx = units_of(e.x, g.unit), dy = units_of(e.y, g.unit);
        if (dx > kFar || dx < -kFar || dy > kFar || dy < -kFar) {
            p.advance = 0;
            break;
        }
        const std::int64_t y = nearest(dy * std::clamp(p.yy, -100 * kMillion, 100 * kMillion), kMillion);
        if (e.sets_leading)
            p.leading = -y;
        p.place(p.x + nearest(dx * std::clamp(p.xx, -100 * kMillion, 100 * kMillion), kMillion), p.y + y, g);
        break;
    }
    case Event::kNextLine: p.place(p.x, p.y - p.leading, g); break;
    case Event::kLeading: p.leading = std::clamp(units_of(e.a, g.unit), -kFar, kFar); break;
    default: break;
    }
}

// Moves the pen by `s` and writes the operands of the move; false when they
// cannot be written.
inline bool follow_step(Pen& p, const Event& e, const Step& s, const Grid& g, Bytes* out)
{
    const Pen before = p;
    if (e.kind == Event::kMatrix) {
        p.xx = e.a;
        p.yy = e.b;
    }
    if (s.across > kMostDots || s.across < -kMostDots || s.row > kMostDots || s.row < -kMostDots || p.xx <= 0 || p.yy <= 0 || p.xx > 100 * kMillion || p.yy > 100 * kMillion)
        return false;
    const std::int64_t x = (s.kind == Step::kStart ? g.column(s.across) : p.x + p.advance + g.across(s.across)) + s.more_x;
    const std::int64_t y = s.row == p.row && s.more_y == 0 ? p.y : g.row(s.row) + s.more_y;
    if (x > kFar || x < -kFar || y > kFar || y < -kFar)
        return false;
    p.x = x;
    p.y = y;
    p.row = s.row;
    p.advance = 0;
    Numeral nx, ny;
    if (e.kind == Event::kMatrix) {
        nx = write_numeral(in_single(x), g.unit, false);
        ny = write_numeral(in_single(y), g.unit, false);
    } else {
        const auto along = [&](std::int64_t units, std::int64_t scale) {
            const std::int64_t common = std::gcd(kMillion, scale);
            return write_numeral(units * (kMillion / common), g.unit * (scale / common), true);
        };
        nx = along(in_single(x) - in_single(before.x), p.xx);
        ny = along(in_single(y) - in_single(before.y), p.yy);
        if (e.sets_leading)
            p.leading = before.y - y;
    }
    if (nx.size == 0 || ny.size == 0)
        return false;
    if (out != nullptr) {
        out->insert(out->end(), nx.text.begin(), nx.text.begin() + static_cast<std::ptrdiff_t>(nx.size));
        out->push_back(' ');
        out->insert(out->end(), ny.text.begin(), ny.text.begin() + static_cast<std::ptrdiff_t>(ny.size));
        out->push_back(' ');
    }
    return true;
}

// ---------------------------------------------------------------- the model

// A string drawn, and how the pen came to it.
struct Item {
    enum How : std::uint8_t { kStay, kGiven, kTaken };  // no move before it; one that stands in the rest; one told by the code
    How how = kStay;
    bool known = false;  // its width is
    std::uint32_t use = 0;
    std::size_t event = 0, move = 0;
    View text;
    Step step;
};

// What the encoder found out about a font in use, for the decoder.
struct UseFacts {
    bool letters = false, spaces = false, factors = false;
    std::array<std::int32_t, 256> error{};  // how much wider a letter is than its dots, in parts of a dot
    std::int32_t plain = 0, after = 0;      // the space of a line that is not stretched, and what the end of a sentence adds
    std::vector<std::pair<std::uint32_t, std::int32_t>> kerns;  // by the pair of letters, sorted
};

// A font at a size and a scale.
struct Use {
    std::uint64_t name = 0;
    std::int64_t size = 0, xx = 0;
    std::int64_t scale = 0;  // units of a thousandth of the size, with kScaleBits
    std::int64_t em = 0;     // the size, in parts of a dot
    const FontWidths* widths = nullptr;
    std::array<std::int32_t, 256> dots{};   // of a letter
    std::array<std::int32_t, 256> error{};  // in parts of a dot
    std::array<bool, 256> seen{};
    bool told = false;
    pdf_spacing::SpaceWidths spaces;
    std::uint32_t spaces_seen = 0;
};

class Model {
public:
    static constexpr std::size_t kContexts = 7;
    using Contexts = std::array<std::uint64_t, kContexts>;
    // Kinds of decisions, which choose the weights; those of a number are
    // kNumberDecisions in a row for each kind of number.
    enum Question : std::size_t {
        kJoins,           // the next string is joined to this one
        kStarts,          // a move starts a line
        kShifts,          // or goes to another row
        kIsSpace,         // a space stands before a string
        kExact,           // the numbers written are those of the dots
        kHasLetters,      // of a font: its letters are told more finely
        kHasSpaces,       // its natural space is told
        kHasFactors,      // its spaces after punctuation differ
        kBeside,          // a line starts near the pen
        kSpaceIs,         // a space is as wide as guessed
        kSpaceIsNext,     // or a dot off, on the nearer side
        kSpaceIsOther,    // or on the other
        kFirstIsNext,     // the same of the first space of a line
        kFirstIsOther,
        kPairSpace,       // a space is as it was between the same letters
        kPairSpaceFirst,  // the same of the first one of a line
        kKernIs,          // a kern is as it was between the same letters
        kFirstSpace,      // the first space of a line is as one of 8 guesses has it
        kNumbers = kFirstSpace + 8
    };
    enum Number : std::size_t { kColumn, kRow, kShift, kKern, kSpace, kMore, kScale, kBesideBy, kFactLetter, kFactKern, kFactSpace, kNumberKinds };
    enum Part : std::size_t { kSame, kSame2, kZero, kSign, kWidth, kMantissa, kNumberDecisions };
    static constexpr std::size_t kQuestions = kNumbers + std::size_t{kNumberKinds} * std::size_t{kNumberDecisions};

    explicit Model(std::size_t literals)
    {
        int bits = 14;
        while (bits < 21 && (std::size_t{1} << bits) < literals * 16)
            ++bits;
        slots_.assign(std::size_t{1} << bits, 0);
        mask_ = slots_.size() - 1;
        weights_.assign(kQuestions * kInputs, 0);
        for (std::size_t q = 0; q < kQuestions; ++q)
            for (std::size_t k = 0; k < kContexts; ++k)
                weights_[q * kInputs + 2 * k] = kOne / 4;
    }

    // Codes a decision in its contexts. `expected`: what the caller holds
    // likely, in the scale of squash16; 0: nothing.
    template <class Coder>
    int bit(Coder& c, std::size_t question, const Contexts& contexts, int value, std::int64_t expected = 0)
    {
        using namespace word_detail;
        std::array<std::size_t, kContexts> at{};
        std::array<std::int32_t, kInputs> in{};
        for (std::size_t k = 0; k < kContexts; ++k) {
            at[k] = static_cast<std::size_t>(hash(contexts[k], question, k)) & mask_;
            const std::uint32_t s = slots_[at[k]];
            const int d = slot_vote(s), n = static_cast<int>(s & 255);
            in[2 * k] = d;
            in[2 * k + 1] = d * std::min(n, 32) / 32;
        }
        in[2 * kContexts] = static_cast<std::int32_t>(std::clamp<std::int64_t>(expected, -2047, 2047));
        in[2 * kContexts + 1] = 256;
        std::int32_t* const w = weights_.data() + question * kInputs;
        std::int64_t sum = 0;
        for (std::size_t k = 0; k < kInputs; ++k)
            sum += std::int64_t{w[k]} * in[k];
        const int p = std::clamp(squash16(static_cast<int>(std::clamp<std::int64_t>(sum >> 16, -2047, 2047))), 24, 65536 - 24);
        const int b = c.bit(value, p);
        const std::int64_t error = (b != 0 ? 65535 : 0) - p;
        for (std::size_t k = 0; k < kInputs; ++k)
            w[k] = static_cast<std::int32_t>(std::clamp<std::int64_t>(w[k] + ((in[k] * error * 44) >> 20), -16 * kOne, 16 * kOne));
        for (const std::size_t a : at)
            slot_update(slots_[a], b, 80);
        return b;
    }

    static constexpr std::int64_t kNone = std::numeric_limits<std::int64_t>::min();

    // Codes `v`: first whether it is one of the two last ones after `key`,
    // or of those given; then as a number, in the contexts.
    template <class Coder>
    bool number(Coder& c, Number kind, std::uint64_t key, std::uint64_t c1, std::uint64_t c2, std::int64_t& v, std::int64_t given = kNone, std::int64_t given2 = kNone,
                std::uint64_t c3 = 0)
    {
        constexpr bool kEncodes = Coder::kEncodes;
        const std::size_t q = kNumbers + std::size_t{kind} * std::size_t{kNumberDecisions};
        Recent& r = recent_[static_cast<std::size_t>(hash(key, kind)) % recent_.size()];
        const std::int64_t g1 = given != kNone ? given : r.last, g2 = given != kNone ? given2 : r.other;
        const std::uint64_t held = given != kNone ? 9 : std::min<std::uint32_t>(r.held, 8);
        const auto learn = [&] {
            if (v == r.last) {
                ++r.held;
            } else {
                r.other = r.last;
                r.last = v;
                r.held = 0;
            }
        };
        if (g1 != kNone && bit(c, q + kSame, {key, c1, c2, held, hash(held, key), hash(c1, static_cast<std::uint64_t>(g1)), hash(c3, static_cast<std::uint64_t>(g1))},
                               kEncodes ? v == g1 : 0)) {
            v = g1;
            learn();
            return true;
        }
        if (g2 != kNone && g2 != g1 && bit(c, q + kSame2, {key, c1, c2, held, hash(held, key), hash(c1, static_cast<std::uint64_t>(g2)),
                                                           hash(c3, static_cast<std::uint64_t>(g2))}, kEncodes ? v == g2 : 0)) {
            v = g2;
            learn();
            return true;
        }
        const std::uint64_t m = kEncodes ? static_cast<std::uint64_t>(v < 0 ? -v : v) : 0;
        if (bit(c, q + kZero, {key, c1, c2, 1, 2, 3, c3}, m == 0 ? 1 : 0)) {
            v = 0;
            learn();
            return true;
        }
        const int minus = bit(c, q + kSign, {key, c1, c2, 1, 2, 3, c3}, v < 0 ? 1 : 0);
        const std::uint64_t width = static_cast<std::uint64_t>(std::bit_width(m));
        std::uint64_t w = 1;
        while (bit(c, q + kWidth, {hash(key, w), hash(c1, w), hash(c2, w), w, w, w, hash(c3, w)}, w < width ? 1 : 0) != 0)
            if (++w > 40)
                return false;
        std::uint64_t n = 1;
        for (std::uint64_t left = w - 1; left != 0; --left) {
            const std::uint64_t node = w << 48 | n, k = left - 1;
            n = n * 2 + static_cast<std::uint64_t>(bit(c, q + kMantissa, {hash(key, node), hash(c1, node), hash(c2, node), node, k + 4 >= w ? node : k, w, hash(c3, node)},
                                                       static_cast<int>(m >> k & 1)));
        }
        v = minus != 0 ? -static_cast<std::int64_t>(n) : static_cast<std::int64_t>(n);
        learn();
        return true;
    }

private:
    static constexpr std::size_t kInputs = 2 * kContexts + 2;
    static constexpr std::int32_t kOne = 65536;  // a weight of one
    struct Recent {
        std::int64_t last = kNone, other = kNone;
        std::uint32_t held = 0;
    };
    std::vector<std::uint32_t> slots_;
    std::size_t mask_ = 0;
    std::vector<std::int32_t> weights_;
    std::vector<Recent> recent_ = std::vector<Recent>(8192);
};

inline std::uint64_t hash_of(View text)
{
    std::uint64_t h = text.size();
    for (const std::uint8_t c : text)
        h = hash(h, c);
    return h;
}

// Codes the steps of a document from line to line. Lengths along a line are
// in parts of a dot (kPart).
class Follower {
public:
    explicit Follower(std::size_t literals) : model_(literals) { kerns_.resize(8192); }

    void start_document(const Grid& grid, std::vector<FontWidths> widths, const std::vector<UseFacts>* facts)
    {
        grid_ = grid;
        widths_ = std::move(widths);
        uses_.clear();
        known_uses_.clear();
        sizes_.clear();
        edges_.clear();
        facts_ = facts;
        ++documents_;
    }
    const Grid& grid() const { return grid_; }
    const std::vector<Use>& uses() const { return uses_; }

    // Whether the literal `next` is joined to `text`, the one before it.
    // `run`: how many were joined before that.
    template <class Coder>
    int joins(Coder& c, View text, View next, std::uint64_t font, std::size_t run, int value)
    {
        const std::uint64_t a = text.empty() ? 0 : text.back(), b = next.empty() ? 0 : next.front(), many = std::min<std::size_t>(run, 20);
        const std::uint64_t length = std::min<std::size_t>(text.size(), 20), next_length = std::min<std::size_t>(next.size(), 20);
        const int joined = model_.bit(c, Model::kJoins,
                                      {hash(font, many, std::min<std::uint64_t>(length, 4)), hash(font, a << 8 | b), hash(font, a, joined_), hash(font, b, joined_),
                                       hash(font, length, next_length), hash(font, joined_), hash(font, hash_of(text), b)},
                                      value);
        joined_ = (joined_ << 1 | static_cast<std::uint64_t>(joined)) & 31;
        return joined;
    }

    // Finds the use of a font at a size and a scale; what is to be known of a
    // new one is told here. False when there are too many, or for a value no
    // encoder writes.
    template <class Coder>
    bool use(Coder& c, std::uint64_t name, std::int64_t size, std::int64_t xx, std::uint32_t& which)
    {
        const std::array<std::uint64_t, 3> key{name, static_cast<std::uint64_t>(size), static_cast<std::uint64_t>(xx)};
        if (const auto k = known_uses_.find(key); k != known_uses_.end()) {
            which = k->second;
            return true;
        }
        if (uses_.size() >= kMaxUses)
            return false;
        known_uses_.emplace(key, static_cast<std::uint32_t>(uses_.size()));
        which = static_cast<std::uint32_t>(uses_.size());
        Use& u = uses_.emplace_back();
        u.name = name;
        u.size = size;
        u.xx = xx;
        for (const FontWidths& w : widths_)
            if (w.name == name)
                u.widths = &w;
        if (size <= 0 || size > 100 * kMillion || xx <= 0 || xx > 100 * kMillion)
            return true;
        const auto told = std::find_if(sizes_.begin(), sizes_.end(), [&](const Grid::Size& s) { return s.size == size; });
        std::int64_t scale = 0;
        if (told != sizes_.end()) {
            scale = told->scale;
        } else {
            const std::int64_t usual = usual_scale(size, grid_.unit);
            std::int64_t more = 0;
            if constexpr (Coder::kEncodes)
                more = scale_of(size) - usual;
            if (!model_.number(c, Model::kScale, 0, 1, 2, more))
                return false;
            scale = usual + more;
            if (scale <= 0 || scale > std::int64_t{1} << 32 || sizes_.size() >= kMaxSizes)
                return false;
            sizes_.push_back({size, scale});
        }
        u.scale = std::min(nearest(scale * xx, kMillion), std::int64_t{1} << 32);
        u.em = std::min(nearest(u.scale * 1000 * (std::int64_t{1} << (kDotBits - kScaleBits)) * kPart, grid_.dot), std::int64_t{1} << 30);
        if (u.widths != nullptr)
            for (std::size_t k = 0; k < 256; ++k)
                if (u.widths->width[k] != FontWidths::kNone) {
                    const std::int64_t parts = nearest(std::min((u.widths->width[k] * u.scale) >> (kScaleBits + 10 - kDotBits), std::int64_t{1} << 50) * kPart, grid_.dot);
                    u.dots[k] = static_cast<std::int32_t>(std::clamp<std::int64_t>(grid_.reached ? (parts + kPart * 15 / 16) / kPart : nearest(parts, kPart), 0, kMostDots));
                    u.error[k] = static_cast<std::int32_t>(std::clamp<std::int64_t>(parts - u.dots[k] * kPart, -kPart / 2, kPart / 2));
                }
        u.spaces.plain = static_cast<std::int32_t>(std::min<std::int64_t>(u.em / 4, 1 << 28));
        u.spaces.after = 0;
        if constexpr (Coder::kEncodes) {
            if (facts_ != nullptr && which < facts_->size()) {
                const UseFacts& f = (*facts_)[which];
                u.told = f.letters;
                u.spaces.factors = f.factors;
                spaces_told_ = f.spaces;
                u.spaces.plain = f.spaces ? f.plain : u.spaces.plain;
                u.spaces.after = f.spaces ? f.after : u.spaces.after;
            } else {
                spaces_told_ = false;
                u.told = false;
            }
        }
        u.told = model_.bit(c, Model::kHasLetters, {1, 1, 1, 1, 1, 1}, u.told ? 1 : 0) != 0;
        if (model_.bit(c, Model::kHasSpaces, {1, 1, 1, 1, 1, 1}, spaces_told_ ? 1 : 0)) {
            std::int64_t plain = u.spaces.plain, after = u.spaces.after;
            if (!model_.number(c, Model::kFactSpace, 0, 1, 2, plain) || !model_.number(c, Model::kFactSpace, 1, 3, 4, after) || plain < 0 || plain > 1 << 28 ||
                after < -(1 << 28) || after > 1 << 28)
                return false;
            u.spaces.plain = static_cast<std::int32_t>(plain);
            u.spaces.after = static_cast<std::int32_t>(after);
        }
        u.spaces.factors = model_.bit(c, Model::kHasFactors, {1, 1, 1, 1, 1, 1}, u.spaces.factors ? 1 : 0) != 0;
        return true;
    }

    // The units that drawing `text` moves the pen by; 0 and false when its
    // width is not known.
    static bool width_of(const Use& u, View text, std::int64_t& units)
    {
        units = 0;
        if (u.widths == nullptr || u.scale <= 0)
            return false;
        std::int64_t t = 0;
        for (const std::uint8_t c : text) {
            if (u.widths->width[c] == FontWidths::kNone)
                return false;
            t += u.widths->width[c];
        }
        if (t >= std::int64_t{1} << 30)
            return false;
        units = (t * u.scale) >> (kScaleBits + 10);
        return true;
    }

    // Codes the steps of the line that starts at items[from], where the pen
    // stands unless its move is told by the code; `to`: where the next one
    // starts. `page`: whether it is the first line of a page.
    template <class Coder>
    bool line(Coder& c, std::vector<Item>& items, std::size_t from, std::size_t& to, const Pen& pen, bool page);

private:
    struct Kern {
        std::uint64_t key = 0;
        std::int32_t dots = 0;
        std::int64_t width = 0;
    };
    struct Edge {
        std::int64_t at = 0;
        std::uint32_t lines = 0, last = 0;
        std::int64_t from = 0;  // where the latest of these lines started, in dots
    };
    struct Learned {
        std::uint64_t key = 0;
        std::int64_t value = 0;
        std::uint32_t held = 0;
    };

    static constexpr std::int64_t kMostTold = 1 << 14;  // of an error, in sixteenths of a dot

    static std::int64_t usual_scale(std::int64_t size, std::int64_t unit) { return nearest(size * unit, 1000) * (std::int64_t{1} << kScaleBits) / kMillion; }
    std::int64_t scale_of(std::int64_t size) const
    {
        for (const Grid::Size& s : grid_.sizes)
            if (s.size == size)
                return s.scale;
        return usual_scale(size, grid_.unit);
    }

    // The size of a length in steps of a quarter octave, and its sign.
    static std::uint64_t scale(std::int64_t length)
    {
        const auto m = static_cast<std::uint64_t>(length < 0 ? -length : length);
        const auto w = static_cast<std::uint64_t>(std::bit_width(m));
        return (w < 3 ? m : w * 4 + ((m >> (w - 3)) & 3)) << 1 | (length < 0 ? 1 : 0);
    }
    static std::int64_t likely(std::int64_t room, std::int64_t spread) { return std::clamp<std::int64_t>(room * 1024 / (spread + 12), -2047, 2047); }
    static std::uint64_t reach(std::int64_t room, std::int64_t spread) { return static_cast<std::uint64_t>(std::clamp<std::int64_t>(room * 8 / (spread + 4), -20, 40) + 20); }

    Learned& learned(std::uint64_t key) { return learned_[static_cast<std::size_t>(key) % learned_.size()]; }
    std::uint64_t state(std::uint64_t key)
    {
        const Learned& e = learned(key);
        return e.key == key ? 1 + std::min<std::uint32_t>(e.held, 6) : 0;
    }
    template <class Coder>
    bool is_learned(Coder& c, std::size_t question, std::uint64_t key, std::uint64_t about, std::int64_t& value)
    {
        Learned& e = learned(key);
        if (e.key != key)
            return false;
        const std::uint64_t held = std::min<std::uint32_t>(e.held, 15);
        const bool same = model_.bit(c, question, {held, key, hash(about, held), about, hash(key, held), hash(about, static_cast<std::uint64_t>(e.value))},
                                     Coder::kEncodes ? value == e.value : 0) != 0;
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

    // Tells what is to be known of the letters of `text`; false for a fact
    // no encoder writes.
    template <class Coder>
    bool tell_letters(Coder& c, std::uint32_t which, View text)
    {
        Use& u = uses_[which];
        if (!u.told)
            return true;
        for (const std::uint8_t b : text) {
            if (u.seen[b])
                continue;
            u.seen[b] = true;
            std::int64_t e = 0;
            if constexpr (Coder::kEncodes)
                e = std::clamp(nearest((*facts_)[which].error[b] - u.error[b], kPart / 16), -kMostTold, kMostTold);
            if (!model_.number(c, Model::kFactLetter, which, 1, 2, e) || e > kMostTold || e < -kMostTold)
                return false;
            u.error[b] += static_cast<std::int32_t>(e * (kPart / 16));
        }
        return true;
    }

    Model model_;
    Grid grid_;
    std::vector<FontWidths> widths_;
    std::vector<Use> uses_;
    std::map<std::array<std::uint64_t, 3>, std::uint32_t> known_uses_;  // by name, size and scale
    std::vector<Grid::Size> sizes_;
    const std::vector<UseFacts>* facts_ = nullptr;
    bool spaces_told_ = false;
    std::vector<Kern> kerns_;
    std::vector<Learned> learned_ = std::vector<Learned>(8192);
    std::vector<Edge> edges_;
    std::uint64_t documents_ = 0;
    std::uint64_t guesses_ = 0, misses_ = 0;
    std::uint64_t joined_ = 0;  // of the last strings, whether the next was joined to them
    std::uint32_t clock_ = 0;
    // Of the line before.
    std::int64_t column_ = 0, row_ = 0, fall_ = 0;
    std::int64_t pen_ = 0;  // where it ended
    std::uint64_t tail_ = 0, tail_use_ = 0;  // its last letter and font
    std::uint64_t ending_ = 0;
    // Of the line being coded, by string: whether a space stands before it,
    // and what stands before that.
    struct Before {
        std::int64_t natural = 0, wide = 0, narrow = 0;
    };
    std::vector<char> spaced_;
    std::vector<Before> before_;
};

template <class Coder>
bool Follower::line(Coder& c, std::vector<Item>& items, std::size_t from, std::size_t& to, const Pen& pen, bool page)
{
    using namespace pdf_spacing;
    constexpr bool kEncodes = Coder::kEncodes;
    Item& head = items[from];
    ++clock_;
    std::int64_t column = pen.column(grid_), row = pen.row;
    if (head.how == Item::kTaken) {
        Step& s = head.step;
        s.kind = Step::kStart;
        // A block starts anew: there, the pen is where the line before ended.
        const std::uint64_t start = page ? 2 : from == 0 ? 1 : 0;
        const std::int64_t last_row = page ? 0 : row_, last_pen = start != 0 ? pen_ : column;
        std::int64_t fall = kEncodes ? s.row - last_row : 0;
        if (!model_.number(c, Model::kRow, hash(static_cast<std::uint64_t>(fall_), ending_, start), hash(ending_, 2, start), hash(head.use, tail_use_, start), fall,
                           Model::kNone, Model::kNone, hash(head.use, ending_, start)))
            return false;
        s.row = fall + last_row;
        fall_ = fall;
        const std::uint64_t first = head.text.empty() ? 0 : head.text.front(), rows = static_cast<std::uint64_t>(fall);
        const std::int64_t em = uses_[head.use].em / kPart, reach = 2 * em;
        const bool level = fall < em && fall > -em;
        bool beside = false;
        if (!page && level) {
            beside = kEncodes && s.across - last_pen < reach && last_pen - s.across < reach;
            beside = model_.bit(c, Model::kBeside, {hash(rows, head.use), hash(rows, start), hash(tail_use_, head.use), hash(tail_, first, head.use),
                                                    hash(ending_, start), hash(rows == 0 ? 1 : 0, start)}, beside ? 1 : 0) != 0;
        }
        if (beside) {
            std::int64_t gap = s.across - last_pen;
            if (!model_.number(c, Model::kBesideBy, hash(rows, head.use, tail_use_), hash(tail_, first, head.use), hash(rows == 0 ? 1 : 0, tail_, tail_use_), gap,
                               Model::kNone, Model::kNone, hash(head.use, tail_use_)))
                return false;
            s.across = last_pen + gap;
        } else {
            if (!model_.number(c, Model::kColumn, hash(static_cast<std::uint64_t>(column_), start, rows), hash(rows, ending_),
                               hash(static_cast<std::uint64_t>(column_), ending_), s.across, column_, Model::kNone, hash(head.use, rows)))
                return false;
        }
        if (s.across > kMostDots || s.across < -kMostDots || s.row > kMostDots || s.row < -kMostDots)
            return false;
        column = s.across;
        row = s.row;
    }
    column_ = column;
    const std::int64_t base = row;
    const auto widen = [&](const Item& it, std::int64_t& length) {
        const Use& u = uses_[it.use];
        for (const std::uint8_t b : it.text)
            length += u.dots[b] * kPart + u.error[b];
    };
    // Which of the two fonts beside a space it is of: the one with more of them.
    const auto space_use = [&](const Item& a, const Item& b) -> Use& { return uses_[uses_[b.use].spaces_seen > uses_[a.use].spaces_seen ? b.use : a.use]; };
    constexpr std::int64_t kLongest = std::int64_t{1} << 40;
    constexpr std::uint64_t kFromHere = 2;
    // How likely a line that starts here ends where others did: most likely where the latest from here did.
    const auto worth = [&](const Edge& e) { return (std::uint64_t{e.lines} * 40 + e.last) * (e.from == column ? kFromHere : 1); };
    const Edge* edge = nullptr;
    for (const Edge& e : edges_)
        if (e.at > column * kPart && (edge == nullptr || worth(e) > worth(*edge)))
            edge = &e;

    // First what the line is made of: its strings, and which of them stand
    // apart by a space.
    std::int64_t natural = 0, wide = 0, narrow = 0;
    std::uint64_t space_count = 0;
    bool measured = head.known;
    if (!tell_letters(c, head.use, head.text))
        return false;
    widen(head, natural);
    spaced_.assign(1, 0);
    before_.assign(1, Before{});
    std::size_t end = from + 1;
    std::uint64_t before = 0;
    for (; end < items.size() && items[end].how != Item::kGiven; ++end) {
        Item& it = items[end];
        before_.push_back({natural, wide, narrow});
        const Item& last = items[end - 1];
        const std::uint8_t a = last.text.empty() ? 0 : last.text.back(), b = it.text.empty() ? 0 : it.text.front();
        const std::uint64_t pair = static_cast<std::uint64_t>(a) << 8 | b, fonts = hash(last.use, it.use), key = hash(fonts, pair, documents_);
        const Kern& k = kerns_[static_cast<std::size_t>(key) % kerns_.size()];
        if (it.how == Item::kTaken) {
            // How much the line would be stretched if it ended here, and with one more string.
            std::uint64_t here = 63, there = 63;
            const Use& su = space_use(last, it);
            const std::int64_t unit = std::max<std::int64_t>(su.spaces.plain / 8, 1);
            if (edge != nullptr && measured) {
                const std::int64_t left = edge->at - column * kPart - natural;
                std::int64_t with = left - su.spaces.plain;
                widen(it, with);
                with = 2 * (left - su.spaces.plain) - with;
                here = static_cast<std::uint64_t>(std::clamp<std::int64_t>(left / (unit * static_cast<std::int64_t>(space_count + 1)), -8, 40) + 8);
                there = static_cast<std::uint64_t>(std::clamp<std::int64_t>(with / (unit * static_cast<std::int64_t>(space_count + 1)), -16, 24) + 16);
            }
            const std::uint64_t many = std::min<std::uint64_t>(space_count, 12), moves = (items[end].move != items[end - 1].event + 1 ? 1U : 0U);
            const bool starts = model_.bit(c, Model::kStarts, {hash(there, here), hash(there, moves), hash(fonts, a, b), hash(fonts, a, there),
                                                               hash(many, here / 2, there / 2), hash(fonts, many, ending_)}, it.step.kind == Step::kStart ? 1 : 0) != 0;
            if (starts) {
                it.step.kind = Step::kStart;
                break;
            }
            const bool off = row != base;
            const bool shifts = model_.bit(c, Model::kShifts, {hash(fonts, off ? 1 : 0), hash(fonts, pair), hash(off ? 1 : 0, before), off ? 1U : 0U,
                                                               hash(fonts, a, off ? 1 : 0), hash(fonts, b, off ? 1 : 0)}, it.step.kind == Step::kShift ? 1 : 0) != 0;
            it.step.kind = shifts ? Step::kShift : Step::kOn;
            if (shifts) {
                std::int64_t fall = kEncodes ? it.step.row - row : 0;
                if (!model_.number(c, Model::kShift, hash(fonts, off ? 1 : 0), hash(static_cast<std::uint64_t>(row - base), 1), 2, fall,
                                   off ? base - row : Model::kNone) || fall > kMostDots || fall < -kMostDots)
                    return false;
                row += fall;
            }
            it.step.row = row;
            const bool wide_apart = kEncodes && it.step.across * kPart * 6 >= su.em;
            const std::uint64_t left_text = hash_of(last.text), right_text = hash_of(it.text);
            const std::uint64_t length = std::min<std::size_t>(last.text.size(), 4);
            const bool space = model_.bit(c, Model::kIsSpace,
                                          {hash(fonts, pair), hash(left_text, b), hash(a, right_text), hash(left_text, right_text), hash(fonts, a, before),
                                           hash(fonts, b, length, k.key == key ? 1 : 0)},
                                          wide_apart ? 1 : 0) != 0;
            spaced_.push_back(space ? 1 : 0);
            before = before << 2 | (space ? 1U : 2U) | (shifts ? 3U : 0U);
            before &= 0xFF;
            if (space) {
                const int factor = su.spaces.factor(last.text, last.text.size());
                natural += su.spaces.natural(factor);
                wide += stretch_share(factor);
                narrow += shrink_share(factor);
                ++space_count;
            } else if (k.key == key) {
                natural += k.width;
            }
        } else {
            spaced_.push_back(0);
        }
        if (!tell_letters(c, it.use, it.text))
            return false;
        widen(it, natural);
        measured = measured && it.known && natural < kLongest && natural > -kLongest;
        natural = std::clamp(natural, -kLongest, kLongest);
    }
    to = end;

    // Then the numbers.
    LinePosition line;
    std::int64_t place = column * kPart;  // of the dots drawn so far
    std::int64_t small = 0, line_space = Model::kNone, line_other = Model::kNone;
    std::uint64_t hits = 0, run = 0, run_before = 0;
    bool lost = false;  // `lost`: where the pen is does not follow from the dots
    std::int64_t last_stretch = Model::kNone;  // of the line, before it strayed
    // What comes next follows from nothing that came before.
    const auto stray = [&] {
        if (line.stretch_known() && hits >= 2)
            last_stretch = line.stretch();
        line = LinePosition{};
        hits = 0;
    };
    const auto draw = [&](const Item& it) {
        const Use& u = uses_[it.use];
        std::int64_t error = 0;
        for (const std::uint8_t b : it.text) {
            place += u.dots[b] * kPart;
            error += u.error[b];
        }
        place = std::clamp(place, -kLongest, kLongest);
        line.add(error);
        if (!it.known) {
            stray();
            lost = true;
        }
    };
    draw(head);
    const auto finish = [&](Step& s) {
        // Whether the numbers written are those of the dots exactly.
        if (model_.bit(c, Model::kExact, {1, 2, s.kind, hash(s.kind, head.known ? 1 : 0), 3, 4}, kEncodes ? s.more_x == 0 && s.more_y == 0 : 0)) {
            s.more_x = s.more_y = 0;
            return true;
        }
        return model_.number(c, Model::kMore, s.kind, 1, 2, s.more_x) && model_.number(c, Model::kMore, hash(s.kind, 3), 4, hash(static_cast<std::uint64_t>(s.more_x), 5), s.more_y) &&
               s.more_x < kFar && s.more_x > -kFar && s.more_y < kFar && s.more_y > -kFar;
    };
    if (head.how == Item::kTaken && !finish(head.step))
        return false;
    for (std::size_t n = from + 1; n < end; ++n) {
        Item& it = items[n];
        const Item& last = items[n - 1];
        if (it.how != Item::kTaken) {
            draw(it);
            continue;
        }
        const std::uint8_t a = last.text.empty() ? 0 : last.text.back(), b = it.text.empty() ? 0 : it.text.front();
        const std::uint64_t pair = static_cast<std::uint64_t>(a) << 8 | b, fonts = hash(last.use, it.use), key = hash(fonts, pair, documents_);
        const std::int64_t value = kEncodes ? it.step.across : 0;
        std::int64_t v = 0;
        bool known = false;
        if (spaced_[n - from] != 0) {
            Use& su = space_use(last, it);
            const auto is = [&](std::size_t question, const Model::Contexts& contexts, std::int64_t guess, std::int64_t expected = 0) {
                if (guess * kPart * 6 < su.em || !model_.bit(c, question, contexts, kEncodes ? value == guess : 0, expected))
                    return false;
                v = guess;
                known = true;
                return true;
            };
            const int factor = su.spaces.factor(last.text, last.text.size());
            const auto kind = static_cast<std::uint64_t>(factor);
            const std::int64_t width = su.spaces.natural(factor);
            const bool first_space = !line.stretch_known();
            const std::uint64_t beside = hash(fonts, pair, 1), strays = state(beside);
            bool apart = false;
            const auto is_apart = [&] {
                v = value;
                apart = known = is_learned(c, first_space ? Model::kPairSpaceFirst : Model::kPairSpace, beside, first_space ? 1 : 0, v);
            };
            if (strays >= 2)
                is_apart();
            if (!known && first_space) {
                struct Tried {
                    std::int64_t low = 0, high = 0;
                    std::size_t guess = 0;
                };
                constexpr std::size_t kNatural = 6, kLast = 5;
                std::array<Tried, 10> tried{};
                std::size_t count = 0;
                const std::int64_t least = -std::int64_t{su.spaces.plain} * 32, most = std::int64_t{su.spaces.plain} * 128;
                const auto offer = [&](std::size_t guess, std::int64_t low, std::int64_t high) {
                    if (low + high >= 2 * least && low + high <= 2 * most)
                        tried[count++] = {low, high, guess};
                };
                std::uint64_t fullness = 31;
                const std::int64_t slack_natural = std::max<std::int64_t>(std::int64_t{su.spaces.plain} * 64 / 100, 64);
                const Before& sofar = before_[n - from];
                const std::int64_t to_come = place + line.middle() + natural - sofar.natural, wide_left = wide - sofar.wide, narrow_left = narrow - sofar.narrow;
                if (last_stretch != Model::kNone)
                    offer(kLast, last_stretch - 1024, last_stretch + 1024);
                if (measured && !lost) {
                    std::array<const Edge*, 4> best{};
                    for (const Edge& e : edges_) {
                        const Edge* in = &e;
                        for (const Edge*& have : best)
                            if (have == nullptr || worth(*in) > worth(*have))
                                if (std::swap(in, have); in == nullptr)
                                    break;
                    }
                    for (std::size_t k = 0; k < best.size() && best[k] != nullptr; ++k) {
                        const std::size_t had = count;
                        const std::int64_t left = best[k]->at - to_come, share = left >= 0 ? wide_left : narrow_left;
                        if (left > -(std::int64_t{1} << 36) && left < std::int64_t{1} << 36 && share > 0) {
                            const std::int64_t s = (left << kProductBits) / share, slack = (std::int64_t{400} << kProductBits) / share;
                            offer(k, s - slack, s + slack);
                        }
                        if (k == 0) {
                            const std::int64_t s = count > had ? (tried[had].low + tried[had].high) / 2 : most;
                            fullness = static_cast<std::uint64_t>(std::clamp<std::int64_t>(s / (std::int64_t{su.spaces.plain} * 8 + 1), -4, 16) + 4);
                            offer(kNatural, -slack_natural, slack_natural);
                        }
                    }
                }
                if (count < 2)
                    offer(kNatural, -slack_natural, slack_natural);
                const std::uint8_t tail = items[end - 1].text.empty() ? 0 : items[end - 1].text.back();
                const std::uint64_t ending = tail == '-' ? 1 : tail == '.' || tail == '?' || tail == '!' ? 2 : tail == ',' || tail == ':' || tail == ';' ? 3 : 0;
                const std::uint64_t many = std::min<std::uint64_t>(space_count, 8);
                std::array<std::int64_t, 10> gone{};
                std::size_t gone_count = 0;
                for (std::size_t k = 0; k < count && !known; ++k) {
                    const std::int64_t guess = rounded(line.middle_at(width, factor, (tried[k].low + tried[k].high) / 2));
                    if (std::find(gone.begin(), gone.begin() + static_cast<std::ptrdiff_t>(gone_count), guess) != gone.begin() + static_cast<std::ptrdiff_t>(gone_count))
                        continue;
                    gone[gone_count++] = guess;
                    const std::uint64_t which = tried[k].guess;
                    if (is(Model::kFirstSpace + which, {hash(which, gone_count, guesses_ & 15), hash(which, fullness, ending), hash(which, guesses_ & 255),
                                                        hash(which, su.name, gone_count), hash(which, many, fullness), hash(which, strays, beside)}, guess)) {
                        for (std::size_t o = k; o < count; ++o)
                            line.offer(tried[o].low, tried[o].high);
                        guesses_ = guesses_ << 4 | std::min<std::uint64_t>(which, 14);
                    }
                }
                for (const int side : {1, -1}) {  // or it is a dot beside the first guess
                    if (known || count == 0)
                        break;
                    const std::int64_t at = line.middle_at(width, factor, (tried[0].low + tried[0].high) / 2), near = rounded(at), off = at - near * kPart;
                    const std::uint64_t far = static_cast<std::uint64_t>((off < 0 ? -off : off) / 64), which = tried[0].guess;
                    if (is(side > 0 ? Model::kFirstIsNext : Model::kFirstIsOther,
                           {hash(which, far), which, far, hash(which, guesses_ & 15), hash(which, fullness, ending), 0}, off < 0 ? near - side : near + side)) {
                        for (std::size_t o = 0; o < count; ++o)
                            line.offer(tried[o].low, tried[o].high);
                        guesses_ = guesses_ << 4 | 14;
                    }
                }
                if (!known)
                    guesses_ = guesses_ << 4 | 15;
            } else if (!known) {
                const std::int64_t at = line.middle_after(width, factor), spread = line.spread_after(factor);
                const std::int64_t near = rounded(at), off = at - near * kPart, room = kHalf - (off < 0 ? -off : off);
                const std::uint64_t far = reach(room, spread), missed = misses_ & 15;
                const Model::Contexts contexts{hash(scale(room), scale(spread)), hash(far, kind), hash(hits, missed), hash(su.name, kind, missed),
                                               hash(far, missed, line.guessed() ? 1 : 0), hash(strays, beside)};
                if (!is(Model::kSpaceIs, contexts, near, likely(room, spread)) && !is(Model::kSpaceIsNext, contexts, off < 0 ? near - 1 : near + 1))
                    is(Model::kSpaceIsOther, contexts, off < 0 ? near + 1 : near - 1);
                misses_ = misses_ << 1 | (known ? 0 : 1);
                hits = known ? std::min<std::uint64_t>(hits + 1, 7) : 0;
            }
            if (!known && strays == 1)
                is_apart();
            if (!known) {
                const bool first = line_space == Model::kNone;
                v = value;
                if (!model_.number(c, Model::kSpace, hash(fonts, first ? 1 : 4), first ? hash(fonts, 2) : hash(pair, 5),
                                   first ? 3 : hash(std::min<std::uint64_t>(run, 7), std::min<std::uint64_t>(run_before, 7)), v, line_space, line_other))
                    return false;
                learn(beside, v);
            }
            if (v > kMostDots || v < -kMostDots)
                return false;
            if (apart || v * kPart > 8 * su.em) {
                stray();
            } else if (!first_space && !known) {
                stray();
            } else {
                if (first_space) {
                    const std::int64_t left = std::clamp(v * kPart - width - line.middle(), -kLongest, kLongest), one = left >= 0 ? stretch_share(factor) : shrink_share(factor);
                    line.set_stretch(((left - kHalf) << kProductBits) / one, ((left + kHalf) << kProductBits) / one);
                }
                line.add(width - v * kPart);
                line.add_space(factor);
                line.settle();
            }
            if (line_space == Model::kNone || v == line_space) {
                ++run;
            } else {
                run_before = run;
                run = 1;
                line_other = line_space;
            }
            line_space = v;
            ++su.spaces_seen;
        } else {
            Kern& k = kerns_[static_cast<std::size_t>(key) % kerns_.size()];
            const bool kerned = k.key == key;
            v = value;
            if (kerned) {
                const std::int64_t at = line.middle();
                const std::uint64_t drift = static_cast<std::uint64_t>(std::clamp<std::int64_t>(at / (kPart / 4), -16, 16) + 16);
                if (model_.bit(c, Model::kKernIs, {key, fonts, drift, hash(key, drift), hash(static_cast<std::uint64_t>(small), fonts), hash(it.step.kind, fonts)},
                               kEncodes ? value == k.dots : 0)) {
                    v = k.dots;
                    known = true;
                }
            }
            if (!known && !model_.number(c, Model::kKern, hash(pair, it.step.kind, kerned ? 1 : 0), hash(fonts, a, kerned ? 3 : 1), hash(fonts, b, 2), v))
                return false;
            if (v > kMostDots || v < -kMostDots)
                return false;
            if (!kerned) {
                std::int64_t more = 0;
                const Use& u = uses_[last.use];
                if (u.told && last.use == it.use) {
                    if constexpr (kEncodes) {
                        const auto& all = (*facts_)[last.use].kerns;
                        const auto f = std::lower_bound(all.begin(), all.end(), pair, [](const auto& x, std::uint64_t y) { return x.first < y; });
                        if (f != all.end() && f->first == pair)
                            more = std::clamp<std::int64_t>(nearest(f->second - v * kPart, kPart / 16), -kMostTold, kMostTold);
                    }
                    if (!model_.number(c, Model::kFactKern, fonts, 1, 2, more) || more < -kMostTold || more > kMostTold)
                        return false;
                }
                k = Kern{key, static_cast<std::int32_t>(v), v * kPart + more * (kPart / 16)};
            }
            small = v;
            if (kerned || uses_[last.use].told)
                line.add(k.width - v * kPart);
        }
        it.step.across = v;
        place += v * kPart;
        if (!finish(it.step))
            return false;
        draw(it);
    }
    row_ = row == base ? row : base;
    const Item& tail = items[end - 1];
    pen_ = nearest(place, kPart);
    tail_ = tail.text.empty() ? 0 : tail.text.back();
    tail_use_ = tail.use;
    const std::uint8_t t = tail.text.empty() ? 0 : tail.text.back();
    std::uint64_t full = 3;
    if (line.stretch_known() && measured && !lost) {
        const std::int64_t at = place + line.middle();
        if (edge != nullptr)
            full = at > edge->at + 2 * kPart ? 2 : at < edge->at - 2 * kPart ? 1 : 0;
        const auto same = std::find_if(edges_.begin(), edges_.end(), [&](const Edge& e) { return e.at - at <= kPart && at - e.at <= kPart; });
        if (same != edges_.end()) {
            ++same->lines;
            same->last = clock_;
            same->from = column;
            same->at += (at - same->at) / std::min<std::int64_t>(same->lines, 32);
        } else if (edges_.size() < 24) {
            edges_.push_back({at, 1, clock_, column});
        } else {
            *std::min_element(edges_.begin(), edges_.end(), [&](const Edge& x, const Edge& y) { return worth(x) < worth(y); }) = {at, 1, clock_, column};
        }
    }
    ending_ = full << 2 | (t == '.' || t == ':' ? 1 : t == '-' ? 2 : 0);
    return true;
}

// ---------------------------------------------------------------- a block

// The literals of the rest, one mark after another, and the lines of the
// text that stand for them.
class Literals {
public:
    Literals(View rest, std::uint8_t mark, View text) : rest_(rest), text_(text), mark_(mark) {}

    // Passes the literals before `to`; false when the text has no line for one.
    bool pass(std::size_t to)
    {
        for (; at_ < to; ++at_)
            if (rest_[at_] == mark_) {
                if (at_ + 1 < rest_.size() && rest_[at_ + 1] == mark_) {
                    ++at_;
                    continue;
                }
                Event e;
                if (!next(e))
                    return false;
            }
        return true;
    }
    // What stands before `to` was read by a Reader.
    void go_to(std::size_t to) { at_ = to; }
    // Gives `e` the next line of the text.
    bool next(Event& e)
    {
        const std::size_t end = line_end();
        if (end == text_.size())
            return false;
        e.text = line_;
        e.length = end - line_;
        line_ = end + 1;
        return true;
    }
    // The line after it, and that after the line of `e`.
    View peek() const { return text_.subspan(line_, line_end() - line_); }
    View after(const Event& e) const
    {
        Literals l = *this;
        l.line_ = e.text + e.length + 1;
        return l.peek();
    }

private:
    std::size_t line_end() const { return static_cast<std::size_t>(std::find(text_.begin() + static_cast<std::ptrdiff_t>(line_), text_.end(), '\n') - text_.begin()); }

    View rest_, text_;
    std::uint8_t mark_ = 0;
    std::size_t at_ = 0, line_ = 0;
};

inline View string_of(const Event& e, const Block& b, View text) { return e.own ? View(b.strings).subspan(e.text, e.length) : text.subspan(e.text, e.length); }

// The strings of a block, and how the pen comes to each.
template <class Coder>
bool gather(Coder& c, Follower& f, Block& b, View text, std::vector<Item>& items)
{
    items.clear();
    std::uint64_t name = 0;
    std::int64_t size = 0, xx = kMillion;
    std::size_t moves = 0, move = 0;
    for (std::size_t k = 0; k < b.events.size(); ++k) {
        Event& e = b.events[k];
        switch (e.kind) {
        case Event::kFont:
            name = e.font;
            size = e.a;
            break;
        case Event::kMatrix: xx = e.a; [[fallthrough]];
        case Event::kMove:
        case Event::kNextLine:
            ++moves;
            move = k;
            break;
        case Event::kText: {
            Item it;
            it.event = k;
            it.move = move;
            it.how = moves == 0 ? Item::kStay : moves == 1 && b.events[move].taken ? Item::kTaken : Item::kGiven;
            it.text = string_of(e, b, text);
            if (!f.use(c, name, size, xx, it.use))
                return false;
            std::int64_t units = 0;
            it.known = e.plain && Follower::width_of(f.uses()[it.use], it.text, units);
            if (moves != 0)
                b.events[move].text = items.size();
            items.push_back(it);
            moves = 0;
            break;
        }
        default: break;
        }
    }
    return true;
}

// Follows events [from, to) of a block with the pen. Writes the places told
// by the code into `out`, with what stands before each in `rest`, from `copied` on.
inline bool follow(Pen& p, const Block& b, const std::vector<Item>& items, const Follower& f, std::size_t from, std::size_t to, Bytes* out, View rest, std::size_t& copied,
                   std::uint8_t mark)
{
    for (std::size_t k = from; k < to; ++k) {
        const Event& e = b.events[k];
        if (e.kind == Event::kText)
            continue;
        if ((e.kind == Event::kMatrix || e.kind == Event::kMove) && e.taken) {
            if (e.text >= items.size())
                return false;
            if (out != nullptr) {
                out->insert(out->end(), rest.begin() + static_cast<std::ptrdiff_t>(copied), rest.begin() + static_cast<std::ptrdiff_t>(e.at));
                copied = e.at;
                if (e.joined)
                    out->insert(out->end(), kBefore.begin(), kBefore.end());
            }
            if (!follow_step(p, e, items[e.text].step, f.grid(), out))
                return false;
            if (out != nullptr && e.joined) {
                out->insert(out->end(), kAfter.begin(), kAfter.end());
                out->push_back(mark);
            }
            continue;
        }
        follow_given(p, e, f.grid());
    }
    return true;
}

// Codes a block; when decoding, writes it out as it goes.
template <class Coder>
bool code_block(Coder& c, Follower& f, const Block& b, std::vector<Item>& items, Bytes* out, View rest, std::size_t& copied,
                std::uint8_t mark)
{
    Pen pen;
    pen.place(0, 0, f.grid());
    std::size_t done = 0;
    const auto pass = [&](std::size_t to) {
        const bool good = follow(pen, b, items, f, done, to, out, rest, copied, mark);
        done = to;
        return good;
    };
    for (std::size_t from = 0; from < items.size();) {
        const Item& head = items[from];
        if (!pass(head.how == Item::kTaken ? head.move : head.event))
            return false;
        std::size_t to = from + 1;
        if (!f.line(c, items, from, to, pen, from == 0 && b.page))
            return false;
        for (; from < to; ++from) {
            if (!pass(items[from].event + 1))
                return false;
            std::int64_t units = 0;
            if (items[from].known && Follower::width_of(f.uses()[items[from].use], items[from].text, units))
                pen.advance = std::min(pen.advance + units, kFar);
        }
    }
    return pass(b.events.size());
}

struct Writer {
    static constexpr bool kEncodes = true;
    word_detail::BitEncoder& coder;
    int bit(int value, int p)
    {
        coder.encode(value, p);
        return value;
    }
};
struct Listener {
    static constexpr bool kEncodes = false;
    word_detail::BitDecoder& coder;
    int bit(int, int p) { return coder.decode(p); }
};
struct Nobody {  // codes nothing
    static constexpr bool kEncodes = true;
    int bit(int value, int) { return value; }
};

// ---------------------------------------------------------------- the encoder's part

// A document as the encoder reads it, block by block.
struct Document {
    View rest, text;
    std::uint8_t mark = 0;
    std::size_t begin = 0, end = 0;
    Literals literals;  // from its start on
    std::vector<FontWidths> widths;

    // Calls `each` with every block until it returns false; false when a
    // block cannot be read. `after`: the literals behind the last block.
    template <class Each>
    bool blocks(Each each, Literals* after = nullptr) const
    {
        Literals lines = literals;
        Reader reader(rest.first(end), mark);
        reader.start(begin);
        for (Block b; reader.next(end, b);) {
            if (!lines.pass(reader.begin()))
                return false;
            for (Event& e : b.events)
                if (e.kind == Event::kText && !e.own && !lines.next(e))
                    return false;
            lines.go_to(reader.place());
            if (!each(b, lines))
                return true;
        }
        if (after != nullptr)
            *after = lines;
        return !reader.failed();
    }
};

// Finds the grid of a document and the steps on it.
class Surveyor {
public:
    explicit Surveyor(const Document& d) : d_(d), nobody_follows_(0) {}

    // The grid; `unit` 0 where the document follows none.
    Grid find()
    {
        Grid g;
        collect();
        if (samples_.size() < kLeast)
            return g;
        const std::int64_t resolution = find_resolution();
        if (resolution == 0)
            return g;
        count_dots(resolution);
        // The size of a dot, worked out by the program that wrote the document
        // with numbers of 24 bits, may be off in its last bits, which only
        // places far from the origin show.
        std::size_t most = 0;
        for (Grid& tried : find_dots(resolution)) {
            find_scales(tried);
            find_origin(tried);
            if (const std::size_t n = count(tried, 8 * kTried).exact; n > most) {
                most = n;
                g = std::move(tried);
            }
        }
        if (g.unit != 0) {
            search(g, g.top, std::int64_t{1} << (kDotBits - 6), 8, 4 * kTried);
            search(g, g.left, std::int64_t{1} << (kDotBits - 6), 8, 4 * kTried);
        }
        return g;
    }

    struct Count {
        std::size_t exact = 0, taken = 0, moves = 0;
    };
    // Counts the moves the grid can tell, of the first `most`, and how many
    // of them are those of the dots exactly.
    Count count(const Grid& g, std::size_t most = SIZE_MAX)
    {
        Count n;
        start(g);
        const bool good = d_.blocks([&](Block& b, const Literals&) { return plan(b, n) && n.moves < most; });
        return good ? n : Count{};
    }

    // Before the first of the blocks that plan is to go through, one by one.
    void start(const Grid& g) { nobody_follows_.start_document(g, d_.widths, nullptr); }
    // Finds the step of every move of `b` the grid can tell, and marks these moves as taken.
    bool plan(Block& b, Count& n)
    {
        Nobody nobody;
        const Grid& g = nobody_follows_.grid();
        if (!gather(nobody, nobody_follows_, b, d_.text, items_))
            return false;
        Pen pen;
        pen.place(0, 0, g);
        std::size_t next = 0;
        bool sure = false;  // the pen is known since the last move
        for (const Item& it : items_) {
            const Use& u = nobody_follows_.uses()[it.use];
            std::size_t moves = 0;
            for (; next < it.event; ++next) {
                Event& e = b.events[next];
                const bool moving = e.kind == Event::kMatrix || e.kind == Event::kMove;
                moves += moving || e.kind == Event::kNextLine ? 1 : 0;
                n.moves += moving ? 1 : 0;
                if (moving && next == it.move && moves == 1 && find_step(pen, e, g, sure, u.em / kPart, e.step)) {
                    e.taken = true;
                    ++n.taken;
                    n.exact += e.step.more_x == 0 && e.step.more_y == 0 ? 1 : 0;
                    follow_step(pen, e, e.step, g, nullptr);
                } else {
                    follow_given(pen, e, g);
                }
                sure = sure || moving;
            }
            std::int64_t units = 0;
            if (it.known && Follower::width_of(u, it.text, units))
                pen.advance += units;
            else
                sure = false;
        }
        return true;
    }

    // How many lines end within a dot of each other, the most that do: only
    // with the letters' true widths do the lines of a text end where they should.
    std::size_t ends_together(const Grid& g)
    {
        std::vector<std::int64_t> ends;
        Count n;
        start(g);
        d_.blocks([&](Block& b, const Literals&) {
            if (!plan(b, n))
                return false;
            std::int64_t at = 0;
            bool known = false;
            for (std::size_t k = 0; k < items_.size(); ++k) {
                const Item& it = items_[k];
                const Event& move = b.events[it.move];
                if (it.how != Item::kStay) {
                    const bool starts = move.taken && move.step.kind == Step::kStart;
                    known = move.taken && (known || starts);
                    at = (starts ? 0 : at) + move.step.across;
                }
                known = known && it.known;
                for (const std::uint8_t c : it.text)
                    at += nobody_follows_.uses()[it.use].dots[c];
                const bool last = k + 1 == items_.size() || (items_[k + 1].how != Item::kStay && b.events[items_[k + 1].move].step.kind == Step::kStart);
                if (known && last)
                    ends.push_back(at);
            }
            return ends.size() < kMostSamples;
        });
        std::sort(ends.begin(), ends.end());
        std::size_t most = 0;
        for (std::size_t from = 0, to = 0; to < ends.size(); ++to) {
            while (ends[to] - ends[from] > 1)
                ++from;
            most = std::max(most, to + 1 - from);
        }
        return most;
    }

    // What the steps found by plan tell of the fonts.
    std::vector<UseFacts> find_facts(const Grid& g);

private:
    static constexpr std::size_t kLeast = 64, kMostSamples = std::size_t{1} << 17, kTried = 2000;

    // A move along a line after one string, drawn as it is.
    struct Sample {
        std::int64_t across = 0, half = 0;  // as written, in millionths, and half of its last digit
        std::int64_t width = 0;             // of the string before it, in 1,024ths of a thousandth of the size
        std::int64_t size = 0, xx = 0;
        std::int64_t to = 0;  // where it ends, in millionths of a point
        std::int64_t dots = 0;
    };
    struct Corner {
        std::int64_t x = 0, y = 0;  // of the first string of a block, in millionths of a point
    };

    // Half of the last of the six digits of a numeral, in millionths.
    static std::int64_t half_digit(std::int64_t v)
    {
        std::int64_t h = 5;
        for (v = v < 0 ? -v : v; v >= 10 * kMillion; v /= 10)
            h *= 10;
        return v < kMillion ? 1 : h;
    }

    void collect()
    {
        d_.blocks([&](const Block& b, const Literals&) {
            std::uint64_t name = 0;
            std::int64_t size = 0, xx = kMillion, x = 0, y = 0;
            std::size_t strings = 0;
            const Event* drawn = nullptr;
            const FontWidths* widths = nullptr;
            std::int64_t width = -1;
            bool first = true;
            for (const Event& e : b.events) {
                if (e.kind == Event::kFont) {
                    name = e.font;
                    size = e.a;
                    widths = nullptr;
                    for (const FontWidths& w : d_.widths)
                        if (w.name == name)
                            widths = &w;
                } else if (e.kind == Event::kText) {
                    if (first && corners_.size() < 65536)
                        corners_.push_back({x, y});
                    first = false;
                    drawn = &e;
                    width = ++strings == 1 && e.plain && widths != nullptr ? 0 : -1;
                    if (width == 0)
                        for (const std::uint8_t c : string_of(e, b, d_.text)) {
                            if (widths->width[c] == FontWidths::kNone) {
                                width = -1;
                                break;
                            }
                            width += widths->width[c];
                        }
                    sample_size_ = size;
                } else if (e.kind == Event::kMatrix) {
                    xx = e.a;
                    x = e.x;
                    y = e.y;
                    strings = 0;
                    drawn = nullptr;
                } else if (e.kind == Event::kMove) {
                    const std::int64_t wide = nearest(std::clamp(e.x, -10000 * kMillion, 10000 * kMillion) * (std::clamp(xx, -100 * kMillion, 100 * kMillion) / 100), kMillion / 100);
                    if (drawn != nullptr && e.y == 0 && width > 0 && width < std::int64_t{1} << 30 && xx > 0 && xx <= 100 * kMillion && sample_size_ > 0 &&
                        sample_size_ <= 100 * kMillion)
                        samples_.push_back({e.x, half_digit(e.x), width, sample_size_, xx, x + wide, 0});
                    x += wide;
                    y += e.y;
                    strings = 0;
                    drawn = nullptr;
                } else if (e.kind == Event::kNextLine || e.kind == Event::kOther) {
                    strings = 0;
                    drawn = nullptr;
                }
            }
            return samples_.size() < kMostSamples;
        });
    }

    // What a sample leaves beyond the string's width, in thousandths of a
    // millionth of a point.
    static std::int64_t beyond(const Sample& s)
    {
        const std::int64_t width = nearest(s.width * nearest(s.size, 1), 1024);
        return nearest((s.across * 1000 - width) / 10 * (s.xx / 100), kMillion / 1000);
    }

    // The dots per inch at which most samples leave whole dots; 0: none.
    std::int64_t find_resolution()
    {
        std::int64_t best = 0, best_score = 0;
        const std::size_t step = samples_.size() / 4000 + 1;
        for (const std::int64_t r : {240, 300, 360, 400, 600, 720, 1000, 1200, 1270, 1440, 1800, 2400, 2540, 3000, 3600, 4000, 4800, 5080, 7200, 8000}) {
            const std::int64_t dot = nearest(std::int64_t{72000000000}, r);
            std::int64_t hits = 0, chance = 0, n = 0;
            for (std::size_t k = 0; k < samples_.size(); k += step) {
                const Sample& s = samples_[k];
                const std::int64_t rest = beyond(s), off = rest - nearest(rest, dot) * dot;
                const std::int64_t open = std::min((s.across < 0 ? -s.across : s.across) / 100 + 600 + s.half * 1000, dot);
                hits += off <= open && -off <= open ? 1 : 0;
                chance += 2 * open * 1000 / dot;
                ++n;
            }
            const std::int64_t score = hits * 1000 - chance;
            if (hits * 100 >= n * 85 && score > best_score && score * 2 > n * 1000) {
                best = r;
                best_score = score;
            }
        }
        return best;
    }

    // The value that lies in the most of the intervals [first, second), the
    // nearest to `near` of those that do, and in how many it does.
    static std::pair<std::int64_t, std::size_t> most_in(const std::vector<std::pair<std::int64_t, std::int64_t>>& all, std::int64_t near)
    {
        std::vector<std::pair<std::int64_t, int>> ends;
        for (const auto& [from, to] : all)
            if (from < to) {
                ends.emplace_back(from, 1);
                ends.emplace_back(to, -1);
            }
        std::sort(ends.begin(), ends.end());
        std::int64_t in = 0, most = 0, best = near, best_away = std::numeric_limits<std::int64_t>::max();
        for (std::size_t k = 0; k < ends.size(); ++k) {
            in += ends[k].second;
            if (k + 1 >= ends.size() || ends[k + 1].first == ends[k].first || in < most || in == 0)
                continue;
            // The interval from here to the next end, a little inside.
            const std::int64_t from = ends[k].first, to = ends[k + 1].first - 1, inside = std::min<std::int64_t>((to - from) / 4, 16);
            const std::int64_t v = std::clamp(near, from + inside, to - inside), away = v < near ? near - v : v - near;
            if (in > most || away < best_away) {
                best = v;
                best_away = away;
            }
            most = in;
        }
        return {best, static_cast<std::size_t>(most)};
    }

    // The scale of the fonts of `size` that explains the most samples, and how
    // many of `tried`.
    std::int64_t scale_for(const Grid& g, std::int64_t size, std::size_t limit, std::size_t& explained, std::size_t& tried) const
    {
        std::vector<std::pair<std::int64_t, std::int64_t>> in;
        const std::int64_t usual = nearest(size * g.unit, 1000) * (std::int64_t{1} << kScaleBits) / kMillion;
        for (const Sample& s : samples_) {
            if (s.size != size || s.to > 400 * kMillion || in.size() >= limit)
                continue;
            const auto units = [&](std::int64_t v) { return v * g.unit / 100 * (s.xx / 100); };  // in 10^-8
            const std::int64_t scale = 100000000, low = units(s.across - s.half), high = units(s.across + s.half);
            const std::int64_t moved = g.across(s.dots), from = (low >= 0 ? (low + scale - 1) / scale : low / scale) - moved, to = high / scale - moved;
            if (to < from || from <= 0)
                continue;
            const auto scale_at = [&](std::int64_t n) { return nearest(((n << (kScaleBits + 10)) + s.width - 1) / s.width * (kMillion / 100), s.xx / 100); };
            in.emplace_back(scale_at(from), scale_at(to + 1));
        }
        tried = in.size();
        const auto [scale, most] = most_in(in, usual);
        explained = most;
        return most == 0 ? usual : scale;
    }

    // How many dots each sample goes beyond its string.
    void count_dots(std::int64_t resolution)
    {
        const std::int64_t dot = nearest(std::int64_t{72000000000}, resolution);
        for (Sample& s : samples_) {
            s.dots = nearest(beyond(s), dot);
            const auto k = std::find_if(sizes_.begin(), sizes_.end(), [&](const auto& x) { return x.first == s.size; });
            if (k != sizes_.end())
                ++k->second;
            else if (sizes_.size() < kMaxSizes)
                sizes_.emplace_back(s.size, 1);
        }
        std::stable_sort(sizes_.begin(), sizes_.end(), [](const auto& a, const auto& b) { return a.second > b.second; });
    }

    // Grids of the unit that explains the most, with every size of dots that may be meant.
    std::vector<Grid> find_dots(std::int64_t resolution) const
    {
        std::vector<Grid> best;
        std::size_t best_explained = 0;
        for (const std::int64_t unit : {40960, 2560}) {
            const std::int64_t exact = nearest((unit * 72) << kDotBits, resolution);
            const int low = static_cast<int>(std::bit_width(static_cast<std::uint64_t>(exact))) - 24;
            const std::int64_t last = low > 0 ? std::int64_t{1} << low : 1, single = nearest(exact, last) * last;
            std::vector<Grid> now;
            for (const std::int64_t d : {exact, single, single - last, single + last}) {
                Grid g;
                g.unit = unit;
                g.dot = d;
                now.push_back(std::move(g));
            }
            std::size_t explained = 0, tried = 0;
            scale_for(now[0], sizes_[0].first, 3000, explained, tried);
            if (explained > best_explained) {
                best = std::move(now);
                best_explained = explained;
            }
        }
        return best;
    }

    void find_scales(Grid& g) const
    {
        for (const auto& [size, n] : sizes_) {
            std::size_t explained = 0, tried = 0;
            g.sizes.push_back({size, scale_for(g, size, SIZE_MAX, explained, tried)});
        }
    }

    void find_origin(Grid& g)
    {
        // Where dot 0 is, up to whole dots, as the most corners have it.
        const auto origin = [&](const auto& value) {
            std::vector<std::pair<std::int64_t, std::int64_t>> in;
            for (const Corner& c : corners_) {
                const std::int64_t v = value(c), half = half_digit(v);
                const std::int64_t from = nearest((v - half) * g.unit, kMillion), to = nearest((v + half) * g.unit, kMillion) + 1;
                if (from <= 0)
                    continue;
                const std::int64_t whole = from * (std::int64_t{1} << kDotBits) / g.dot, start = from - g.across(whole);
                for (const std::int64_t more : {std::int64_t{0}, nearest(g.dot, std::int64_t{1} << kDotBits)})
                    in.emplace_back(start + more, start + more + (to - from));
            }
            return most_in(in, 0).first * (std::int64_t{1} << kDotBits);
        };
        std::int64_t highest = 0;
        for (const Corner& c : corners_)
            highest = std::max(highest, c.y);
        const std::int64_t rows = nearest(std::min(highest, 100000 * kMillion) * g.unit, kMillion) * (std::int64_t{1} << kDotBits) / g.dot + 1;
        g.left = origin([](const Corner& c) { return c.x; });
        g.top = origin([](const Corner& c) { return c.y; }) + rows * g.dot;
        for (const int step : {kDotBits, kDotBits - 3}) {
            search(g, g.top, std::int64_t{1} << step, 8, kTried);
            search(g, g.left, std::int64_t{1} << step, 8, kTried);
        }
    }

    // Moves `what`, a part of `g`, by up to `reach` steps to where the most of
    // the first `most` moves are exact.
    void search(const Grid& g, std::int64_t& what, std::int64_t step, std::int64_t reach, std::size_t most)
    {
        const std::int64_t middle = what;
        std::int64_t best = middle;
        std::size_t best_count = 0;
        for (std::int64_t k = 0; k <= 2 * reach; ++k) {
            what = middle + (k % 2 == 0 ? k / 2 : -(k + 1) / 2) * step;
            if (const std::size_t n = count(g, most).exact; n > best_count) {
                best_count = n;
                best = what;
            }
        }
        what = best;
    }

    // The step that writes the operands of `e` as they are.
    bool find_step(const Pen& pen, const Event& e, const Grid& g, bool sure, std::int64_t em, Step& s)
    {
        const View written = d_.rest.subspan(e.at, e.end - e.at);
        if (written.size() < 4 || written.size() > 32)
            return false;
        const auto writes = [&] {
            Pen p = pen;
            again_.clear();
            return follow_step(p, e, s, g, &again_) && again_.size() == written.size() && std::equal(again_.begin(), again_.end(), written.begin());
        };
        const std::int64_t xx = e.kind == Event::kMatrix ? e.a : pen.xx, yy = e.kind == Event::kMatrix ? e.b : pen.yy;
        if (xx <= 0 || yy <= 0 || xx > 100 * kMillion || yy > 100 * kMillion || e.x > 10000 * kMillion || e.x < -10000 * kMillion || e.y > 10000 * kMillion || e.y < -10000 * kMillion)
            return false;
        const std::int64_t x = e.kind == Event::kMatrix ? units_of(e.x, g.unit) : pen.x + nearest(units_of(e.x, g.unit) * xx, kMillion);
        const std::int64_t y = e.kind == Event::kMatrix ? units_of(e.y, g.unit) : pen.y + nearest(units_of(e.y, g.unit) * yy, kMillion);
        const auto dots = [&](std::int64_t units, std::int64_t from) { return nearest(units * (std::int64_t{1} << kDotBits) - from, g.dot); };
        const std::int64_t row = e.kind == Event::kMove && e.y == 0 ? pen.row : -dots(y, g.top);
        const std::int64_t on = dots(x - pen.x - pen.advance, 0), start = dots(x, g.left), fall = row - pen.row;
        s = Step{};
        s.row = row;
        const bool near = sure && fall < em * 3 / 2 && fall > -em * 3 / 2 && on < em * 2 && on > -em * 2, along = sure && fall == 0;
        const Step::Kind further = fall == 0 ? Step::kOn : Step::kShift;
        const auto attempt = [&](Step::Kind kind, std::int64_t across) {
            s.kind = kind;
            s.across = across;
            return writes();
        };
        if (((near || along) && attempt(further, on)) || attempt(Step::kStart, start))
            return true;
        if (!sure)
            return false;
        // A little beside the dots of the page, or of the text before it.
        struct Way {
            Step::Kind kind;
            std::int64_t across, away;
        };
        const Way page{Step::kStart, start, x - g.column(start)}, line{further, on, x - pen.x - pen.advance - g.across(on)};
        const bool by_line = along || (near && line.away * line.away < page.away * page.away);
        for (const Way& way : {by_line ? line : page, by_line || !near ? page : line}) {
            s.kind = way.kind;
            s.across = way.across;
            for (const std::int64_t more_y : {0, 1, -1, 2, -2}) {
                s.more_y = more_y;
                if (more_y != 0 && fall == 0)
                    break;
                for (const std::int64_t more_x : {std::int64_t{0}, std::int64_t{1}, std::int64_t{-1}, std::int64_t{2}, std::int64_t{-2}, way.away, way.away + 1,
                                                  way.away - 1, way.away + 2, way.away - 2}) {
                    s.more_x = more_x;
                    if (writes())
                        return true;
                }
            }
        }
        return false;
    }

    const Document& d_;
    Follower nobody_follows_;
    std::vector<Item> items_;
    std::vector<Sample> samples_;
    std::vector<Corner> corners_;
    std::vector<std::pair<std::int64_t, std::size_t>> sizes_;  // of the fonts, and how many samples each has
    std::int64_t sample_size_ = 0;
    Bytes again_;
};

// A mark that no name, number or operator holds.
inline bool good_mark(std::uint8_t mark)
{
    const bool letter = (mark >= 'a' && mark <= 'z') || (mark >= 'A' && mark <= 'Z');
    return !letter && !is_digit(mark) && !is_delimiter(mark) && mark != '-' && mark != '.' && mark != '*' && mark != '\'' && mark != '"' && mark != '\\';
}

// Finds what is to be told of the fonts of a document from its lines. The
// program knew every letter's width much more finely than a dot. It put each
// word, the first letter after a space, at the dot nearest to its place, so
// between two spaces the dots that the letters, the kerns and the space took
// differ from their true widths by less than one. The mean of that is
// nothing: whatever is left over on the average is taken out of the widths of
// the letters and kerns between the two spaces, each by its share, again and
// again until little is left. All integer arithmetic.
class FactFinder {
public:
    // `items` of one block after another, with their steps; `uses` as the
    // decoder comes to know them.
    void add(const std::vector<Item>& items, const std::vector<Use>& uses)
    {
        for (std::size_t from = 0; from < items.size();) {
            std::size_t to = from + 1;
            while (to < items.size() && (items[to].how == Item::kStay || (items[to].how == Item::kTaken && items[to].step.kind != Step::kStart)))
                ++to;
            add_line(std::span(items).subspan(from, to - from), uses);
            from = to;
        }
    }

    bool full() const { return letters_ >= kMostLetters; }

    std::vector<UseFacts> find(const std::vector<Use>& uses)
    {
        std::vector<UseFacts> facts(uses.size());
        // Whether spaces after punctuation differ is tried both ways: where
        // they do, the marks before them take no part in the solution.
        std::vector<UseFacts> without(uses.size());
        number_keys(uses);
        solve(false);
        const std::int64_t off_without = find_spaces(uses, without, false);
        std::vector<std::int64_t> widths = x_;
        solve(true);
        if (const std::int64_t off_with = find_spaces(uses, facts, true); off_without <= off_with) {
            facts = std::move(without);
            x_ = std::move(widths);
        }
        std::vector<std::size_t> words(uses.size());
        for (const Word& w : words_)
            ++words[w.use];
        for (std::size_t u = 0; u < uses.size(); ++u) {
            facts[u].letters = words[u] >= kTold;
            facts[u].error = uses[u].error;
        }
        for (std::size_t k = 0; k < keys_.size(); ++k) {
            const std::size_t u = static_cast<std::size_t>(keys_[k] >> 32);
            if (u >= uses.size())
                continue;
            const auto what = static_cast<std::uint32_t>(keys_[k]);
            const auto value = static_cast<std::int32_t>(nearest(x_[k], kFine));
            if (what < 256) {
                if (seen_[k] >= 4)
                    facts[u].error[what] = value;
            } else {
                facts[u].kerns.emplace_back(what - 65536, value);
            }
        }
        return facts;
    }

private:
    static constexpr std::size_t kMostLetters = 1 << 20, kTold = 100;
    static constexpr std::int64_t kFine = 1024;  // parts of a part, that the widths are kept in

    struct Word {
        std::uint32_t first = 0, count = 0;  // of its letters and kerns
        std::uint32_t use = 0;               // of the space after it
        std::int32_t factor = 1000;
        std::int64_t taken = 0;              // by its kerns and the space, in parts of parts of a dot
    };
    struct Line {
        std::uint32_t first = 0, count = 0;  // words
        std::uint32_t use = 0;
        std::int64_t space = 0;
    };

    void add_line(std::span<const Item> items, const std::vector<Use>& uses)
    {
        Line line;
        line.first = static_cast<std::uint32_t>(words_.size());
        Word w;
        w.first = static_cast<std::uint32_t>(tokens_.size());
        const auto letters = [&](const Item& it) {
            for (const std::uint8_t b : it.text)
                tokens_.push_back(std::uint64_t{it.use} << 32 | b);
            letters_ += it.text.size();
        };
        letters(items[0]);
        bool good = items[0].known;
        for (std::size_t k = 1; k < items.size(); ++k) {
            const Item& it = items[k];
            const Item& last = items[k - 1];
            if (it.how == Item::kTaken) {
                const Use& u = uses[last.use];
                if (it.step.across * kPart * 6 >= u.em) {
                    w.count = static_cast<std::uint32_t>(tokens_.size()) - w.first;
                    w.use = last.use;
                    w.factor = pdf_spacing::space_factor(last.text, last.text.size());
                    w.taken += it.step.across * kPart * kFine;
                    if (good && last.use == it.use && it.step.across * kPart < u.em * 2) {
                        words_.push_back(w);
                    }
                    w = Word{};
                    w.first = static_cast<std::uint32_t>(tokens_.size());
                    good = true;
                } else {
                    good = good && last.use == it.use && it.step.kind == Step::kOn && !last.text.empty() && !it.text.empty();
                    if (good) {
                        const std::uint32_t pair = static_cast<std::uint32_t>(last.text.back()) << 8 | it.text.front();
                        tokens_.push_back(std::uint64_t{it.use} << 32 | (65536 + pair));
                        w.taken += it.step.across * kPart * kFine;
                        kerned_.emplace_back(tokens_.back(), it.step.across * kPart * kFine);
                    }
                }
            }
            letters(it);
            good = good && it.known;
        }
        line.count = static_cast<std::uint32_t>(words_.size()) - line.first;
        if (line.count != 0) {
            line.use = words_[line.first].use;
            lines_.push_back(line);
        }
    }

    std::int64_t length_of(const Word& w) const
    {
        std::int64_t sum = -w.taken;
        for (std::uint32_t k = w.first; k < w.first + w.count; ++k)
            sum += x_[ids_[k]];
        return sum;
    }

    void number_keys(const std::vector<Use>& uses)
    {
        keys_ = tokens_;
        std::sort(keys_.begin(), keys_.end());
        keys_.erase(std::unique(keys_.begin(), keys_.end()), keys_.end());
        ids_.resize(tokens_.size());
        const auto id_of = [&](std::uint64_t key) { return static_cast<std::uint32_t>(std::lower_bound(keys_.begin(), keys_.end(), key) - keys_.begin()); };
        for (std::size_t k = 0; k < tokens_.size(); ++k)
            ids_[k] = id_of(tokens_[k]);
        x_.assign(keys_.size(), 0);
        seen_.assign(keys_.size(), 0);
        for (std::size_t k = 0; k < keys_.size(); ++k)
            if (static_cast<std::uint32_t>(keys_[k]) < 256)
                x_[k] = std::int64_t{uses[static_cast<std::size_t>(keys_[k] >> 32)].error[static_cast<std::uint32_t>(keys_[k])]} * kFine;
        std::vector<std::int64_t> count(keys_.size());
        for (const auto& [key, width] : kerned_) {
            const std::uint32_t k = id_of(key);
            x_[k] += (width - x_[k]) / ++count[k];
        }
        for (const Word& w : words_)
            for (std::uint32_t k = w.first; k < w.first + w.count; ++k)
                ++seen_[ids_[k]];
        first_ = x_;
    }

    void solve(bool factors)
    {
        factors_ = factors;
        x_ = first_;
        std::vector<std::int64_t> more(keys_.size());
        for (int round = 0; round < 100; ++round) {
            // Two places rounded to dots are off by one dot at most; what is
            // further off is no plain space.
            const std::int64_t most = (round < 30 ? 4 * kPart : round < 50 ? 2 * kPart : kPart * 5 / 4) * kFine;
            std::fill(more.begin(), more.end(), 0);
            for (Line& l : lines_) {
                fit(l, true);
                if (l.count < 3 || l.space == 0)
                    continue;
                for (std::uint32_t n = l.first; n < l.first + l.count; ++n) {
                    const Word& w = words_[n];
                    if (!plain(w, l))
                        continue;
                    const std::int64_t off = length_of(w) + l.space;
                    if (off > most || off < -most)
                        continue;
                    const std::int64_t part = off / w.count;
                    for (std::uint32_t k = w.first; k < w.first + w.count; ++k)
                        more[ids_[k]] += part;
                }
            }
            for (std::size_t k = 0; k < x_.size(); ++k)
                if (seen_[k] != 0)
                    x_[k] -= (more[k] + (x_[k] - first_[k])) / (seen_[k] + 1);
        }
    }

    // Whether the space after a word is as wide as most of the line.
    bool plain(const Word& w, const Line& l) const { return w.use == l.use && w.count != 0 && (!factors_ || w.factor == 1000); }

    // The width of the plain spaces of a line, as all of them leave it. With
    // `shared`, a word of many letters counts less, as when its rest is shared
    // out among them: only so do the two steps lead to one end.
    void fit(Line& l, bool shared) const
    {
        std::int64_t sum = 0, all = 0;
        for (std::uint32_t k = l.first; k < l.first + l.count; ++k)
            if (const Word& w = words_[k]; plain(w, l)) {
                const std::int64_t weight = shared ? 5040 / std::min<std::int64_t>(w.count, 5040) : 1;
                sum -= length_of(w) * weight;
                all += weight;
            }
        l.space = all != 0 ? sum / all : 0;
    }

    // Finds the spaces of the fonts, after solve(); how far all those after
    // punctuation are off.
    std::int64_t find_spaces(const std::vector<Use>& uses, std::vector<UseFacts>& facts, bool factors)
    {
        std::int64_t all_off = 0;
        struct Seen {
            std::int64_t plain = 0, space = 0;
            int factor = 0;
        };
        for (std::size_t u = 0; u < uses.size(); ++u) {
            std::vector<std::int64_t> spaces;
            std::vector<Seen> seen;
            for (Line& l : lines_) {
                if (l.use != u || l.count < 2)
                    continue;
                fit(l, false);
                if (l.space == 0)
                    continue;
                spaces.push_back(l.space / kFine);
                for (std::uint32_t k = l.first; k < l.first + l.count; ++k)
                    if (words_[k].use == u && words_[k].factor != 1000)
                        seen.push_back({l.space / kFine, -length_of(words_[k]) / kFine, words_[k].factor});
            }
            if (spaces.size() < 4)
                continue;
            std::sort(spaces.begin(), spaces.end());
            const std::int64_t window = std::max<std::int64_t>(kPart / 4, uses[u].em / 2000);
            std::size_t first = 0, best = 0, best_first = 0;
            for (std::size_t k = 0; k < spaces.size(); ++k) {
                while (spaces[k] - spaces[first] > window)
                    ++first;
                if (k + 1 - first > best) {
                    best = k + 1 - first;
                    best_first = first;
                }
            }
            const std::int64_t plain = spaces[best_first + best / 2];
            std::int64_t off = 0, after = 0;
            std::vector<std::int64_t> added;
            const auto capped = [](std::int64_t v) { return std::min(v < 0 ? -v : v, 8 * kPart); };
            for (const Seen& s : seen) {
                const std::int64_t stretch = s.plain - plain, share = stretch >= 0 ? pdf_spacing::stretch_share(s.factor) : pdf_spacing::shrink_share(s.factor);
                const std::int64_t more = s.space - plain - ((stretch * share) >> pdf_spacing::kStretchBits);
                if (!factors)
                    off += capped(s.space - s.plain);
                else if (s.factor >= 2000)
                    added.push_back(more);
                else
                    off += capped(more);
            }
            if (!added.empty()) {
                std::nth_element(added.begin(), added.begin() + static_cast<std::ptrdiff_t>(added.size() / 2), added.end());
                after = added[added.size() / 2];
                for (const std::int64_t a : added)
                    off += capped(a - after);
            }
            all_off += off;
            facts[u].spaces = true;
            facts[u].factors = factors;
            facts[u].plain = static_cast<std::int32_t>(std::clamp<std::int64_t>(plain, 0, 1 << 28));
            facts[u].after = static_cast<std::int32_t>(std::clamp<std::int64_t>(after, -(1 << 28), 1 << 28));
        }
        return all_off;
    }

    std::vector<Line> lines_;
    std::vector<Word> words_;
    std::vector<std::uint64_t> tokens_, keys_;  // the font in use, and a letter or 65,536 and a pair of them
    std::vector<std::uint32_t> ids_;
    std::vector<std::int64_t> x_, first_, seen_;  // by key: the error of a letter, the width of a kern
    std::vector<std::pair<std::uint64_t, std::int64_t>> kerned_;
    std::size_t letters_ = 0;
    bool factors_ = false;
};

inline std::vector<UseFacts> Surveyor::find_facts(const Grid& g)
{
    FactFinder finder;
    Count n;
    start(g);
    d_.blocks([&](Block& b, const Literals&) {
        if (!plan(b, n) || finder.full())
            return false;
        for (Item& it : items_) {
            it.how = it.how == Item::kGiven && b.events[it.move].taken ? Item::kTaken : it.how;
            it.step = b.events[it.move].step;
        }
        finder.add(items_, nobody_follows_.uses());
        return true;
    });
    return finder.find(nobody_follows_.uses());
}

// The size of dots of a document and where they lie, from the head of the code.
inline bool read_grid(View head, std::size_t& at, Grid& g)
{
    std::uint64_t unit = 0, dot = 0, left = 0, top = 0;
    if (!read_varint(head, at, unit) || !read_varint(head, at, dot) || !read_varint(head, at, left) || !read_varint(head, at, top) || unit == 0 || unit > 1U << 16 ||
        dot < 1U << 16 || dot > std::uint64_t{1} << 40 ||
        left > std::uint64_t{1} << 57 || top > std::uint64_t{1} << 57)
        return false;
    const auto number = [](std::uint64_t v) { return static_cast<std::int64_t>(v >> 1) * ((v & 1) != 0 ? -1 : 1); };
    g.unit = static_cast<std::int64_t>(unit);
    g.dot = static_cast<std::int64_t>(dot);
    g.left = number(left);
    g.top = number(top);
    return true;
}

}  // namespace pdf_moves_detail

// Puts the places told by `code` back into `rest`, whose marks stand for the
// lines of `text`, and writes the `size` bytes that makes to `out`; false
// when they do not fit each other.
inline bool put_back_pdf_moves(std::span<const std::uint8_t> code, std::span<const std::uint8_t> rest, std::uint8_t mark, std::span<const std::uint8_t> text, std::size_t size,
                               std::vector<std::uint8_t>& out)
{
    using namespace pdf_moves_detail;
    out.clear();
    std::size_t at = 0;
    std::uint64_t head_size = 0;
    if (!good_mark(mark) || !read_varint(code, at, head_size) || head_size > code.size() - at)
        return false;
    const View head = code.subspan(at, static_cast<std::size_t>(head_size));
    word_detail::BitDecoder coder(code.subspan(at + static_cast<std::size_t>(head_size)));
    Listener listener{coder};
    const std::string_view all = pdf_spacing::reading::as_text(rest);
    Follower follower(static_cast<std::size_t>(std::count(text.begin(), text.end(), '\n')));
    Literals literals(rest, mark, text);
    std::size_t copied = 0;
    std::vector<Item> items;
    Block b, full;
    at = 0;
    for (std::size_t begin = all.find("%PDF-"); begin != std::string_view::npos;) {
        const std::size_t next = all.find("%PDF-", begin + 1), end = std::min(next, rest.size());
        if (at >= head.size() || head[at] > kReachedDots)
            return false;
        const std::uint8_t kind = head[at++];
        if (kind == kNotFollowed) {
            begin = next;
            continue;
        }
        Grid g;
        g.reached = kind == kReachedDots;
        if (!read_grid(head, at, g) || !literals.pass(begin))
            return false;
        follower.start_document(g, pdf_spacing::read_fonts(rest.subspan(begin, end - begin)), nullptr);
        Reader reader(rest.first(end), mark);
        reader.start(begin);
        while (reader.next(end, b)) {
            if (!literals.pass(reader.begin()))
                return false;
            literals.go_to(reader.place());
            // The strings that are joined to others come back.
            full.events.clear();
            full.strings.swap(b.strings);
            full.page = b.page;
            std::uint64_t font = 0;
            for (Event& e : b.events) {
                if (e.kind == Event::kFont)
                    font = e.font;
                if (e.kind == Event::kText && !e.own) {
                    if (!literals.next(e))
                        return false;
                    for (std::size_t run = 0; follower.joins(listener, text.subspan(e.text, e.length), literals.peek(), font, run, 0) != 0; ++run) {
                        Event first = e, move;
                        first.plain = true;
                        full.events.push_back(first);
                        move.kind = Event::kMove;
                        move.taken = move.joined = true;
                        move.at = e.at + 1;
                        full.events.push_back(move);
                        if (full.events.size() >= kMaxEvents || !literals.next(e))
                            return false;
                    }
                }
                full.events.push_back(e);
            }
            if (!gather(listener, follower, full, text, items) || !code_block(listener, follower, full, items, &out, rest, copied, mark) || out.size() > size)
                return false;
        }
        if (reader.failed())
            return false;
        begin = next;
    }
    if (at != head.size() || rest.size() - copied != size - out.size())
        return false;
    out.insert(out.end(), rest.begin() + static_cast<std::ptrdiff_t>(copied), rest.end());
    return true;
}

// The rest of an input (pdf_text_coding.hpp) without the places that its
// text moves to, and the code of these.
struct PdfMoves {
    std::vector<std::uint8_t> rest, code;
    std::size_t taken = 0;                     // places; 0: nothing is taken out
    std::vector<std::uint64_t> member_starts;  // moved into the rest
};

// Takes the places out of `rest`, whose marks stand for the lines of `text`.
// `member_starts`: where files joined into it start, in order.
inline PdfMoves take_pdf_moves(std::span<const std::uint8_t> rest, std::uint8_t mark, std::span<const std::uint8_t> text, const std::vector<std::uint64_t>& member_starts)
{
    using namespace pdf_moves_detail;
    PdfMoves out;
    if (!good_mark(mark))
        return out;
    const std::string_view all = pdf_spacing::reading::as_text(rest);
    Follower follower(static_cast<std::size_t>(std::count(text.begin(), text.end(), '\n')));
    std::vector<std::uint8_t> head, bits;
    word_detail::BitEncoder coder(bits);
    Writer writer{coder};
    Literals literals(rest, mark, text);
    std::size_t copied = 0;
    const auto copy = [&](std::size_t to) {
        while (out.member_starts.size() < member_starts.size() && member_starts[out.member_starts.size()] <= to)
            out.member_starts.push_back(out.rest.size() + static_cast<std::size_t>(std::max<std::uint64_t>(member_starts[out.member_starts.size()], copied)) - copied);
        out.rest.insert(out.rest.end(), rest.begin() + static_cast<std::ptrdiff_t>(copied), rest.begin() + static_cast<std::ptrdiff_t>(to));
    };
    std::vector<Item> items;
    for (std::size_t begin = all.find("%PDF-"); begin != std::string_view::npos;) {
        const std::size_t next = all.find("%PDF-", begin + 1);
        Document d{rest, text, mark, begin, std::min(next, rest.size()), literals, {}};
        if (!d.literals.pass(begin))
            return PdfMoves{};
        d.widths = pdf_spacing::read_fonts(rest.subspan(d.begin, d.end - d.begin));
        literals = d.literals;
        begin = next;
        Surveyor surveyor(d);
        Grid g = surveyor.find();
        if (g.unit != 0) {
            Grid other = g;
            other.reached = true;
            if (surveyor.ends_together(other) > surveyor.ends_together(g))
                g = std::move(other);
        }
        const Surveyor::Count count = g.unit != 0 ? surveyor.count(g) : Surveyor::Count{};
        if (count.taken < kLeastTaken || count.exact * 10 < count.taken * 8) {
            head.push_back(kNotFollowed);
            continue;
        }
        head.push_back(g.reached ? kReachedDots : kNearestDots);
        write_varint(head, static_cast<std::uint64_t>(g.unit));
        write_varint(head, static_cast<std::uint64_t>(g.dot));
        for (const std::int64_t v : {g.left, g.top})
            write_varint(head, static_cast<std::uint64_t>(v < 0 ? -v * 2 + 1 : v * 2));
        const std::vector<UseFacts> facts = surveyor.find_facts(g);
        follower.start_document(g, d.widths, &facts);
        surveyor.start(g);
        Surveyor::Count now;
        bool good = true;
        const auto code_it = [&](Block& b, const Literals& after) {
            if (!surveyor.plan(b, now))
                return false;
            // The strings that the usual operators join to the one before.
            std::size_t last = SIZE_MAX;
            for (std::size_t k = 0; k < b.events.size(); ++k) {
                Event& e = b.events[k];
                if (e.kind != Event::kText)
                    continue;
                if (last != SIZE_MAX && k == last + 2 && !e.own && b.events[k - 1].taken && b.events[k - 1].kind == Event::kMove) {
                    Event& m = b.events[k - 1];
                    const std::size_t from = b.events[last].at + 1;
                    m.joined = e.joined = all.substr(from, m.at - from) == kBefore && all.substr(m.end, e.at - m.end) == kAfter;
                }
                last = e.own ? SIZE_MAX : k;
            }
            std::uint64_t font = 0;
            std::size_t run = 0;
            for (std::size_t k = 0; k < b.events.size(); ++k) {
                const Event& e = b.events[k];
                if (e.kind == Event::kFont)
                    font = e.font;
                if (e.kind != Event::kText || e.own)
                    continue;
                const bool joined = k + 2 < b.events.size() && b.events[k + 2].joined && b.events[k + 2].kind == Event::kText;
                run = e.joined ? run + 1 : 0;
                follower.joins(writer, text.subspan(e.text, e.length), after.after(e), font, run, joined ? 1 : 0);
            }
            if (!gather(writer, follower, b, text, items))
                return false;
            for (Item& it : items)
                if (it.how == Item::kTaken)
                    it.step = b.events[it.move].step;
            std::size_t none = 0;
            if (!code_block(writer, follower, b, items, nullptr, rest, none, mark))
                return false;
            for (const Event& e : b.events) {
                if ((e.kind != Event::kMove && e.kind != Event::kMatrix) || !e.taken)
                    continue;
                copy(e.joined ? e.at - kBefore.size() : e.at);
                copied = e.joined ? e.end + kAfter.size() + 1 : e.end;
            }
            return true;
        };
        good = d.blocks([&](Block& b, const Literals& after) { return good = code_it(b, after); }, &literals) && good;
        if (!good)
            return PdfMoves{};
        out.taken += count.taken;
    }
    if (out.taken == 0)
        return PdfMoves{};
    copy(rest.size());
    coder.finish();
    write_varint(out.code, head.size());
    out.code.insert(out.code.end(), head.begin(), head.end());
    out.code.insert(out.code.end(), bits.begin(), bits.end());
    // The numerals of a page, packed as they are, take about a tenth of their
    // size. A code that takes more than that gains nothing.
    if (out.code.size() * 10 > rest.size() - out.rest.size())
        return PdfMoves{};
    // An input may hold what the rules above do not foresee.
    std::vector<std::uint8_t> again;
    if (!put_back_pdf_moves(out.code, out.rest, mark, text, rest.size(), again) || !std::equal(again.begin(), again.end(), rest.begin(), rest.end()))
        return PdfMoves{};
    return out;
}

}  // namespace flz::detail
