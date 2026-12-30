// Where the letters of a PDF document stand. A typesetting program knows the
// width of every letter to a small part of a point, but the numbers it writes
// between the strings of a drawing operator are whole thousandths of the font
// size. So it follows two positions, its own and the one a reader of the
// document arrives at, and wherever the two would round apart it ends the
// string and writes the difference: the word spaces of a justified line, the
// kerns between pairs of letters, and now and then a move of 1 that makes up
// for the rounding of the letters before it. All of these follow from few
// facts: the letters' widths, which the document holds for its readers; how
// far each is from the letter's own width; the kerns; and one number for the
// line, how much its spaces are stretched, which follows in turn from where
// the line ends.
//
// This file holds what can be computed from the document alone, by the
// encoder and the decoder alike: the widths of its fonts (read_fonts), the
// place on the page where a string starts (PlaceTracker), the spaces of a
// font (SpaceWidths) and the difference of the two positions along a line
// (LinePosition). pdf_text_coding.hpp codes the numbers with it.
//
// Lengths along a line are in parts of a thousandth of the font size, 1,024
// each (kUnit); the stretch of a line, which many spaces multiply, in 65,536
// each; places on the page in thousandths of a point. All integer arithmetic.
#pragma once

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <span>
#include <string_view>
#include <vector>

namespace flz::detail::pdf_spacing {

inline constexpr std::int64_t kUnit = 1024;
inline constexpr std::int64_t kHalf = kUnit / 2;
inline constexpr int kStretchBits = 16;  // of a line's stretch and of a space's share of it
inline constexpr int kProductBits = 2 * kStretchBits - 10;  // a stretch times a share, to a length
inline constexpr std::size_t kMaxFonts = 512;  // of a document; further ones have no widths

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

// The nearest whole thousandth to a length.
constexpr std::int64_t rounded(std::int64_t length) { return (length + kHalf) >> 10; }

// The widths of a font's letters, as the document gives them.
struct FontWidths {
    static constexpr std::int32_t kNone = -1;
    std::uint64_t name = 0;  // hashed as PlaceTracker hashes it
    std::array<std::int32_t, 256> width{};
};

namespace reading {

// A text of the document at a moving place, within its bounds.
struct Cursor {
    std::span<const std::uint8_t> d;
    std::size_t at = 0;

    void skip_white()
    {
        while (at < d.size() && is_white(d[at]))
            ++at;
    }
    bool next_is(std::string_view s) const
    {
        return s.size() <= d.size() - std::min(at, d.size()) && std::equal(s.begin(), s.end(), d.begin() + static_cast<std::ptrdiff_t>(at));
    }
    bool take(std::string_view s)
    {
        if (!next_is(s))
            return false;
        at += s.size();
        return true;
    }
    // A whole number of at most nine digits.
    bool number(std::uint32_t& n)
    {
        skip_white();
        const std::size_t first = at;
        n = 0;
        while (at < d.size() && is_digit(d[at]) && at - first < 9)
            n = n * 10 + static_cast<std::uint32_t>(d[at++] - '0');
        return at != first && (at >= d.size() || !is_digit(d[at]));
    }
    // `12 0 R`: the number of the object referred to.
    bool reference(std::uint32_t& object)
    {
        std::uint32_t generation = 0;
        if (!number(object) || !number(generation))
            return false;
        skip_white();
        return take("R");
    }
    // A width: a number that may have a point, in parts of kUnit; no minus
    // sign, no more than five digits before the point.
    bool width(std::int32_t& w)
    {
        skip_white();
        const std::size_t first = at;
        std::int64_t v = 0, scale = 1;
        while (at < d.size() && is_digit(d[at]) && at - first < 5)
            v = v * 10 + (d[at++] - '0');
        if (at < d.size() && d[at] == '.') {
            ++at;
            while (at < d.size() && is_digit(d[at])) {
                if (scale < 100000) {
                    v = v * 10 + (d[at] - '0');
                    scale *= 10;
                }
                ++at;
            }
        }
        if (at == first || (at < d.size() && !is_delimiter(d[at])))
            return false;
        w = static_cast<std::int32_t>((v * kUnit + scale / 2) / scale);
        return true;
    }
};

inline std::string_view as_text(std::span<const std::uint8_t> d) { return {reinterpret_cast<const char*>(d.data()), d.size()}; }

struct Wanted {
    std::uint32_t object = 0;
    std::size_t at = 0;  // where the object's contents start; 0: not found
};

// Finds the objects of `wanted` (sorted by number, each once) in the document
// `d`: those that start `12 0 obj`, and those inside streams of objects,
// which start with the numbers of theirs and where each begins. Of an object
// written twice the later one counts, as for a reader of the document.
inline void find_objects(std::span<const std::uint8_t> d, std::vector<Wanted>& wanted)
{
    if (wanted.empty())
        return;
    const std::string_view text = as_text(d);
    const auto found = [&](std::uint32_t object, std::size_t at) {
        const auto w = std::lower_bound(wanted.begin(), wanted.end(), object, [](const Wanted& a, std::uint32_t b) { return a.object < b; });
        if (w != wanted.end() && w->object == object && at < d.size())
            w->at = at;
    };
    for (std::size_t p = text.find(" obj"); p != std::string_view::npos; p = text.find(" obj", p + 4)) {
        std::size_t k = p;
        while (k > 0 && is_digit(d[k - 1]) && p - k < 5)
            --k;
        if (k == p || k < 2 || !is_white(d[k - 1]))
            continue;
        const std::size_t end = --k;
        while (k > 0 && is_digit(d[k - 1]) && end - k < 9)
            --k;
        std::uint32_t object = 0;
        Cursor c{d, k};
        if (k != end && c.number(object))
            found(object, p + 4);
    }
    for (std::size_t p = text.find("/ObjStm"); p != std::string_view::npos; p = text.find("/ObjStm", p + 7)) {
        // The dictionary around it, up to its stream.
        const std::size_t from = p < 512 ? 0 : p - 512;
        const std::size_t open = text.substr(from, p - from).rfind("<<");
        const std::size_t stream = text.substr(p, 1024).find("stream");
        if (open == std::string_view::npos || stream == std::string_view::npos)
            continue;
        const std::string_view dictionary = text.substr(from + open, p + stream - (from + open));
        const auto entry = [&](std::string_view key, std::uint32_t& n) {
            const std::size_t k = dictionary.find(key);
            Cursor c{d, from + open + (k == std::string_view::npos ? 0 : k + key.size())};
            return k != std::string_view::npos && c.at < d.size() && is_white(d[c.at]) && c.number(n);
        };
        std::uint32_t count = 0, first = 0;
        if (!entry("/N", count) || !entry("/First", first))
            continue;
        Cursor c{d, p + stream + 6};
        if (c.at < d.size() && d[c.at] == '\r')
            ++c.at;
        if (c.at < d.size() && d[c.at] == '\n')
            ++c.at;
        const std::size_t start = c.at;
        for (std::uint32_t k = 0; k < count; ++k) {
            std::uint32_t object = 0, offset = 0;
            if (!c.number(object) || !c.number(offset))
                break;
            found(object, start + first + offset);
        }
    }
}

// Sorts `wanted` by number and leaves each once.
inline void settle(std::vector<Wanted>& wanted)
{
    std::sort(wanted.begin(), wanted.end(), [](const Wanted& a, const Wanted& b) { return a.object < b.object; });
    wanted.erase(std::unique(wanted.begin(), wanted.end(), [](const Wanted& a, const Wanted& b) { return a.object == b.object; }), wanted.end());
}

inline std::size_t place_of(const std::vector<Wanted>& wanted, std::uint32_t object)
{
    const auto w = std::lower_bound(wanted.begin(), wanted.end(), object, [](const Wanted& a, std::uint32_t b) { return a.object < b; });
    return w != wanted.end() && w->object == object ? w->at : 0;
}

}  // namespace reading

// The fonts that the pages of the document `d` name in their resources, with
// the widths of their letters; those without widths are left out. A name
// that stands for several fonts gets the first.
inline std::vector<FontWidths> read_fonts(std::span<const std::uint8_t> d)
{
    using namespace reading;
    std::vector<FontWidths> fonts;
    const std::string_view text = as_text(d);
    if (text.find("/Widths") == std::string_view::npos)
        return fonts;
    struct Named {
        std::uint64_t name = 0;
        std::uint32_t object = 0;
    };
    std::vector<Named> named;
    std::size_t read = 0;  // names, a repeated one again
    constexpr std::size_t kMaxRead = 65536;
    // The fonts of the dictionary at `c`: << /F8 12 0 R /F11 15 0 R >>.
    const auto names_at = [&](Cursor c) {
        c.skip_white();
        if (!c.take("<<"))
            return;
        while (named.size() < kMaxFonts && read < kMaxRead) {
            c.skip_white();
            if (!c.take("/"))
                return;
            ++read;
            Named n;
            n.name = 1;
            const std::size_t first = c.at;
            while (c.at < d.size() && !is_delimiter(d[c.at]) && c.at - first < 128)
                n.name = hash(n.name, d[c.at++]);
            if (!c.reference(n.object))
                return;
            if (std::none_of(named.begin(), named.end(), [&](const Named& o) { return o.name == n.name; }))
                named.push_back(n);
        }
    };
    std::vector<Wanted> dictionaries;
    for (std::size_t p = text.find("/Font"); p != std::string_view::npos; p = text.find("/Font", p + 5)) {
        Cursor c{d, p + 5};
        std::uint32_t object = 0;
        c.skip_white();
        if (c.next_is("<<"))
            names_at(c);
        else if (c.at > p + 5 && c.reference(object) && dictionaries.size() < 65536)
            dictionaries.push_back({object, 0});
    }
    if (!dictionaries.empty()) {
        settle(dictionaries);
        find_objects(d, dictionaries);
        for (const Wanted& w : dictionaries)
            if (w.at != 0)
                names_at(Cursor{d, w.at});
    }
    std::vector<Wanted> objects;
    for (const Named& n : named)
        objects.push_back({n.object, 0});
    settle(objects);
    find_objects(d, objects);
    // Each font's widths stand in its dictionary or in an object of their own.
    struct Open {
        std::uint64_t name = 0;
        std::uint32_t first = 0, object = 0;
        std::size_t at = 0;
    };
    std::vector<Open> open;
    std::vector<Wanted> arrays;
    for (const Named& n : named) {
        const std::size_t at = place_of(objects, n.object);
        if (at == 0)
            continue;
        const std::string_view all = text.substr(at, 4096);
        const std::string_view dictionary = all.substr(0, all.find("endobj"));
        const std::size_t widths = dictionary.find("/Widths"), first = dictionary.find("/FirstChar");
        if (widths == std::string_view::npos || first == std::string_view::npos)
            continue;
        Open o;
        o.name = n.name;
        Cursor c{d, at + first + 10};
        if (!c.number(o.first) || o.first > 255)
            continue;
        c.at = at + widths + 7;
        c.skip_white();
        if (c.next_is("[")) {
            o.at = c.at;
        } else if (c.reference(o.object)) {
            arrays.push_back({o.object, 0});
        } else {
            continue;
        }
        open.push_back(o);
    }
    settle(arrays);
    find_objects(d, arrays);
    for (const Open& o : open) {
        Cursor c{d, o.at != 0 ? o.at : place_of(arrays, o.object)};
        if (c.at == 0)
            continue;
        c.skip_white();
        if (!c.take("["))
            continue;
        FontWidths f;
        f.name = o.name;
        f.width.fill(FontWidths::kNone);
        for (std::size_t k = o.first; k < 256 && c.width(f.width[k]); ++k) {
        }
        fonts.push_back(f);
    }
    return fonts;
}

// Where the bytes of a page's contents fed so far leave the pen: the font in
// use and its size, and the start of the line of text.
class PlaceTracker {
public:
    std::uint64_t font() const { return font_; }
    std::int64_t size() const { return size_; }  // in ten-thousandths of a point
    std::int64_t x() const { return x_; }
    std::int64_t y() const { return y_; }
    std::uint32_t block() const { return block_; }  // counts the text blocks (BT): places of two of them do not compare

    void feed(std::uint8_t c)
    {
        if (in_name_) {
            if (is_delimiter(c)) {
                in_name_ = false;
                last_name_ = name_;
            } else {
                name_ = hash(name_, c);
            }
        } else if (is_digit(c)) {
            if (!in_number_)
                start_number(1);
            if (digits_ < kDigits) {
                number_ = number_ * 10 + (c - '0');
                ++digits_;
                fraction_ += point_ ? 1 : 0;
            } else if (!point_) {
                digits_ = kDigits + 1;  // too large: no place on a page
            }
        } else if (c == '.' && !point_) {
            if (!in_number_)
                start_number(1);
            point_ = true;
        } else if (c == '-') {
            start_number(-1);
        } else if (in_number_) {
            end_number();
        }
        if (c == '/') {
            in_name_ = true;
            name_ = 1;
        }
        if (before_ == 'T' && is_white(before2_)) {
            if (c == 'f') {
                font_ = last_name_;
                size_ = std::clamp<std::int64_t>(last_, 0, kMost);
            } else if (c == 'd' || c == 'D') {
                x_ = std::clamp(x_ + last2_ / 10, -kMost, kMost);
                y_ = std::clamp(y_ + last_ / 10, -kMost, kMost);
            } else if (c == 'm') {
                x_ = std::clamp(last2_ / 10, -kMost, kMost);
                y_ = std::clamp(last_ / 10, -kMost, kMost);
            } else if (c == '*') {
                ++block_;
            }
        } else if (c == 'T' && before_ == 'B' && is_delimiter(before2_)) {
            x_ = y_ = 0;
            ++block_;
        }
        before2_ = before_;
        before_ = c;
    }

private:
    static constexpr int kDigits = 12;
    static constexpr std::int64_t kMost = 1000000000;

    void start_number(int sign)
    {
        in_number_ = true;
        point_ = false;
        sign_ = sign;
        number_ = 0;
        digits_ = fraction_ = 0;
    }
    // Ends a number: in ten-thousandths, the last one and the one before.
    void end_number()
    {
        in_number_ = point_ = false;
        std::int64_t v = digits_ > kDigits ? 0 : number_;
        for (; fraction_ > 4; --fraction_)
            v /= 10;
        for (; fraction_ < 4; ++fraction_)
            v = v > kMost * 1000 ? 0 : v * 10;
        last2_ = last_;
        last_ = sign_ * v;
    }

    bool in_name_ = false, in_number_ = false, point_ = false;
    int sign_ = 1, digits_ = 0, fraction_ = 0;
    std::uint32_t block_ = 0;
    std::int64_t number_ = 0, last_ = 0, last2_ = 0;
    std::uint64_t name_ = 0, last_name_ = 0, font_ = 0;
    std::int64_t size_ = 0, x_ = 0, y_ = 0;
    std::uint8_t before_ = ' ', before2_ = ' ';
};

// How much wider than others typesetters make the space after the
// punctuation that ends at text[p - 1], in thousandths: a space there takes
// that much more of a line's stretch and that much less of its shrinking.
inline int space_factor(std::span<const std::uint8_t> text, std::size_t p)
{
    while (p > 0 && (text[p - 1] == ')' || text[p - 1] == '\'' || text[p - 1] == ']' || text[p - 1] == '"'))
        --p;
    if (p == 0)
        return 1000;
    const std::uint8_t c = text[p - 1];
    // An initial, not the end of a sentence.
    if (p >= 2 && text[p - 2] >= 'A' && text[p - 2] <= 'Z' && (c == '.' || c == '?' || c == '!' || c == ':'))
        return 1000;
    switch (c) {
    case '.':
    case '?':
    case '!': return 3000;
    case ':': return 2000;
    case ';': return 1500;
    case ',': return 1250;
    default: return 1000;
    }
}

// Whether the space at text[p] stands before a dot of a dotted line, as from
// a title to its page number: these have a width of their own.
inline bool before_dot(std::span<const std::uint8_t> text, std::size_t p)
{
    return p + 1 < text.size() && text[p + 1] == '.' && (p + 2 >= text.size() || text[p + 2] == ' ');
}

// The spaces of a font: in a line that is not stretched, and what the end of
// a sentence adds.
struct SpaceWidths {
    std::int32_t plain = kUnit * 1000 / 3, after = kUnit * 1000 / 9;
    bool factors = true;  // spaces after punctuation differ

    int factor(std::span<const std::uint8_t> text, std::size_t p) const { return factors ? space_factor(text, p) : 1000; }
    std::int64_t natural(int factor) const { return plain + (factor >= 2000 ? after : 0); }
};

// The shares a space of `factor` takes of the stretch of its line, and of
// its shrinking.
constexpr std::int64_t stretch_share(int factor) { return (std::int64_t{factor} << kStretchBits) / 1000; }
constexpr std::int64_t shrink_share(int factor) { return (std::int64_t{1000} << kStretchBits) / factor; }

// The difference between the two positions along a line: a known part, and
// the stretch of the line times the shares that the spaces so far take of it.
// Every number read, and every place without one, says that the difference
// left is no more than half a thousandth, which bounds the stretch. Guesses
// of the stretch (that the line ends where others did) are each believed
// until these bounds exclude it, in the order offered.
class LinePosition {
public:
    static constexpr std::int64_t kMost = std::int64_t{4000} << kStretchBits;  // of a stretch
    static constexpr std::size_t kGuesses = 10;

    bool stretch_known() const { return known_; }
    std::int64_t low() const { return low_; }
    std::int64_t high() const { return high_; }
    std::int64_t stretch() const { return (low_ + high_) / 2; }
    bool guessed() const { return guess_ < guesses_; }

    // A guess of the stretch, between `low` and `high`.
    void offer(std::int64_t low, std::int64_t high)
    {
        if (guesses_ < kGuesses)
            offered_[guesses_++] = {low, high};
    }
    // The stretch as the first space of the line bounds it.
    void set_stretch(std::int64_t low, std::int64_t high)
    {
        known_ = true;
        sure_ = {std::clamp(low, -kMost, kMost), std::clamp(high, -kMost, kMost)};
        choose();
    }
    void add(std::int64_t length) { fixed_ += length; }
    void add_space(int factor)
    {
        wide_ += stretch_share(factor);
        narrow_ += shrink_share(factor);
    }
    // The difference in the middle of its bounds, and how far it may be from
    // there.
    std::int64_t middle() const { return known_ ? fixed_ + ((share() * stretch()) >> kProductBits) : fixed_; }
    std::int64_t spread() const { return (known_ ? (share() * (high_ - low_)) >> (kProductBits + 1) : 0) + blur_; }
    // The same once a space of `factor` whose natural width is `length`
    // follows.
    std::int64_t middle_after(std::int64_t length, int factor) const
    {
        return fixed_ + length + (((share() + one(factor, stretch())) * stretch()) >> kProductBits);
    }
    std::int64_t spread_after(int factor) const
    {
        return (((share() + one(factor, stretch())) * (high_ - low_)) >> (kProductBits + 1)) + blur_;
    }
    // And were the stretch `stretch`.
    std::int64_t middle_at(std::int64_t length, int factor, std::int64_t stretch) const
    {
        return fixed_ + length + ((((stretch >= 0 ? wide_ : narrow_) + one(factor, stretch)) * stretch) >> kProductBits);
    }
    // The difference is at most half a thousandth here.
    void settle()
    {
        if (fixed_ > kFar || fixed_ < -kFar)
            restart();
        const std::int64_t s = known_ ? share() : 0;
        if (s == 0) {
            fixed_ = std::clamp(fixed_, -kHalf, kHalf);
            return;
        }
        const auto at = [&](std::int64_t stretch) { return fixed_ + ((s * stretch) >> kProductBits); };
        if (at(sure_.low) >= -kHalf - kSlack && at(sure_.high) <= kHalf + kSlack)
            return;
        // No further than any line is stretched, whatever a damaged file says.
        const auto bound = [&](std::int64_t length) { return std::clamp(((length - fixed_) << kProductBits) / s, -kMost, kMost); };
        const std::int64_t from = std::max(sure_.low, bound(-kHalf - kSlack)), to = std::min(sure_.high, bound(kHalf + kSlack));
        // Bounds that exclude each other, as errors that add up make them:
        // the truth lies between them.
        sure_ = {std::min(from, to), std::max(from, to)};
        choose();
    }
    // A number that does not follow from the line: what comes after it
    // starts anew, within half a thousandth.
    void restart()
    {
        fixed_ = 0;
        wide_ = narrow_ = 0;
        blur_ = kHalf / 2;
    }

private:
    static constexpr std::int64_t kFar = std::int64_t{1} << 36;
    static constexpr std::int64_t kSlack = 20;  // for what small errors add up to

    struct Bounds {
        std::int64_t low = 0, high = 0;
    };

    std::int64_t share() const { return low_ + high_ >= 0 ? wide_ : narrow_; }
    static std::int64_t one(int factor, std::int64_t stretch) { return stretch >= 0 ? stretch_share(factor) : shrink_share(factor); }

    // Goes by the first guess that the bounds allow.
    void choose()
    {
        for (; guess_ < guesses_; ++guess_) {
            low_ = std::max(sure_.low, offered_[guess_].low);
            high_ = std::min(sure_.high, offered_[guess_].high);
            if (low_ <= high_)
                return;
        }
        low_ = sure_.low;
        high_ = sure_.high;
    }

    bool known_ = false;
    std::int64_t fixed_ = 0, wide_ = 0, narrow_ = 0, blur_ = 0;
    Bounds sure_;                        // by the numbers alone
    std::int64_t low_ = 0, high_ = 0;    // with the guess
    std::array<Bounds, kGuesses> offered_{};
    std::size_t guesses_ = 0, guess_ = 0;  // offered; the first not excluded
};

}  // namespace flz::detail::pdf_spacing
