// A reversible transform of program source text, applied before compression
// and undone after decompression.
//
// In C, C++ and the languages written like them, the white space at the start
// of a line (its indent) mostly follows from the brackets around the line.
// The transform replaces each line's indent by its rank among four
// predictions made from the lines before it and from the rest of the line
// itself, which the decoder reads before it writes the indent in front:
//   * kFromLine: the indent of the line that opened the innermost open
//     bracket (no indent outside brackets), changed as it was the last time
//     for the same kind of line;
//   * kFromColumn: the column just after the innermost open "(" or "[",
//     changed as it was the last time for the same kind of line;
//   * kPrevious: the indent of the last line that is not blank;
//   * kNone: no indent.
// The kind of a line: inside a block comment (and whether it starts with
// "*"), inside a raw string, a preprocessor line, or else how the line starts
// (a closing bracket, "case" or "default", an access label, a comment, "{",
// an operator, anything else), whether the code before it ended a statement,
// and the innermost open bracket with the word that started its line. Per
// kind, the prediction that has been right most often so far has rank 0 and
// the others ranks 1 to 3 in the order above (the first in that order wins a
// tie). A line of rank 0 is written without its indent, a line of rank r as
// the byte r followed by the line without its indent, and any other line as
// the byte 07 (kRawIndent) followed by the line as it is. A line of white
// space only is written after byte 07, an empty line as it is.
//
// Encoder and decoder walk each whole line with the same lenient lexer: "//"
// comments, block comments, string and character literals, raw strings, and
// preprocessor lines with their continuations (which open no brackets). Only
// text without the bytes 01 to 07 is transformed, so the decoder tells a rank
// or byte 07 from the first byte of a line.
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <span>
#include <string>
#include <string_view>
#include <vector>

namespace flz::detail {

inline constexpr std::uint8_t kRawIndent = 0x07;
inline constexpr std::size_t kSourceDepth = 256;  // open brackets kept; deeper ones push out the outermost

// Whether the transform takes `in`: no byte 01 to 07.
inline bool source_transformable(std::span<const std::uint8_t> in)
{
    for (int b = 1; b <= kRawIndent; ++b)
        if (std::memchr(in.data(), b, in.size()) != nullptr)
            return false;
    return true;
}

namespace source_detail {

enum Prediction : std::uint8_t { kFromLine, kFromColumn, kPrevious, kNone, kPredictions };

// How a line starts.
enum Start : std::uint8_t {
    kCloseBrace,
    kCloseParenthesis,
    kCloseBracket,
    kCase,
    kAccess,
    kComment,
    kOpenBrace,
    kOperator,
    kOtherStart,
    kStarts
};

// The word that starts the line of an open bracket.
enum Opener : std::uint8_t { kNamespace, kClass, kStruct, kUnion, kEnum, kSwitch, kExtern, kTemplate, kOtherOpener, kOpeners };

// Kinds of line: 0 and 1 inside a block comment (without and with "*"
// first), 2 inside a raw string, 3 preprocessor; from kOutside, outside
// brackets by start and statement end; from kInside, by the innermost
// bracket ("{", "(", "["), its opener, start and statement end.
inline constexpr std::size_t kOutside = 4;
inline constexpr std::size_t kInside = kOutside + 2 * kStarts;
inline constexpr std::size_t kKinds = kInside + 3 * kOpeners * kStarts * 2;

// Bytes the lexer looks at (kSyntax), white space it skips (kSpace), and the
// rest (kPlain).
enum ByteClass : std::uint8_t { kPlain, kSpace, kSyntax };
inline constexpr std::array<std::uint8_t, 256> kByteClass = [] {
    std::array<std::uint8_t, 256> c{};
    for (const char b : std::string_view(" \t\r"))
        c[static_cast<unsigned char>(b)] = kSpace;
    for (const char b : std::string_view("/\"'{}()[]"))
        c[static_cast<unsigned char>(b)] = kSyntax;
    return c;
}();

inline bool letter(char c) { return (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || c == '_'; }
inline bool alphanumeric(char c) { return (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9'); }
inline bool white(char c) { return c == ' ' || c == '\t' || c == '\r' || c == '\n' || c == '\v' || c == '\f'; }

// The word that `s` starts with (a letter or "_", then letters, digits and
// "_"), empty when it starts with something else.
inline std::string_view first_word(std::string_view s)
{
    if (s.empty() || !letter(s[0]))
        return {};
    std::size_t n = 1;
    while (n < s.size() && (letter(s[n]) || (s[n] >= '0' && s[n] <= '9')))
        ++n;
    return s.substr(0, n);
}

inline Start start_of(std::string_view content)
{
    const char c = content[0];
    if (c == '}')
        return kCloseBrace;
    if (c == ')')
        return kCloseParenthesis;
    if (c == ']')
        return kCloseBracket;
    const std::string_view word = first_word(content);
    if (word == "case" || word == "default")
        return kCase;
    if (word == "public" || word == "private" || word == "protected") {
        std::size_t k = word.size();
        while (k < content.size() && white(content[k]))
            ++k;
        if (k < content.size() && content[k] == ':')
            return kAccess;
    }
    if (content.size() >= 2 && c == '/' && (content[1] == '/' || content[1] == '*'))
        return kComment;
    if (c == '{')
        return kOpenBrace;
    if (std::string_view("<>&|+-*/?:.,=").find(c) != std::string_view::npos)
        return kOperator;
    return kOtherStart;
}

inline Opener opener_of(std::string_view content)
{
    static constexpr std::array<std::string_view, kOtherOpener> kWords{"namespace", "class", "struct", "union",
                                                                       "enum",      "switch", "extern", "template"};
    const std::string_view word = first_word(content);
    for (std::size_t k = 0; k < kWords.size(); ++k)
        if (word == kWords[k])
            return static_cast<Opener>(k);
    return kOtherOpener;
}

// An indent: `head`, then `spaces` spaces, then `extra` copies of `fill`.
struct Indent {
    std::string_view head;
    std::size_t spaces = 0;
    std::size_t extra = 0;
    char fill = ' ';
    bool valid = false;

    std::size_t size() const { return head.size() + spaces + extra; }
    char at(std::size_t i) const { return i < head.size() ? head[i] : i < head.size() + spaces ? ' ' : fill; }
    // The first `n` bytes (n <= size()).
    Indent prefix(std::size_t n) const
    {
        Indent r = *this;
        if (n <= head.size()) {
            r.head = head.substr(0, n);
            r.spaces = r.extra = 0;
        } else if (n <= head.size() + spaces) {
            r.spaces = n - head.size();
            r.extra = 0;
        } else {
            r.extra = n - head.size() - spaces;
        }
        return r;
    }
    bool starts(std::string_view s) const
    {
        if (s.size() > size())
            return false;
        for (std::size_t i = 0; i < s.size(); ++i)
            if (at(i) != s[i])
                return false;
        return true;
    }
    bool equals(std::string_view s) const { return s.size() == size() && starts(s); }
    void write(char* out) const
    {
        std::memcpy(out, head.data(), head.size());
        std::memset(out + head.size(), ' ', spaces);
        std::memset(out + head.size() + spaces, fill, extra);
    }
};

// How the indent of a kind of line differed from a base the last time: by
// `delta` bytes, added ones being copies of `fill`.
struct Change {
    bool known = false;
    std::ptrdiff_t delta = 0;
    char fill = ' ';
};

struct Bracket {
    char symbol;
    Opener opener;
    std::string_view indent;  // of the line that opened it
    std::size_t column;       // just after it, in bytes from the start of that line
};

// What the predictions of a line start from.
struct LineKind {
    std::size_t kind = 0;
    Indent line;    // the base of kFromLine, when valid
    Indent column;  // the base of kFromColumn, when valid
};

// The state the encoder and the decoder keep alike. Every string_view points
// into the text already seen, which stays where it is.
class SourceState {
public:
    SourceState() : changes_(kKinds), counts_(kKinds) {}

    // The kind of a line whose text after its indent is `content` (not empty).
    LineKind classify(std::string_view content) const
    {
        LineKind k;
        if (block_) {
            k.kind = content[0] == '*' ? 1 : 0;
            return k;
        }
        if (!raw_.empty()) {
            k.kind = 2;
            return k;
        }
        if (content[0] == '#') {
            k.kind = 3;
            k.line.valid = true;
            return k;
        }
        const Start start = start_of(content);
        bool continued = std::string_view(";{}:#").find(previous_end_) == std::string_view::npos;
        if (stack_.empty()) {
            k.kind = kOutside + start * 2 + (continued ? 1 : 0);
            k.line.valid = true;
            return k;
        }
        const Bracket& b = stack_.back();
        if (start == kCloseBrace || start == kCloseParenthesis || start == kCloseBracket)
            continued = false;
        const std::size_t symbol = b.symbol == '{' ? 0 : b.symbol == '(' ? 1 : 2;
        k.kind = kInside + ((symbol * kOpeners + b.opener) * kStarts + start) * 2 + (continued ? 1 : 0);
        k.line = {b.indent, 0, 0, ' ', true};
        if (b.symbol != '{')
            k.column = {b.indent, b.column - b.indent.size(), 0, ' ', true};
        return k;
    }

    std::array<Indent, kPredictions> predict(const LineKind& k) const
    {
        std::array<Indent, kPredictions> p{};
        const std::array<Indent, 2> bases{k.line, k.column};
        for (std::size_t b = 0; b < 2; ++b) {
            const Change& c = changes_[k.kind][b];
            if (!bases[b].valid || !c.known)
                continue;
            if (c.delta <= 0) {
                const std::size_t cut = static_cast<std::size_t>(-c.delta);
                p[b] = bases[b].prefix(bases[b].size() - std::min(bases[b].size(), cut));
            } else {
                p[b] = bases[b];
                p[b].extra = static_cast<std::size_t>(c.delta);
                p[b].fill = c.fill;
            }
        }
        p[kPrevious] = {previous_, 0, 0, ' ', true};
        p[kNone].valid = true;
        return p;
    }

    // The predictions in rank order for a kind of line.
    std::array<Prediction, kPredictions> ranking(std::size_t kind) const
    {
        const std::array<std::uint32_t, kPredictions>& c = counts_[kind];
        std::size_t best = 0;
        for (std::size_t p = 1; p < kPredictions; ++p)
            if (c[p] > c[best])
                best = p;
        std::array<Prediction, kPredictions> r{};
        r[0] = static_cast<Prediction>(best);
        for (std::size_t p = 0, n = 1; p < kPredictions; ++p)
            if (p != best)
                r[n++] = static_cast<Prediction>(p);
        return r;
    }

    void count(std::size_t kind, Prediction p) { ++counts_[kind][p]; }

    // Remembers how the line's actual indent differs from its bases.
    void learn(const LineKind& k, std::string_view indent)
    {
        const std::array<Indent, 2> bases{k.line, k.column};
        for (std::size_t b = 0; b < 2; ++b) {
            const Indent& base = bases[b];
            if (!base.valid)
                continue;
            Change& c = changes_[k.kind][b];
            if (indent.size() >= base.size()) {
                bool prefix = true;
                for (std::size_t i = 0; i < base.size() && prefix; ++i)
                    prefix = base.at(i) == indent[i];
                if (!prefix)
                    continue;
                const std::string_view rest = indent.substr(base.size());
                if (rest.find_first_not_of(rest.empty() ? ' ' : rest[0]) == std::string_view::npos)
                    c = {true, static_cast<std::ptrdiff_t>(rest.size()), rest.empty() ? ' ' : rest[0]};
            } else if (base.starts(indent)) {
                c = {true, -static_cast<std::ptrdiff_t>(base.size() - indent.size()), ' '};
            }
        }
    }

    // Walks a whole line (without its line end) whose indent is its first
    // `indent_size` bytes.
    void feed(std::string_view line, std::size_t indent_size)
    {
        const std::string_view content = line.substr(indent_size);
        for (const char c : content)
            if (!white(c)) {
                previous_ = line.substr(0, indent_size);
                break;
            }
        const std::size_t n = line.size();
        std::size_t i = indent_size;
        const bool starts_directive = !block_ && raw_.empty() && !directive_ && !content.empty() && content[0] == '#';
        const bool in_directive = directive_ || starts_directive;
        const Opener opener = opener_of(content);
        int last = -1;
        while (i < n) {
            if (block_) {
                const std::size_t j = line.find("*/", i);
                if (j == std::string_view::npos)
                    break;
                block_ = false;
                i = j + 2;
                continue;
            }
            if (!raw_.empty()) {
                const std::size_t j = line.find(raw_, i);
                if (j == std::string_view::npos)
                    break;
                i = j + raw_.size();
                raw_.clear();
                last = '"';
                continue;
            }
            const char c = line[i];
            if (kByteClass[static_cast<unsigned char>(c)] != kSyntax) {
                // A run of plain bytes and white space: only its last plain
                // byte matters.
                std::size_t j = i;
                int plain = -1;
                for (; j < n; ++j) {
                    const unsigned char b = static_cast<unsigned char>(line[j]);
                    if (kByteClass[b] == kSyntax)
                        break;
                    if (kByteClass[b] == kPlain)
                        plain = b;
                }
                if (plain >= 0)
                    last = plain;
                i = j;
                continue;
            }
            if (c == '/' && i + 1 < n && line[i + 1] == '/')
                break;
            if (c == '/' && i + 1 < n && line[i + 1] == '*') {
                block_ = true;
                i += 2;
                continue;
            }
            if (c == '"') {
                if (i > 0 && line[i - 1] == 'R') {
                    const std::size_t k = line.find('(', i);
                    if (k != std::string_view::npos && k <= i + 17) {
                        raw_ = ")";
                        raw_ += line.substr(i + 1, k - i - 1);
                        raw_ += '"';
                        i = k + 1;
                        continue;
                    }
                }
                for (++i; i < n && line[i] != '"';)
                    i += line[i] == '\\' ? 2 : 1;
                ++i;
                last = '"';
                continue;
            }
            if (c == '\'' && !(i > 0 && alphanumeric(line[i - 1]))) {
                for (++i; i < n && line[i] != '\'';)
                    i += line[i] == '\\' ? 2 : 1;
                ++i;
                last = '\'';
                continue;
            }
            if (!in_directive) {
                if (c == '{' || c == '(' || c == '[') {
                    stack_.push_back({c, opener, line.substr(0, indent_size), i + 1});
                    if (stack_.size() > kSourceDepth)
                        stack_.erase(stack_.begin());
                } else if (c == '}' || c == ')' || c == ']') {
                    const char open = c == '}' ? '{' : c == ')' ? '(' : '[';
                    if (!stack_.empty() && stack_.back().symbol == open)
                        stack_.pop_back();
                }
            }
            last = static_cast<unsigned char>(c);
            ++i;
        }
        if (in_directive) {
            std::size_t e = n;
            while (e > 0 && line[e - 1] == '\r')
                --e;
            directive_ = e > 0 && line[e - 1] == '\\';
            if (!directive_)
                previous_end_ = '#';
        } else if (last >= 0) {
            previous_end_ = static_cast<char>(last);
        }
    }

private:
    bool block_ = false;      // inside a block comment
    bool directive_ = false;  // a preprocessor line continues on the next one
    std::string raw_;         // what ends the raw string the text is in; empty outside one
    std::vector<Bracket> stack_;
    std::string_view previous_;  // indent of the last line that is not blank
    char previous_end_ = ';';    // last byte of code that is not white space, "#" after a preprocessor line
    std::vector<std::array<Change, 2>> changes_;
    std::vector<std::array<std::uint32_t, kPredictions>> counts_;
};

inline std::size_t indent_size(std::string_view line)
{
    std::size_t k = 0;
    while (k < line.size() && (line[k] == ' ' || line[k] == '\t'))
        ++k;
    return k;
}

}  // namespace source_detail

// The transformed text of `in`, which must be source_transformable().
inline std::vector<std::uint8_t> transform_source(std::span<const std::uint8_t> in)
{
    using namespace source_detail;
    SourceState state;
    std::vector<std::uint8_t> out;
    out.reserve(in.size() + 16);
    const auto put = [&](std::string_view s) { out.insert(out.end(), s.begin(), s.end()); };
    const std::string_view text(reinterpret_cast<const char*>(in.data()), in.size());
    for (std::size_t start = 0;;) {
        std::size_t end = text.find('\n', start);
        if (end == std::string_view::npos)
            end = text.size();
        const std::string_view line = text.substr(start, end - start);
        const std::size_t k = indent_size(line);
        const std::string_view indent = line.substr(0, k), content = line.substr(k);
        if (content.empty()) {
            if (!indent.empty()) {
                out.push_back(kRawIndent);
                put(indent);
            }
        } else {
            const LineKind kind = state.classify(content);
            const std::array<Indent, kPredictions> predictions = state.predict(kind);
            const std::array<Prediction, kPredictions> ranking = state.ranking(kind.kind);
            std::size_t rank = 0;
            while (rank < kPredictions && !(predictions[ranking[rank]].valid && predictions[ranking[rank]].equals(indent)))
                ++rank;
            if (rank == kPredictions) {
                out.push_back(kRawIndent);
                put(line);
            } else {
                if (rank > 0)
                    out.push_back(static_cast<std::uint8_t>(rank));
                put(content);
                state.count(kind.kind, ranking[rank]);
            }
            state.learn(kind, indent);
        }
        state.feed(line, k);
        if (end == text.size())
            break;
        out.push_back('\n');
        start = end + 1;
    }
    return out;
}

// Writes into `out`, filling it exactly, the text that `transformed` stands
// for; false when `transformed` is not what transform_source() writes for a
// text of that size.
inline bool restore_source(std::span<const std::uint8_t> transformed, std::span<std::uint8_t> out)
{
    using namespace source_detail;
    SourceState state;
    const std::string_view t(reinterpret_cast<const char*>(transformed.data()), transformed.size());
    char* const o = reinterpret_cast<char*>(out.data());
    const std::size_t capacity = out.size();
    std::size_t at = 0;
    for (std::size_t start = 0;;) {
        std::size_t end = t.find('\n', start);
        if (end == std::string_view::npos)
            end = t.size();
        const std::string_view coded = t.substr(start, end - start);
        const std::size_t line_at = at;
        std::size_t indent = 0;
        if (!coded.empty() && coded[0] == static_cast<char>(kRawIndent)) {
            const std::string_view line = coded.substr(1);
            if (line.size() > capacity - at)
                return false;
            std::memcpy(o + at, line.data(), line.size());
            at += line.size();
            indent = indent_size(line);
            if (indent < line.size())
                state.learn(state.classify(line.substr(indent)), std::string_view(o + line_at, indent));
        } else if (!coded.empty()) {
            std::size_t rank = 0;
            std::string_view content = coded;
            if (coded[0] > 0 && coded[0] < static_cast<char>(kRawIndent)) {
                rank = static_cast<std::size_t>(coded[0]);
                content = coded.substr(1);
            }
            if (rank >= kPredictions || content.empty() || content[0] == ' ' || content[0] == '\t')
                return false;
            const LineKind kind = state.classify(content);
            const Prediction p = state.ranking(kind.kind)[rank];
            const Indent prediction = state.predict(kind)[p];
            if (!prediction.valid || prediction.size() > capacity - at || content.size() > capacity - at - prediction.size())
                return false;
            prediction.write(o + at);
            at += prediction.size();
            std::memcpy(o + at, content.data(), content.size());
            at += content.size();
            indent = prediction.size();
            state.count(kind.kind, p);
            state.learn(kind, std::string_view(o + line_at, indent));
        }
        state.feed(std::string_view(o + line_at, at - line_at), indent);
        if (end == t.size())
            break;
        if (at == capacity)
            return false;
        o[at++] = '\n';
        start = end + 1;
    }
    return at == capacity;
}

}  // namespace flz::detail
