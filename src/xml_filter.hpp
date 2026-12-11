// A reversible transform of XML documents, applied before compression with
// context models or byte codes and undone after decompression.
//
// Two kinds of bytes in XML are coded poorly while they are mixed with the
// markup around them:
//   * a closing tag repeats the name of the element it closes: when it closes
//     the innermost open element it becomes the byte 01 (kCloseTag), and the
//     decoder writes the name back;
//   * attribute values (numbers, colours, identifiers) sit between names and
//     punctuation: each moves to the container of its attribute's name,
//     followed by the byte 00, and the byte 02 (kValue) takes its place.
// The first kXmlContainers - 1 names get a container each in order of first
// value; later names share the last one.
//
// Encoder and decoder walk the document with the same lenient parser: content
// up to a "<"; comments, CDATA sections, processing instructions and
// declarations (with brackets) as they are; closing tags; and start tags with
// their attributes (name, "=", a value in single or double quotes). Open
// elements form a stack of at most kXmlDepth; a closing tag that does not
// close the innermost one pops the elements up to the one it names when that
// is among the kXmlSearch innermost, and nothing otherwise. The two bytes the
// transform writes stand only where the parser looks for them: 01 in content,
// 02 right after the opening quote of a value. Only documents that start with
// an XML declaration and hold no byte 00, 01 or 02 are transformed, so the
// decoder can tell both from the bytes of the document; every other byte the
// parser decides by is the same in the document and the transformed stream.
#pragma once

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <span>
#include <string_view>
#include <unordered_map>
#include <vector>

namespace flz::detail {

inline constexpr std::uint8_t kCloseTag = 0x01;
inline constexpr std::uint8_t kValue = 0x02;
inline constexpr std::size_t kXmlContainers = 64;
inline constexpr std::size_t kXmlDepth = 1 << 16;
inline constexpr std::size_t kXmlSearch = 64;

// Whether `in` is a document the transform takes: an XML declaration first
// (after a UTF-8 byte order mark and white space) and no byte 00, 01 or 02.
inline bool looks_like_xml(std::span<const std::uint8_t> in)
{
    std::size_t at = 0;
    if (in.size() >= 3 && in[0] == 0xEF && in[1] == 0xBB && in[2] == 0xBF)
        at = 3;
    while (at < in.size() && (in[at] == ' ' || in[at] == '\t' || in[at] == '\r' || in[at] == '\n'))
        ++at;
    static constexpr std::string_view kDeclaration = "<?xml";
    if (in.size() - at < kDeclaration.size() || std::memcmp(in.data() + at, kDeclaration.data(), kDeclaration.size()) != 0)
        return false;
    for (const int b : {0, 1, 2})
        if (std::memchr(in.data(), b, in.size()) != nullptr)
            return false;
    return true;
}

namespace xml_detail {

inline bool space(std::uint8_t c) { return c == ' ' || c == '\t' || c == '\r' || c == '\n'; }

// The first position at or after `from` where `needle` starts, or `size`.
inline std::size_t find(const std::uint8_t* d, std::size_t from, std::size_t size, std::string_view needle)
{
    if (from > size || size - from < needle.size())
        return size;
    const auto* end = d + size - needle.size() + 1;
    for (const std::uint8_t* p = d + from; p < end;) {
        p = static_cast<const std::uint8_t*>(std::memchr(p, static_cast<unsigned char>(needle[0]), static_cast<std::size_t>(end - p)));
        if (p == nullptr)
            return size;
        if (std::memcmp(p, needle.data(), needle.size()) == 0)
            return static_cast<std::size_t>(p - d);
        ++p;
    }
    return size;
}

inline std::size_t find_byte(const std::uint8_t* d, std::size_t from, std::size_t size, std::uint8_t b)
{
    if (from >= size)
        return size;
    const void* p = std::memchr(d + from, b, size - from);
    return p == nullptr ? size : static_cast<std::size_t>(static_cast<const std::uint8_t*>(p) - d);
}

// The end of the markup that starts with "<!" or "<?" at `at`: a comment,
// CDATA section, processing instruction or declaration; `size` when it does
// not end.
inline std::size_t markup_end(const std::uint8_t* d, std::size_t at, std::size_t size)
{
    const auto starts = [&](std::string_view s) { return size - at >= s.size() && std::memcmp(d + at, s.data(), s.size()) == 0; };
    if (d[at + 1] == '?') {
        const std::size_t e = find(d, at + 2, size, "?>");
        return e == size ? size : e + 2;
    }
    if (starts("<!--")) {
        const std::size_t e = find(d, at + 4, size, "-->");
        return e == size ? size : e + 3;
    }
    if (starts("<![CDATA[")) {
        const std::size_t e = find(d, at + 9, size, "]]>");
        return e == size ? size : e + 3;
    }
    int depth = 0;
    for (std::size_t p = at + 2; p < size; ++p) {
        if (d[p] == '[')
            ++depth;
        else if (d[p] == ']')
            --depth;
        else if (d[p] == '>' && depth == 0)
            return p + 1;
    }
    return size;
}

// The open elements: their names, as positions in a buffer that stays.
class ElementStack {
public:
    void open(std::size_t at, std::size_t length)
    {
        if (names_.size() < kXmlDepth)
            names_.push_back({at, length});
    }
    bool empty() const { return names_.empty(); }
    std::pair<std::size_t, std::size_t> top() const { return names_.back(); }
    void pop() { names_.pop_back(); }
    // A closing tag of the name `name` that is not the innermost one.
    void close(const std::uint8_t* buffer, std::string_view name)
    {
        const std::size_t limit = std::min(names_.size(), kXmlSearch);
        for (std::size_t k = 1; k <= limit; ++k) {
            const auto [at, length] = names_[names_.size() - k];
            if (std::string_view(reinterpret_cast<const char*>(buffer + at), length) == name) {
                names_.resize(names_.size() - k);
                return;
            }
        }
    }

private:
    std::vector<std::pair<std::size_t, std::size_t>> names_;
};

// Container numbers of attribute names, in order of first value.
class Containers {
public:
    std::size_t of(std::string_view name)
    {
        const auto [it, added] = numbers_.try_emplace(name, numbers_.size());
        if (added && it->second >= kXmlContainers)
            it->second = kXmlContainers - 1;
        return it->second;
    }

private:
    std::unordered_map<std::string_view, std::size_t> numbers_;
};

}  // namespace xml_detail

// What split_xml makes of a document: the main stream, and the values of
// each container, each followed by 00.
struct XmlSplit {
    std::vector<std::uint8_t> structure;
    std::vector<std::vector<std::uint8_t>> containers;
};

inline XmlSplit split_xml(std::span<const std::uint8_t> input)
{
    using namespace xml_detail;
    const std::uint8_t* d = input.data();
    const std::size_t n = input.size();
    XmlSplit s;
    s.structure.reserve(n);
    ElementStack stack;
    Containers numbers;
    const auto copy = [&](std::size_t from, std::size_t to) { s.structure.insert(s.structure.end(), d + from, d + to); };
    std::size_t i = 0;
    while (i < n) {
        if (d[i] != '<') {
            const std::size_t j = find_byte(d, i, n, '<');
            copy(i, j);
            i = j;
            continue;
        }
        if (i + 1 < n && (d[i + 1] == '!' || d[i + 1] == '?')) {
            const std::size_t j = markup_end(d, i, n);
            copy(i, j);
            i = j;
            continue;
        }
        if (i + 1 < n && d[i + 1] == '/') {
            const std::size_t j = find_byte(d, i + 2, n, '>');
            const std::string_view name(reinterpret_cast<const char*>(d + i + 2), j - (i + 2));
            if (j < n && !stack.empty()) {
                const auto [at, length] = stack.top();
                if (std::string_view(reinterpret_cast<const char*>(d + at), length) == name) {
                    s.structure.push_back(kCloseTag);
                    stack.pop();
                    i = j + 1;
                    continue;
                }
            }
            stack.close(d, name);
            copy(i, std::min(j + 1, n));
            i = std::min(j + 1, n);
            continue;
        }
        // A start tag: its name, then attributes up to ">".
        std::size_t p = i + 1;
        while (p < n && !space(d[p]) && d[p] != '/' && d[p] != '>')
            ++p;
        if (p == i + 1) {  // "<" followed by no name: content
            copy(i, i + 1);
            ++i;
            continue;
        }
        const std::size_t name_at = i + 1, name_length = p - (i + 1);
        copy(i, p);
        bool slash = false;
        while (p < n) {
            const std::uint8_t c = d[p];
            if (space(c)) {
                copy(p, p + 1);
                ++p;
                continue;
            }
            if (c == '>') {
                copy(p, p + 1);
                ++p;
                if (!slash)
                    stack.open(name_at, name_length);
                break;
            }
            slash = c == '/';
            std::size_t q = p;
            while (q < n && !space(d[q]) && d[q] != '=' && d[q] != '>' && d[q] != '/' && d[q] != '"' && d[q] != '\'')
                ++q;
            if (q == p) {
                copy(p, p + 1);
                ++p;
                continue;
            }
            const std::string_view attribute(reinterpret_cast<const char*>(d + p), q - p);
            copy(p, q);
            p = q;
            for (; p < n && space(d[p]); ++p)
                copy(p, p + 1);
            if (p >= n || d[p] != '=')
                continue;
            copy(p, p + 1);
            ++p;
            for (; p < n && space(d[p]); ++p)
                copy(p, p + 1);
            if (p >= n || (d[p] != '"' && d[p] != '\''))
                continue;
            const std::uint8_t quote = d[p];
            copy(p, p + 1);
            ++p;
            const std::size_t close = find_byte(d, p, n, quote);
            if (close == n) {  // a value that does not end: left as it is
                copy(p, n);
                p = n;
                break;
            }
            const std::size_t k = numbers.of(attribute);
            if (s.containers.size() <= k)
                s.containers.resize(k + 1);
            s.containers[k].insert(s.containers[k].end(), d + p, d + close);
            s.containers[k].push_back(0);
            s.structure.push_back(kValue);
            copy(close, close + 1);
            p = close + 1;
        }
        i = p;
    }
    return s;
}

// Undoes split_xml: `data` holds the main stream in its last `rest_size`
// bytes and gets the document; `containers` gives the values of each
// container, read from the start.
// False when the streams do not fit: not used up exactly, or too short.
inline bool join_xml(std::span<std::uint8_t> data, std::size_t rest_size, std::vector<std::span<const std::uint8_t>*> containers)
{
    using namespace xml_detail;
    // The document grows at `w` from the main stream, read at `r`; `w` stays
    // at or before `r`, and names and values are written only where they fit.
    std::uint8_t* const d = data.data();
    const std::size_t n = data.size();
    std::size_t w = 0, r = n - rest_size;
    ElementStack stack;
    Containers numbers;
    const auto copy = [&](std::size_t to) {  // main stream bytes up to `to`
        std::memmove(d + w, d + r, to - r);
        w += to - r;
        r = to;
    };
    const auto fits = [&](std::size_t length) { return length <= r - w; };
    // The next "<" at or after `r` (the bytes from `r` on never change), once
    // looked for.
    std::size_t lt = 0;
    bool lt_known = false;
    while (r < n) {
        if (d[r] != '<') {
            if (!lt_known || lt < r) {
                lt = find_byte(d, r, n, '<');
                lt_known = true;
            }
            const std::size_t j = find_byte(d, r, lt, kCloseTag);
            copy(j);
            if (j < n && d[j] == kCloseTag) {
                ++r;
                if (stack.empty())
                    return false;
                const auto [at, length] = stack.top();
                if (!fits(length + 3))
                    return false;
                d[w] = '<';
                d[w + 1] = '/';
                std::memmove(d + w + 2, d + at, length);
                d[w + 2 + length] = '>';
                w += length + 3;
                stack.pop();
            }
            continue;
        }
        if (r + 1 < n && (d[r + 1] == '!' || d[r + 1] == '?')) {
            copy(markup_end(d, r, n));
            continue;
        }
        if (r + 1 < n && d[r + 1] == '/') {
            const std::size_t j = find_byte(d, r + 2, n, '>');
            const std::size_t name_at = w + 2, name_length = j - (r + 2);
            copy(std::min(j + 1, n));
            stack.close(d, std::string_view(reinterpret_cast<const char*>(d + name_at), name_length));
            continue;
        }
        std::size_t p = r + 1;
        while (p < n && !space(d[p]) && d[p] != '/' && d[p] != '>')
            ++p;
        if (p == r + 1) {
            copy(r + 1);
            continue;
        }
        const std::size_t name_at = w + 1, name_length = p - (r + 1);
        copy(p);
        bool slash = false;
        while (r < n) {
            const std::uint8_t c = d[r];
            if (space(c)) {
                copy(r + 1);
                continue;
            }
            if (c == '>') {
                copy(r + 1);
                if (!slash)
                    stack.open(name_at, name_length);
                break;
            }
            slash = c == '/';
            std::size_t q = r;
            while (q < n && !space(d[q]) && d[q] != '=' && d[q] != '>' && d[q] != '/' && d[q] != '"' && d[q] != '\'')
                ++q;
            if (q == r) {
                copy(r + 1);
                continue;
            }
            const std::size_t attribute_at = w, attribute_length = q - r;
            copy(q);
            while (r < n && space(d[r]))
                copy(r + 1);
            if (r >= n || d[r] != '=')
                continue;
            copy(r + 1);
            while (r < n && space(d[r]))
                copy(r + 1);
            if (r >= n || (d[r] != '"' && d[r] != '\''))
                continue;
            const std::uint8_t quote = d[r];
            copy(r + 1);
            if (r >= n || d[r] != kValue) {  // a value that does not end
                copy(n);
                break;
            }
            ++r;
            const std::size_t k = numbers.of(std::string_view(reinterpret_cast<const char*>(d + attribute_at), attribute_length));
            if (k >= containers.size())
                return false;
            std::span<const std::uint8_t>& source = *containers[k];
            const auto* end = static_cast<const std::uint8_t*>(std::memchr(source.data(), 0, source.size()));
            if (end == nullptr)
                return false;
            const auto length = static_cast<std::size_t>(end - source.data());
            if (!fits(length))
                return false;
            std::memcpy(d + w, source.data(), length);
            w += length;
            source = source.subspan(length + 1);
            if (r >= n || d[r] != quote)
                return false;
            copy(r + 1);
        }
    }
    if (w != n)
        return false;
    for (const std::span<const std::uint8_t>* c : containers)
        if (!c->empty())
            return false;
    return true;
}

}  // namespace flz::detail
