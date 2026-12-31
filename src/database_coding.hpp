#pragma once

// SQLite databases, opened: a database file is a row of pages, and its tables
// and indexes are trees of them. The cells of a page lie from its end down in
// the order they were written, each a record: the types of its values, then
// the values. An index holds nothing new: its entries are columns of the rows
// of its table, sorted.
//
// The transform takes a file apart and writes it as four streams: `side` (the
// shape of the trees, the types of the values, the order of the cells on the
// pages), `numbers` (whole numbers and floats, column by column, numbers of
// rows and pages, bytes of unknown meaning), `text` (the texts, column by
// column) and `raw` (the file's header, tables whose rows repeat as wholes,
// what deleted cells left behind, pages of no tree). An index whose entries are all found in the rows of its table
// is written as the numbers of its columns and how each is sorted: unpacking
// sorts the rows again. Where the sorting is not one of ours, the numbers of
// the rows follow.
//
// The file format of SQLite is public (https://www.sqlite.org/fileformat2.html).
// The encoder restores each database it opens and compares; one that does not
// come back the same stays as it is. The decoder trusts nothing: every size is
// held to what is there, and to the size of the file.
//
// The table of the transform, after the region table: a varint with the size
// of the transformed input (at most max_databases_transformed), one with the
// number of databases (one or more), and for each the bytes between it and the
// one before, its size, and the sizes of its streams, which stand one after
// the other in the transformed input in its place, in the order above. Then
// the packed stream, with its own byte 0, of the transformed input; it never
// holds a region of kind kDatabases, kObjects, kMachineCode, kPrograms, kVideo
// or kZip itself.
//
// In the streams stand, in this order: the header and the size of a page
// (Shape); the tree that lists the others; the other trees, each table with its
// indexes after it (Restorer::run); and the pages of no tree. DESIGN.md
// describes each part, "SQLite databases (kind 34)".

#include <algorithm>
#include <array>
#include <bit>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <deque>
#include <functional>
#include <future>
#include <map>
#include <numeric>
#include <span>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "code_filter.hpp"

namespace flz::detail {

// The most the transformed input may hold for an input of `size` bytes.
inline std::uint64_t max_databases_transformed(std::uint64_t size) { return std::min<std::uint64_t>(0xFFFFFFFFu, size * 4 + 4096); }

namespace database_detail {

using Bytes = std::vector<std::uint8_t>;
using View = std::span<const std::uint8_t>;

inline constexpr std::string_view kMagic{"SQLite format 3\0", 16};
inline constexpr std::size_t kHeader = 100;  // bytes before the first page's tree
inline constexpr std::size_t kStreams = 4;
inline constexpr int kMaxHeight = 24;          // of a tree
inline constexpr std::uint64_t kMaxColumns = 32768;
// The streams end as far from a multiple of this as the database does, for the
// programs after it, whose code is looked for at multiples of 4.
inline constexpr std::size_t kAlignment = 16;

inline std::uint32_t get16(const std::uint8_t* p) { return static_cast<std::uint32_t>(p[0] << 8 | p[1]); }
inline std::uint32_t get32(const std::uint8_t* p) { return get16(p) << 16 | get16(p + 2); }
inline void put16(std::uint8_t* p, std::uint32_t v)
{
    p[0] = static_cast<std::uint8_t>(v >> 8);
    p[1] = static_cast<std::uint8_t>(v);
}
inline void put32(std::uint8_t* p, std::uint32_t v)
{
    put16(p, v >> 16);
    put16(p + 2, v);
}

// SQLite's numbers of one to nine bytes, the most significant seven bits first.
inline bool read_big(View in, std::size_t& at, std::uint64_t& v)
{
    v = 0;
    for (int i = 0; i < 9; ++i) {
        if (at >= in.size())
            return false;
        const std::uint8_t b = in[at++];
        if (i == 8) {
            v = v << 8 | b;
            return true;
        }
        v = v << 7 | (b & 127);
        if (b < 128)
            return true;
    }
    return true;
}
inline std::size_t size_big(std::uint64_t v)
{
    const auto bits = static_cast<std::size_t>(std::bit_width(v));
    return bits > 56 ? 9 : std::max<std::size_t>(1, (bits + 6) / 7);
}
inline std::uint8_t* put_big(std::uint8_t* out, std::uint64_t v)
{
    std::size_t size = size_big(v);
    std::uint8_t* const end = out + size;
    if (size == 9) {
        out[8] = static_cast<std::uint8_t>(v);
        v >>= 8;
        size = 8;
        for (std::size_t k = size; k-- > 0; v >>= 7)
            out[k] = static_cast<std::uint8_t>((v & 127) | 128);
        return end;
    }
    for (std::size_t k = size; k-- > 0; v >>= 7)
        out[k] = static_cast<std::uint8_t>((v & 127) | (k + 1 < size ? 128 : 0));
    return end;
}

// A value of a record: its type as SQLite writes it, and its bytes.
struct Field {
    std::uint64_t type = 0;
    const std::uint8_t* data = nullptr;
};
inline std::uint64_t length_of(std::uint64_t type)
{
    constexpr std::array<std::uint8_t, 12> kLengths{0, 1, 2, 3, 4, 6, 8, 8, 0, 0, 0, 0};
    return type < 12 ? kLengths[static_cast<std::size_t>(type)] : (type - 12) / 2;
}
inline bool is_whole(std::uint64_t type) { return type >= 1 && type <= 9 && type != 7; }
inline std::int64_t whole_of(const Field& f)
{
    if (f.type >= 8)
        return static_cast<std::int64_t>(f.type - 8);
    const std::uint64_t size = length_of(f.type);
    std::uint64_t v = (f.data[0] & 128) != 0 ? ~std::uint64_t{0} : 0;
    for (std::uint64_t k = 0; k < size; ++k)
        v = v << 8 | f.data[k];
    return static_cast<std::int64_t>(v);
}
inline void put_whole(std::uint8_t* out, std::int64_t v, std::uint64_t size)
{
    for (std::uint64_t k = size; k-- > 0;) {
        *out++ = static_cast<std::uint8_t>(static_cast<std::uint64_t>(v) >> (8 * k));
    }
}
// The fewest bytes of 1, 2, 3, 4, 6 and 8 that hold `v`.
inline std::uint64_t width_of(std::int64_t v)
{
    const int bits = std::bit_width(static_cast<std::uint64_t>(v < 0 ? ~v : v)) + 1;
    const std::uint64_t bytes = static_cast<std::uint64_t>((bits + 7) / 8);
    return bytes == 5 ? 6 : bytes == 7 ? 8 : bytes;
}
// The type SQLite gives a whole number; before its file format 4 there were none for 0 and 1.
inline std::uint64_t type_of(std::int64_t v, bool old)
{
    if (!old && (v == 0 || v == 1))
        return static_cast<std::uint64_t>(8 + v);
    const std::uint64_t w = width_of(v);
    return w <= 4 ? w : w == 6 ? 5 : 6;
}

// The records of a tree: the fields of all, and where those of each begin.
struct Rows {
    std::vector<Field> fields;
    std::vector<std::size_t> first{0};
    std::size_t size() const { return first.size() - 1; }
    std::span<const Field> operator[](std::size_t r) const { return std::span(fields).subspan(first[r], first[r + 1] - first[r]); }
};

inline std::uint64_t record_header(std::span<const Field> fields)
{
    std::uint64_t size = 0;
    for (const Field& f : fields)
        size += size_big(f.type);
    const std::uint64_t own = size_big(size);
    size += own;
    return size + (size_big(size) > own ? 1 : 0);
}
inline std::uint64_t record_size(std::span<const Field> fields)
{
    std::uint64_t size = record_header(fields);
    for (const Field& f : fields)
        size += length_of(f.type);
    return size;
}
inline void write_record(std::uint8_t* out, std::span<const Field> fields)
{
    out = put_big(out, record_header(fields));
    for (const Field& f : fields)
        out = put_big(out, f.type);
    for (const Field& f : fields) {
        const auto size = static_cast<std::size_t>(length_of(f.type));
        if (size != 0)
            std::memcpy(out, f.data, size);
        out += size;
    }
}
// The record that `in` is, or with `end` the one it starts with, whose end that
// says. False, too, for one of more than `most` fields.
inline bool read_record(View in, std::vector<Field>& fields, std::uint64_t* end = nullptr, std::uint64_t most = ~std::uint64_t{0})
{
    std::size_t at = 0;
    std::uint64_t header = 0, type = 0;
    if (!read_big(in, at, header) || header > in.size() || header < at)
        return false;
    std::uint64_t data = header;
    while (at < header) {
        if (most-- == 0 || !read_big(in, at, type) || type == 10 || type == 11 || length_of(type) > in.size() - data)
            return false;
        fields.push_back({type, in.data() + data});
        data += length_of(type);
    }
    if (end != nullptr)
        *end = data;
    return at == header && (end != nullptr || data == in.size());
}

struct Streams {
    Bytes side, numbers, text, raw;
};

// Reads a stream; `good` is false once more was asked for than there is.
class Reader {
public:
    Reader() = default;
    explicit Reader(View in) : in_(in) {}
    std::uint8_t byte()
    {
        const View b = take(1);
        return b.empty() ? std::uint8_t{0} : b[0];
    }
    // A byte of at most `most`: what no encoder writes is refused, for it may
    // come to mean something.
    std::uint8_t byte_up_to(std::uint8_t most)
    {
        const std::uint8_t b = byte();
        good = good && b <= most;
        return b;
    }
    bool flag() { return byte_up_to(1) != 0; }
    std::uint64_t varint()
    {
        std::uint64_t v = 0;
        if (!read_varint(in_, at_, v)) {
            good = false;
            return 0;
        }
        return v;
    }
    View take(std::uint64_t size)
    {
        if (size > in_.size() - at_) {
            good = false;
            return {};
        }
        const View v = in_.subspan(at_, static_cast<std::size_t>(size));
        at_ += static_cast<std::size_t>(size);
        return v;
    }
    // All that is left; nothing of it is taken.
    View rest() const { return in_.subspan(at_); }
    // Up to the byte `end`, which is passed over.
    View until(std::uint8_t end)
    {
        const void* const hit = at_ < in_.size() ? std::memchr(in_.data() + at_, end, in_.size() - at_) : nullptr;
        if (hit == nullptr) {
            good = false;
            return {};
        }
        const View v = take(static_cast<std::size_t>(static_cast<const std::uint8_t*>(hit) - in_.data()) - at_);
        ++at_;
        return v;
    }
    bool good = true;

private:
    View in_;
    std::size_t at_ = 0;
};
struct Readers {
    Reader side, numbers, text, raw;
    bool good() const { return side.good && numbers.good && text.good && raw.good; }
};

inline std::uint64_t folded(std::int64_t v) { return static_cast<std::uint64_t>(v) << 1 ^ static_cast<std::uint64_t>(v >> 63); }
inline std::int64_t unfolded(std::uint64_t v) { return static_cast<std::int64_t>(v >> 1 ^ (~(v & 1) + 1)); }

// About what `bytes` pack to, in 256ths of a bit, each of the `width` places of a number by itself.
inline std::uint64_t cost_of(View bytes, std::size_t width)
{
    const auto bits = [](std::uint64_t v) {  // the logarithm of `v`, about
        const int k = std::bit_width(v) - 1;
        return static_cast<std::uint64_t>(k) * 256 + ((v << 8 >> k) & 255);
    };
    std::uint64_t cost = 0;
    for (std::size_t w = 0; w < width; ++w) {
        std::array<std::uint64_t, 256> count{};
        for (std::size_t i = w; i < bytes.size(); i += width)
            ++count[bytes[i]];
        for (const std::uint64_t c : count)
            if (c != 0)
                cost += c * (bits(bytes.size() / width) - bits(c));
    }
    return cost;
}

// Whole numbers: one that all are, or each in 1, 2, 3, 4, 6 or 8 bytes, as many
// as the longest takes, plain or as differences.
inline constexpr std::uint8_t kSame = 1, kPlain = 2, kDifferences = 3;
inline void put_numbers(Bytes& out, const std::vector<std::int64_t>& v)
{
    if (v.empty())
        return;
    if (std::all_of(v.begin(), v.end(), [&](std::int64_t x) { return x == v[0]; })) {
        out.push_back(kSame);
        write_varint(out, folded(v[0]));
        return;
    }
    const auto written = [](const std::vector<std::int64_t>& x) {
        std::uint64_t width = 1;
        for (const std::int64_t n : x)
            width = std::max(width, width_of(n));
        Bytes b(1 + x.size() * static_cast<std::size_t>(width));
        b[0] = static_cast<std::uint8_t>(width);
        for (std::size_t i = 0; i < x.size(); ++i)
            put_whole(&b[1 + i * static_cast<std::size_t>(width)], x[i], width);
        return b;
    };
    std::vector<std::int64_t> steps(v.size());
    for (std::size_t i = 0; i < v.size(); ++i)
        steps[i] = static_cast<std::int64_t>(static_cast<std::uint64_t>(v[i]) - (i > 0 ? static_cast<std::uint64_t>(v[i - 1]) : 0));
    const Bytes plain = written(v), differences = written(steps);
    const bool by_steps = cost_of(View(differences).subspan(1), differences[0]) < cost_of(View(plain).subspan(1), plain[0]);
    out.push_back(by_steps ? kDifferences : kPlain);
    const Bytes& best = by_steps ? differences : plain;
    out.insert(out.end(), best.begin(), best.end());
}
// Such numbers, read one by one.
class Numbers {
public:
    Numbers() = default;
    // Takes `count` of them from `in`; next() may be asked for as many, if `in` is good.
    Numbers(Reader& in, std::size_t count)
    {
        if (count == 0)
            return;
        how_ = in.byte();
        if (how_ == kSame) {
            before_ = static_cast<std::uint64_t>(unfolded(in.varint()));
            return;
        }
        width_ = in.byte();
        if ((how_ != kPlain && how_ != kDifferences) || width_ == 0 || width_ > 8 || width_ == 5 || width_ == 7)
            in.good = false;
        at_ = in.take(std::uint64_t{count} * width_).data();
    }
    std::int64_t next()
    {
        if (how_ == kSame)
            return static_cast<std::int64_t>(before_);
        std::uint64_t x = (at_[0] & 128) != 0 ? ~std::uint64_t{0} : 0;
        for (std::size_t k = 0; k < width_; ++k)
            x = x << 8 | at_[k];
        at_ += width_;
        before_ = how_ == kDifferences ? before_ + x : x;
        return static_cast<std::int64_t>(before_);
    }

private:
    const std::uint8_t* at_ = nullptr;
    std::uint64_t before_ = 0;
    std::uint8_t how_ = kSame, width_ = 0;
};
inline std::vector<std::int64_t> get_numbers(Reader& in, std::size_t count)
{
    Numbers from(in, count);
    std::vector<std::int64_t> v(in.good ? count : 0);
    for (std::int64_t& n : v)
        n = from.next();
    return v;
}
// Small numbers, mostly the same.
inline void put_marks(Bytes& out, const std::vector<std::uint64_t>& v)
{
    if (v.empty())
        return;
    const bool same = std::all_of(v.begin(), v.end(), [&](std::uint64_t x) { return x == v[0]; });
    out.push_back(same ? kSame : kPlain);
    for (std::size_t i = 0; i < (same ? 1 : v.size()); ++i)
        write_varint(out, v[i]);
}
// Such marks, read one by one.
class Marks {
public:
    Marks() = default;
    // Takes `count` of them from `in` and shows each to `see`, with how many of
    // it there are; next() may be asked for as many, if `in` is good.
    template <class See>
    Marks(Reader& in, std::size_t count, const See& see)
    {
        if (count == 0)
            return;
        const std::uint8_t how = in.byte();
        if (how == kSame) {
            value_ = in.varint();
            if (in.good)
                see(value_, count);
            return;
        }
        if (how != kPlain)
            in.good = false;
        same_ = false;
        from_ = in;
        for (std::size_t i = 0; i < count && in.good; ++i)
            see(in.varint(), std::size_t{1});
    }
    std::uint64_t next() { return same_ ? value_ : from_.varint(); }

private:
    bool same_ = true;
    std::uint64_t value_ = 0;
    Reader from_;
};

// What a value is: nothing, a whole number, a float, bytes, a text; from
// kTyped on, a whole number whose type SQLite would write otherwise; and from
// kSmall on, in a column whose whole numbers are all small, the number itself.
inline constexpr std::uint64_t kNothing = 0, kWhole = 1, kFloat = 2, kBlob = 3, kText = 4, kTyped = 16, kSmall = 32, kSmallest = 96;
inline constexpr std::uint8_t kOldTypes = 1, kGivenTypes = 2, kSmallNumbers = 4;  // of a column
inline constexpr std::uint8_t kSameLength = 0, kEnded = 1, kLengths = 2;  // of the texts or blobs of a column
inline constexpr std::uint8_t kKindsByRow = 1, kFloatsByRow = 2, kRecords = 4;  // of a table

inline std::uint64_t kind_of(const Field& f, bool given)
{
    return is_whole(f.type) ? (given ? kTyped + f.type : kWhole) : f.type == 0 ? kNothing : f.type == 7 ? kFloat : f.type % 2 == 0 ? kBlob : kText;
}
// Whether the types and the floats of `rows` follow each other better along
// the rows, as the values of a curve do, than along the columns.
inline std::uint8_t find_layout(const Rows& rows)
{
    std::uint64_t kinds_along = 0, kinds_down = 0;
    std::size_t floats = 0;
    Bytes along, down;  // the steps between neighbours, as whole numbers
    std::vector<const Field*> above;
    const Field* left = nullptr;
    const auto step = [](Bytes& to, const Field* a, const Field& b) {
        std::uint64_t x = 0, y = 0;
        for (int k = 0; k < 8; ++k) {
            x = x << 8 | (a != nullptr && a->type == 7 ? a->data[k] : 0);
            y = y << 8 | b.data[k];
        }
        for (int k = 7; k >= 0; --k)
            to.push_back(static_cast<std::uint8_t>((y - x) >> (8 * k)));
    };
    for (std::size_t r = 0; r < rows.size(); ++r) {
        const std::span<const Field> row = rows[r];
        if (row.size() > above.size())
            above.resize(row.size(), nullptr);
        for (std::size_t k = 0; k < row.size(); ++k) {
            const std::uint64_t kind = kind_of(row[k], false);
            kinds_along += left == nullptr || kind_of(*left, false) != kind;
            kinds_down += above[k] == nullptr || kind_of(*above[k], false) != kind;
            if (row[k].type == 7 && ++floats <= 65536) {
                step(along, left, row[k]);
                step(down, above[k], row[k]);
            }
            left = above[k] = &row[k];
        }
    }
    return static_cast<std::uint8_t>((kinds_along * 2 < kinds_down ? kKindsByRow : 0) | (cost_of(along, 8) < cost_of(down, 8) ? kFloatsByRow : 0));
}

inline void put_each_column(Streams& out, const Rows& rows, const std::vector<std::uint64_t>& widths, std::uint8_t layout);

// The rows of a tree, column by column.
inline void put_columns(Streams& out, const Rows& rows)
{
    std::vector<std::uint64_t> widths;
    for (std::size_t r = 0; r < rows.size(); ++r)
        widths.push_back(rows.first[r + 1] - rows.first[r]);
    const std::uint8_t layout = find_layout(rows);
    out.side.push_back(layout);
    put_marks(out.side, widths);
    if (rows.fields.empty())
        return;
    if ((layout & kKindsByRow) != 0)
        for (const Field& f : rows.fields)
            out.side.push_back(static_cast<std::uint8_t>(kind_of(f, false)));
    put_each_column(out, rows, widths, layout);
    if ((layout & kFloatsByRow) != 0)
        for (const Field& f : rows.fields)
            if (f.type == 7)
                out.numbers.insert(out.numbers.end(), f.data, f.data + 8);
}

inline void put_each_column(Streams& out, const Rows& rows, const std::vector<std::uint64_t>& widths, std::uint8_t layout)
{
    std::vector<std::size_t> with(rows.size());  // the rows that have the column
    std::iota(with.begin(), with.end(), std::size_t{0});
    for (std::size_t k = 0;; ++k) {
        std::erase_if(with, [&](std::size_t r) { return widths[r] <= k; });
        if (with.empty())
            return;
        const auto field = [&](std::size_t r) -> const Field& { return rows.fields[rows.first[r] + k]; };
        const bool old = std::any_of(with.begin(), with.end(), [&](std::size_t r) { return field(r).type == 1 && field(r).data[0] <= 1; });
        const bool given = std::any_of(with.begin(), with.end(), [&](std::size_t r) { return is_whole(field(r).type) && field(r).type != type_of(whole_of(field(r)), old); });
        // Small numbers among values of other kinds go with the kinds.
        bool other = false, small = !given && (layout & kKindsByRow) == 0;
        for (std::size_t i = 0; i < with.size() && small; ++i) {
            const Field& f = field(with[i]);
            other = other || !is_whole(f.type);
            small = !is_whole(f.type) || (whole_of(f) >= 0 && static_cast<std::uint64_t>(whole_of(f)) < kSmallest);
        }
        small = small && other;
        out.side.push_back(static_cast<std::uint8_t>((old ? kOldTypes : 0) | (given ? kGivenTypes : 0) | (small ? kSmallNumbers : 0)));
        std::vector<std::uint64_t> kinds;
        std::vector<std::int64_t> whole;
        for (const std::size_t r : with) {
            const Field& f = field(r);
            if (small && is_whole(f.type)) {
                kinds.push_back(kSmall + static_cast<std::uint64_t>(whole_of(f)));
                continue;
            }
            if (is_whole(f.type))
                whole.push_back(whole_of(f));
            if ((layout & kKindsByRow) == 0)
                kinds.push_back(kind_of(f, given));
            else if (given && is_whole(f.type))
                kinds.push_back(f.type);
        }
        put_marks(out.side, kinds);
        put_numbers(out.numbers, whole);
        for (const std::size_t r : with)
            if (field(r).type == 7 && (layout & kFloatsByRow) == 0)
                out.numbers.insert(out.numbers.end(), field(r).data, field(r).data + 8);
        for (const bool text : {false, true}) {
            std::vector<View> values;
            for (const std::size_t r : with)
                if (field(r).type >= 12 && (field(r).type % 2 == 1) == text)
                    values.push_back({field(r).data, static_cast<std::size_t>(length_of(field(r).type))});
            if (values.empty())
                continue;
            Bytes& to = text ? out.text : out.numbers;
            const auto holds = [&](int b) { return std::any_of(values.begin(), values.end(), [&](View v) { return !v.empty() && std::memchr(v.data(), b, v.size()) != nullptr; }); };
            // An end after each text, also where all have one length: a coder of
            // words finds one again only where it begins and ends as before.
            const int end = !text ? -1 : !holds('\n') ? '\n' : !holds(0) ? 0 : -1;
            const bool same = end < 0 && std::all_of(values.begin(), values.end(), [&](View v) { return v.size() == values[0].size(); });
            out.side.push_back(end >= 0 ? kEnded : same ? kSameLength : kLengths);
            if (end >= 0) {
                out.side.push_back(static_cast<std::uint8_t>(end));
            } else if (same) {
                write_varint(out.side, values[0].size());
            } else {
                std::vector<std::int64_t> lengths;
                for (const View v : values)
                    lengths.push_back(static_cast<std::int64_t>(v.size()));
                put_numbers(out.numbers, lengths);
            }
            for (const View v : values) {
                to.insert(to.end(), v.begin(), v.end());
                if (end >= 0)
                    to.push_back(static_cast<std::uint8_t>(end));
            }
        }
    }
}

// About how small bytes are packed, by which the encoder chooses; none: it does
// not ask.
using SizeOf = std::function<std::uint64_t(View)>;
inline std::array<std::uint64_t, 2> sizes_of(const SizeOf& size_of, View a, View b)
{
    std::future<std::uint64_t> other = std::async(std::launch::async, [&] { return size_of(b); });
    const std::uint64_t size = size_of(a);
    return {size, other.get()};
}

// The rows of a tree: column by column, or, where that packs smaller, as rows
// that repeat as wholes do, one record after the other in `raw`. Returns
// whether as records.
inline bool put_rows(Streams& out, const Rows& rows, const SizeOf& size_of)
{
    constexpr std::size_t kFewBytes = 1024;  // too few to ask
    if (rows.size() == 0)
        return false;
    Streams columns;
    put_columns(columns, rows);
    if (size_of) {
        std::uint64_t size = 0;
        for (std::size_t r = 0; r < rows.size(); ++r)
            size += record_size(rows[r]);
        if (size >= kFewBytes) {
            Bytes records(static_cast<std::size_t>(size)), all = columns.side;
            for (std::size_t r = 0, at = 0; r < rows.size(); at += static_cast<std::size_t>(record_size(rows[r])), ++r)
                write_record(records.data() + at, rows[r]);
            for (const Bytes* b : {&columns.numbers, &columns.text})
                all.insert(all.end(), b->begin(), b->end());
            if (const auto [as_records, as_columns] = sizes_of(size_of, records, all); as_records < as_columns) {
                out.side.push_back(kRecords);
                out.raw.insert(out.raw.end(), records.begin(), records.end());
                return true;
            }
        }
    }
    out.side.insert(out.side.end(), columns.side.begin(), columns.side.end());
    out.numbers.insert(out.numbers.end(), columns.numbers.begin(), columns.numbers.end());
    out.text.insert(out.text.end(), columns.text.begin(), columns.text.end());
    return false;
}

// A column while its rows are put together: where its next values are.
struct Column {
    struct Strings {
        std::uint8_t ends = kLengths, end = 0;
        std::uint64_t same = 0;
        Numbers lengths;
        Reader from;
    };
    std::uint8_t how = 0;
    Marks kinds;  // or, where those stand row by row, the types of its whole numbers
    Numbers whole;
    const std::uint8_t* floats = nullptr;
    std::array<Strings, 2> strings;               // bytes and texts
    std::array<std::size_t, kText + 1> count{};  // of its values of each kind
};

// Reads `count` records and gives the fields of each to `sink`, which says
// whether it takes them; false for impossible ones, or for more than `limit`
// values. Holds nothing for each row: every column is read along with the others.
template <class Sink>
bool get_rows(Readers& in, std::size_t count, std::uint64_t limit, const Sink& sink)
{
    if (count == 0)
        return true;
    const std::uint8_t layout = in.side.byte_up_to(kRecords);
    if (!in.good())
        return false;
    std::uint64_t values = 0;
    std::vector<Field> row;
    if (layout == kRecords) {
        for (std::size_t r = 0; r < count; ++r) {
            std::uint64_t size = 0;
            row.clear();
            if (!read_record(in.raw.rest(), row, &size, std::min(limit - values, kMaxColumns)) || !sink(std::span<const Field>(row)))
                return false;
            values += row.size();
            in.raw.take(size);
        }
        return true;
    }
    // How many rows have each column.
    std::vector<std::size_t> with;
    bool good = true;
    const Marks widths(in.side, count, [&](std::uint64_t width, std::size_t n) {
        if (width > kMaxColumns || width * n > limit - values) {
            good = false;
            return;
        }
        values += width * n;
        if (width > with.size())
            with.resize(static_cast<std::size_t>(width), 0);
        if (width != 0)
            with[static_cast<std::size_t>(width) - 1] += n;
    });
    if (!good || !in.good())
        return false;
    for (std::size_t k = with.size(); k-- > 1;)
        with[k - 1] += with[k];
    std::vector<Column> columns(with.size());
    const bool by_row = (layout & kKindsByRow) != 0;
    const View kinds = in.side.take(by_row ? values : 0);
    if (!in.good() || std::any_of(kinds.begin(), kinds.end(), [](std::uint8_t kind) { return kind > kText; }))
        return false;
    if (by_row) {
        Marks width = widths;
        for (std::size_t r = 0, at = 0; r < count; ++r)
            for (std::size_t k = 0, n = static_cast<std::size_t>(width.next()); k < n; ++k)
                ++columns[k].count[kinds[at++]];
    }
    // Where the values of each column are.
    std::uint64_t all_floats = 0;
    for (std::size_t k = 0; k < columns.size(); ++k) {
        Column& c = columns[k];
        c.how = in.side.byte_up_to(kOldTypes | kGivenTypes | kSmallNumbers);
        const bool given = (c.how & kGivenTypes) != 0, small = (c.how & kSmallNumbers) != 0;
        if (small && (given || by_row))
            return false;
        const auto typed = [](std::uint64_t kind) { return kind > kTyped && is_whole(kind - kTyped); };
        if (!by_row)
            c.kinds = Marks(in.side, with[k], [&](std::uint64_t kind, std::size_t n) {
                if (kind == kWhole ? !given && !small : given && typed(kind))
                    c.count[kWhole] += n;
                else if (kind <= kText && kind != kWhole)
                    c.count[static_cast<std::size_t>(kind)] += n;
                else if (!small || kind < kSmall || kind >= kSmall + kSmallest)
                    good = false;
            });
        else if (given)
            c.kinds = Marks(in.side, c.count[kWhole], [&](std::uint64_t type, std::size_t) { good = good && is_whole(type); });
        c.whole = Numbers(in.numbers, c.count[kWhole]);
        all_floats += c.count[kFloat];
        if ((layout & kFloatsByRow) == 0)
            c.floats = in.numbers.take(std::uint64_t{c.count[kFloat]} * 8).data();
        for (const bool text : {false, true}) {
            const std::size_t n = c.count[text ? kText : kBlob];
            if (n == 0)
                continue;
            Column::Strings& v = c.strings[text ? 1 : 0];
            v.ends = in.side.byte_up_to(kLengths);
            if (v.ends == kSameLength)
                v.same = in.side.varint();
            else if (v.ends == kEnded)
                v.end = in.side.byte();
            else
                v.lengths = Numbers(in.numbers, n);
            if (!good || !in.good())
                return false;
            Reader& from = text ? in.text : in.numbers;
            v.from = from;
            if (v.ends == kSameLength && v.same > from.rest().size() / n)
                return false;
            Numbers lengths = v.lengths;
            if (v.ends == kSameLength)
                from.take(v.same * n);
            else
                for (std::size_t i = 0; i < n && from.good; ++i)
                    v.ends == kEnded ? from.until(v.end) : from.take(static_cast<std::uint64_t>(lengths.next()));
        }
        if (!good || !in.good())
            return false;
    }
    const std::uint8_t* floats = in.numbers.take((layout & kFloatsByRow) != 0 ? all_floats * 8 : 0).data();
    if (!in.good())
        return false;
    // Row by row.
    Marks width = widths;
    Bytes numbers(columns.size() * 8);
    for (std::size_t r = 0, at = 0; r < count; ++r) {
        row.resize(static_cast<std::size_t>(width.next()));
        for (std::size_t k = 0; k < row.size(); ++k) {
            Column& c = columns[k];
            std::uint64_t kind = by_row ? kinds[at++] : c.kinds.next();
            if (by_row && kind == kWhole && (c.how & kGivenTypes) != 0)
                kind = kTyped + c.kinds.next();
            if (kind == kWhole || kind >= kTyped) {
                const std::int64_t value = kind >= kSmall ? static_cast<std::int64_t>(kind - kSmall) : c.whole.next();
                row[k] = {kind == kWhole || kind >= kSmall ? type_of(value, (c.how & kOldTypes) != 0) : kind - kTyped, &numbers[k * 8]};
                put_whole(&numbers[k * 8], value, length_of(row[k].type));
                if (whole_of(row[k]) != value)
                    return false;
            } else if (kind == kFloat) {
                const std::uint8_t*& from = c.floats != nullptr ? c.floats : floats;
                row[k] = {7, from};
                from += 8;
            } else if (kind == kNothing) {
                row[k] = {};
            } else {
                Column::Strings& v = c.strings[kind == kText ? 1 : 0];
                const View bytes = v.ends == kEnded ? v.from.until(v.end) : v.from.take(v.ends == kSameLength ? v.same : static_cast<std::uint64_t>(v.lengths.next()));
                row[k] = {12 + std::uint64_t{bytes.size()} * 2 + (kind == kText ? 1 : 0), bytes.data()};
            }
        }
        if (!sink(std::span<const Field>(row)))
            return false;
    }
    return true;
}

// How a column of an index is sorted.
inline constexpr std::uint8_t kFalling = 1, kNoCase = 2;
// The place of a float among all: its 64 bits, those of floats below 0 turned
// round, sort as the values do. Both zeros have one place.
inline std::uint64_t place_of(std::uint64_t bits)
{
    constexpr std::uint64_t kSign = std::uint64_t{1} << 63;
    return bits == kSign ? kSign : (bits & kSign) != 0 ? ~bits : bits | kSign;
}
// The order of a whole number and the float with the bits `bits`, exactly:
// -1, 0 or 1.
inline int compare_with_float(std::int64_t v, std::uint64_t bits)
{
    // The float next to `v` on the side of 0, and whether it is not `v` itself.
    std::uint64_t near = 0;
    bool rest = false;
    if (v != 0) {
        const std::uint64_t size = v < 0 ? 0 - static_cast<std::uint64_t>(v) : static_cast<std::uint64_t>(v);
        const int above = static_cast<int>(std::bit_width(size)) - 53;  // bits a float has no room for
        const std::uint64_t kept = above > 0 ? size >> above : size << -above;
        rest = above > 0 && (kept << above) != size;
        near = (v < 0 ? std::uint64_t{1} << 63 : 0) | static_cast<std::uint64_t>(1023 + 52 + above) << 52 | (kept & ((std::uint64_t{1} << 52) - 1));
    }
    const std::uint64_t x = place_of(near), y = place_of(bits);
    return x != y ? (x < y ? -1 : 1) : !rest ? 0 : v < 0 ? -1 : 1;
}
// The order of two values as SQLite has it: nothing, numbers by their value,
// texts, bytes. 0 for those that it holds to be the same.
inline int compare(const Field& a, const Field& b, bool no_case)
{
    const auto group = [](const Field& f) { return f.type == 0 ? 0 : f.type < 12 ? 1 : f.type % 2 == 1 ? 2 : 3; };
    const int ga = group(a), gb = group(b);
    if (ga != gb)
        return ga < gb ? -1 : 1;
    if (ga == 0)
        return 0;
    if (ga == 1) {
        if (is_whole(a.type) && is_whole(b.type)) {
            const std::int64_t x = whole_of(a), y = whole_of(b);
            return x < y ? -1 : x > y ? 1 : 0;
        }
        const auto bits_of = [](const Field& f) {
            std::uint64_t bits = 0;
            for (int k = 0; k < 8; ++k)
                bits = bits << 8 | f.data[k];
            return bits;
        };
        if (is_whole(a.type))
            return compare_with_float(whole_of(a), bits_of(b));
        if (is_whole(b.type))
            return -compare_with_float(whole_of(b), bits_of(a));
        const std::uint64_t x = place_of(bits_of(a)), y = place_of(bits_of(b));
        return x < y ? -1 : x > y ? 1 : 0;
    }
    const std::uint64_t na = length_of(a.type), nb = length_of(b.type);
    const auto n = static_cast<std::size_t>(std::min(na, nb));
    int c = 0;
    if (no_case && ga == 2) {
        const auto small = [](std::uint8_t x) { return x >= 'A' && x <= 'Z' ? x + 32 : int{x}; };
        for (std::size_t k = 0; k < n && c == 0; ++k)
            c = small(a.data[k]) - small(b.data[k]);
    } else if (n != 0) {
        c = std::memcmp(a.data, b.data, n);
    }
    return c != 0 ? (c < 0 ? -1 : 1) : na < nb ? -1 : na > nb ? 1 : 0;
}

inline constexpr std::uint8_t kTable = 0, kOwnRows = 1, kIndex = 2;  // kinds of trees
inline constexpr std::uint8_t kRowNumber = 255;                      // a column of an index: the number of the row
inline constexpr std::size_t kMaxPicks = 250;                        // of columns of an index

struct PageOfTree {
    std::uint32_t number = 0;
    bool inner = false;
    std::uint32_t cells = 0;
    std::size_t first = 0;     // of its cells in those of the tree
    std::size_t children = 0;  // of its children in those of the tree, for an inner page
};
struct Tree {
    std::uint8_t kind = kTable;
    int height = 0;
    std::vector<PageOfTree> pages;       // each before its children, those in order
    std::vector<std::size_t> entry;      // for each cell: its record's number, or for one of a table's inner pages that of the last row before
    std::vector<std::uint32_t> child;    // the numbers of the children's pages
    std::size_t entries = 0;
};

// Finds the pages' children and the cells' records from the numbers of cells;
// false when the pages are not such a tree.
inline bool arrange(Tree& t)
{
    std::size_t next = 0;
    const auto visit = [&](const auto& self, int depth) -> bool {
        if (next >= t.pages.size())
            return false;
        PageOfTree& p = t.pages[next++];
        p.inner = depth < t.height;
        p.first = t.entry.size();
        t.entry.resize(p.first + p.cells);
        if (!p.inner) {
            for (std::size_t i = 0; i < p.cells; ++i)
                t.entry[p.first + i] = t.entries++;
            return true;
        }
        p.children = t.child.size();
        t.child.resize(p.children + p.cells + 1);
        for (std::size_t i = 0; i <= p.cells; ++i) {
            if (next >= t.pages.size())
                return false;
            t.child[p.children + i] = t.pages[next].number;
            if (!self(self, depth + 1))
                return false;
            if (i == p.cells)
                break;
            if (t.kind == kTable) {
                if (t.entries == 0)
                    return false;
                t.entry[p.first + i] = t.entries - 1;
            } else {
                t.entry[p.first + i] = t.entries++;
            }
        }
        return true;
    };
    return visit(visit, 0) && next == t.pages.size();
}

// The sizes of a page and what of a record stays on it.
struct Shape {
    std::size_t page = 0;
    std::size_t used = 0;  // of its bytes; the rest at its end is kept for extensions of SQLite
    std::uint64_t local(std::uint64_t payload, bool table) const
    {
        const std::uint64_t most = table ? used - 35 : (used - 12) * 64 / 255 - 23, least = (used - 12) * 32 / 255 - 23;
        if (payload <= most)
            return payload;
        const std::uint64_t k = least + (payload - least) % (used - 4);
        return k <= most ? k : least;
    }
    std::uint64_t overflow(std::uint64_t payload, bool table) const
    {
        const std::uint64_t here = local(payload, table);
        return (payload - here + used - 5) / (used - 4);
    }
};
inline bool read_shape(View file, Shape& s)
{
    if (file.size() < 512 || std::memcmp(file.data(), kMagic.data(), kMagic.size()) != 0)
        return false;
    s.page = get16(&file[16]);
    s.page = s.page == 1 ? 65536 : s.page;
    s.used = s.page - std::min<std::size_t>(s.page, file[20]);
    return s.page >= 512 && s.used >= 480 && std::has_single_bit(s.page) && file.size() % s.page == 0;
}

// The order the cells lie in from the end of a page down is guessed from what
// is left: the first in the tree's order, the last, or for an index the one
// whose row comes first. The guess that held for the cell before goes first.
class CellOrder {
public:
    // `rows` holds the row of each cell of an index, else nothing.
    CellOrder(std::size_t cells, std::span<const std::size_t> rows) : done_(cells, 0), high_(cells)
    {
        by_row_.resize(rows.size());
        std::iota(by_row_.begin(), by_row_.end(), std::size_t{0});
        std::stable_sort(by_row_.begin(), by_row_.end(), [&](std::size_t a, std::size_t b) { return rows[a] < rows[b]; });
    }
    static constexpr std::uint8_t kListed = 3;
    // The cell of guess `how`, or the number of cells for none.
    std::size_t guess(std::uint8_t how)
    {
        if (how == 0) {
            while (low_ < done_.size() && done_[low_] != 0)
                ++low_;
            return low_;
        }
        if (how == 1) {
            while (high_ > 0 && done_[high_ - 1] != 0)
                --high_;
            return high_ > 0 ? high_ - 1 : done_.size();
        }
        while (row_ < by_row_.size() && done_[by_row_[row_]] != 0)
            ++row_;
        return how == 2 && row_ < by_row_.size() ? by_row_[row_] : done_.size();
    }
    bool take(std::size_t cell)
    {
        if (cell >= done_.size() || done_[cell] != 0)
            return false;
        done_[cell] = 1;
        return true;
    }

private:
    std::vector<char> done_;
    std::vector<std::size_t> by_row_;
    std::size_t low_ = 0, high_ = 0, row_ = 0;
};

inline constexpr std::uint8_t kMarkedRows = 0, kEveryRow = 1, kListedRows = 2;  // of the table, in an index
inline constexpr std::uint8_t kHoleKept = 1, kHeadGiven = 2;  // of a page

// The restorer of a file from its streams.
class Restorer {
public:
    Restorer(const Readers& in, std::span<std::uint8_t> file) : in_(in), file_(file) {}

    bool restore()
    {
        const View header = in_.raw.take(kHeader);
        if (!in_.good() || file_.size() < kHeader)
            return false;
        std::fill(file_.begin(), file_.end(), std::uint8_t{0});
        std::copy(header.begin(), header.end(), file_.begin());
        if (!read_shape(file_, shape_))
            return false;
        used_.assign(file_.size() / shape_.page + 1, 0);
        const std::uint64_t trees = in_.side.varint();
        if (!in_.good() || trees > used_.size())
            return false;
        for (std::uint64_t k = 0; k < trees; ++k)
            if (!tree())
                return false;
        const bool ends = in_.side.flag();
        for (std::size_t p = 1; p < used_.size(); ++p) {
            if (used_[p] != 0 && !ends)
                continue;
            const std::size_t from = used_[p] != 0 ? shape_.used : p == 1 ? kHeader : 0;
            const View left = in_.raw.take(shape_.page - from);
            if (!in_.good())
                return false;
            std::copy(left.begin(), left.end(), file_.begin() + static_cast<std::ptrdiff_t>((p - 1) * shape_.page + from));
        }
        // Nothing is left over but the zeros that fill up `raw` (kAlignment).
        const View over = in_.raw.rest();
        return in_.good() && in_.side.rest().empty() && in_.numbers.rest().empty() && in_.text.rest().empty() && over.size() < kAlignment &&
               std::all_of(over.begin(), over.end(), [](std::uint8_t b) { return b == 0; });
    }

private:
    // The records of a tree one after the other, where each ends, and the numbers of the rows of a table.
    struct Records {
        Bytes bytes;
        std::vector<std::size_t> ends{0};
        std::vector<std::int64_t> numbers;
        std::size_t size() const { return ends.size() - 1; }
        View operator[](std::size_t r) const { return View(bytes).subspan(ends[r], ends[r + 1] - ends[r]); }
    };

    bool page_number(std::uint32_t& number, std::uint64_t given)
    {
        const std::int64_t n = static_cast<std::int64_t>(static_cast<std::uint64_t>(before_) + 1 + static_cast<std::uint64_t>(unfolded(given)));
        if (n < 1 || static_cast<std::uint64_t>(n) >= used_.size() || used_[static_cast<std::size_t>(n)] != 0)
            return false;
        used_[static_cast<std::size_t>(n)] = 1;
        before_ = n;
        number = static_cast<std::uint32_t>(n);
        return true;
    }

    // The pages of a tree, as their numbers of cells give them.
    bool pages(Tree& t)
    {
        const auto visit = [&](const auto& self, int depth) -> bool {
            PageOfTree p;
            const std::uint64_t cells = in_.side.varint();
            if (!in_.good() || cells > shape_.page / 6 || !page_number(p.number, in_.numbers.varint()) || !in_.good())
                return false;
            p.cells = static_cast<std::uint32_t>(cells);
            t.pages.push_back(p);
            if (depth < t.height)
                for (std::uint64_t i = 0; i <= cells; ++i)
                    if (!self(self, depth + 1))
                        return false;
            return true;
        };
        return visit(visit, 0) && arrange(t);
    }

    bool tree()
    {
        Tree t;
        t.kind = in_.side.byte_up_to(kIndex);
        t.height = in_.side.byte_up_to(kMaxHeight);
        if (!in_.good())
            return false;
        if (!pages(t))
            return false;
        // The table before is not asked for again.
        if (t.kind == kTable)
            table_ = {};
        Records records;
        std::vector<std::int64_t> keys;
        std::vector<std::size_t> rows;
        if (t.kind == kIndex) {
            if (!index_records(t, rows, records))
                return false;
        } else {
            if (t.kind == kTable) {
                records.numbers = get_numbers(in_.numbers, t.entries);
                for (std::size_t i = 1; i < records.numbers.size(); ++i)
                    records.numbers[i] = static_cast<std::int64_t>(static_cast<std::uint64_t>(records.numbers[i]) + static_cast<std::uint64_t>(records.numbers[i - 1]) + 1);
                std::size_t inner = 0;
                for (const PageOfTree& p : t.pages)
                    inner += p.inner ? p.cells : 0;
                keys = get_numbers(in_.numbers, inner);
                if (!in_.good())
                    return false;
            }
            // Room for what the tree's own pages hold; where records go on on others, for the most there can be.
            records.bytes.reserve(t.pages.size() * shape_.page);
            records.ends.reserve(t.entries + 1);
            const auto add = [&](std::span<const Field> row) {
                const std::uint64_t size = record_size(row);
                const std::size_t from = records.bytes.size();
                if (size > file_.size() - from)
                    return false;
                if (size > records.bytes.capacity() - from)
                    records.bytes.reserve(file_.size());
                records.bytes.resize(from + static_cast<std::size_t>(size));
                write_record(records.bytes.data() + from, row);
                records.ends.push_back(records.bytes.size());
                return true;
            };
            if (!get_rows(in_, t.entries, file_.size(), add))
                return false;
        }
        if (records.size() != t.entries || !cells(t, keys, rows, records))
            return false;
        if (t.kind == kTable)
            table_ = std::move(records);
        return true;
    }

    // The records of an index of the latest table, and the rows they are of.
    bool index_records(const Tree& t, std::vector<std::size_t>& rows, Records& records)
    {
        const bool sorted = in_.side.flag();
        const std::uint8_t which = in_.side.byte_up_to(kListedRows);
        const bool old = in_.side.flag();
        const std::size_t picks = in_.side.byte();
        const View pick = in_.side.take(picks), how = in_.side.take(picks);
        // Every value takes a byte of the file at least, and every record one more.
        if (!in_.good() || picks == 0 || picks > kMaxPicks || (which == kEveryRow && t.entries != table_.size()) || t.entries > table_.size() ||
            t.entries > file_.size() / (picks + 2) || std::any_of(how.begin(), how.end(), [](std::uint8_t h) { return h > (kFalling | kNoCase); }))
            return false;
        rows.reserve(t.entries);
        if (!sorted || which == kListedRows) {
            for (const std::int64_t r : get_numbers(in_.numbers, t.entries))
                rows.push_back(static_cast<std::size_t>(r));
        } else if (which == kEveryRow) {
            rows.resize(t.entries);
            std::iota(rows.begin(), rows.end(), std::size_t{0});
        } else {
            for (std::size_t r = 0; r < table_.size() && in_.side.good; ++r)
                if (in_.side.flag())
                    rows.push_back(r);
        }
        if (!in_.good() || rows.size() != t.entries)
            return false;
        // The fields of the entries, by row.
        Bytes numbers(rows.size() * 8);
        std::vector<Field> fields(rows.size() * (picks + 1)), row;
        const auto entry = [&](std::size_t i) { return std::span<const Field>(fields).subspan(i * (picks + 1), picks + 1); };
        for (std::size_t i = 0; i < rows.size(); ++i) {
            row.clear();
            if (rows[i] >= table_.size() || !read_record(table_[rows[i]], row))
                return false;
            const std::int64_t number = table_.numbers[rows[i]];
            const Field own{type_of(number, old), &numbers[i * 8]};
            put_whole(&numbers[i * 8], number, length_of(own.type));
            for (std::size_t k = 0; k < picks; ++k) {
                if (pick[k] != kRowNumber && pick[k] >= row.size())
                    return false;
                fields[i * (picks + 1) + k] = pick[k] == kRowNumber ? own : row[pick[k]];
            }
            fields[i * (picks + 1) + picks] = own;
        }
        // All sizes before the sorting, whose time they bound.
        std::uint64_t size = 0;
        for (std::size_t i = 0; i < rows.size(); ++i)
            if ((size += record_size(entry(i))) > file_.size())
                return false;
        std::vector<std::size_t> order(rows.size());
        std::iota(order.begin(), order.end(), std::size_t{0});
        if (sorted)
            std::sort(order.begin(), order.end(), [&](std::size_t a, std::size_t b) {
                for (std::size_t k = 0; k < picks; ++k)
                    if (const int c = compare(fields[a * (picks + 1) + k], fields[b * (picks + 1) + k], (how[k] & kNoCase) != 0); c != 0)
                        return ((how[k] & kFalling) != 0) == (c > 0);
                return a < b;
            });
        records.bytes.resize(static_cast<std::size_t>(size));
        records.ends.reserve(rows.size() + 1);
        std::vector<std::size_t> sorted_rows(rows.size());
        for (std::size_t i = 0; i < order.size(); ++i) {
            sorted_rows[i] = rows[order[i]];
            write_record(records.bytes.data() + records.ends.back(), entry(order[i]));
            records.ends.push_back(records.ends.back() + static_cast<std::size_t>(record_size(entry(order[i]))));
        }
        rows = std::move(sorted_rows);
        return true;
    }

    // Writes the cells of the pages of `t`.
    bool cells(const Tree& t, const std::vector<std::int64_t>& keys, const std::vector<std::size_t>& rows, const Records& records)
    {
        const std::vector<std::size_t>& ends = records.ends;
        const bool table = t.kind == kTable;
        const std::size_t page = shape_.page;
        // The records that go on on other pages, and those pages.
        std::vector<std::uint32_t> first_page(t.entries, 0);
        std::uint64_t chained = 0;
        for (std::size_t e = 0; e < t.entries; ++e)
            chained += shape_.overflow(ends[e + 1] - ends[e], table);
        if (chained >= used_.size())
            return false;
        const std::vector<std::int64_t> chain = get_numbers(in_.numbers, static_cast<std::size_t>(chained));
        const bool tails = chained != 0 && in_.side.flag();
        if (!in_.good())
            return false;
        for (std::size_t e = 0, c = 0; e < t.entries; ++e) {
            const std::uint64_t size = ends[e + 1] - ends[e];
            std::size_t from = ends[e] + static_cast<std::size_t>(shape_.local(size, table));
            std::uint8_t* link = nullptr;
            for (std::uint64_t left = shape_.overflow(size, table); left > 0; --left) {
                std::uint32_t number = 0;
                if (!page_number(number, folded(chain[c++])))
                    return false;
                if (link == nullptr)
                    first_page[e] = number;
                else
                    put32(link, number);
                link = file_.data() + (std::size_t{number} - 1) * page;
                const std::size_t here = std::min(shape_.used - 4, ends[e + 1] - from);
                std::memcpy(link + 4, records.bytes.data() + from, here);
                from += here;
                if (left == 1 && tails && in_.side.flag()) {
                    const View tail = in_.raw.take(shape_.used - 4 - here);
                    std::copy(tail.begin(), tail.end(), link + 4 + here);
                }
            }
        }
        const View order = in_.side.take(t.entry.size());
        if (!in_.good() || std::any_of(order.begin(), order.end(), [](std::uint8_t how) { return how > CellOrder::kListed; }))
            return false;
        std::vector<std::uint64_t> listed(static_cast<std::size_t>(std::count(order.begin(), order.end(), CellOrder::kListed)));
        for (std::uint64_t& l : listed)
            l = in_.numbers.varint();
        std::uint64_t gaps = in_.numbers.varint(), gap_at = gaps != 0 ? in_.numbers.varint() : 0, gap = gaps != 0 ? in_.numbers.varint() : 0;
        const bool pads = in_.side.flag();
        std::size_t cell = 0, list = 0, key = 0;
        std::vector<std::size_t> at, rows_here;
        for (const PageOfTree& p : t.pages) {
            const std::size_t start = p.number == 1 ? kHeader : 0;
            std::uint8_t* const base = file_.data() + (std::size_t{p.number} - 1) * page;
            std::uint8_t* const head = base + start;
            head[0] = table ? (p.inner ? 5 : 13) : (p.inner ? 2 : 10);
            const std::size_t array = start + (p.inner ? 12 : 8), array_end = array + std::size_t{p.cells} * 2;
            if (array_end > shape_.used)
                return false;
            rows_here.clear();
            if (t.kind == kIndex)
                for (std::size_t i = 0; i < p.cells; ++i)
                    rows_here.push_back(rows[t.entry[p.first + i]]);
            CellOrder guesses(p.cells, rows_here);
            std::size_t end = shape_.used;
            for (std::size_t n = 0; n < p.cells; ++n, ++cell) {
                const std::size_t i = order[cell] == CellOrder::kListed ? static_cast<std::size_t>(std::min<std::uint64_t>(listed[list++], p.cells)) : guesses.guess(order[cell]);
                if (!guesses.take(i))
                    return false;
                const std::size_t e = t.entry[p.first + i];
                if (gaps != 0 && gap_at == 0) {
                    const View left = in_.raw.take(gap);
                    if (!in_.good() || gap > end - array_end)
                        return false;
                    end -= left.size();
                    std::copy(left.begin(), left.end(), base + end);
                    if (--gaps != 0) {
                        gap_at = in_.numbers.varint();
                        gap = in_.numbers.varint();
                        if (gap_at == 0)
                            return false;
                    }
                }
                if (gap_at != 0)
                    --gap_at;
                // The cell: a child, the size of its record, the number of its row, the record.
                std::array<std::uint8_t, 32> before;
                std::uint8_t* b = before.data();
                if (p.inner) {
                    put32(b, t.child[p.children + i]);
                    b += 4;
                }
                const std::uint64_t size = ends[e + 1] - ends[e];
                std::size_t local = 0;
                if (table && p.inner) {
                    b = put_big(b, static_cast<std::uint64_t>(records.numbers[e]) + static_cast<std::uint64_t>(keys[key + i]));
                } else {
                    b = put_big(b, size);
                    if (table)
                        b = put_big(b, static_cast<std::uint64_t>(records.numbers[e]));
                    local = static_cast<std::size_t>(shape_.local(size, table));
                }
                const auto lead = static_cast<std::size_t>(b - before.data());
                const std::size_t whole = lead + local + (local != 0 && local < size ? 4 : 0), taken = std::max<std::size_t>(whole, 4);
                if (taken > end - array_end)
                    return false;
                end -= taken;
                std::memcpy(base + end, before.data(), lead);
                if (local != 0)
                    std::memcpy(base + end + lead, records.bytes.data() + ends[e], local);
                if (whole > lead + local)
                    put32(base + end + lead + local, first_page[e]);
                if (pads && taken > whole) {
                    const View pad = in_.raw.take(taken - whole);
                    std::copy(pad.begin(), pad.end(), base + end + whole);
                }
                put16(base + array + i * 2, static_cast<std::uint32_t>(end));
            }
            if (table && p.inner)
                key += p.cells;
            if (p.inner)
                put32(head + 8, t.child[p.children + p.cells]);
            const std::uint8_t about = in_.side.byte_up_to(kHoleKept | kHeadGiven);
            if ((about & kHoleKept) != 0) {
                const std::uint64_t skipped = in_.side.varint();
                const View hole = in_.raw.take(in_.side.varint());
                if (!in_.good() || skipped > end - array_end || hole.size() > end - array_end - skipped)
                    return false;
                std::copy(hole.begin(), hole.end(), base + array_end + skipped);
            }
            std::uint64_t free = 0, content = 0, fragments = 0;
            if ((about & kHeadGiven) != 0) {
                free = in_.side.varint();
                content = in_.side.varint();
                fragments = in_.side.varint();
            }
            if (!in_.good() || free > 65535 || content > 65535 || fragments > 255)
                return false;
            put16(head + 1, static_cast<std::uint32_t>(free));
            put16(head + 3, p.cells);
            put16(head + 5, static_cast<std::uint32_t>(end - static_cast<std::size_t>(content)));
            head[7] = static_cast<std::uint8_t>(fragments);
        }
        return gaps == 0;
    }

    Readers in_;
    std::span<std::uint8_t> file_;
    Shape shape_;
    std::vector<char> used_;     // the pages written so far, by number
    std::int64_t before_ = 0;    // the number of the page before
    Records table_;              // the latest, which the indexes after it are of
};

// What restoring a database takes: the bytes held besides its streams, about,
// and the values and rows written, the values of indexes apart, which are sorted.
struct Work {
    std::uint64_t held = 0, values = 0, sorted = 0;
};

// The writer of the streams of a file.
class Opener {
public:
    explicit Opener(View file, const SizeOf& size_of = {}) : file_(file), size_of_(size_of) {}

    // Writes the streams of the file, or with `trees_only` those of its trees alone.
    bool open(Streams& out, bool trees_only = false)
    {
        if (!read_shape(file_, shape_))
            return false;
        used_.assign(file_.size() / shape_.page + 1, 0);
        out.raw.assign(file_.begin(), file_.begin() + kHeader);
        // The first tree lists the others: kind, name, table, first page.
        Parsed trees;
        if (!read_tree(1, trees) || trees.tree.kind != kTable)
            return false;
        struct Listed {
            std::uint32_t root;
            std::size_t name, table;  // the fields
        };
        std::vector<Listed> listed;
        const Rows& schema = trees.rows;
        for (std::size_t r = 0; r < schema.size(); ++r) {
            const std::span<const Field> row = schema[r];
            if (row.size() < 5 || !is_whole(row[3].type) || whole_of(row[3]) < 1)
                continue;
            if (whole_of(row[3]) > static_cast<std::int64_t>(used_.size()))
                return false;
            listed.push_back({static_cast<std::uint32_t>(whole_of(row[3])), schema.first[r] + 1, schema.first[r] + 2});
        }
        // Each table with its indexes after it, then the trees of no table.
        std::vector<std::vector<std::size_t>> groups;
        std::vector<std::size_t> alone;
        std::map<std::string, std::size_t> by_name;  // the tables' groups
        std::size_t count = 1;
        for (const bool tables : {true, false})
            for (std::size_t k = 0; k < listed.size(); ++k) {
                if (listed[k].root >= used_.size() || is_table(listed[k].root) != tables)
                    continue;
                ++count;
                if (tables) {
                    by_name.insert_or_assign(name_of(schema.fields[listed[k].name]), groups.size());
                    groups.push_back({k});
                } else if (const auto hit = by_name.find(name_of(schema.fields[listed[k].table])); hit != by_name.end()) {
                    groups[hit->second].push_back(k);
                } else {
                    alone.push_back(k);
                }
            }
        write_varint(out.side, count);
        // Streams that grow far beyond the file are given up.
        const auto put = [&](Parsed& t, const Parsed* of) {
            return put_tree(out, t, of) && out.side.size() + out.numbers.size() + out.text.size() + out.raw.size() <= max_databases_transformed(file_.size());
        };
        if (!put(trees, nullptr))
            return false;
        for (const std::vector<std::size_t>& group : groups) {
            Parsed table;
            if (!read_tree(listed[group[0]].root, table) || !put(table, nullptr))
                return false;
            for (std::size_t n = 1; n < group.size(); ++n) {
                Parsed index;
                if (!read_tree(listed[group[n]].root, index) || !put(index, &table))
                    return false;
            }
        }
        for (const std::size_t k : alone) {
            Parsed t;
            if (!read_tree(listed[k].root, t) || !put(t, nullptr))
                return false;
        }
        if (trees_only)
            return true;
        // The pages of no tree, and the unused ends of the others where they hold anything.
        const auto rest = [&](std::size_t p) {
            const std::size_t from = used_[p] != 0 ? shape_.used : p == 1 ? kHeader : 0;
            return file_.subspan((p - 1) * shape_.page + from, shape_.page - from);
        };
        bool ends = false;
        for (std::size_t p = 1; p < used_.size(); ++p)
            ends = ends || (used_[p] != 0 && holds_any(rest(p)));
        out.side.push_back(ends);
        for (std::size_t p = 1; p < used_.size(); ++p)
            if (used_[p] == 0 || ends)
                out.raw.insert(out.raw.end(), rest(p).begin(), rest(p).end());
        return true;
    }
    // What restoring the file takes, once it is open.
    const Work& work() const { return work_; }
    // Whether any of its tables is written as records, once it is open.
    bool any_records() const { return any_records_; }
    // How many pages of trees were read, also where it does not open.
    std::uint64_t pages_read() const { return static_cast<std::uint64_t>(std::count(used_.begin(), used_.end(), char{1})); }
    // The number of the last page of a tree, once it is open.
    std::size_t last_page() const
    {
        return static_cast<std::size_t>(std::find_if(used_.rbegin(), used_.rend(), [](char c) { return c != 0; }).base() - used_.begin()) - 1;
    }

private:
    static bool holds_any(View v)
    {
        return std::any_of(v.begin(), v.end(), [](std::uint8_t b) { return b != 0; });
    }

    struct Cell {
        std::size_t at = 0, size = 0, whole = 0;  // on its page: where, the bytes it takes, and those it fills
    };
    struct Parsed {
        Tree tree;
        std::vector<Cell> cells;
        std::vector<std::int64_t> numbers;  // of the rows of a table
        std::vector<std::int64_t> keys;     // of the inner pages of a table
        Rows rows;
        std::vector<std::uint32_t> chain;   // the pages records go on on, by record
        std::vector<View> tails;            // what is left of the last page of each such record
        std::deque<Bytes> joined;           // those records
    };

    // The name of a table as SQLite compares it: capitals are small letters.
    static std::string name_of(const Field& f)
    {
        std::string name(f.data, f.data + length_of(f.type));
        for (char& c : name)
            c = static_cast<char>(c >= 'A' && c <= 'Z' ? c + 32 : c);
        return name;
    }

    std::uint8_t kind_of(std::uint32_t page) const { return file_[(std::size_t{page} - 1) * shape_.page + (page == 1 ? kHeader : 0)]; }
    bool is_table(std::uint32_t page) const { return kind_of(page) == 13 || kind_of(page) == 5; }

    bool read_tree(std::uint32_t root, Parsed& t)
    {
        if (root < 1 || root >= used_.size())
            return false;
        const bool table = is_table(root);
        t.tree.kind = table ? kTable : kOwnRows;
        t.tree.height = -1;
        // First the pages, each before its children.
        const auto visit = [&](const auto& self, std::uint32_t number, int depth) -> bool {
            if (number < 1 || number >= used_.size() || used_[number] != 0 || depth > kMaxHeight)
                return false;
            used_[number] = 1;
            const std::uint8_t kind = kind_of(number);
            const bool inner = kind == 5 || kind == 2;
            if (kind != (table ? (inner ? 5 : 13) : (inner ? 2 : 10)))
                return false;
            if (!inner) {
                if (t.tree.height < 0)
                    t.tree.height = depth;
                if (t.tree.height != depth)
                    return false;
            }
            const std::uint8_t* const base = file_.data() + (std::size_t{number} - 1) * shape_.page;
            const std::uint8_t* const head = base + (number == 1 ? kHeader : 0);
            const std::uint32_t cells = get16(head + 3);
            if (cells > shape_.page / 6)
                return false;
            t.tree.pages.push_back({number, inner, cells, 0, 0});
            if (!inner)
                return true;
            for (std::uint32_t i = 0; i < cells; ++i) {
                const std::uint32_t at = get16(head + 12 + i * 2);
                if (at + 4 > shape_.page || !self(self, get32(base + at), depth + 1))
                    return false;
            }
            return self(self, get32(head + 8), depth + 1);
        };
        if (!visit(visit, root, 0) || !arrange(t.tree))
            return false;
        // Then the cells, and their records in the tree's order.
        struct Place {
            std::size_t page = 0, cell = 0;
        };
        std::vector<Place> places(t.tree.entries);
        t.cells.resize(t.tree.entry.size());
        for (std::size_t p = 0; p < t.tree.pages.size(); ++p) {
            const PageOfTree& page = t.tree.pages[p];
            const std::uint8_t* const base = file_.data() + (std::size_t{page.number} - 1) * shape_.page;
            const std::size_t array = (page.number == 1 ? kHeader : 0) + (page.inner ? 12 : 8);
            if (array + std::size_t{page.cells} * 2 > shape_.page)
                return false;
            for (std::size_t i = 0; i < page.cells; ++i) {
                Cell& c = t.cells[page.first + i];
                c.at = get16(base + array + i * 2);
                if (c.at < array + std::size_t{page.cells} * 2)
                    return false;
                if (!table || !page.inner) {
                    places[t.tree.entry[page.first + i]] = {p, page.first + i};
                    continue;
                }
                std::size_t at = c.at + 4;
                std::uint64_t key = 0;
                if (at > shape_.page || !read_big({base, shape_.page}, at, key))
                    return false;
                c.whole = at - c.at;
                c.size = c.whole;
                t.keys.push_back(static_cast<std::int64_t>(key));
            }
        }
        for (const Place& place : places) {
            const PageOfTree& page = t.tree.pages[place.page];
            Cell& c = t.cells[place.cell];
            const View bytes = file_.subspan((std::size_t{page.number} - 1) * shape_.page, shape_.used);
            std::size_t at = c.at + (page.inner ? 4 : 0);
            std::uint64_t size = 0, number = 0;
            if (!read_big(bytes, at, size) || (table && !read_big(bytes, at, number)) || size > file_.size())
                return false;
            if (table)
                t.numbers.push_back(static_cast<std::int64_t>(number));
            const auto local = static_cast<std::size_t>(shape_.local(size, table));
            if (at > shape_.used || local + (local < size ? 4 : 0) > shape_.used - at)
                return false;
            View record = bytes.subspan(at, local);
            at += local;
            if (local < size) {
                Bytes& whole = t.joined.emplace_back(record.begin(), record.end());
                std::uint32_t next = get32(&bytes[at]);
                at += 4;
                while (whole.size() < size) {
                    if (next < 1 || next >= used_.size() || used_[next] != 0)
                        return false;
                    used_[next] = 1;
                    t.chain.push_back(next);
                    const View on = file_.subspan((std::size_t{next} - 1) * shape_.page, shape_.used);
                    const std::size_t here = std::min(shape_.used - 4, static_cast<std::size_t>(size) - whole.size());
                    whole.insert(whole.end(), on.begin() + 4, on.begin() + 4 + static_cast<std::ptrdiff_t>(here));
                    next = get32(on.data());
                    if (whole.size() == size)
                        t.tails.push_back(on.subspan(4 + here));
                }
                record = whole;
            }
            c.whole = at - c.at;
            c.size = std::max<std::size_t>(c.whole, 4);
            if (!read_record(record, t.rows.fields))
                return false;
            t.rows.first.push_back(t.rows.fields.size());
        }
        return true;
    }

    // The columns of `of` that the entries of `t` are, and the rows they come
    // from, by number; false when they are not columns of it.
    static bool find_picks(const Parsed& t, const Parsed& of, std::vector<std::uint8_t>& picks, std::vector<std::size_t>& rows, bool& old)
    {
        const std::size_t width = t.rows.size() != 0 ? t.rows[0].size() : 0;
        if (width < 2 || width - 1 > kMaxPicks || !std::is_sorted(of.numbers.begin(), of.numbers.end()))
            return false;
        std::vector<std::vector<std::uint8_t>> may(width - 1);
        old = false;
        for (std::size_t e = 0; e < t.rows.size(); ++e) {
            const std::span<const Field> entry = t.rows[e];
            if (entry.size() != width || !is_whole(entry.back().type))
                return false;
            const std::int64_t number = whole_of(entry.back());
            const auto hit = std::lower_bound(of.numbers.begin(), of.numbers.end(), number);
            if (hit == of.numbers.end() || *hit != number)
                return false;
            old = old || (entry.back().type == 1 && (number == 0 || number == 1));
            rows.push_back(static_cast<std::size_t>(hit - of.numbers.begin()));
            const std::span<const Field> row = of.rows[rows.back()];
            for (std::size_t k = 0; k + 1 < width; ++k) {
                const Field& f = entry[k];
                const auto is = [&](std::uint8_t c) {
                    if (c == kRowNumber)
                        return is_whole(f.type) && whole_of(f) == number;
                    return c < row.size() && row[c].type == f.type && (length_of(f.type) == 0 || std::memcmp(row[c].data, f.data, static_cast<std::size_t>(length_of(f.type))) == 0);
                };
                if (e == 0) {
                    for (std::size_t c = 0; c < std::min<std::size_t>(row.size(), kMaxPicks); ++c)
                        if (is(static_cast<std::uint8_t>(c)))
                            may[k].push_back(static_cast<std::uint8_t>(c));
                    if (is(kRowNumber))
                        may[k].push_back(kRowNumber);
                } else {
                    std::erase_if(may[k], [&](std::uint8_t c) { return !is(c); });
                }
                if (may[k].empty())
                    return false;
            }
        }
        for (const std::vector<std::uint8_t>& m : may)
            picks.push_back(m[0]);
        return true;
    }

    // How each column is sorted; false when the entries are not sorted in one of our ways.
    static bool find_sorting(const Parsed& t, const std::vector<std::size_t>& rows, std::vector<std::uint8_t>& how)
    {
        const std::size_t picks = how.size(), n = t.rows.size();
        std::vector<char> tied(n, 1);  // with the entry before, in the columns so far
        for (std::size_t k = 0; k < picks; ++k) {
            bool found = false;
            for (const std::uint8_t h : {std::uint8_t{0}, kFalling, kNoCase, static_cast<std::uint8_t>(kFalling | kNoCase)}) {
                found = true;
                for (std::size_t e = 1; e < n && found; ++e)
                    if (tied[e] != 0)
                        if (const int c = compare(t.rows[e - 1][k], t.rows[e][k], (h & kNoCase) != 0); c != 0)
                            found = ((h & kFalling) != 0) == (c > 0);
                if (found) {
                    how[k] = h;
                    break;
                }
            }
            if (!found)
                return false;
            for (std::size_t e = 1; e < n; ++e)
                tied[e] = tied[e] != 0 && compare(t.rows[e - 1][k], t.rows[e][k], (how[k] & kNoCase) != 0) == 0;
        }
        for (std::size_t e = 1; e < n; ++e)
            if (tied[e] != 0 && rows[e - 1] >= rows[e])
                return false;
        return true;
    }

    bool put_tree(Streams& out, Parsed& t, const Parsed* of)
    {
        std::vector<std::uint8_t> picks;
        std::vector<std::size_t> rows;
        bool old = false;
        if (of != nullptr && find_picks(t, *of, picks, rows, old))
            t.tree.kind = kIndex;
        else
            rows.clear();
        out.side.push_back(t.tree.kind);
        out.side.push_back(static_cast<std::uint8_t>(t.tree.height));
        for (const PageOfTree& p : t.tree.pages) {
            write_varint(out.side, p.cells);
            write_varint(out.numbers, folded(static_cast<std::int64_t>(p.number) - before_ - 1));
            before_ = p.number;
        }
        if (t.tree.kind == kIndex) {
            std::vector<std::uint8_t> how(picks.size(), 0);
            const bool sorted = find_sorting(t, rows, how);
            // Rows of one in eight or fewer are listed, others marked.
            const std::uint8_t which = rows.size() == of->rows.size() ? kEveryRow : rows.size() < of->rows.size() / 8 ? kListedRows : kMarkedRows;
            for (const std::uint8_t b : {std::uint8_t{sorted}, which, std::uint8_t{old}, static_cast<std::uint8_t>(picks.size())})
                out.side.push_back(b);
            out.side.insert(out.side.end(), picks.begin(), picks.end());
            out.side.insert(out.side.end(), how.begin(), how.end());
            if (!sorted) {
                put_numbers(out.numbers, std::vector<std::int64_t>(rows.begin(), rows.end()));
            } else if (which == kListedRows) {
                std::vector<std::int64_t> listed(rows.begin(), rows.end());
                std::sort(listed.begin(), listed.end());
                put_numbers(out.numbers, listed);
            } else if (which == kMarkedRows) {
                Bytes marks(of->rows.size(), 0);
                for (const std::size_t r : rows)
                    marks[r] = 1;
                out.side.insert(out.side.end(), marks.begin(), marks.end());
            }
        } else {
            if (t.tree.kind == kTable) {
                std::vector<std::int64_t> steps = t.numbers;
                for (std::size_t i = steps.size(); i-- > 1;)
                    steps[i] = static_cast<std::int64_t>(static_cast<std::uint64_t>(t.numbers[i]) - static_cast<std::uint64_t>(t.numbers[i - 1]) - 1);
                put_numbers(out.numbers, steps);
                std::vector<std::int64_t> keys;
                std::size_t key = 0;
                for (const PageOfTree& p : t.tree.pages)
                    for (std::size_t i = 0; p.inner && i < p.cells; ++i)
                        keys.push_back(static_cast<std::int64_t>(static_cast<std::uint64_t>(t.keys[key++]) - static_cast<std::uint64_t>(t.numbers[t.tree.entry[p.first + i]])));
                put_numbers(out.numbers, keys);
            }
            any_records_ = put_rows(out, t.rows, size_of_) || any_records_;
        }
        return put_cells(out, t, rows);
    }

    // Counts what the restorer holds of `t`: of a table until the next, its
    // records and two numbers for each; of each tree while it is written, its
    // records, or the pages it makes room for, and some numbers for each; the
    // places of its columns, or of an index its values.
    void count(const Parsed& t)
    {
        const std::uint64_t rows = t.rows.size(), values = t.rows.fields.size(), pages = std::uint64_t{t.tree.pages.size()} * shape_.page;
        std::uint64_t records = 0;
        std::size_t width = 0;
        for (std::size_t r = 0; r < t.rows.size(); ++r) {
            records += record_size(t.rows[r]);
            width = std::max(width, t.rows[r].size());
        }
        const bool index = t.tree.kind == kIndex;
        const std::uint64_t kept = (index ? records : records > pages ? pages + file_.size() : pages) + rows * 16;
        if (!index)
            table_ = 0;
        work_.held = std::max(work_.held, table_ + kept + rows * 48 + (index ? values * sizeof(Field) : width * (sizeof(Column) + 32)));
        if (!index)
            table_ = kept;
        (index ? work_.sorted : work_.values) += values + (index ? 0 : rows);
    }

    bool put_cells(Streams& out, const Parsed& t, const std::vector<std::size_t>& rows)
    {
        count(t);
        std::vector<std::int64_t> chain;
        for (const std::uint32_t p : t.chain) {
            chain.push_back(static_cast<std::int64_t>(p) - before_ - 1);
            before_ = p;
        }
        put_numbers(out.numbers, chain);
        if (!chain.empty()) {
            const bool tails = std::any_of(t.tails.begin(), t.tails.end(), holds_any);
            out.side.push_back(tails);
            for (std::size_t k = 0; tails && k < t.tails.size(); ++k) {
                out.side.push_back(holds_any(t.tails[k]));
                if (holds_any(t.tails[k]))
                    out.raw.insert(out.raw.end(), t.tails[k].begin(), t.tails[k].end());
            }
        }
        // What the pages say beside the cells; the bytes of unused places go to `raw` in the order the restorer meets them.
        const auto bytes_of = [&](const PageOfTree& p) { return file_.subspan((std::size_t{p.number} - 1) * shape_.page, shape_.used); };
        bool pads = false;
        for (const PageOfTree& p : t.tree.pages)
            for (std::size_t i = 0; i < p.cells; ++i) {
                const Cell& c = t.cells[p.first + i];
                if (c.at > shape_.used || c.size > shape_.used - c.at)
                    return false;
                pads = pads || holds_any(bytes_of(p).subspan(c.at + c.whole, c.size - c.whole));
            }
        Bytes order, heads, listed, gaps;
        std::uint64_t gap_count = 0, since = 0;
        std::vector<std::size_t> lying, rows_here;
        for (const PageOfTree& p : t.tree.pages) {
            const View bytes = bytes_of(p);
            const std::size_t start = p.number == 1 ? kHeader : 0, array_end = start + (p.inner ? 12 : 8) + std::size_t{p.cells} * 2;
            lying.resize(p.cells);
            std::iota(lying.begin(), lying.end(), std::size_t{0});
            std::stable_sort(lying.begin(), lying.end(), [&](std::size_t a, std::size_t b) { return t.cells[p.first + a].at > t.cells[p.first + b].at; });
            rows_here.clear();
            if (!rows.empty())
                for (std::size_t i = 0; i < p.cells; ++i)
                    rows_here.push_back(rows[t.tree.entry[p.first + i]]);
            CellOrder guesses(p.cells, rows_here);
            std::size_t end = shape_.used;
            for (const std::size_t i : lying) {
                const Cell& c = t.cells[p.first + i];
                std::uint8_t how = CellOrder::kListed;
                const std::uint8_t last = order.empty() ? std::uint8_t{0} : order.back();
                if (last != CellOrder::kListed && guesses.guess(last) == i)
                    how = last;
                for (std::uint8_t h = 0; h < CellOrder::kListed && how == CellOrder::kListed; ++h)
                    if (guesses.guess(h) == i)
                        how = h;
                order.push_back(how);
                if (how == CellOrder::kListed)
                    write_varint(listed, i);
                if (!guesses.take(i) || c.at + c.size > end)
                    return false;
                if (const std::size_t gap = end - c.at - c.size; gap != 0) {
                    ++gap_count;
                    write_varint(gaps, since);
                    write_varint(gaps, gap);
                    since = 0;
                    out.raw.insert(out.raw.end(), bytes.begin() + static_cast<std::ptrdiff_t>(c.at + c.size), bytes.begin() + static_cast<std::ptrdiff_t>(end));
                }
                ++since;
                if (pads)
                    out.raw.insert(out.raw.end(), bytes.begin() + static_cast<std::ptrdiff_t>(c.at + c.whole), bytes.begin() + static_cast<std::ptrdiff_t>(c.at + c.size));
                end = c.at;
            }
            const View hole = bytes.subspan(array_end, end - array_end);
            const std::uint8_t* const head = bytes.data() + start;
            const std::uint32_t free = get16(head + 1), content = static_cast<std::uint32_t>(end - get16(head + 5)) & 65535, fragments = head[7];
            const bool given = free != 0 || content != 0 || fragments != 0;
            heads.push_back(static_cast<std::uint8_t>((holds_any(hole) ? kHoleKept : 0) | (given ? kHeadGiven : 0)));
            if (holds_any(hole)) {
                const auto some = [](std::uint8_t b) { return b != 0; };
                const auto first = std::find_if(hole.begin(), hole.end(), some);
                const auto last = std::find_if(hole.rbegin(), hole.rend(), some).base();
                write_varint(heads, static_cast<std::uint64_t>(first - hole.begin()));
                write_varint(heads, static_cast<std::uint64_t>(last - first));
                out.raw.insert(out.raw.end(), first, last);
            }
            if (given)
                for (const std::uint32_t v : {free, content, fragments})
                    write_varint(heads, v);
        }
        out.side.insert(out.side.end(), order.begin(), order.end());
        out.side.push_back(pads);
        out.side.insert(out.side.end(), heads.begin(), heads.end());
        out.numbers.insert(out.numbers.end(), listed.begin(), listed.end());
        write_varint(out.numbers, gap_count);
        out.numbers.insert(out.numbers.end(), gaps.begin(), gaps.end());
        return true;
    }

    View file_;
    SizeOf size_of_;
    Shape shape_;
    std::vector<char> used_;
    std::int64_t before_ = 0;
    Work work_;
    std::uint64_t table_ = 0;  // held of the latest table
    bool any_records_ = false;
};

}  // namespace database_detail

// A database in the input, and the sizes of its streams in the transformed input.
struct DatabaseEntry {
    std::uint64_t offset = 0, size = 0;
    std::array<std::uint64_t, database_detail::kStreams> streams{};
    std::uint64_t opened() const { return streams[0] + streams[1] + streams[2] + streams[3]; }
};
struct DatabaseTransform {
    std::vector<DatabaseEntry> databases;
    std::vector<std::uint8_t> transformed;
    std::vector<std::uint64_t> member_starts;  // those of the input, moved into the transformed input
    std::uint64_t held = 0, values = 0, sorted = 0;  // the most any takes to restore, and the values of all (database_detail::Work)
};

// Restores a database from its streams, which stand one after the other in `opened`.
inline bool restore_database(std::span<const std::uint8_t> opened, const DatabaseEntry& e, std::span<std::uint8_t> file)
{
    database_detail::Readers in;
    std::size_t at = 0;
    std::array<database_detail::Reader*, database_detail::kStreams> readers{&in.side, &in.numbers, &in.text, &in.raw};
    for (std::size_t k = 0; k < readers.size(); ++k) {
        if (e.streams[k] > opened.size() - at)
            return false;
        *readers[k] = database_detail::Reader(opened.subspan(at, static_cast<std::size_t>(e.streams[k])));
        at += static_cast<std::size_t>(e.streams[k]);
    }
    return database_detail::Restorer(in, file).restore();
}

namespace database_detail {

// Of each of the databases at `places` (where, how long and with how large
// pages), how much of 256 parts stands in `data` once more outside them all, as
// the pages of one do in its log or in a copy: a few places on each page, where
// it holds something, are looked for.
struct PlaceOfFile {
    std::uint64_t offset = 0, size = 0, page = 0;
};
inline std::vector<std::uint32_t> found_outside(View data, const std::vector<PlaceOfFile>& places)
{
    constexpr std::size_t kLong = 32, kFilterBits = 22;
    constexpr std::uint64_t kFactor = 0x9E3779B97F4A7C15u;
    std::uint64_t last = 1;  // the factor of the byte that leaves
    for (std::size_t k = 1; k < kLong; ++k)
        last *= kFactor;
    struct Sample {
        std::uint64_t hash;
        std::uint32_t of;
        bool found;
    };
    std::vector<Sample> samples;
    for (std::size_t f = 0; f < places.size(); ++f)
        for (std::uint64_t quarter = places[f].page / 4, end = quarter; end <= places[f].size; end += quarter) {
            // Not the last bytes of a page, which extensions keep for themselves.
            const View here = data.subspan(static_cast<std::size_t>(places[f].offset + end) - kLong - 16, kLong);
            if (std::all_of(here.begin(), here.end(), [&](std::uint8_t b) { return b == here[0]; }))
                continue;
            std::uint64_t hash = 0;
            for (const std::uint8_t b : here)
                hash = hash * kFactor + b;
            samples.push_back({hash, static_cast<std::uint32_t>(f), false});
        }
    std::sort(samples.begin(), samples.end(), [](const Sample& a, const Sample& b) { return a.hash < b.hash; });
    std::vector<char> filter(std::size_t{1} << kFilterBits, 0);
    const auto slot = [](std::uint64_t hash) { return static_cast<std::size_t>((hash ^ hash >> 29) * kFactor >> (64 - kFilterBits)); };
    for (const Sample& p : samples)
        filter[slot(p.hash)] = 1;
    std::uint64_t from = 0;
    for (std::size_t f = 0; f <= places.size(); ++f) {
        const View between = data.subspan(static_cast<std::size_t>(from), static_cast<std::size_t>((f < places.size() ? places[f].offset : data.size()) - from));
        std::uint64_t hash = 0;
        for (std::size_t i = 0; i < between.size(); ++i) {
            if (i >= kLong)
                hash -= between[i - kLong] * last;
            hash = hash * kFactor + between[i];
            if (i + 1 < kLong || filter[slot(hash)] == 0)
                continue;
            for (auto hit = std::lower_bound(samples.begin(), samples.end(), hash, [](const Sample& p, std::uint64_t h) { return p.hash < h; });
                 hit != samples.end() && hit->hash == hash && !hit->found; ++hit)
                hit->found = true;
        }
        if (f < places.size())
            from = places[f].offset + places[f].size;
    }
    std::vector<std::uint64_t> all(places.size(), 0), found(places.size(), 0);
    for (const Sample& p : samples) {
        ++all[p.of];
        found[p.of] += p.found ? 1 : 0;
    }
    std::vector<std::uint32_t> parts(places.size(), 0);
    for (std::size_t f = 0; f < places.size(); ++f)
        parts[f] = all[f] == 0 ? 0 : static_cast<std::uint32_t>(found[f] * 256 / all[f]);
    return parts;
}

}  // namespace database_detail

// The databases of `data` that come back exactly and whose streams pack no
// larger than they do, by `size_of` (none: all), and the input with their
// streams in their place. None is taken across one of `member_starts`.
inline DatabaseTransform transform_databases(std::span<const std::uint8_t> data, const std::vector<std::uint64_t>& member_starts, const database_detail::SizeOf& size_of = {})
{
    using namespace database_detail;
    DatabaseTransform out;
    struct Opened {
        DatabaseEntry entry;
        std::uint64_t page = 0;
        Bytes streams;
        Work work;
        std::array<std::uint64_t, 2> packed{};  // the file and the streams, by `size_of`
    };
    std::vector<Opened> opened;
    std::uint64_t in_vain = 0;  // bytes of the pages read that were no database to open
    const std::string_view all(reinterpret_cast<const char*>(data.data()), data.size());
    for (std::size_t at = 0; (at = all.find(kMagic, at)) != std::string_view::npos;) {
        const std::size_t here = at++;
        if (data.size() - here < 512)
            break;
        std::uint64_t limit = data.size();
        if (const auto next_start = std::upper_bound(member_starts.begin(), member_starts.end(), std::uint64_t{here}); next_start != member_starts.end())
            limit = std::min(limit, *next_start);
        const std::uint8_t* const h = data.data() + here;
        const std::uint64_t page = get16(h + 16) == 1 ? 65536 : get16(h + 16);
        if (page < 512)
            continue;
        // The number of pages; versions that did not write it leave another number behind.
        const bool counted = get32(h + 28) != 0 && get32(h + 24) == get32(h + 92);
        std::uint64_t size = counted ? get32(h + 28) * page : (limit - here) / page * page;
        if (size == 0 || size > limit - here)
            continue;
        // Of an input full of headers and nothing behind them, not every one is tried.
        if (in_vain > data.size() * 8)
            break;
        const auto opens = [&](Opener& opener, Streams& streams, bool trees_only = false) {
            const bool good = opener.open(streams, trees_only);
            in_vain += good ? 0 : opener.pages_read() * page;
            return good;
        };
        if (!counted) {
            // Up to the last page that its trees reach: other files may follow.
            Opener opener(data.subspan(here, static_cast<std::size_t>(size)));
            Streams trees;
            if (!opens(opener, trees, true))
                continue;
            size = opener.last_page() * page;
        }
        const std::span<const std::uint8_t> file = data.subspan(here, static_cast<std::size_t>(size));
        Opened o{{here, size, {}}, page, {}, {}, {}};
        // Takes the four streams one after the other, filled up to the
        // alignment of the file, if the file comes back from them.
        const auto takes = [&](Streams& from) {
            const std::uint64_t streams = from.side.size() + from.numbers.size() + from.text.size() + from.raw.size();
            from.raw.resize(from.raw.size() + static_cast<std::size_t>((size - streams) % kAlignment), 0);
            DatabaseEntry entry{here, size, {from.side.size(), from.numbers.size(), from.text.size(), from.raw.size()}};
            Bytes one = std::move(from.side);
            for (const Bytes* b : {&from.numbers, &from.text, &from.raw})
                one.insert(one.end(), b->begin(), b->end());
            Bytes back(file.size());
            if (!restore_database(one, entry, back) || !std::equal(file.begin(), file.end(), back.begin()))
                return false;
            o.entry = entry;
            o.streams = std::move(one);
            return true;
        };
        {
            Opener opener(file);
            Streams columns;
            if (!opens(opener, columns))
                continue;
            o.work = opener.work();
            if (!takes(columns)) {
                in_vain += size;
                continue;
            }
        }
        if (size_of) {
            // Each table is asked for alone; what stands in several of them is
            // found again only where all are written alike.
            Opener opener(file, size_of);
            Streams mixed;
            if (opener.open(mixed) && opener.any_records()) {
                const Opened columns = o;
                if (takes(mixed))
                    if (const auto [size_mixed, size_alike] = sizes_of(size_of, o.streams, columns.streams); size_alike <= size_mixed)
                        o = columns;
            }
            o.packed = sizes_of(size_of, file, o.streams);
            if (o.packed[1] > o.packed[0]) {
                in_vain += size;
                continue;
            }
        }
        opened.push_back(std::move(o));
        at = here + static_cast<std::size_t>(size);
    }
    // What stands outside once more would no longer be found there.
    for (bool again = static_cast<bool>(size_of); again && !opened.empty();) {
        std::vector<PlaceOfFile> places;
        for (const Opened& o : opened)
            places.push_back({o.entry.offset, o.entry.size, o.page});
        const std::vector<std::uint32_t> parts = found_outside(data, places);
        std::size_t k = 0;
        again = std::erase_if(opened, [&](const Opened& o) { return o.packed[1] + o.packed[0] * parts[k++] / 256 > o.packed[0]; }) != 0;
    }
    std::uint64_t grown = data.size();
    std::vector<const Bytes*> streams_of;
    for (const Opened& o : opened) {
        if (grown - o.entry.size + o.streams.size() > max_databases_transformed(data.size()))
            continue;
        grown = grown - o.entry.size + o.streams.size();
        out.databases.push_back(o.entry);
        streams_of.push_back(&o.streams);
        out.held = std::max(out.held, o.work.held);
        out.values += o.work.values;
        out.sorted += o.work.sorted;
    }
    if (out.databases.empty())
        return out;
    std::size_t from = 0, next = 0;
    const auto starts_up_to = [&](std::uint64_t input_at) {
        for (; next < member_starts.size() && member_starts[next] <= input_at; ++next)
            out.member_starts.push_back(out.transformed.size() - (input_at - member_starts[next]));
    };
    for (std::size_t k = 0; k < out.databases.size(); ++k) {
        const DatabaseEntry& e = out.databases[k];
        out.transformed.insert(out.transformed.end(), data.begin() + static_cast<std::ptrdiff_t>(from), data.begin() + static_cast<std::ptrdiff_t>(e.offset));
        starts_up_to(e.offset);
        out.transformed.insert(out.transformed.end(), streams_of[k]->begin(), streams_of[k]->end());
        from = static_cast<std::size_t>(e.offset + e.size);
    }
    out.transformed.insert(out.transformed.end(), data.begin() + static_cast<std::ptrdiff_t>(from), data.end());
    starts_up_to(data.size());
    return out;
}

// Appends the table of `t` to `out`.
inline void write_database_table(std::vector<std::uint8_t>& out, const DatabaseTransform& t)
{
    write_varint(out, t.transformed.size());
    write_varint(out, t.databases.size());
    std::uint64_t end = 0;
    for (const DatabaseEntry& e : t.databases) {
        write_varint(out, e.offset - end);
        write_varint(out, e.size);
        for (const std::uint64_t s : e.streams)
            write_varint(out, s);
        end = e.offset + e.size;
    }
}

// Reads a table at `at` for an input of `size` bytes and moves `at` past it;
// false for one that is truncated or impossible.
inline bool read_database_table(std::span<const std::uint8_t> in, std::size_t& at, std::uint64_t size, std::uint64_t& transformed, std::vector<DatabaseEntry>& entries)
{
    std::uint64_t count = 0;
    if (!read_varint(in, at, transformed) || transformed > max_databases_transformed(size) || !read_varint(in, at, count) || count == 0 || count > (in.size() - at) / 6)
        return false;
    std::uint64_t end = 0, left = transformed;
    for (std::uint64_t k = 0; k < count; ++k) {
        DatabaseEntry e;
        std::uint64_t gap = 0;
        if (!read_varint(in, at, gap) || gap > size - end || !read_varint(in, at, e.size) || e.size > size - end - gap || gap > left)
            return false;
        left -= gap;
        for (std::uint64_t& s : e.streams) {
            if (!read_varint(in, at, s) || s > left)
                return false;
            left -= s;
        }
        e.offset = end + gap;
        end = e.offset + e.size;
        entries.push_back(e);
    }
    return left == size - end;
}

// Restores the input from the transformed input; false when it does not fit.
inline bool restore_databases(const std::vector<DatabaseEntry>& entries, std::span<const std::uint8_t> transformed, std::span<std::uint8_t> output)
{
    std::size_t from = 0, to = 0;
    const auto copy_to = [&](std::size_t end) {
        const std::size_t n = end - to;
        if (n > transformed.size() - from)
            return false;
        std::copy_n(transformed.begin() + static_cast<std::ptrdiff_t>(from), n, output.begin() + static_cast<std::ptrdiff_t>(to));
        from += n;
        to = end;
        return true;
    };
    for (const DatabaseEntry& e : entries) {
        if (!copy_to(static_cast<std::size_t>(e.offset)) || e.opened() > transformed.size() - from ||
            !restore_database(transformed.subspan(from, static_cast<std::size_t>(e.opened())), e, output.subspan(to, static_cast<std::size_t>(e.size))))
            return false;
        from += static_cast<std::size_t>(e.opened());
        to += static_cast<std::size_t>(e.size);
    }
    return copy_to(output.size()) && from == transformed.size();
}

}  // namespace flz::detail
