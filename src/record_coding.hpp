// Data of any kind coded byte by byte, for binary data above all: tables of
// records, databases, the data sections of programs. Nothing is copied from
// before; every byte is coded by a FieldModel (field_model.hpp) whose
// contexts know the bytes before it, the word it stands in and its place in
// the record.
//
// Records of one length line up in columns, and so do records of any length
// that start after the same bytes: the lines of a text after a line feed, the
// rows of a database after two bytes that stand in every row. In a column,
// the byte above says more than the byte before, and which contexts are worth
// listening to is learned for each column by itself: columns of random bytes
// are told from those that repeat. The encoder finds the layout by itself
// (find_layouts) and tries the likely ones on parts of the data.
//
// What followed the last places with the same 24, 10 and 5 bytes before them
// is handed to the model as values to expect, beside the byte above. Long
// runs of zeros, such as stand in place of code that is coded elsewhere, are
// left out and written back.
//
// Region of kind kRecords (format.hpp), after the code region table: a byte
// with the layout (LayoutKind), then for kFixed a byte with the length of the
// records less one, for kAfterByte the byte that a record starts after, for
// kAfterPair both, the first one first; a byte with the binary logarithm of
// the number of the model's buckets per context; a varint with the number of
// runs of zeros, and for each, in order, a varint with the bytes from the end
// of the one before (or the start) to it and a varint with its length; then,
// to the end, the range-coded stream. The model computes in whole numbers only.
#pragma once

#include <algorithm>
#include <array>
#include <bit>
#include <cstddef>
#include <cstdint>
#include <future>
#include <memory>
#include <span>
#include <string>
#include <type_traits>
#include <vector>

#include "code_filter.hpp"
#include "field_model.hpp"
#include "sample_coding.hpp"

namespace flz::detail {

enum class LayoutKind : std::uint8_t { kNone, kFixed, kAfterByte, kAfterPair };

// How records lie in data: of `length` bytes each, or each after the bytes `marker`.
struct RecordLayout {
    LayoutKind kind = LayoutKind::kNone;
    std::uint32_t length = 0;  // 2 to kMaxRecord
    std::uint32_t marker = 0;  // the last byte lowest

    bool operator==(const RecordLayout&) const = default;
    bool marked() const { return kind == LayoutKind::kAfterByte || kind == LayoutKind::kAfterPair; }
    std::uint32_t marker_mask() const { return kind == LayoutKind::kAfterByte ? 0xFFu : 0xFFFFu; }
};

namespace record_detail {

using field_detail::FieldModel;
using field_detail::FieldSettings;
using word_detail::hash;

inline constexpr std::uint32_t kMaxRecord = 256;
inline constexpr int kMinTableBits = 10, kMaxTableBits = 18;
// Fewer zeros than this in a row are coded like other bytes.
inline constexpr std::size_t kMinZeros = 512;

inline constexpr FieldSettings kRecordSettings{.contexts = 24, .last_pace = 6, .node_fields = 1, .by_choice = true, .field_in_contexts = false, .refiner_bits = 16};
template <bool kDecode> using RecordModel = FieldModel<kDecode, kRecordSettings>;

// The binary logarithm of the number of buckets per context for `size` bytes.
constexpr int table_bits(std::uint64_t size) { return std::clamp(static_cast<int>(std::bit_width(size)) - 5, kMinTableBits, kMaxTableBits); }
// That of the number of places a search for the same bytes keeps.
constexpr int place_bits(std::uint64_t size) { return std::clamp(static_cast<int>(std::bit_width(size)), 12, 22); }
// About the bytes that unpacking `size` bytes takes beside them.
constexpr std::uint64_t memory(std::uint64_t size, int bits) { return RecordModel<true>::bytes(bits) + (std::uint64_t{12} << place_bits(size)); }

// What followed the last place that had the same `need` bytes before it. A
// place followed for long is kept over single differences.
class Match {
public:
    Match(std::size_t need, int bits) : need_(need), shift_(64 - bits), heads_(std::size_t{1} << bits) {}

    // After the byte before `here`, which the bytes of `data` before it are known up to.
    void next(const std::uint8_t* data, std::size_t here)
    {
        if (length_ > 0) {
            if (data[place_] == data[here - 1]) {
                ++length_;
                ++place_;
                if (missed_ != 0 && length_ % 16 == 0)
                    --missed_;
            } else if (length_ >= 32 && missed_ < 8) {
                ++missed_;
                ++place_;
                length_ = 8 + length_ / 4;
            } else {
                length_ = 0;
            }
        }
        if (here < need_)
            return;
        std::uint64_t h = 0;
        for (std::size_t k = 1; k <= need_; ++k)
            h = (h + data[here - k] + 1) * 0x9E3779B97F4A7C15ULL;
        std::uint32_t& head = heads_[static_cast<std::size_t>(((h ^ h >> 29) * 0xD6E8FEB86659FD93ULL) >> shift_)];
        if (length_ == 0 && head != 0) {
            const std::size_t place = head;
            std::uint32_t n = 0;
            while (n < kLongest && place > n && data[place - 1 - n] == data[here - 1 - n])
                ++n;
            if (n >= need_) {
                place_ = place;
                length_ = n;
                missed_ = 0;
            }
        }
        head = static_cast<std::uint32_t>(here);
    }
    bool found() const { return length_ > 0; }
    std::uint32_t length() const { return length_; }
    std::size_t place() const { return place_; }
    int trust() const
    {
        const std::uint32_t n = length_;
        const int c = n < 6 ? 0 : n < 8 ? 1 : n < 12 ? 2 : n < 16 ? 3 : n < 24 ? 4 : n < 32 ? 5 : n < 64 ? 6 : 7;
        return c * 4 + static_cast<int>(std::min<std::uint32_t>(missed_, 3));
    }

private:
    static constexpr std::uint32_t kLongest = 400;
    std::size_t need_;
    int shift_;
    std::vector<std::uint32_t> heads_;
    std::size_t place_ = 0;
    std::uint32_t length_ = 0, missed_ = 0;
};

// The class of a byte: zero, control, space, punctuation, digit, capital, small letter, above.
constexpr std::uint32_t class_of(std::uint64_t c)
{
    return c == 0 ? 0 : c < 32 ? 1 : c == 32 ? 2 : c < 48 ? 3 : c < 58 ? 4 : c < 65 ? 3 : c < 91 ? 5 : c < 97 ? 3 : c < 123 ? 6 : 7;
}

// Codes the bytes of `data` outside `zeros`, which are runs of zeros.
template <bool kDecode>
void code_records(RecordModel<kDecode>& model, const RecordLayout& layout, const std::vector<SampleRange>& zeros,
                  std::span<std::conditional_t<kDecode, std::uint8_t, const std::uint8_t>> data)
{
    constexpr std::size_t kContexts = RecordModel<kDecode>::kContexts;
    const std::size_t size = data.size(), length = layout.kind == LayoutKind::kFixed ? layout.length : 0;
    const bool marked = layout.marked();
    const std::uint32_t mask = layout.marker_mask();
    Match far(24, place_bits(size)), middle(10, place_bits(size)), near(5, place_bits(size));
    std::uint64_t word = 0, word_before = 0;        // of letters and digits, hashed
    std::uint64_t shape = 0;                        // the classes of the bytes since the start of the record, hashed
    std::size_t start = 0, above = 0, above2 = 0;   // of this record and of the two before
    std::size_t next_zeros = 0;
    for (std::size_t i = 0; i < size; ++i) {
        if (next_zeros < zeros.size() && zeros[next_zeros].begin == i) {
            i = static_cast<std::size_t>(zeros[next_zeros++].end) - 1;
            continue;
        }
        const auto at = [&](std::size_t back) -> std::uint64_t { return i >= back ? data[i - back] : 0u; };
        const std::uint64_t c1 = at(1), c2 = at(2), c3 = at(3), c4 = at(4), c5 = at(5), c6 = at(6);
        const std::uint64_t two = c1 | c2 << 8, three = two | c3 << 16, four = three | c4 << 24, six = four | c5 << 32 | c6 << 40;
        const std::size_t place = i - start, column = length != 0 ? i % length : marked ? std::min<std::size_t>(place, 255) : 0;
        std::size_t k = 0;
        const auto add = [&](std::uint64_t h) {
            model.context[k] = hash(k + 1, h);
            ++k;
        };
        add(0);
        add(c1);
        add(two);
        add(three);
        add(four);
        add(six);
        model.expected = {};
        std::size_t field = 0;
        const std::uint64_t eight = six | at(7) << 48 | at(8) << 56;
        const std::uint64_t rough = (four & 0xe0e0e0e0) | c5 >> 5 << 32 | c6 >> 5 << 40;
        if (length != 0) {
            const std::uint64_t up = at(length), up2 = at(2 * length), up_left = at(length + 1), col = column;
            add(col << 16 | up);
            add(col << 16 | up | c1 << 8);
            add(col << 24 | up | up2 << 8);
            add(col << 16 | c1);
            add(col << 24 | two);
            add(up | c1 << 8 | up_left << 16);
            add(col);
            add(col << 32 | up | c1 << 8 | up_left << 16 | up2 << 24);
            add(c2 | c3 << 8);
            add(col << 24 | up2 | at(3 * length) << 8 | up << 16);
            add(eight);
            add(c1 | c3 << 8 | c5 << 16);
            add(at(4) | at(8) << 8 | at(12) << 16);
            add(rough);
            add(three & 0xf0ffff);
            add(col << 32 | up >> 3 | c1 >> 4 << 8 | up2 >> 4 << 16);
            add(col << 32 | three);
            add(col << 32 | up | at(length - 1) << 8);
            if (i >= length)
                model.expected[3] = {static_cast<std::uint32_t>(up), (up == up2 ? 1 : 0) + (c1 == up_left ? 2 : 0) + (c2 == at(length + 2) ? 4 : 0)};
            field = length <= 32 ? column : std::min<std::size_t>(column * 32 / length, 31);
        } else if (marked) {
            // The record above, as far as it reaches.
            const auto in_above = [&](std::size_t c) -> std::uint64_t { return above + c < start ? data[above + c] : 0u; };
            const std::uint64_t up = in_above(place), up_right = in_above(place + 1), up_left = place != 0 ? in_above(place - 1) : 0,
                                up2 = above2 + place < above ? data[above2 + place] : 0u, col = column;
            add(hash(word, c1));
            add(hash(word, word_before));
            add(col << 8 | up);
            add(col << 16 | up << 8 | c1);
            add(up | c1 << 8 | up_left << 16 | up_right << 24);
            add(col << 24 | up | up2 << 8 | c1 << 16);
            add(col << 16 | two);
            add(hash(shape, col));
            add(hash(shape, up | c1 << 8));
            add(four | c5 << 32);
            add(eight);
            add(hash(col, three));
            add(1 + col);
            add(rough);
            add(three & 0xf0ffff);
            add(c3 | c1 << 8);
            add(hash(word, word_before, c1));
            add(c5 | c6 << 8 | c4 << 16);
            if (up != 0)
                model.expected[4] = {static_cast<std::uint32_t>(up),
                                     (up_left == c1 ? 1 : 0) + (place > 1 && in_above(place - 2) == c2 ? 2 : 0) + (up == up2 ? 4 : 0)};
            field = std::min<std::size_t>(place / 2, 31);
        } else {
            const std::uint64_t by_four = i & 3;
            add(hash(word, c1));
            add(hash(word, word_before));
            add(c2 | c3 << 8);
            add(c2 | 1 << 8);
            add(c3 | c4 << 8);
            add(c4 | c1 << 8 | by_four << 16);
            add(by_four | c1 << 8 | c2 << 16);
            add(four & 0xf0f0f0f0);
            add(four | c5 << 32);
            add(c4 | at(8) << 8);
            add(eight);
            add(c1 | c3 << 8 | c5 << 16);
            add(at(4) | at(8) << 8 | at(12) << 16);
            add(rough);
            add(three & 0xf0ffff);
            add(c3 | c1 << 8);
            add(hash(word, word_before, c1));
            add(c5 | c6 << 8 | c4 << 16);
            field = class_of(c1) * 4 + (i & 3);
        }
        static_assert(kContexts == 24);
        std::size_t e = 0, used = ~std::size_t{0};
        for (const Match* const m : {&far, &middle, &near}) {
            if (m->found() && m->place() != used) {
                model.expected[e] = {data[m->place()], m->trust()};
                used = m->place();
            }
            ++e;
        }
        model.kind = class_of(c2) * 6 + (far.found() ? 3u : 0u) + (middle.found() ? (middle.length() > 16 ? 2u : 1u) : 0u);
        model.choice = length != 0 || marked ? column & 255 : static_cast<std::size_t>(c1);
        const std::uint32_t v = model.code(field, 8, kDecode ? 0u : data[i]);
        if constexpr (kDecode)
            data[i] = static_cast<std::uint8_t>(v);
        far.next(data.data(), i + 1);
        middle.next(data.data(), i + 1);
        near.next(data.data(), i + 1);
        shape = hash(shape, class_of(v) + 1);
        if (marked && ((static_cast<std::uint32_t>(c1) << 8 | v) & mask) == layout.marker) {
            above2 = above;
            above = start;
            start = i + 1;
            shape = 0;
        }
        if (v >= 128 || (class_of(v) >= 4 && class_of(v) <= 6)) {
            word = hash(word, v);
        } else if (word != 0) {
            word_before = word;
            word = 0;
        }
    }
}

// How well a layout foresees `parts` of data: the cost of their bytes, in
// 65536ths of a bit, by adaptive counts of the bytes in every column, and by
// those under the byte above mixed with them.
struct LayoutCost {
    std::uint64_t by_column = 0, by_above = 0;
};
inline LayoutCost cost_of(const RecordLayout& layout, std::span<const std::span<const std::uint8_t>> parts)
{
    constexpr std::size_t kColumns = 256, kAbove = 4096, kWide = 257;  // counts of 256 values and their sum
    std::vector<std::uint32_t> columns(kColumns * kWide), under(kAbove * kWide);
    LayoutCost cost;
    const bool marked = layout.marked();
    const std::size_t length = layout.kind == LayoutKind::kFixed ? layout.length : 1;
    const std::uint32_t mask = layout.marker_mask();
    for (const std::span<const std::uint8_t> d : parts) {
        std::size_t start = 0, above = 0, column = 0;
        for (std::size_t i = 0; i < d.size(); ++i) {
            const std::size_t c = marked ? std::min<std::size_t>(i - start, kColumns - 1) : column;
            const std::uint32_t up = marked ? (above + (i - start) < start ? d[above + (i - start)] : 0u) : i >= length ? d[i - length] : 0u;
            std::uint32_t* const a = &columns[c * kWide];
            std::uint32_t* const b = &under[((c * 31 + up * 977) & (kAbove - 1)) * kWide];
            const std::uint8_t v = d[i];
            // Chances as 2^24ths: a value not seen yet has a twentieth of a count in the column's.
            const std::uint64_t alone = ((std::uint64_t{a[v]} * 20 + 1) << 24) / (std::uint64_t{a[256]} * 20 + 256);
            const std::uint64_t mixed = ((std::uint64_t{b[v]} << 24) + 4 * alone) / (b[256] + 4);
            cost.by_column += (std::uint64_t{24} << 16) - sample_detail::log2_16(static_cast<std::uint32_t>(std::max<std::uint64_t>(alone, 1)));
            cost.by_above += (std::uint64_t{24} << 16) - sample_detail::log2_16(static_cast<std::uint32_t>(std::max<std::uint64_t>(mixed, 1)));
            ++a[v];
            ++a[256];
            ++b[v];
            ++b[256];
            column = column + 1 == length ? 0 : column + 1;
            if (marked && (((i > 0 ? std::uint32_t{d[i - 1]} : 0u) << 8 | v) & mask) == layout.marker) {
                above = start;
                start = i + 1;
            }
        }
    }
    return cost;
}

// The layouts that `parts` of data may have, the likeliest first, at most four; kNone is always among them.
inline std::vector<RecordLayout> find_layouts(std::span<const std::span<const std::uint8_t>> parts)
{
    struct Candidate {
        RecordLayout layout;
        LayoutCost cost;
    };
    std::vector<Candidate> candidates;
    candidates.push_back({});
    for (std::uint32_t length = 2; length <= kMaxRecord; ++length)
        candidates.push_back({{LayoutKind::kFixed, length, 0}, {}});
    // Pairs of bytes that stand in one place of 8 to 250.
    std::vector<std::uint32_t> pairs(65536);
    std::uint64_t all = 0;
    bool feeds = false;
    for (const std::span<const std::uint8_t> d : parts)
        for (std::size_t i = 1; i < d.size(); ++i) {
            ++pairs[static_cast<std::size_t>(d[i - 1]) << 8 | d[i]];
            feeds = feeds || d[i] == '\n';
            ++all;
        }
    std::vector<std::uint32_t> usual;
    for (std::uint32_t p = 0; p < pairs.size(); ++p)
        if (std::uint64_t{pairs[p]} * 250 > all && std::uint64_t{pairs[p]} * 8 < all)
            usual.push_back(p);
    constexpr std::size_t kMostPairs = 120;
    std::stable_sort(usual.begin(), usual.end(), [&](std::uint32_t x, std::uint32_t y) { return pairs[x] > pairs[y]; });
    usual.resize(std::min(usual.size(), kMostPairs));
    for (const std::uint32_t p : usual)
        candidates.push_back({{LayoutKind::kAfterPair, 0, p}, {}});
    if (feeds)
        candidates.push_back({{LayoutKind::kAfterByte, 0, '\n'}, {}});
    constexpr std::size_t kThreads = 4;
    std::array<std::future<void>, kThreads> threads;
    for (std::size_t t = 0; t < kThreads; ++t)
        threads[t] = std::async(std::launch::async, [&, t] {
            for (std::size_t k = t; k < candidates.size(); k += kThreads)
                candidates[k].cost = cost_of(candidates[k].layout, parts);
        });
    for (std::future<void>& t : threads)
        t.get();
    // The best two by the byte above, the best one by the column alone.
    std::vector<RecordLayout> found{RecordLayout{}};
    const auto take = [&](std::size_t most, auto cost) {
        std::stable_sort(candidates.begin(), candidates.end(), [&](const Candidate& x, const Candidate& y) { return cost(x.cost) < cost(y.cost); });
        for (std::size_t k = 0; k < std::min(most, candidates.size()); ++k)
            if (std::find(found.begin(), found.end(), candidates[k].layout) == found.end())
                found.push_back(candidates[k].layout);
    };
    take(2, [](const LayoutCost& c) { return c.by_above; });
    take(1, [](const LayoutCost& c) { return c.by_column; });
    return found;
}

// The runs of kMinZeros zeros or more of `data`.
inline std::vector<SampleRange> zero_runs(std::span<const std::uint8_t> data)
{
    std::vector<SampleRange> runs;
    for (std::size_t i = 0; i < data.size();) {
        // A run of that many holds a multiple of half of it.
        constexpr std::size_t kStep = kMinZeros / 2;
        const std::size_t probe = (i + kStep - 1) / kStep * kStep;
        if (probe >= data.size())
            break;
        if (data[probe] != 0) {
            i = probe + 1;
            continue;
        }
        std::size_t begin = probe, end = probe;
        while (begin > i && data[begin - 1] == 0)
            --begin;
        while (end < data.size() && data[end] == 0)
            ++end;
        if (end - begin >= kMinZeros)
            runs.push_back({begin, end});
        i = end + 1;
    }
    return runs;
}

}  // namespace record_detail

// The record code of `input`, which is not empty, in the layout `layout`,
// with 2^bits buckets per context: what follows the code region table.
inline std::vector<std::uint8_t> encode_records(std::span<const std::uint8_t> input, const RecordLayout& layout, int bits)
{
    std::vector<std::uint8_t> out{static_cast<std::uint8_t>(layout.kind)};
    if (layout.kind == LayoutKind::kFixed)
        out.push_back(static_cast<std::uint8_t>(layout.length - 1));
    if (layout.kind == LayoutKind::kAfterPair)
        out.push_back(static_cast<std::uint8_t>(layout.marker >> 8));
    if (layout.marked())
        out.push_back(static_cast<std::uint8_t>(layout.marker));
    out.push_back(static_cast<std::uint8_t>(bits));
    const std::vector<SampleRange> zeros = record_detail::zero_runs(input);
    write_varint(out, zeros.size());
    std::uint64_t end = 0;
    for (const SampleRange& r : zeros) {
        write_varint(out, r.begin - end);
        write_varint(out, r.end - r.begin);
        end = r.end;
    }
    std::vector<std::uint8_t> code;
    const auto model = std::make_unique<record_detail::RecordModel<false>>(bits, &code, std::span<const std::uint8_t>{});
    record_detail::code_records<false>(*model, layout, zeros, input);
    model->finish();
    out.insert(out.end(), code.begin(), code.end());
    return out;
}

// The layout of the records in that code, for people.
inline std::string describe_records(std::span<const std::uint8_t> code)
{
    const auto digit = [](std::uint32_t v) { return static_cast<char>(v < 10 ? '0' + v : 'a' + v - 10); };
    const auto two = [&](std::uint32_t v) { return std::string{digit(v >> 4 & 15), digit(v & 15)}; };
    if (code.size() >= 2 && code[0] == static_cast<std::uint8_t>(LayoutKind::kFixed))
        return "records of " + std::to_string(code[1] + 1) + " bytes";
    if (code.size() >= 2 && code[0] == static_cast<std::uint8_t>(LayoutKind::kAfterByte))
        return "records after " + two(code[1]);
    if (code.size() >= 3 && code[0] == static_cast<std::uint8_t>(LayoutKind::kAfterPair))
        return "records after " + two(code[1]) + " " + two(code[2]);
    return "binary data";
}

// Unpacks into `output` what encode_records made; false for what is truncated or impossible.
inline bool decode_records(std::span<const std::uint8_t> in, std::span<std::uint8_t> output)
{
    using namespace record_detail;
    std::size_t at = 0;
    const auto byte = [&](std::uint32_t& v) {
        if (at >= in.size())
            return false;
        v = in[at++];
        return true;
    };
    RecordLayout layout;
    std::uint32_t kind = 0, first = 0, second = 0, bits = 0;
    if (!byte(kind) || kind > static_cast<std::uint32_t>(LayoutKind::kAfterPair))
        return false;
    layout.kind = static_cast<LayoutKind>(kind);
    if (layout.kind == LayoutKind::kFixed) {
        if (!byte(first) || first == 0)
            return false;
        layout.length = first + 1;
    }
    if ((layout.kind == LayoutKind::kAfterPair && !byte(first)) || (layout.marked() && !byte(second)))
        return false;
    layout.marker = first << 8 | second;
    if (layout.kind == LayoutKind::kFixed)
        layout.marker = 0;
    std::uint64_t count = 0, end = 0;
    if (!byte(bits) || static_cast<int>(bits) < kMinTableBits || static_cast<int>(bits) > table_bits(output.size()) || !read_varint(in, at, count) || count > in.size() - at)
        return false;
    std::vector<SampleRange> zeros;
    for (std::uint64_t k = 0; k < count; ++k) {
        std::uint64_t gap = 0, length = 0;
        if (!read_varint(in, at, gap) || gap > output.size() - end || !read_varint(in, at, length) || length == 0 || length > output.size() - end - gap)
            return false;
        zeros.push_back({static_cast<std::size_t>(end + gap), static_cast<std::size_t>(end + gap + length)});
        std::fill_n(output.begin() + static_cast<std::ptrdiff_t>(end + gap), static_cast<std::ptrdiff_t>(length), std::uint8_t{0});
        end += gap + length;
    }
    const auto model = std::make_unique<RecordModel<true>>(static_cast<int>(bits), nullptr, in.subspan(at));
    code_records<true>(*model, layout, zeros, output);
    return true;
}

}  // namespace flz::detail
