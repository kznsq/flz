// The fax code of black-and-white pictures (ITU-T T.6, "Group 4"), read into
// rows of pixels and written again. PDF documents and TIFF files keep scanned
// pages in it.
//
// A row is told by its changes, the places where the colour is not that of the
// pixel before; a row starts white. Each change is coded by what lies near it in
// the row above (which is white above the first row): passed over (two changes of
// the row above without one here), vertical (up to three pixels beside a change
// above), or horizontal (two runs by their lengths, white and black in turn, in
// the run codes of T.4). T.6 says which of the three a place takes, so the rows
// alone give the code back, but for the places where an encoder chose otherwise
// (some write two runs where that is shorter than passing over many changes):
// those are listed. Where the data is damaged the picture ends before that row.
// An end mark of 24 bits, twice the end of line of T.4, may follow the last row.
//
// The rows here have 1 for black, the highest bit of a byte leftmost, and 0 in
// the bits after the last pixel.

#pragma once

#include <algorithm>
#include <array>
#include <bit>
#include <cstddef>
#include <cstdint>
#include <span>
#include <string_view>
#include <vector>

namespace flz::detail {

namespace fax_detail {

struct Code {
    std::uint16_t bits = 0;
    std::uint8_t length = 0;
};

// The run codes of T.4: 64 for the lengths 0 to 63, then those for 64, 128 and
// so on up to 2,560; the last 13 are the same for both colours.
inline constexpr std::size_t kRunCodes = 64 + 40;
inline constexpr std::uint32_t kLongestCode = 2560;
inline constexpr std::string_view kWhiteCodes =
    "00110101 000111 0111 1000 1011 1100 1110 1111 10011 10100 00111 01000 001000 000011 110100 110101 "
    "101010 101011 0100111 0001100 0001000 0010111 0000011 0000100 0101000 0101011 0010011 0100100 0011000 "
    "00000010 00000011 00011010 00011011 00010010 00010011 00010100 00010101 00010110 00010111 00101000 "
    "00101001 00101010 00101011 00101100 00101101 00000100 00000101 00001010 00001011 01010010 01010011 "
    "01010100 01010101 00100100 00100101 01011000 01011001 01011010 01011011 01001010 01001011 00110010 "
    "00110011 00110100 "
    "11011 10010 010111 0110111 00110110 00110111 01100100 01100101 01101000 01100111 011001100 011001101 "
    "011010010 011010011 011010100 011010101 011010110 011010111 011011000 011011001 011011010 011011011 "
    "010011000 010011001 010011010 011000 010011011 ";
inline constexpr std::string_view kBlackCodes =
    "0000110111 010 11 10 011 0011 0010 00011 000101 000100 0000100 0000101 0000111 00000100 00000111 "
    "000011000 0000010111 0000011000 0000001000 00001100111 00001101000 00001101100 00000110111 00000101000 "
    "00000010111 00000011000 000011001010 000011001011 000011001100 000011001101 000001101000 000001101001 "
    "000001101010 000001101011 000011010010 000011010011 000011010100 000011010101 000011010110 000011010111 "
    "000001101100 000001101101 000011011010 000011011011 000001010100 000001010101 000001010110 000001010111 "
    "000001100100 000001100101 000001010010 000001010011 000000100100 000000110111 000000111000 000000100111 "
    "000000101000 000001011000 000001011001 000000101011 000000101100 000001011010 000001100110 000001100111 "
    "0000001111 000011001000 000011001001 000001011011 000000110011 000000110100 000000110101 0000001101100 "
    "0000001101101 0000001001010 0000001001011 0000001001100 0000001001101 0000001110010 0000001110011 "
    "0000001110100 0000001110101 0000001110110 0000001110111 0000001010010 0000001010011 0000001010100 "
    "0000001010101 0000001011010 0000001011011 0000001100100 0000001100101 ";
inline constexpr std::string_view kSharedCodes =
    "00000001000 00000001100 00000001101 000000010010 000000010011 000000010100 000000010101 000000010110 "
    "000000010111 000000011100 000000011101 000000011110 000000011111 ";

constexpr std::array<Code, kRunCodes> run_codes(std::string_view own)
{
    std::array<Code, kRunCodes> codes{};
    std::size_t n = 0;
    for (const std::string_view part : {own, kSharedCodes})
        for (const char c : part)
            if (c == ' ') {
                ++n;
            } else {
                codes[n].bits = static_cast<std::uint16_t>(codes[n].bits << 1 | (c == '1' ? 1 : 0));
                ++codes[n].length;
            }
    return codes;
}
inline constexpr std::array<std::array<Code, kRunCodes>, 2> kRuns{run_codes(kWhiteCodes), run_codes(kBlackCodes)};
static_assert(kRuns[0][kRunCodes - 1].length == 12 && kRuns[1][kRunCodes - 1].length == 12);

// Which run code the next 13 bits start with: its place in kRuns plus one, or 0.
inline constexpr int kRunBits = 13;
constexpr std::array<std::uint8_t, std::size_t{1} << kRunBits> run_table(const std::array<Code, kRunCodes>& codes)
{
    std::array<std::uint8_t, std::size_t{1} << kRunBits> table{};
    for (std::size_t n = 0; n < kRunCodes; ++n) {
        const int rest = kRunBits - codes[n].length;
        for (std::size_t k = 0; k < std::size_t{1} << rest; ++k)
            table[(std::size_t{codes[n].bits} << rest) + k] = static_cast<std::uint8_t>(n + 1);
    }
    return table;
}
inline constexpr std::array<std::array<std::uint8_t, std::size_t{1} << kRunBits>, 2> kRunTables{run_table(kRuns[0]), run_table(kRuns[1])};

// The codes of a change's distance from the one above, from three to the left
// (-3) to three to the right, and of the other two ways.
inline constexpr std::array<Code, 7> kVerticalCodes{Code{0b0000010, 7}, Code{0b000010, 6}, Code{0b010, 3}, Code{0b1, 1}, Code{0b011, 3}, Code{0b000011, 6}, Code{0b0000011, 7}};
inline constexpr Code kPassCode{0b0001, 4}, kHorizontalCode{0b001, 3};
inline constexpr std::uint32_t kEndMark = 0x001001;  // 24 bits

enum class Way : std::uint8_t { kPass, kVertical, kHorizontal };

constexpr std::uint8_t reverse_bits(std::uint8_t b)
{
    b = static_cast<std::uint8_t>((b & 0x0F) << 4 | b >> 4);
    b = static_cast<std::uint8_t>((b & 0x33) << 2 | (b >> 2 & 0x33));
    return static_cast<std::uint8_t>((b & 0x55) << 1 | (b >> 1 & 0x55));
}

class BitReader {
public:
    BitReader(std::span<const std::uint8_t> in, bool reversed) : in_(in), reversed_(reversed) {}
    // The next `n` bits, up to 24, with zeros after the end.
    std::uint32_t peek(int n) const
    {
        std::uint32_t v = 0;
        for (std::size_t k = 0; k < 4; ++k)
            v = v << 8 | byte(static_cast<std::size_t>(at_ >> 3) + k);
        return v << (at_ & 7) >> (32 - n);
    }
    void skip(int n) { at_ += static_cast<std::uint64_t>(n); }
    void to_byte() { at_ = (at_ + 7) & ~std::uint64_t{7}; }
    std::uint64_t at() const { return at_; }
    void go_to(std::uint64_t at) { at_ = at; }

private:
    std::uint32_t byte(std::size_t k) const
    {
        return k >= in_.size() ? 0 : reversed_ ? reverse_bits(in_[k]) : in_[k];
    }
    std::span<const std::uint8_t> in_;
    std::uint64_t at_ = 0;
    bool reversed_;
};

class BitWriter {
public:
    explicit BitWriter(std::vector<std::uint8_t>& out) : out_(out) {}
    void put(Code c) { put(c.bits, c.length); }
    void put(std::uint32_t bits, int n)  // up to 24
    {
        held_ = held_ << n | bits;
        for (count_ += n; count_ >= 8; count_ -= 8)
            out_.push_back(static_cast<std::uint8_t>(held_ >> (count_ - 8)));
    }
    // `bits`, zeros in most forms, up to the next whole byte.
    void to_byte(std::uint32_t bits = 0)
    {
        if (count_ > 0)
            put(bits, 8 - count_);
    }
    int count() const { return count_; }  // bits after the last whole byte

private:
    std::vector<std::uint8_t>& out_;
    std::uint64_t held_ = 0;
    int count_ = 0;
};

// The changes of a row, in order, then the row's length four times over, for
// what looks past the last one.
using Changes = std::vector<std::uint32_t>;
inline void end_changes(Changes& c, std::uint32_t columns) { c.insert(c.end(), 4, columns); }

// The changes of a packed row.
inline void find_changes(const std::uint8_t* row, std::uint32_t columns, Changes& c)
{
    c.clear();
    std::uint32_t before = 0;  // the last pixel of the byte before
    for (std::uint32_t x = 0; x < columns; x += 8) {
        const std::uint32_t b = row[x / 8];
        for (std::uint32_t change = (b ^ (before << 7 | b >> 1)) & 255; change != 0;) {
            const std::uint32_t k = static_cast<std::uint32_t>(std::countl_zero(change << 24));
            if (x + k < columns)
                c.push_back(x + k);
            change &= ~(128u >> k);
        }
        before = b & 1;
    }
    end_changes(c, columns);
}

// Paints the black runs of a row of zeros.
inline void paint(const Changes& c, std::uint32_t columns, std::uint8_t* row)
{
    for (std::size_t k = 0; c[k] < columns; k += 2) {
        const std::uint32_t from = c[k], to = c[k + 1];  // not empty
        const std::uint32_t first = from / 8, last = (to - 1) / 8;
        const std::uint32_t head = 255u >> (from % 8), tail = (255u << (7 - (to - 1) % 8)) & 255;
        if (first == last) {
            row[first] = static_cast<std::uint8_t>(row[first] | (head & tail));
        } else {
            row[first] = static_cast<std::uint8_t>(row[first] | head);
            std::fill(row + first + 1, row + last, std::uint8_t{255});
            row[last] = static_cast<std::uint8_t>(row[last] | tail);
        }
    }
}

inline void put_run(BitWriter& out, std::size_t colour, std::uint32_t length)
{
    for (; length >= kLongestCode + 64; length -= kLongestCode)
        out.put(kRuns[colour][kRunCodes - 1]);
    if (length >= 64)
        out.put(kRuns[colour][63 + length / 64]);
    out.put(kRuns[colour][length % 64]);
}

// Writes the code of the row with the changes `now` below that with `above`.
// `choose` is told the way T.6 takes at each place and gives the way to take;
// false when that one is not possible there.
template <class Choose>
bool put_row(BitWriter& out, const Changes& above, const Changes& now, std::uint32_t columns, Choose&& choose)
{
    std::size_t b = 0, a = 0;  // the next change of the row above, and of this one
    std::uint32_t at = 0;
    for (bool start = true; at < columns; start = false) {
        // The first change above to the right of the place, of the other colour.
        while (b > 0 && above[b - 1] > at)
            --b;
        while (above[b] < columns && (above[b] < at || (above[b] == at && !start) || (b & 1) != (a & 1)))
            ++b;
        const bool passes = above[b + 1] < now[a], near = now[a] + 3 >= above[b] && now[a] <= above[b] + 3;
        const Way way = choose(passes ? Way::kPass : near ? Way::kVertical : Way::kHorizontal);
        if (way == Way::kPass) {
            if (!passes)
                return false;
            out.put(kPassCode);
            at = above[b + 1];
        } else if (way == Way::kVertical) {
            if (!near)
                return false;
            out.put(kVerticalCodes[now[a] + 3 - above[b]]);
            at = now[a++];
        } else {
            out.put(kHorizontalCode);
            put_run(out, a & 1, now[a] - at);
            put_run(out, (a & 1) ^ 1, now[a + 1] - now[a]);
            at = now[a + 1];
            a += 2;
        }
    }
    return true;
}

// Reads a run; false for no run code or one longer than `most`.
inline bool get_run(BitReader& in, std::size_t colour, std::uint32_t most, std::uint32_t& length)
{
    for (length = 0;;) {
        const std::uint32_t n = kRunTables[colour][in.peek(kRunBits)];
        if (n == 0)
            return false;
        in.skip(kRuns[colour][n - 1].length);
        length += n <= 64 ? n - 1 : (n - 64) * 64;
        if (length > most)
            return false;
        if (n <= 64)
            return true;
    }
}

// Reads the row below that with the changes `above`, and the ways its code
// takes; false for a code that is none or leaves the row.
inline bool get_row(BitReader& in, const Changes& above, Changes& now, std::uint32_t columns, std::vector<Way>& ways)
{
    now.clear();
    ways.clear();
    std::size_t b = 0, colour = 0;
    std::uint32_t at = 0;
    // Two changes at one place are none.
    const auto change = [&] {
        if (!now.empty() && now.back() == at)
            now.pop_back();
        else
            now.push_back(at);
    };
    for (bool start = true; at < columns; start = false) {
        while (b > 0 && above[b - 1] > at)
            --b;
        while (above[b] < columns && (above[b] < at || (above[b] == at && !start) || (b & 1) != colour))
            ++b;
        const std::uint32_t bits = in.peek(7);
        if (bits >> 3 == kPassCode.bits) {
            in.skip(kPassCode.length);
            ways.push_back(Way::kPass);
            at = above[b + 1];
            continue;
        }
        if (bits >> 4 == kHorizontalCode.bits) {
            in.skip(kHorizontalCode.length);
            ways.push_back(Way::kHorizontal);
            for (std::size_t k = 0; k < 2; ++k) {
                std::uint32_t length = 0;
                if (!get_run(in, colour ^ k, columns - at, length))
                    return false;
                at += length;
                change();
            }
            continue;
        }
        std::size_t v = 0;
        while (v < kVerticalCodes.size() && bits >> (7 - kVerticalCodes[v].length) != kVerticalCodes[v].bits)
            ++v;
        if (v == kVerticalCodes.size())
            return false;
        in.skip(kVerticalCodes[v].length);
        ways.push_back(Way::kVertical);
        const std::uint32_t place = above[b] + static_cast<std::uint32_t>(v);
        if (place < at + 3 || place > columns + 3)
            return false;
        at = place - 3;
        change();
        colour ^= 1;
    }
    if (!now.empty() && now.back() == columns)  // no change either
        now.pop_back();
    end_changes(now, columns);
    return true;
}

}  // namespace fax_detail

// How a picture is written as a fax code.
struct FaxForm {
    std::uint32_t columns = 0;
    bool aligned = false;   // every row starts at a whole byte
    bool reversed = false;  // the lowest bit of a byte first
    bool end_mark = false;
    std::uint8_t last = 0;  // the bits after the code in its last byte
    // The places where the way taken is not that of T.6, and the way: how many
    // places lie between it and the one before, times two, and one for vertical.
    std::vector<std::uint64_t> others;
};

// The code of `rows` rows; nothing when `form.others` names a way that is not
// possible where it stands.
inline std::vector<std::uint8_t> write_fax(const FaxForm& form, const std::uint8_t* pixels, std::size_t rows)
{
    using namespace fax_detail;
    const std::size_t row = (std::size_t{form.columns} + 7) / 8;
    std::vector<std::uint8_t> out;
    BitWriter writer(out);
    Changes above, now;
    end_changes(above, form.columns);
    auto other = form.others.begin();
    std::uint64_t until = other == form.others.end() ? UINT64_MAX : *other / 2;
    const auto choose = [&](Way way) {
        if (until-- != 0)
            return way;
        way = *other % 2 != 0 ? Way::kVertical : Way::kHorizontal;
        until = ++other == form.others.end() ? UINT64_MAX : *other / 2;
        return way;
    };
    for (std::size_t y = 0; y < rows; ++y) {
        find_changes(pixels + y * row, form.columns, now);
        if (!put_row(writer, above, now, form.columns, choose))
            return {};
        if (form.aligned)
            writer.to_byte();
        std::swap(above, now);
    }
    if (form.end_mark)
        writer.put(kEndMark, 24);
    writer.to_byte(form.last);
    if (form.reversed)
        for (std::uint8_t& b : out)
            b = reverse_bits(b);
    return out;
}

// A picture read from a fax code: its form, its rows, and how many bytes of
// the input they are, which write_fax makes of them again.
struct FaxPicture {
    FaxForm form;
    std::vector<std::uint8_t> pixels;
    std::size_t rows = 0;
    std::size_t bytes = 0;
};

// Reads the picture at the start of `in`, `form` telling the columns, the
// alignment and the order of bits, up to the end mark, the end of the input, or
// the first row that write_fax would not write as it stands there; at most
// `most_rows` rows.
inline FaxPicture read_fax(std::span<const std::uint8_t> in, FaxForm form, std::size_t most_rows)
{
    using namespace fax_detail;
    FaxPicture p;
    form.end_mark = false;
    const std::size_t row = (std::size_t{form.columns} + 7) / 8;
    const std::uint64_t end = std::uint64_t{in.size()} * 8;
    BitReader reader(in, form.reversed);
    Changes above, now;
    end_changes(above, form.columns);
    std::vector<std::uint8_t> again;
    std::vector<Way> ways;
    std::uint64_t between = 0;  // places since the last one listed
    while (p.rows < most_rows) {
        const std::uint64_t start = reader.at();
        if (start + 24 <= end && reader.peek(24) == kEndMark) {
            form.end_mark = true;
            reader.skip(24);
            break;
        }
        bool same = get_row(reader, above, now, form.columns, ways);
        if (same && form.aligned)
            reader.to_byte();
        same = same && reader.at() <= end;
        if (same) {
            const std::uint64_t stop = reader.at();
            again.clear();
            BitWriter writer(again);
            const std::size_t listed = form.others.size();
            const std::uint64_t between_before = between;
            std::size_t place = 0;
            same = put_row(writer, above, now, form.columns, [&](Way way) {
                const Way taken = place < ways.size() ? ways[place] : way;
                ++place;
                if (taken == way || taken == Way::kPass) {
                    ++between;
                } else {
                    form.others.push_back(between * 2 + (taken == Way::kVertical ? 1 : 0));
                    between = 0;
                }
                return taken;
            });
            const std::uint64_t bits = std::uint64_t{again.size()} * 8 + static_cast<std::uint64_t>(writer.count());
            same = same && (form.aligned ? (start + bits + 7) / 8 * 8 == stop : start + bits == stop);
            writer.to_byte();
            reader.go_to(start);
            for (std::uint64_t k = 0; same && k < stop - start; k += 8) {
                const int n = static_cast<int>(std::min<std::uint64_t>(stop - start - k, 8));
                const std::size_t i = static_cast<std::size_t>(k / 8);
                same = reader.peek(n) == (i < again.size() ? again[i] >> (8 - n) : 0u);
                reader.skip(n);
            }
            if (!same) {
                form.others.resize(listed);
                between = between_before;
            }
        }
        if (!same) {
            reader.go_to(start);
            break;
        }
        p.pixels.resize(p.pixels.size() + row);
        paint(now, form.columns, p.pixels.data() + p.rows * row);
        ++p.rows;
        std::swap(above, now);
    }
    if (const int over = static_cast<int>(reader.at() % 8); over != 0) {
        form.last = static_cast<std::uint8_t>(reader.peek(8 - over));
        reader.to_byte();
    }
    p.bytes = static_cast<std::size_t>(reader.at() / 8);
    p.form = form;
    return p;
}

// Where a fax code may start, where it ends at the latest, and its form.
struct FaxPlace {
    std::size_t begin = 0, limit = 0;
    FaxForm form;
};

namespace fax_detail {

inline std::size_t find_text(std::span<const std::uint8_t> in, std::string_view text, std::size_t from, std::size_t to)
{
    to = std::min(to, in.size());
    if (from >= to)
        return SIZE_MAX;
    const auto end = in.begin() + static_cast<std::ptrdiff_t>(to);
    const auto at = std::search(in.begin() + static_cast<std::ptrdiff_t>(from), end, text.begin(), text.end(), [](std::uint8_t a, char b) { return a == static_cast<std::uint8_t>(b); });
    return at == end ? SIZE_MAX : static_cast<std::size_t>(at - in.begin());
}

// The whole number that follows `key` in a PDF dictionary, or `otherwise` when
// the key is not there or what follows is no number, or one of another object.
inline long number_after(std::span<const std::uint8_t> dictionary, std::string_view key, long otherwise)
{
    for (std::size_t at = 0; (at = find_text(dictionary, key, at, dictionary.size())) != SIZE_MAX;) {
        at += key.size();
        std::size_t k = at;
        const auto next = [&] { return k < dictionary.size() ? dictionary[k] : std::uint8_t{0}; };
        while (next() == ' ' || next() == '\r' || next() == '\n' || next() == '\t')
            ++k;
        const bool minus = next() == '-';
        k += minus;
        long value = 0;
        const std::size_t digits = k;
        for (; k < digits + 6 && next() >= '0' && next() <= '9'; ++k)
            value = value * 10 + (next() - '0');
        if (k == digits || (digits == at && !minus))  // a longer key, or no number
            continue;
        const std::size_t reference = find_text(dictionary, " R", k, k + 8);
        return reference != SIZE_MAX && std::all_of(dictionary.begin() + static_cast<std::ptrdiff_t>(k), dictionary.begin() + static_cast<std::ptrdiff_t>(reference), [](std::uint8_t b) { return b == ' ' || (b >= '0' && b <= '9'); }) ? otherwise : minus ? -value : value;
    }
    return otherwise;
}

// The streams of PDF documents in [from, to) with the filter CCITTFaxDecode
// and the code of T.6 (a K below 0).
inline void find_pdf_faxes(std::span<const std::uint8_t> in, std::size_t from, std::size_t to, std::vector<FaxPlace>& places)
{
    constexpr std::size_t kNear = 2048;  // the most bytes of a dictionary at either side of the filter
    std::size_t end = 0;                 // of the stream: looked for again only once a stream begins behind it
    for (std::size_t at = from; (at = find_text(in, "/CCITTFaxDecode", at, to)) != SIZE_MAX;) {
        const std::size_t name = at;
        at += 15;
        std::size_t begin = find_text(in, "stream", at, std::min(to, at + kNear));
        const std::size_t end_of_object = find_text(in, "endobj", at, std::min(to, at + kNear));
        if (begin == SIZE_MAX || end_of_object < begin)
            continue;
        std::size_t start = name - std::min(name - from, kNear);
        for (std::size_t k; (k = find_text(in, " obj", start, name)) != SIZE_MAX;)
            start = k + 4;
        const std::span<const std::uint8_t> dictionary = in.subspan(start, begin - start);
        begin += 6;
        if (begin < to && in[begin] == '\r')
            ++begin;
        if (begin < to && in[begin] == '\n')
            ++begin;
        const long columns = number_after(dictionary, "/Columns", number_after(dictionary, "/Width", 1728));
        if (number_after(dictionary, "/K", -1) >= 0 || columns <= 0)
            continue;
        FaxPlace p;
        p.begin = begin;
        if (end < begin)
            end = find_text(in, "endstream", begin, to);
        p.limit = std::min(to, end);
        p.form.columns = static_cast<std::uint32_t>(columns);
        p.form.aligned = find_text(dictionary, "/EncodedByteAlign true", 0, dictionary.size()) != SIZE_MAX;
        places.push_back(p);
        at = begin;
    }
}

// The strips of TIFF files in [from, to) with the compression 4, that of T.6.
inline void find_tiff_faxes(std::span<const std::uint8_t> in, std::size_t from, std::size_t to, std::vector<FaxPlace>& places)
{
    // The directories and lists of strips of a file lie apart, so all together
    // are no longer than the input. More is read only where they name each
    // other or lie over each other, and that has an end here.
    std::uint64_t left = 4 * std::uint64_t{to - from};  // bytes that may still be read
    const auto may_read = [&](std::uint64_t bytes) {
        const bool enough = bytes <= left;
        left -= enough ? bytes : 0;
        return enough;
    };
    for (std::size_t file = from; file + 8 <= to; ++file) {
        const bool little = in[file] == 'I' && in[file + 1] == 'I' && in[file + 2] == 42 && in[file + 3] == 0;
        if (!little && !(in[file] == 'M' && in[file + 1] == 'M' && in[file + 2] == 0 && in[file + 3] == 42))
            continue;
        const std::size_t size = to - file;
        const auto number = [&](std::uint64_t at, std::size_t bytes) {  // 0 past the end
            std::uint32_t v = 0;
            for (std::size_t k = 0; k < bytes && at + bytes <= size; ++k)
                v = v << 8 | in[file + static_cast<std::size_t>(at) + (little ? bytes - 1 - k : k)];
            return v;
        };
        std::uint64_t directory = number(4, 4);
        for (std::size_t pages = 0; directory >= 8 && directory + 2 <= size && pages < 4096; ++pages) {
            const std::uint32_t entries = number(directory, 2);
            if (!may_read(6 + 12 * std::uint64_t{entries}))
                break;
            // The value of the tag at an entry, or the k-th of several.
            const auto value = [&](std::uint64_t entry, std::uint32_t k) {
                const std::size_t bytes = number(entry + 2, 2) == 3 ? 2 : 4;
                const std::uint64_t all = std::uint64_t{number(entry + 4, 4)} * bytes;
                return number((all <= 4 ? entry + 8 : number(entry + 8, 4)) + std::uint64_t{k} * bytes, bytes);
            };
            std::uint64_t offsets = 0, counts = 0;
            FaxForm form;
            bool fax = false;
            for (std::uint32_t k = 0; k < entries; ++k) {
                const std::uint64_t entry = directory + 2 + std::uint64_t{k} * 12;
                switch (number(entry, 2)) {
                case 256: form.columns = value(entry, 0); break;
                case 259: fax = value(entry, 0) == 4; break;
                case 266: form.reversed = value(entry, 0) == 2; break;
                case 273: offsets = entry; break;
                case 279: counts = entry; break;
                default: break;
                }
            }
            if (fax && offsets != 0 && counts != 0) {
                const std::uint64_t strips = std::min<std::uint64_t>({number(offsets + 4, 4), number(counts + 4, 4), size / 8});
                if (!may_read(4 * strips))
                    break;
                for (std::uint32_t k = 0; k < strips; ++k) {
                    const std::uint64_t begin = value(offsets, k), bytes = value(counts, k);
                    if (begin >= 8 && bytes != 0 && bytes <= size && begin <= size - bytes)
                        places.push_back({file + static_cast<std::size_t>(begin), file + static_cast<std::size_t>(begin + bytes), form});
                }
            }
            directory = number(directory + 2 + std::uint64_t{entries} * 12, 4);
        }
    }
}

}  // namespace fax_detail

// The places of fax codes in [from, to), in order, none inside another.
inline std::vector<FaxPlace> find_faxes(std::span<const std::uint8_t> in, std::size_t from, std::size_t to)
{
    std::vector<FaxPlace> places, apart;
    fax_detail::find_pdf_faxes(in, from, to, places);
    fax_detail::find_tiff_faxes(in, from, to, places);
    std::stable_sort(places.begin(), places.end(), [](const FaxPlace& a, const FaxPlace& b) { return a.begin < b.begin; });
    for (FaxPlace& p : places)
        if (p.begin < p.limit && p.form.columns != 0 && (apart.empty() || p.begin >= apart.back().limit))
            apart.push_back(std::move(p));
    return apart;
}

}  // namespace flz::detail
