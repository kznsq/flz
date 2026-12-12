// Fujifilm's lossless compressed raw data: decoding it into sensor samples,
// and encoding the samples back into the same bytes.
//
// The data starts with a header of 16 bytes (numbers big-endian): "IS", 1
// (lossless), the type (16 X-Trans, 0 Bayer), the bits per sample (12, 14 or
// 16), the height (2 bytes), the width rounded up to whole blocks (2), the
// width (2), the block width (2), the number of blocks (1) and the number of
// groups of 6 rows (2). Then the size of each block's data (4 bytes each), zero
// bytes up to a multiple of 16, and the blocks, each followed by zero bytes up
// to a multiple of 16 (so cameras write them, and so does the encoder here). A
// block is a strip of the image block-width columns wide and the full height,
// coded on its own; the last one reaches past the width, and its columns there
// are coded like the others.
//
// Within a block, each group of 6 rows is coded as 12 lines of values: red in
// lines R2, R3 and R4 (one per pair of rows), green in G2 to G7 (one per row)
// and blue in B2, B3 and B4, each `line width` values long (half the block width
// for Bayer, two thirds for X-Trans). Before them in the line buffer sit the
// last two lines of the group above (R0 and R1, G0 and G1, B0 and B1), zeros
// for the first group. Every line also has a value left of its first and right
// of its last, copied from the line before it.
//
// A sample's place in the lines: its colour (from the pattern: for X-Trans the
// 6 x 6 pattern, for Bayer the 2 x 2 one) picks the line of its row (red and
// blue: the pair of rows), and its column picks the place: for Bayer the column
// over 2; for X-Trans 2 places for every 3 columns, column 3k going to 2k,
// 3k + 1 and 3k + 2 to 2k + 1 (they differ in colour). In X-Trans lines some
// even places hold no sample: they are filled with the prediction below and
// not coded (all of R2, B2, G4 and G7; every 4th from place 0 of R3 and B4,
// from place 2 of R4 and B3).
//
// The lines are coded in 6 passes of two lines each: R2 and G2, G3 and B2, R3
// and G4, G5 and B3, R4 and G6, G7 and B4. A pass walks both lines together,
// a step at a time: the next even place (0, 2, 4, ...) of the first line, then
// of the second; and from the fifth step on, then the next odd place (1, 3,
// 5, ...) of each, so the odd places run four steps behind.
//
// An even place is predicted from the line before (b above it, c and d left
// and right of b) and the one before that (f above b): (f + d + 2b) / 4 when c
// differs from b more than d and f do, (f + c + 2b) / 4 when d does, else
// (c + d + 2b) / 4, rounded down. An odd place is predicted from its
// neighbours a (left) and g (right) on its own line: (a + g + 2b) / 4 when b
// is above or below both c and d, else (a + g) / 2. The context is
// 9 q(b - f) + q(c - b) for even places, 9 q(b - c) + q(c - a) for odd ones,
// where q puts a difference into -4..4 at 0, 18, 67 and 276; its sign flips
// the residual's. The residual is taken modulo 2^bits into -2^(bits-1) up to
// 2^(bits-1) - 1, folded to 0, 1, 2, ... for 0, -1, 1, -2, ..., and written
// as a Golomb-Rice code: the quotient by 2^k in zeros, a one, then the k low
// bits; when the quotient reaches 3 bits - 1 (41 for 14 bits), that many
// zeros, a one, and the folded residual minus one in `bits` bits. Bits fill
// bytes from the top. k is the least number for which the context's count
// times 2^k is at least its sum of residual magnitudes (0 when the count is),
// at most 15. Each pass uses one of three sets of 41 contexts (the first,
// second and third pass of each half of the group: 0, 1, 2, 0, 1, 2),
// separately for even and odd places; a context starts with a count of 1 and a
// sum of 2^bits / 64; after each residual it adds the magnitude to the sum,
// halves both when the count is 64, and adds one to the count.
//
// After each pass the line ends are copied again: for every line of the
// colours just coded (from R2, G2 or B2 on), from the line before it. After a
// group, R3 and R4 move to R0 and R1, G6 and G7 to G0 and G1, B3 and B4 to B0
// and B1; R2 to R4, G2 to G7 and B2 to B4 are cleared, and the ends of R2, G2
// and B2 copied from R1, G1 and B1.
#pragma once

#include <algorithm>
#include <array>
#include <bit>
#include <cstdint>
#include <span>
#include <vector>

#include "sensor_coding.hpp"

namespace flz::detail {

struct FujiHeader {
    bool xtrans = false;               // else Bayer
    std::uint32_t bits = 0;            // per sample: 12, 14 or 16
    std::uint32_t height = 0;          // rows, a multiple of 6
    std::uint32_t rounded_width = 0;   // columns coded: blocks * block_width
    std::uint32_t width = 0;           // columns of the image
    std::uint32_t block_width = 0;
    std::uint32_t blocks = 0;
};

// What a sensor region of Fuji's compressed data needs besides its samples.
struct FujiData {
    FujiHeader header;
    // The pattern that places the samples in the lines, 0 red, 1 green, 2 blue:
    // X-Trans 6 x 6 row by row, Bayer 2 x 2 in the first 4.
    std::array<std::uint8_t, 36> colours{};

    std::size_t colour_count() const { return header.xtrans ? 36 : 4; }
};

namespace fuji_detail {

inline constexpr std::size_t kHeaderBytes = 16;
inline constexpr int kRed = 0, kGreen = 5, kBlue = 13, kLineCount = 18;  // R0..R4, G0..G7, B0..B4
inline constexpr int kContexts = 41;
inline constexpr std::int32_t kMaxCount = 64;

// Which even places of a line hold samples; the others are filled by prediction.
enum class Evens : std::uint8_t { kAll, kNone, kNotFourth, kNotSecondOfFour };

struct Pass {
    int first, second;
    Evens first_evens, second_evens;
};

inline constexpr std::array<Pass, 6> kXTransPasses = {{
    {kRed + 2, kGreen + 2, Evens::kNone, Evens::kAll},
    {kGreen + 3, kBlue + 2, Evens::kAll, Evens::kNone},
    {kRed + 3, kGreen + 4, Evens::kNotFourth, Evens::kNone},
    {kGreen + 5, kBlue + 3, Evens::kAll, Evens::kNotSecondOfFour},
    {kRed + 4, kGreen + 6, Evens::kNotSecondOfFour, Evens::kAll},
    {kGreen + 7, kBlue + 4, Evens::kNone, Evens::kNotFourth},
}};

inline bool holds_sample(Evens e, std::uint32_t place)
{
    if (place % 2 == 1)
        return true;
    switch (e) {
        case Evens::kAll: return true;
        case Evens::kNone: return false;
        case Evens::kNotFourth: return place % 4 != 0;
        case Evens::kNotSecondOfFour: return place % 4 != 2;
    }
    return true;
}

inline std::uint32_t be(std::span<const std::uint8_t> d, std::size_t at, int n)
{
    std::uint32_t v = 0;
    for (int i = 0; i < n; ++i)
        v = v << 8 | d[at + static_cast<std::size_t>(i)];
    return v;
}

inline void put_be(std::vector<std::uint8_t>& out, std::uint32_t v, int n)
{
    for (int i = n - 1; i >= 0; --i)
        out.push_back(static_cast<std::uint8_t>(v >> (8 * i)));
}

// The place in the image of every sample in the lines of one group of a block,
// as an offset from the group's first sample; -1 where a line holds no sample.
struct Layout {
    std::uint32_t line_width = 0;
    std::vector<std::int64_t> places;  // kLineCount lines of line_width

    std::int64_t place(int line, std::uint32_t p) const { return places[static_cast<std::size_t>(line) * line_width + p]; }
};

inline Evens evens_of(const FujiHeader& h, int line)
{
    if (!h.xtrans)
        return Evens::kAll;
    for (const Pass& p : kXTransPasses) {
        if (p.first == line)
            return p.first_evens;
        if (p.second == line)
            return p.second_evens;
    }
    return Evens::kAll;
}

// False when the pattern does not put every sample in a place of its own that
// holds one.
inline bool make_layout(const FujiHeader& h, std::span<const std::uint8_t> colours, std::uint64_t stride, Layout& layout)
{
    const std::uint32_t bw = h.block_width, lw = h.xtrans ? bw / 3 * 2 : bw / 2;
    if (colours.size() != (h.xtrans ? 36u : 4u))
        return false;
    layout.line_width = lw;
    layout.places.assign(static_cast<std::size_t>(kLineCount) * lw, -1);
    for (std::uint32_t r = 0; r < 6; ++r)
        for (std::uint32_t c = 0; c < bw; ++c) {
            const std::uint8_t colour = h.xtrans ? colours[r * 6 + c % 6] : colours[(r % 2) * 2 + c % 2];
            const int line = colour == 0 ? kRed + 2 + static_cast<int>(r / 2)
                             : colour == 1 ? kGreen + 2 + static_cast<int>(r)
                             : colour == 2 ? kBlue + 2 + static_cast<int>(r / 2)
                                           : -1;
            if (line < 0)
                return false;
            const std::uint32_t p = h.xtrans ? c / 3 * 2 + (c % 3 != 0 ? 1 : 0) : c / 2;
            std::int64_t& slot = layout.places[static_cast<std::size_t>(line) * lw + p];
            if (slot >= 0 || !holds_sample(evens_of(h, line), p))
                return false;
            slot = static_cast<std::int64_t>(r * stride + c);
        }
    for (int line = 0; line < kLineCount; ++line) {
        const bool coded = (line >= kRed + 2 && line < kGreen) || (line >= kGreen + 2 && line < kBlue) || line >= kBlue + 2;
        for (std::uint32_t p = 0; p < lw; ++p)
            if (coded && holds_sample(evens_of(h, line), p) && layout.place(line, p) < 0)
                return false;
    }
    return true;
}

inline int quantise(int d)
{
    const int a = d < 0 ? -d : d;
    const int q = a == 0 ? 0 : a < 18 ? 1 : a < 67 ? 2 : a < 276 ? 3 : 4;
    return d < 0 ? -q : q;
}

struct Context {
    std::int32_t sum = 0, count = 0;

    int k() const
    {
        int k = 0;
        while (k < 15 && (count << k) < sum)
            ++k;
        return k;
    }

    void add(std::int32_t magnitude)
    {
        sum += magnitude;
        if (count == kMaxCount) {
            sum >>= 1;
            count >>= 1;
        }
        ++count;
    }
};

class BitReader {
public:
    explicit BitReader(std::span<const std::uint8_t> data) : data_(data) {}

    // Zeros up to the next one; consumes the one.
    std::uint32_t zeros()
    {
        std::uint32_t n = 0;
        for (;;) {
            refill();
            if (buffer_ != 0) {
                const int z = std::countl_zero(buffer_);
                n += static_cast<std::uint32_t>(z);
                buffer_ = buffer_ << z << 1;
                available_ -= z + 1;
                return n;
            }
            n += static_cast<std::uint32_t>(available_);
            available_ = 0;
            if (next_ > data_.size() + 8) {
                failed_ = true;
                return 0;
            }
        }
    }

    std::uint32_t read(int n)
    {
        if (n == 0)
            return 0;
        refill();
        const std::uint32_t v = static_cast<std::uint32_t>(buffer_ >> (64 - n));
        buffer_ <<= n;
        available_ -= n;
        return v;
    }

    bool failed() const { return failed_; }

private:
    void refill()
    {
        while (available_ <= 56) {
            const std::uint64_t byte = next_ < data_.size() ? data_[next_] : 0;
            buffer_ |= byte << (56 - available_);
            ++next_;
            available_ += 8;
        }
    }

    std::span<const std::uint8_t> data_;
    std::size_t next_ = 0;
    std::uint64_t buffer_ = 0;
    int available_ = 0;
    bool failed_ = false;
};

class BitWriter {
public:
    void put(std::uint32_t value, int n)
    {
        while (n > 24) {
            put(0, 24);
            n -= 24;
        }
        acc_ = acc_ << n | value;
        bits_ += n;
        while (bits_ >= 8) {
            bits_ -= 8;
            out_.push_back(static_cast<std::uint8_t>(acc_ >> bits_));
        }
        acc_ &= (std::uint64_t{1} << bits_) - 1;
    }

    std::vector<std::uint8_t> finish()
    {
        if (bits_ > 0)
            put(0, 8 - bits_);
        return std::move(out_);
    }

private:
    std::vector<std::uint8_t> out_;
    std::uint64_t acc_ = 0;
    int bits_ = 0;
};

// The coding of one block, in either direction: Io::sample returns the value
// of a place that holds a sample (decoding it, or reading it from the image and
// encoding it).
template <class Io>
class BlockCoder {
public:
    BlockCoder(const FujiHeader& h, const Layout& layout, Io& io)
        : h_(h), layout_(layout), io_(io), lw_(layout.line_width), buffer_(static_cast<std::size_t>(kLineCount) * (lw_ + 2), 0)
    {
        const std::int32_t start = std::max<std::int32_t>(2, ((std::int32_t{1} << h.bits) + 32) >> 6);
        for (auto* set : {&even_, &odd_})
            for (auto& contexts : *set)
                contexts.fill(Context{start, 1});
    }

    // Codes every group of the block; `origin` is the offset of the block's
    // first sample in the image, `stride` the image width.
    void run(std::int64_t origin, std::uint64_t stride)
    {
        static constexpr std::array<std::array<int, 2>, 6> kMoves = {{{kRed, kRed + 3},
                                                                      {kRed + 1, kRed + 4},
                                                                      {kGreen, kGreen + 6},
                                                                      {kGreen + 1, kGreen + 7},
                                                                      {kBlue, kBlue + 3},
                                                                      {kBlue + 1, kBlue + 4}}};
        for (std::uint32_t g = 0; g < h_.height / 6; ++g) {
            group_ = origin + static_cast<std::int64_t>(6 * g * stride);
            for (std::size_t i = 0; i < 6; ++i) {
                const Pass bayer{kXTransPasses[i].first, kXTransPasses[i].second, Evens::kAll, Evens::kAll};
                const Pass& ps = h_.xtrans ? kXTransPasses[i] : bayer;
                pass(ps, static_cast<int>(i % 3));
                extend(i % 2 == 0 ? kRed : kBlue);
                extend(kGreen);
            }
            for (const std::array<int, 2>& m : kMoves)
                std::copy_n(line(m[1]) - 1, lw_ + 2, line(m[0]) - 1);
            for (const int first : {kRed + 2, kGreen + 2, kBlue + 2}) {
                const int last = first == kGreen + 2 ? kBlue - 1 : first == kRed + 2 ? kGreen - 1 : kLineCount - 1;
                std::fill(line(first) - 1, line(last) + lw_ + 1, std::uint16_t{0});
                line(first)[-1] = line(first - 1)[0];
                line(first)[lw_] = line(first - 1)[lw_ - 1];
            }
        }
    }

private:
    std::uint16_t* line(int i) { return buffer_.data() + static_cast<std::size_t>(i) * (lw_ + 2) + 1; }

    void extend(int colour)
    {
        const int last = colour == kRed ? kRed + 4 : colour == kGreen ? kGreen + 7 : kBlue + 4;
        for (int i = colour + 2; i <= last; ++i) {
            line(i)[-1] = line(i - 1)[0];
            line(i)[lw_] = line(i - 1)[lw_ - 1];
        }
    }

    void pass(const Pass& ps, int set)
    {
        std::uint32_t e = 0, o = 1;
        while (e < lw_ || o < lw_) {
            if (e < lw_) {
                even(ps.first, ps.first_evens, e, set);
                even(ps.second, ps.second_evens, e, set);
                e += 2;
            }
            if (e > 8) {
                odd(ps.first, o, set);
                odd(ps.second, o, set);
                o += 2;
            }
        }
    }

    void even(int l, Evens rule, std::uint32_t p, int set)
    {
        std::uint16_t* cur = line(l);
        const std::uint16_t* prev = line(l - 1);
        const std::uint16_t* prev2 = line(l - 2);
        const int b = prev[p], c = prev[static_cast<std::ptrdiff_t>(p) - 1], d = prev[p + 1], f = prev2[p];
        const int cb = std::abs(c - b), fb = std::abs(f - b), db = std::abs(d - b);
        const int sum = cb > fb && cb > db ? f + d : db > cb && db > fb ? f + c : d + c;
        const int prediction = (sum + 2 * b) >> 2;
        if (!holds_sample(rule, p)) {
            cur[p] = static_cast<std::uint16_t>(prediction);
            return;
        }
        const int context = 9 * quantise(b - f) + quantise(c - b);
        cur[p] = io_.sample(prediction, context, even_[static_cast<std::size_t>(set)][static_cast<std::size_t>(std::abs(context))],
                            group_ + layout_.place(l, p));
    }

    void odd(int l, std::uint32_t p, int set)
    {
        std::uint16_t* cur = line(l);
        const std::uint16_t* prev = line(l - 1);
        const int a = cur[p - 1], b = prev[p], c = prev[p - 1], d = prev[p + 1], g = cur[p + 1];
        const int context = 9 * quantise(b - c) + quantise(c - a);
        const int prediction = (b > c && b > d) || (b < c && b < d) ? (g + a + 2 * b) >> 2 : (a + g) >> 1;
        cur[p] = io_.sample(prediction, context, odd_[static_cast<std::size_t>(set)][static_cast<std::size_t>(std::abs(context))],
                            group_ + layout_.place(l, p));
    }

    const FujiHeader& h_;
    const Layout& layout_;
    Io& io_;
    std::uint32_t lw_;
    std::vector<std::uint16_t> buffer_;
    std::array<std::array<Context, kContexts>, 3> even_{}, odd_{};
    std::int64_t group_ = 0;
};

struct Limits {
    std::int32_t total, half, max, escape, bits;

    explicit Limits(const FujiHeader& h)
        : total(std::int32_t{1} << h.bits), half(total / 2), max(total - 1), escape(3 * static_cast<std::int32_t>(h.bits) - 1),
          bits(static_cast<std::int32_t>(h.bits))
    {
    }
};

class Decoding {
public:
    Decoding(const FujiHeader& h, std::span<const std::uint8_t> data, std::uint16_t* image) : limits_(h), reader_(data), image_(image) {}

    std::uint16_t sample(int prediction, int context, Context& ctx, std::int64_t place)
    {
        const std::uint32_t z = reader_.zeros();
        std::int32_t folded;
        if (z < static_cast<std::uint32_t>(limits_.escape)) {
            const int k = ctx.k();
            folded = static_cast<std::int32_t>((z << k) + reader_.read(k));
        } else {
            folded = static_cast<std::int32_t>(reader_.read(limits_.bits)) + 1;
        }
        if (folded >= limits_.total)
            failed_ = true;
        const std::int32_t residual = folded & 1 ? -1 - folded / 2 : folded / 2;
        ctx.add(std::abs(residual));
        std::int32_t v = context < 0 ? prediction - residual : prediction + residual;
        if (v < 0)
            v += limits_.total;
        else if (v > limits_.max)
            v -= limits_.total;
        v = std::clamp(v, 0, limits_.max);
        image_[place] = static_cast<std::uint16_t>(v);
        return static_cast<std::uint16_t>(v);
    }

    bool failed() const { return failed_ || reader_.failed(); }

private:
    Limits limits_;
    BitReader reader_;
    std::uint16_t* image_;
    bool failed_ = false;
};

class Encoding {
public:
    Encoding(const FujiHeader& h, const std::uint16_t* image) : limits_(h), image_(image) {}

    std::uint16_t sample(int prediction, int context, Context& ctx, std::int64_t place)
    {
        const std::int32_t v = image_[place];
        std::int32_t residual = context < 0 ? prediction - v : v - prediction;
        if (residual < -limits_.half)
            residual += limits_.total;
        else if (residual >= limits_.half)
            residual -= limits_.total;
        const std::uint32_t folded = static_cast<std::uint32_t>(residual >= 0 ? 2 * residual : -2 * residual - 1);
        const int k = ctx.k();
        const std::uint32_t q = folded >> k;
        if (q < static_cast<std::uint32_t>(limits_.escape)) {
            writer_.put(0, static_cast<int>(q));
            writer_.put(1, 1);
            writer_.put(folded & ((std::uint32_t{1} << k) - 1), k);
        } else {
            writer_.put(0, limits_.escape);
            writer_.put(1, 1);
            writer_.put(folded - 1, limits_.bits);
        }
        ctx.add(std::abs(residual));
        return static_cast<std::uint16_t>(v);
    }

    std::vector<std::uint8_t> finish() { return writer_.finish(); }

private:
    Limits limits_;
    BitWriter writer_;
    const std::uint16_t* image_;
};

inline std::size_t sizes_end(const FujiHeader& h) { return kHeaderBytes + (4 * static_cast<std::size_t>(h.blocks) + 15) / 16 * 16; }

}  // namespace fuji_detail

// Reads the header at the start of `data`: false when it is not lossless
// compressed data of a shape this coder takes.
inline bool read_fuji_header(std::span<const std::uint8_t> data, FujiHeader& h)
{
    using fuji_detail::be;
    if (data.size() < fuji_detail::kHeaderBytes || data[0] != 'I' || data[1] != 'S' || data[2] != 1 || (data[3] != 0 && data[3] != 16))
        return false;
    h.xtrans = data[3] == 16;
    h.bits = data[4];
    h.height = be(data, 5, 2);
    h.rounded_width = be(data, 7, 2);
    h.width = be(data, 9, 2);
    h.block_width = be(data, 11, 2);
    h.blocks = data[13];
    const std::uint32_t groups = be(data, 14, 2);
    return (h.bits == 12 || h.bits == 14 || h.bits == 16) && h.height > 0 && h.height % 6 == 0 && groups == h.height / 6 &&
           h.block_width >= 24 && h.block_width % 12 == 0 && h.blocks > 0 && h.rounded_width == h.blocks * h.block_width &&
           h.width <= h.rounded_width && h.width + h.block_width > h.rounded_width;
}

// The header's 16 bytes.
inline std::vector<std::uint8_t> fuji_header_bytes(const FujiHeader& h)
{
    using fuji_detail::put_be;
    std::vector<std::uint8_t> out = {'I', 'S', 1, static_cast<std::uint8_t>(h.xtrans ? 16 : 0), static_cast<std::uint8_t>(h.bits)};
    put_be(out, h.height, 2);
    put_be(out, h.rounded_width, 2);
    put_be(out, h.width, 2);
    put_be(out, h.block_width, 2);
    put_be(out, h.blocks, 1);
    put_be(out, h.height / 6, 2);
    return out;
}

namespace fuji_detail {

// The rounded_width x height samples of `data` (header, block sizes and
// blocks); false when the data or the pattern does not fit.
inline bool decode(std::span<const std::uint8_t> data, const FujiData& fuji, std::vector<std::uint16_t>& image)
{
    const FujiHeader& h = fuji.header;
    Layout layout;
    if (!make_layout(h, std::span(fuji.colours).first(fuji.colour_count()), h.rounded_width, layout) || data.size() < sizes_end(h))
        return false;
    std::vector<std::span<const std::uint8_t>> blocks;
    std::size_t at = sizes_end(h);
    for (std::uint32_t b = 0; b < h.blocks; ++b) {
        const std::size_t size = be(data, kHeaderBytes + 4 * b, 4);
        if (size > data.size() - at)
            return false;
        blocks.push_back(data.subspan(at, size));
        at += size;
    }
    image.assign(static_cast<std::size_t>(h.rounded_width) * h.height, 0);
    std::vector<char> ok(h.blocks, 0);
    sensor_detail::for_each_band(h.blocks, [&](std::size_t b) {
        Decoding io(h, blocks[b], image.data());
        BlockCoder<Decoding> coder(h, layout, io);
        coder.run(static_cast<std::int64_t>(b * h.block_width), h.rounded_width);
        ok[b] = io.failed() ? 0 : 1;
    });
    return std::find(ok.begin(), ok.end(), 0) == ok.end();
}

// The data of `image` (rounded_width x height samples, each at most
// 2^bits - 1): the header, the block sizes, and each block's code followed by
// zero bytes up to a multiple of 16. Empty when the pattern does not fit.
inline std::vector<std::uint8_t> encode(std::span<const std::uint16_t> image, const FujiData& fuji)
{
    const FujiHeader& h = fuji.header;
    Layout layout;
    if (!make_layout(h, std::span(fuji.colours).first(fuji.colour_count()), h.rounded_width, layout) ||
        image.size() != static_cast<std::size_t>(h.rounded_width) * h.height)
        return {};
    std::vector<std::vector<std::uint8_t>> blocks(h.blocks);
    sensor_detail::for_each_band(h.blocks, [&](std::size_t b) {
        Encoding io(h, image.data());
        BlockCoder<Encoding> coder(h, layout, io);
        coder.run(static_cast<std::int64_t>(b * h.block_width), h.rounded_width);
        blocks[b] = io.finish();
        blocks[b].resize((blocks[b].size() + 15) / 16 * 16, 0);
    });
    std::vector<std::uint8_t> out = fuji_header_bytes(h);
    for (const std::vector<std::uint8_t>& b : blocks)
        put_be(out, static_cast<std::uint32_t>(b.size()), 4);
    out.resize(sizes_end(h), 0);
    for (const std::vector<std::uint8_t>& b : blocks)
        out.insert(out.end(), b.begin(), b.end());
    return out;
}

}  // namespace fuji_detail

// The size of the data that starts at `data` (header, block sizes and
// blocks), by its block sizes; 0 when it does not fit in `data`.
inline std::uint64_t fuji_data_size(std::span<const std::uint8_t> data, const FujiHeader& h)
{
    using namespace fuji_detail;
    if (data.size() < sizes_end(h))
        return 0;
    std::uint64_t size = sizes_end(h);
    for (std::uint32_t b = 0; b < h.blocks; ++b)
        size += be(data, kHeaderBytes + 4 * b, 4);
    return size <= data.size() ? size : 0;
}

// The samples of `data`, Fuji's compressed data: `width` columns, the width of
// the image when every sample past it is zero, else the rounded width. False
// unless the samples encode back into exactly `data`.
inline bool fuji_samples(std::span<const std::uint8_t> data, const FujiData& fuji, std::vector<std::uint16_t>& samples,
                         std::uint64_t& width)
{
    const FujiHeader& h = fuji.header;
    if (!fuji_detail::decode(data, fuji, samples))
        return false;
    const std::vector<std::uint8_t> again = fuji_detail::encode(samples, fuji);
    if (!std::equal(again.begin(), again.end(), data.begin(), data.end()))
        return false;
    const std::size_t rw = h.rounded_width, w = h.width;
    std::uint16_t* s = samples.data();
    width = rw;
    if (w == rw)
        return true;
    for (std::size_t y = 0; y < h.height; ++y)
        if (std::any_of(s + y * rw + w, s + (y + 1) * rw, [](std::uint16_t v) { return v != 0; }))
            return true;
    for (std::size_t y = 1; y < h.height; ++y)
        std::copy(s + y * rw, s + y * rw + w, s + y * w);
    samples.resize(w * h.height);
    width = w;
    return true;
}

// Undoes fuji_samples into `out`: `samples` holds `width` x height samples,
// and is widened in place to the rounded width. False when they do not encode
// into exactly out.size() bytes.
inline bool fuji_restore(std::vector<std::uint16_t>& samples, std::uint64_t width, const FujiData& fuji, std::span<std::uint8_t> out)
{
    const FujiHeader& h = fuji.header;
    const std::size_t rw = h.rounded_width, w = static_cast<std::size_t>(width);
    if ((width != h.width && width != h.rounded_width) || samples.size() != w * h.height)
        return false;
    const std::uint16_t max = static_cast<std::uint16_t>((std::uint32_t{1} << h.bits) - 1);
    if (std::any_of(samples.begin(), samples.end(), [max](std::uint16_t v) { return v > max; }))
        return false;
    if (w < rw) {
        samples.resize(rw * h.height, 0);
        std::uint16_t* s = samples.data();
        for (std::size_t y = h.height; y-- > 0;) {
            if (y > 0)
                std::copy_backward(s + y * w, s + y * w + w, s + y * rw + w);
            std::fill(s + y * rw + w, s + (y + 1) * rw, std::uint16_t{0});
        }
    }
    const std::vector<std::uint8_t> bytes = fuji_detail::encode(samples, fuji);
    if (bytes.size() != out.size())
        return false;
    std::copy(bytes.begin(), bytes.end(), out.begin());
    return true;
}

}  // namespace flz::detail
