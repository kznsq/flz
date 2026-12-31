// Black-and-white pictures, one bit a pixel (scanned pages, faxes, masks,
// halftones), coded pixel by pixel.
//
// A picture is rows of whole bytes, the highest bit of a byte leftmost. The
// more common of the two values is paper, the other ink. A stretch of paper
// in the middle of paper is one decision; every other pixel is one of its
// own, coded with a probability mixed from what 32 contexts of the pixel saw:
// - the pixels around, by templates of 6 to 60, near and far;
// - where the rows above change from paper to ink and back;
// - how much ink there is around;
// - the pixels around earlier places that look like this one. A page of text
//   repeats its letters, so the pixels before a place mostly stand elsewhere
//   already, and there those after it are known, too. Places are found by a
//   hash of the nearest pixels and compared over a window; the best two are
//   followed, and all vote on the pixel, the more the less they differ;
// - the pixels one step of a repeated pattern away, for halftones: the packer
//   finds the two offsets at which the picture is most like itself.
// Five sets of weights mix all that, a last one mixes them, and two tables
// refine the result. The model computes in whole numbers only.
//
// find_bitmaps finds such pictures in any input by their bytes alone: most
// are all paper or all ink, the others hold few changes, and there is a
// distance, the length of a row, at which the input is much like itself.
// Pictures in the fax code of T.6 (fax_coding.hpp), in PDF documents and TIFF
// files, are read into rows and coded like the others; unpacking writes the fax
// code again. Pictures one after the other with rows of the same length, the
// pages of a document or the strips of a page, make a sheet: they are coded as
// one, so that the letters of a page are known on the next.
//
// Table, after a code region table whose one region, of kind kBitmaps, covers
// the whole input: a byte with the number of sheets that may be unpacked at once
// (1 to kBitmapThreads); a varint with the number of pictures (one or more); per
// picture, in order:
//   - a varint with the bytes since the end of the picture before (or the start);
//   - a flags byte (kPaperOnes: paper is ones; kFollows: of one sheet with the
//     picture before; kFax: in a fax code, and then kFaxAligned, kFaxReversed,
//     kFaxEndMark and kFaxOthers for its form);
//   - a varint with the bytes of a row (kMinRow to kMaxRow), or for a fax code
//     with the pixels of one (1 to 8 * kMaxRow), and a varint with the number of
//     rows (one or more). The pictures of a sheet have rows of as many bytes;
//   - for a fax code, a varint with its bytes in the input, a byte with the bits
//     after the code in its last byte, and with kFaxOthers a varint with the
//     number of places in FaxForm::others and those, each a varint;
//   - for the first of a sheet, two offsets of two bytes each (columns to the
//     right plus 32, 0 to 64; rows up, 0 to 24; to the pixel that they lead to,
//     which comes before, or 32 and 0 for none), and a varint with the size of
//     the sheet's code. The others have the flag kPaperOnes of the first.
// Then the codes of the sheets, and, unless nothing is left of the input, the
// packed stream of the input without the pictures, with its own byte 0.
#pragma once

#include <algorithm>
#include <array>
#include <atomic>
#include <bit>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <future>
#include <memory>
#include <span>
#include <utility>
#include <vector>

#include "code_filter.hpp"
#include "fax_coding.hpp"
#include "field_model.hpp"

namespace flz::detail {

namespace bitmap_detail {

using word_detail::hash;
using word_detail::kFineLeast;
using word_detail::kFineMost;
using word_detail::kStretch12;
using word_detail::squash22;

inline constexpr std::size_t kMinRow = 8, kMaxRow = 8192;          // bytes
inline constexpr std::uint64_t kMaxBytes = std::uint64_t{1} << 28;  // of a picture
inline constexpr std::size_t kBitmapThreads = 4;
inline constexpr int kMinTableBits = 12, kMaxTableBits = 20;

// How far away a pixel is, which comes before this one; nothing, when both are 0.
struct Offset {
    int right = 0, up = 0;
    bool operator==(const Offset&) const = default;
};
inline constexpr int kMostRight = 32, kMostUp = 24;

inline constexpr std::uint8_t kPaperOnes = 1, kFollows = 2, kFax = 4, kFaxAligned = 8, kFaxReversed = 16, kFaxEndMark = 32, kFaxOthers = 64;
inline constexpr std::uint64_t kMaxSheet = std::uint64_t{1} << 23;  // bytes of rows that the encoder joins
// The most bytes that the rows of all fax codes of an input of so many bytes
// may take (Bitmap::held). A few bytes of code can stand for a large blank page,
// and each of its rows is coded: without a limit, a tiny file could take hours
// to unpack.
constexpr std::uint64_t most_fax_rows(std::uint64_t input) { return input * 128 + (std::uint64_t{1} << 24); }

struct Bitmap {
    std::uint64_t begin = 0;       // in the input
    std::size_t row = 0, rows = 0;  // bytes of a row, rows
    bool ones = false;             // paper is ones
    std::array<Offset, 2> steps{};
    bool follows = false;          // of one sheet with the picture before
    std::uint64_t fax_bytes = 0;   // in the input, for one in a fax code of the form `fax`
    FaxForm fax;
    std::uint64_t bytes() const { return std::uint64_t{row} * rows; }
    // What its rows take while they are coded (Rows).
    std::uint64_t held() const { return (std::uint64_t{row} + 40) * rows; }
    std::uint64_t in_input() const { return fax_bytes != 0 ? fax_bytes : bytes(); }
};

// The binary logarithm of the number of slots per context.
constexpr int table_bits(std::uint64_t pixels) { return std::clamp(static_cast<int>(std::bit_width(pixels)) - 3, kMinTableBits, kMaxTableBits); }

// Rows of pixels as bits, ink set, the leftmost highest, with paper around:
// 64 pixels at each side and 64 rows above.
class Rows {
public:
    Rows(std::size_t width, std::size_t height) : words_((width + 2 * kSide + 63) / 64 + 2), bits_(words_ * (height + kAbove + 2)) {}
    std::uint64_t* row(std::ptrdiff_t y) { return bits_.data() + static_cast<std::size_t>(y + kAbove) * words_; }
    const std::uint64_t* row(std::ptrdiff_t y) const { return bits_.data() + static_cast<std::size_t>(y + kAbove) * words_; }
    // The 64 pixels of a row that end with column x, which is the lowest bit; x from -1 to the width + 62.
    static std::uint64_t ending(const std::uint64_t* r, std::ptrdiff_t x)
    {
        const std::size_t at = static_cast<std::size_t>(x + kSide), w = at >> 6, b = at & 63;
        return b == 63 ? r[w] : r[w] >> (63 - b) | (w == 0 ? 0 : r[w - 1] << (b + 1));
    }
    static void set(std::uint64_t* r, std::size_t x) { r[(x + kSide) >> 6] |= std::uint64_t{1} << (63 - ((x + kSide) & 63)); }
    static int at(const std::uint64_t* r, std::size_t x) { return static_cast<int>(r[(x + kSide) >> 6] >> (63 - ((x + kSide) & 63)) & 1); }
    // Reads the row from bytes, or writes it to them; `flip` is 255 where paper is ones.
    static void read(std::uint64_t* r, const std::uint8_t* bytes, std::size_t count, std::uint8_t flip)
    {
        for (std::size_t i = 0; i < count; ++i)
            r[(i >> 3) + 1] |= static_cast<std::uint64_t>(static_cast<std::uint8_t>(bytes[i] ^ flip)) << (56 - 8 * (i & 7));
    }
    static void write(const std::uint64_t* r, std::uint8_t* bytes, std::size_t count, std::uint8_t flip)
    {
        for (std::size_t i = 0; i < count; ++i)
            bytes[i] = static_cast<std::uint8_t>(static_cast<std::uint8_t>(r[(i >> 3) + 1] >> (56 - 8 * (i & 7))) ^ flip);
    }

private:
    static constexpr std::ptrdiff_t kSide = 64, kAbove = 64;
    std::size_t words_;
    std::vector<std::uint64_t> bits_;
};

// Single pixels, each {rows up, columns to the right}, that tell the most
// about a pixel beside the other templates: found by a search over scanned
// pages, one after the other.
struct Pixel {
    std::int8_t up, right;
};
inline constexpr std::size_t kSparse = 6;
inline constexpr std::array<std::array<Pixel, 16>, kSparse> kTemplates{{
    {{{14, 0}, {3, 0}, {6, 0}, {1, 0}, {5, 1}, {1, 2}, {3, 2}, {9, 1}, {2, -1}, {5, 2}, {2, 1}, {9, -1}, {10, 0}, {7, 1}, {10, 2}, {7, -1}}},
    {{{14, 0}, {3, 0}, {6, 0}, {1, 0}, {5, 1}, {3, 1}, {11, 1}, {5, -1}, {14, 4}, {4, 2}, {1, 3}, {1, -1}, {6, 3}, {1, 1}, {8, 2}, {6, 1}}},
    {{{14, 0}, {3, 0}, {6, 0}, {1, 0}, {4, 1}, {9, 1}, {2, 1}, {6, 2}, {1, 2}, {3, -1}, {8, -2}, {4, 3}, {8, 4}, {1, 4}, {1, 9}, {4, 5}}},
    {{{3, 0}, {6, 0}, {10, 0}, {1, 0}, {4, 1}, {2, 0}, {4, -1}, {6, 1}, {8, -2}, {2, -1}, {3, -2}, {8, 0}, {14, 0}, {0, -1}, {14, -4}, {5, -4}}},
    {{{3, 0}, {6, 0}, {10, 0}, {1, 0}, {4, 1}, {2, 1}, {5, 2}, {1, 2}, {9, 1}, {2, -1}, {9, -1}, {2, 2}, {1, 7}, {4, 7}, {5, 4}, {1, 4}}},
    {{{3, 0}, {6, 0}, {14, 0}, {1, 0}, {5, 1}, {3, 1}, {10, 0}, {6, -1}, {6, 4}, {1, 4}, {0, -1}, {10, 2}, {7, -3}, {3, -1}, {7, 1}, {5, -3}}},
}};

template <bool kDecode> class Coder {
public:
    Coder(const Bitmap& b, std::vector<std::uint8_t>* out, std::span<const std::uint8_t> in)
        : b_(b), width_(b.row * 8), port_(out, in), rows_(width_, b.rows), bits_(table_bits(b.bytes() * 8))
    {
        table_.allocate(kContexts << bits_);
        for (auto& w : weights_)
            w.set_up(kInputs, kSetSize, 250);
        last_.assign(kSets * 64, 65536 / static_cast<std::int32_t>(kSets));
        history_.assign(kContexts * 256, 0);
        by_guess_.set_up(1024);
        by_pixels_.set_up(65536);
        blank_.assign(16 * 16, 0);
        trust_.assign(64 * 32, 0);
        places_.assign(std::size_t{kWays * kLooks} << kPlaceBits, 0);
        guides_.assign(width_, {});
        seconds_.assign(width_, {});
    }
    static constexpr std::uint64_t memory(std::uint64_t row, std::uint64_t rows)
    {
        return (std::uint64_t{kContexts * 4} << table_bits(row * rows * 8)) + (std::uint64_t{kWays * kLooks * 4} << kPlaceBits) + row * 8 * 2 * sizeof(Guide) + (row + 40) * (rows + 66) +
               word_detail::FineRefiner::bytes(65536 + 1024) + kSets * Weights::bytes(kInputs, kSetSize) + 65536;
    }

    // Codes the picture at `in`, or unpacks it to `out`.
    // False for a code that ends before the picture does.
    bool run(const std::uint8_t* in, std::uint8_t* out)
    {
        const std::uint8_t flip = b_.ones ? 255 : 0;
        for (std::size_t y = 0; y < b_.rows; ++y) {
            std::uint64_t* const now = rows_.row(static_cast<std::ptrdiff_t>(y));
            if constexpr (!kDecode)
                Rows::read(now, in + y * b_.row, b_.row, flip);
            code_row(static_cast<std::ptrdiff_t>(y), now);
            if constexpr (kDecode)
                Rows::write(now, out + y * b_.row, b_.row, flip);
            if (kDecode && port_.past_end())
                return false;
        }
        port_.finish();
        return true;
    }
    std::uint64_t pixels() const { return pixels_; }  // that were a decision of their own

private:
    static constexpr std::size_t kContexts = 32, kExtra = 8, kInputs = kContexts * 3 + kExtra, kSets = 5, kSetSize = 1024;
    static constexpr int kPlaceBits = 16, kAhead = 16;
    static constexpr std::size_t kWays = 8, kLooks = 2, kSpan = 32, kAbove = 17;
    static constexpr std::ptrdiff_t kLongest = 4000;  // run of pixels that is told from longer ones
    // The window over which places are compared: columns before, rows above, columns after.
    static constexpr int kBefore = 12, kUp = 11, kAfter = 8;
    using Weights = field_detail::PacedWeights<3, 60>;
    using Above = std::array<const std::uint64_t*, kAbove>;

    // An earlier place that looks like this one, `left` columns and `up` rows away.
    struct Guide {
        std::int32_t left = 0, up = 0;
        int score = 0;  // 0: none
    };

    static constexpr std::uint64_t low(std::uint64_t v, int n) { return v & ((std::uint64_t{1} << n) - 1); }

    void code_row(std::ptrdiff_t y, std::uint64_t* now)
    {
        const auto w = static_cast<std::ptrdiff_t>(width_), span = static_cast<std::ptrdiff_t>(kSpan);
        Above above;
        for (std::size_t k = 0; k < kAbove; ++k)
            above[k] = rows_.row(y - static_cast<std::ptrdiff_t>(k));
        std::uint64_t left = 0;    // the pixels before in this row, the last lowest
        std::ptrdiff_t since = 0;  // the pixels since the last change in it
        Guide guide;
        std::size_t blanks = 0;
        for (std::ptrdiff_t x = 0; x < w; ++x) {
            if (x % span == 0 && x + span <= w && left == 0) {
                // With five columns more at each side.
                const auto ink = [&](std::size_t k) { return low(Rows::ending(above[k], x + span + 5), kSpan + 12); };
                if ((ink(1) | ink(2)) == 0) {
                    std::size_t clear = 0;
                    while (clear < 9 && ink(clear + 3) == 0)
                        ++clear;
                    std::uint32_t& slot = blank_[clear << 4 | std::min<std::size_t>(blanks, 15)];
                    const int chance = std::clamp(static_cast<int>((slot ^ 0x80000000u) >> 16), kFineLeast, 65535 - kFineLeast);
                    const int bit = port_.code(!kDecode && low(Rows::ending(now, x + span - 1), kSpan) == 0 ? 1 : 0, chance);
                    word_detail::slot_update(slot, bit, kSlotLimit);
                    if (bit != 0) {
                        ++blanks;
                        since = std::min(since + span, kLongest);
                        guide = {};
                        std::fill_n(guides_.begin() + x, kSpan, Guide{});
                        x += span - 1;
                        continue;
                    }
                    blanks = 0;
                }
            }
            const int bit = code_pixel(x, y, now, above, left, since, guide);
            since = bit == static_cast<int>(left & 1) ? std::min(since + 1, kLongest) : 0;
            left = left << 1 | static_cast<std::uint64_t>(bit);
            if constexpr (kDecode)
                if (bit != 0)
                    Rows::set(now, static_cast<std::size_t>(x));
        }
    }

    // How much the pixels known around (x, y) differ from those around the place that `g` leads to.
    int differ(std::ptrdiff_t x, std::ptrdiff_t y, std::uint64_t left, const Guide& g) const
    {
        const std::ptrdiff_t gx = x - g.left, gy = y - g.up;
        int d = std::popcount(low(left ^ Rows::ending(rows_.row(gy), gx - 1), kBefore)) * 2;
        for (std::ptrdiff_t k = 1; k <= kUp; ++k)
            d += std::popcount(low(Rows::ending(rows_.row(y - k), x + kAfter) ^ Rows::ending(rows_.row(gy - k), gx + kAfter), kBefore + kAfter + 1)) * (k <= 2 ? 2 : 1);
        return d;
    }
    bool leads_back(std::ptrdiff_t x, std::ptrdiff_t y, const Guide& g) const
    {
        const std::ptrdiff_t gx = x - g.left;
        return g.up <= y && gx >= 0 && gx < static_cast<std::ptrdiff_t>(width_) && (g.up > 0 || g.left > 0);
    }
    // The pixels from `l` columns before column `cx` of row `cy` to `r` after it, those not known yet as paper.
    std::uint64_t around(std::ptrdiff_t x, std::ptrdiff_t y, std::ptrdiff_t cx, std::ptrdiff_t cy, int l, int r) const
    {
        if (cy > y)
            return 0;
        const std::ptrdiff_t end = std::clamp<std::ptrdiff_t>(cx + r, -1, static_cast<std::ptrdiff_t>(width_) + 62);
        std::uint64_t v = Rows::ending(rows_.row(cy), end);
        if (cy == y && end >= x)
            v = end - x >= 63 ? 0 : v >> (end - x + 1) << (end - x + 1);
        return low(v, l + r + 1);
    }

    // What earlier places that look like this one say.
    struct Said {
        std::uint64_t vote = 0;      // 0: none, else how many of them have ink here, 1 to 16
        std::uint64_t distance = 0;  // of the nearest, in steps
        Guide best, second;
    };
    Said ask(std::ptrdiff_t x, std::ptrdiff_t y, std::uint64_t left, const Guide& guide, const std::array<std::uint32_t*, kLooks>& looks) const
    {
        std::array<Guide, 4 + kWays * kLooks> place;
        std::array<int, 4 + kWays * kLooks> far;
        std::size_t many = 0;
        const auto offer = [&](const Guide& g) {
            if (g.score <= 0 || !leads_back(x, y, g))
                return;
            for (std::size_t k = 0; k < many; ++k)
                if (place[k].left == g.left && place[k].up == g.up)
                    return;
            place[many++] = g;
        };
        offer(guide);
        offer(guides_[static_cast<std::size_t>(x)]);
        offer(second_);
        offer(seconds_[static_cast<std::size_t>(x)]);
        for (const std::uint32_t* const look : looks)
            for (std::size_t k = 0; k < kWays && look[k] != 0; ++k) {
                const std::uint32_t at = look[k] - 1;
                offer({static_cast<std::int32_t>(x - static_cast<std::ptrdiff_t>(at % width_)), static_cast<std::int32_t>(y - static_cast<std::ptrdiff_t>(at / width_)), 1});
            }
        Said said;
        if (many == 0) {
            said.distance = 18;
            return said;
        }
        constexpr int kNone = 1000;
        int nearest = kNone, next = kNone;
        for (std::size_t k = 0; k < many; ++k) {
            const int d = far[k] = differ(x, y, left, place[k]);
            Guide g = place[k];
            g.score = std::max(d == 0 ? 63 : 60 - d, 1);
            if (d < nearest) {
                next = nearest;
                said.second = said.best;
                nearest = d;
                said.best = g;
            } else if (d < next) {
                next = d;
                said.second = g;
            }
        }
        int all = 0, ink = 0;
        for (std::size_t k = 0; k < many; ++k) {
            const int weight = 4096 >> std::min((far[k] - nearest) / 6, 12);
            all += weight;
            ink += weight * static_cast<int>(Rows::ending(rows_.row(y - place[k].up), x - place[k].left) & 1);
        }
        said.vote = 1 + static_cast<std::uint64_t>(ink * 15 / all);
        said.distance = static_cast<std::uint64_t>(nearest < 8 ? nearest : nearest < 32 ? 6 + nearest / 4 : nearest < 96 ? 12 + nearest / 16 : 18);
        return said;
    }

    int code_pixel(std::ptrdiff_t x, std::ptrdiff_t y, const std::uint64_t* now, const Above& above, std::uint64_t left, std::ptrdiff_t since, Guide& guide)
    {
        ++pixels_;
        const std::size_t column = static_cast<std::size_t>(x);
        std::array<std::uint64_t, kAbove> r{left};  // the rows above, the pixel kAhead columns to the right lowest
        for (std::size_t k = 1; k < kAbove; ++k)
            r[k] = Rows::ending(above[k], x + kAhead);
        // `l` pixels to the left, the one `k` rows up and `rr` to the right of it; and the last n before this one.
        const auto up = [&](std::size_t k, int l, int rr) { return low(r[k] >> (kAhead - rr), l + rr + 1); };
        const auto before = [&](int n) { return low(left, n); };

        // The earlier places. Where all is paper or all ink around, the one followed so far is kept.
        const std::uint64_t look = before(5) | up(1, 4, 4) << 5 | up(2, 4, 4) << 14 | up(3, 3, 3) << 23 | up(4, 2, 2) << 30, look2 = before(3) | up(1, 3, 5) << 3 | up(2, 2, 3) << 12;
        const bool plain = look == 0 || look == (std::uint64_t{1} << 35) - 1;
        const auto place_of = [](std::uint64_t h) { return static_cast<std::size_t>(h >> (64 - kPlaceBits)) * kWays; };
        const std::array<std::uint32_t*, kLooks> looks{&places_[place_of(hash(look, 77))], &places_[(kWays << kPlaceBits) + place_of(hash(look2, 78))]};
        Said said;
        if (!plain) {
            said = ask(x, y, left, guide, looks);
        } else {
            said.distance = 18;
            said.best = guides_[column].score > guide.score ? guides_[column] : guide;
            if (said.best.score > 0 && !leads_back(x, y, said.best))
                said.best = {};
        }
        Guide& best = said.best;
        const Guide& second = said.second;
        const auto trust_in = [](const Guide& g) { return g.score > 0 ? static_cast<std::size_t>(std::min(g.score, 63) / 4 + 1) : std::size_t{0}; };
        const auto near_place = [&](const Guide& g) {
            const std::ptrdiff_t gx = x - g.left, gy = y - g.up;
            return g.score > 0 ? around(x, y, gx, gy, 1, 1) | around(x, y, gx, gy + 1, 1, 1) << 3 | around(x, y, gx, gy - 1, 1, 1) << 6 : 0;
        };
        const std::uint64_t there = near_place(best), there2 = near_place(second);
        const std::size_t trust = trust_in(best), trust2 = trust_in(second);
        const int guess = best.score > 0 ? static_cast<int>(there >> 1 & 1) : -1;

        // One step of a repeated pattern away.
        std::array<std::uint64_t, 2> step{};
        for (std::size_t k = 0; k < 2; ++k)
            if (const Offset o = b_.steps[k]; o != Offset{}) {
                const std::ptrdiff_t cx = x + o.right, cy = y - o.up;
                step[k] = around(x, y, cx, cy, 2, 2) | around(x, y, cx, cy + 1, 1, 1) << 5 | around(x, y, cx, cy - 1, 1, 1) << 8;
            }

        // How far the row above goes on as it is, to the left and to the right.
        const std::uint64_t over = r[1] >> kAhead;  // this column lowest
        const int back = std::min(std::countr_zero((over ^ over >> 1) | std::uint64_t{1} << 40), 40);
        const std::uint64_t ahead = up(1, 0, 8);  // this column highest
        const int forward = std::min(std::countl_zero(((ahead >> 8) != 0 ? ~ahead : ahead) << 56), 8);
        const std::uint64_t run = static_cast<std::uint64_t>(std::min<std::ptrdiff_t>(since, 63));

        const std::uint64_t four = before(2) | up(1, 1, 1) << 2 | up(2, 0, 0) << 5;
        const std::uint64_t t10 = before(4) | up(1, 2, 2) << 4 | up(2, 0, 0) << 9, t12 = before(4) | up(1, 2, 2) << 4 | up(2, 1, 1) << 9;
        const std::uint64_t t16 = before(4) | up(1, 3, 3) << 4 | up(2, 2, 2) << 11;
        std::uint64_t straight = 0, leaning = 0, leaning2 = 0;  // columns of pixels upwards
        for (std::size_t k = 1; k < 12; ++k) {
            straight = straight << 1 | (r[k] >> kAhead & 1);
            leaning = leaning << 1 | (r[k] >> (static_cast<std::size_t>(kAhead) - k) & 1);
            leaning2 = leaning2 << 1 | (r[k] >> (static_cast<std::size_t>(kAhead) + k) & 1);
        }
        // How much ink there is around, and where the rows above change.
        const auto in_steps = [](int v) { return static_cast<std::uint64_t>(v < 8 ? v : v < 64 ? 6 + v / 8 : 13 + v / 64); };
        const int near_ink = std::popcount(before(8)) + std::popcount(up(1, 8, 8)) + std::popcount(up(2, 8, 8)) + std::popcount(up(3, 8, 8)) + std::popcount(up(4, 6, 6));
        int far_ink = std::popcount(before(32));
        for (std::size_t k = 1; k < 12; ++k)
            far_ink += std::popcount(low(r[k], 32));
        const auto change = [&](std::size_t k) {
            const std::uint64_t v = r[k] ^ r[k] >> 1;
            const int to_right = std::min(std::countl_zero(low(v, kAhead) << (64 - kAhead) | std::uint64_t{1} << 40), 16);
            const int to_left = std::min(std::countr_zero(v >> kAhead | std::uint64_t{1} << 40), 24);
            return static_cast<std::uint64_t>(to_right) << 5 | static_cast<std::uint64_t>(to_left) | (r[k] >> kAhead & 1) << 10;
        };
        const std::uint64_t c1 = change(1), c2 = change(2), c3 = change(3);

        std::array<std::uint32_t*, kContexts> slot;
        std::size_t n = 0;
        const auto add = [&](std::uint64_t v) {
            slot[n] = table_.data() + (n << bits_) + static_cast<std::size_t>(hash(n + 1, v) >> (64 - bits_));
            prefetch(slot[n]);
            ++n;
        };
        add(four);
        add(t12);
        add(t16);
        add(before(8) | up(1, 6, 6) << 8 | up(2, 5, 5) << 21 | up(3, 3, 3) << 32 | up(4, 2, 2) << 39);
        add(hash(before(9) | up(1, 7, 7) << 9 | up(2, 6, 6) << 24 | up(3, 5, 5) << 37 | up(4, 4, 4) << 48, up(5, 3, 3) | up(6, 2, 2) << 7 | up(7, 1, 1) << 12));
        add(before(3) | straight << 3 | up(1, 1, 1) << 14);
        add(before(16) | up(1, 0, 1) << 16);
        add(before(1) | up(1, 8, 8) << 1);
        add(before(2) | up(1, 1, 5) << 2 | up(2, 0, 5) << 9 | up(3, 0, 4) << 15);
        add(run | static_cast<std::uint64_t>(back) << 6 | static_cast<std::uint64_t>(forward) << 12 | before(1) << 16 | up(1, 0, 0) << 17);
        add(before(1) | leaning << 1 | up(1, 1, 1) << 12);
        add(before(1) | leaning2 << 1 | up(1, 1, 1) << 12);
        add(before(6) | up(1, 1, 1) << 6 | up(2, 1, 1) << 9 | up(3, 1, 1) << 12 | up(4, 1, 1) << 15 | up(5, 1, 1) << 18);
        add(hash(said.vote, said.distance));
        add(hash(there, there2, (trust / 3) << 8 | trust2 / 3, before(1) | up(1, 0, 1) << 1));
        add(hash(step[1], step[0], before(1) | up(1, 0, 0) << 1));
        add(hash(step[0], step[1], t12));
        add(hash(column, up(1, 1, 1) | before(1) << 3 | up(2, 0, 0) << 4));
        for (const auto& pixels : kTemplates) {
            std::uint64_t v = 0;
            for (const Pixel& p : pixels)
                v = v << 1 | (p.up == 0 ? (p.right < 0 ? left >> (-p.right - 1) & 1 : 0) : r[static_cast<std::size_t>(p.up)] >> (kAhead - p.right) & 1);
            add(v);
        }
        add(hash(in_steps(near_ink), four));
        add(hash(in_steps(far_ink), t12));
        add(hash(c1, run, before(1)));
        add(hash(c1, c2, before(2)));
        add(hash(c1, c2, run, low(c3, 10)));
        add(hash(up(1, 2, 14), before(2)));
        add(hash(up(1, 2, 12) | up(2, 2, 12) << 15 | up(3, 2, 8) << 30, before(3)));
        add(hash(up(1, 12, 3) | up(2, 12, 3) << 16 | up(3, 8, 2) << 32, before(12)));

        // A slot: a probability in the high 16 bits, the last bits it saw
        // from a leading 1 in the next 8, how many it saw in the lowest 8.
        alignas(64) std::array<std::int16_t, kInputs> in{};
        std::array<std::uint32_t*, kContexts> past;
        for (std::size_t i = 0; i < kContexts; ++i) {
            const std::uint32_t s = *slot[i];
            past[i] = &history_[i << 8 | (s >> 8 & 255)];
            in[i] = kStretch12[(s ^ 0x80000000u) >> 20];
            in[kContexts + i] = static_cast<std::int16_t>(word_detail::slot_vote(*past[i]));
            in[2 * kContexts + i] = static_cast<std::int16_t>(((static_cast<std::int32_t>(s) >> 16) * field_detail::kSure[s & 255]) >> 9);
        }
        const std::size_t known = ((*slot[2] & 255) != 0 ? 1u : 0u) + ((*slot[3] & 255) != 0 ? 1u : 0u) + ((*slot[4] & 255) != 0 ? 1u : 0u);
        std::uint32_t& believed = trust_[static_cast<std::size_t>(std::min(best.score, 63)) << 5 | static_cast<std::size_t>(low(four, 5))];
        if (guess >= 0) {
            const int vote = word_detail::slot_vote(believed);
            in[3 * kContexts] = static_cast<std::int16_t>(guess != 0 ? vote : -vote);
        }
        in[3 * kContexts + 1] = 256;

        const std::size_t by_guess = trust << 2 | static_cast<std::size_t>(guess + 1);
        const std::array<std::size_t, kSets> set{static_cast<std::size_t>(four) | known << 6, by_guess, static_cast<std::size_t>(std::min<std::uint64_t>(run, 31)) << 4 | static_cast<std::size_t>(forward),
                                                 static_cast<std::size_t>(t10), static_cast<std::size_t>(low(step[0], 10))};
        std::array<int, kSets> voice;
        std::int32_t* const last = &last_[static_cast<std::size_t>(four) * kSets];
        std::int64_t sum = 0;
        for (std::size_t i = 0; i < kSets; ++i) {
            voice[i] = weights_[i].template mix<kInputs, true>(in.data(), set[i], i != 0 ? &weights_[0] : nullptr);
            sum += std::int64_t{last[i]} * voice[i];
        }
        const int d = static_cast<int>(std::clamp<std::int64_t>(sum >> 16, -kFineMost, kFineMost)), mixed = squash22(d);
        const int refined = by_guess_.refine(d, by_guess) + by_pixels_.refine(d, static_cast<std::size_t>(t16));
        const int chance = std::clamp((mixed * 2 + refined) >> 8, kFineLeast, 65535 - kFineLeast);
        const int bit = port_.code(kDecode ? 0 : Rows::at(now, column), chance);

        turn_ = static_cast<std::uint16_t>(turn_ + 0x9E37);
        for (std::size_t i = 0; i < kSets; ++i) {
            weights_[i].template learn<kInputs, true, 8>(in.data(), bit << 12, turn_);
            last[i] = std::clamp(last[i] + ((voice[i] * ((bit << 16) - (mixed >> 6)) + (1 << 16)) >> 17), -(1 << 19), (1 << 19) - 1);
        }
        by_guess_.learn(bit);
        by_pixels_.learn(bit);
        for (std::size_t i = 0; i < kContexts; ++i) {
            word_detail::slot_update(*past[i], bit, 255);
            std::uint32_t s = *slot[i], seen = std::max<std::uint32_t>(s >> 8 & 255, 1) << 1 | static_cast<std::uint32_t>(bit);
            if (seen > 255)
                seen = (seen & 127) | 128;
            word_detail::slot_update(s, bit, kSlotLimit);
            *slot[i] = (s & 0xFFFF00FFu) | seen << 8;
        }
        if (guess >= 0) {
            word_detail::slot_update(believed, guess == bit, 255);
            if (plain && guess != bit)
                best.score = std::max(best.score * 3 / 4 - 3, 0);
        }
        guide = guides_[column] = best;
        second_ = seconds_[column] = second;
        if (!plain)
            for (std::uint32_t* const l : looks) {
                std::copy_backward(l, l + kWays - 1, l + kWays);
                l[0] = static_cast<std::uint32_t>(static_cast<std::size_t>(y) * width_ + column) + 1;
            }
        return bit;
    }

    static constexpr std::uint32_t kSlotLimit = 250;

    Bitmap b_;
    std::size_t width_;
    field_detail::CodePort<kDecode> port_;
    Rows rows_;
    int bits_;
    word_detail::ZeroedWords table_;
    std::array<Weights, kSets> weights_;
    std::vector<std::int32_t> last_;
    std::vector<std::uint32_t> history_, blank_, trust_, places_;  // places_: the latest pixels by what is around them, plus one
    std::vector<Guide> guides_, seconds_;                          // those of the row above
    Guide second_;
    word_detail::FineRefiner by_guess_, by_pixels_;
    std::uint16_t turn_ = 0;
    std::uint64_t pixels_ = 0;
};

// Sets which value is paper, and the two offsets at which the picture at `in`
// is most like itself outside of plain areas.
inline void look_at(Bitmap& b, const std::uint8_t* in)
{
    std::uint64_t ones = 0;
    for (std::uint64_t i = 0; i < b.bytes(); ++i)
        ones += static_cast<std::uint64_t>(std::popcount(in[i]));
    b.ones = ones > b.bytes() * 4;
    Rows rows(b.row * 8, b.rows);
    for (std::size_t y = 0; y < b.rows; ++y)
        Rows::read(rows.row(static_cast<std::ptrdiff_t>(y)), in + y * b.row, b.row, b.ones ? 255 : 0);
    struct Found {
        std::uint64_t miss;
        Offset o;
    };
    std::vector<Found> all;
    const std::size_t step = std::max<std::size_t>(1, b.rows / 300);
    for (int up = 0; up <= kMostUp; ++up)
        for (int right = -kMostRight; right <= kMostRight; ++right) {
            if ((up == 0 && right >= 0) || up * up + right * right < 10)
                continue;
            std::uint64_t miss = 0;
            for (std::size_t y = static_cast<std::size_t>(up); y < b.rows; y += step) {
                const std::uint64_t *const here = rows.row(static_cast<std::ptrdiff_t>(y)), *const there = rows.row(static_cast<std::ptrdiff_t>(y) - up);
                for (std::ptrdiff_t x = 95; x + 40 < static_cast<std::ptrdiff_t>(b.row * 8); x += 64)
                    miss += static_cast<std::uint64_t>(std::popcount(Rows::ending(here, x) ^ Rows::ending(there, x + right)));
            }
            all.push_back({miss, {right, up}});
        }
    std::stable_sort(all.begin(), all.end(), [](const Found& a, const Found& c) { return a.miss < c.miss; });
    b.steps = {all[0].o, Offset{}};
    for (const Found& f : all) {
        const int dx = f.o.right - all[0].o.right, dy = f.o.up - all[0].o.up;
        if (dx * dx + dy * dy >= 8) {
            b.steps[1] = f.o;
            break;
        }
    }
}

inline std::vector<std::uint8_t> encode_bitmap(const Bitmap& b, const std::uint8_t* in, std::uint64_t* pixels = nullptr)
{
    std::vector<std::uint8_t> code;
    const auto coder = std::make_unique<Coder<false>>(b, &code, std::span<const std::uint8_t>{});
    coder->run(in, nullptr);
    if (pixels != nullptr)
        *pixels = coder->pixels();
    return code;
}
inline bool decode_bitmap(const Bitmap& b, std::span<const std::uint8_t> code, std::uint8_t* out)
{
    return std::make_unique<Coder<true>>(b, nullptr, code)->run(nullptr, out);
}

// Runs `work(k)` for every k below `count`, `at_once` at the same time.
template <class Work> void for_each_bitmap(std::size_t count, std::size_t at_once, const Work& work)
{
    std::atomic<std::size_t> next{0};
    const auto some = [&] {
        for (std::size_t k; (k = next++) < count;)
            work(k);
    };
    std::vector<std::future<void>> others;
    for (std::size_t t = 1; t < std::min(at_once, count); ++t)
        others.push_back(std::async(std::launch::async, some));
    some();
    for (std::future<void>& f : others)
        f.get();
}

}  // namespace bitmap_detail
}  // namespace flz::detail

namespace flz::detail {
namespace bitmap_detail {

inline constexpr std::size_t kJudged = 4096;          // the input is judged block by block
inline constexpr std::uint64_t kLeastBytes = 8192;   // of a picture
inline constexpr std::uint64_t kWidestGap = 65536;   // of blocks inside a picture that do not look like one, such as a halftone

inline bool is_plain(std::uint8_t b) { return b == 0 || b == 255; }
inline std::uint64_t load(const std::uint8_t* p)
{
    std::uint64_t v;
    std::memcpy(&v, p, sizeof v);
    return v;
}
// How many bits of the `size` bytes at `at` differ from those `row` bytes
// before; one word in every `step` bytes is looked at.
inline std::uint64_t unlike(std::span<const std::uint8_t> d, std::size_t at, std::size_t row, std::size_t size = kJudged, std::size_t step = 40)
{
    std::uint64_t n = 0;
    for (std::size_t i = at < row ? row - at : 0; i + 8 <= size && at + i + 8 <= d.size(); i += step)
        n += static_cast<std::uint64_t>(std::popcount(load(d.data() + at + i) ^ load(d.data() + at + i - row)));
    return n;
}

}  // namespace bitmap_detail

// The pictures of `input`, in order: where they lie and the length of their
// rows. None reaches across one of `cuts` (in order), nor out of the input.
inline std::vector<bitmap_detail::Bitmap> find_bitmaps(std::span<const std::uint8_t> input, const std::vector<std::uint64_t>& cuts)
{
    using namespace bitmap_detail;
    std::vector<Bitmap> found;
    const std::size_t blocks = input.size() / kJudged;
    enum : std::uint8_t { kOther, kPlain, kLike };
    // A block looks like a part of a picture when a quarter of its bytes or
    // more are all paper or all ink and the others change two and a half times
    // or less; bytes at random do three and a half times.
    std::vector<std::uint8_t> kind(blocks, kOther);
    for (std::size_t b = 0; b < blocks; ++b) {
        std::uint32_t mixed = 0, changes = 0;
        for (const std::uint8_t v : input.subspan(b * kJudged, kJudged)) {
            mixed += !is_plain(v);
            changes += static_cast<std::uint32_t>(std::popcount(static_cast<std::uint8_t>((v ^ v >> 1) & 127)));
        }
        // All-ink and all-paper bytes have no change inside.
        kind[b] = mixed == 0 ? kPlain : mixed <= kJudged * 3 / 4 && changes * 2 <= mixed * 5 ? kLike : kOther;
    }
    std::uint64_t free_from = 0;  // the end of the picture before
    // Blocks that look like a picture and start none. Every 32 of them make the
    // search pass over one block more after each, so that its time grows with
    // the square root of a long input that is all like that. A picture that
    // starts in what is passed over is found from a later block of it, but one
    // that ends there, too, is missed.
    constexpr std::size_t kFailuresPerSkip = 32;
    std::size_t failures = 0;
    for (std::size_t first = 0; first < blocks; ++first) {
        if (kind[first] != kLike || first * kJudged < free_from)
            continue;
        const auto cut = std::upper_bound(cuts.begin(), cuts.end(), first * kJudged);
        const std::uint64_t from = std::max(free_from, cut == cuts.begin() ? std::uint64_t{0} : *(cut - 1)), to = cut == cuts.end() ? input.size() : *cut;
        // Of the next blocks like it, 16 spread over 128 tell the length of a
        // row: where the input is most like itself, and far more than elsewhere.
        // Those before the first gap tell it by themselves when they can, as
        // another picture may follow the gap.
        std::vector<std::size_t> probes;
        std::size_t near = 0;  // of them, those before the first gap
        for (std::size_t b = first; b < blocks && b < first + 128 && (b + 1) * kJudged <= to; ++b)
            if (kind[b] == kLike) {
                probes.push_back(b * kJudged);
            } else if (kind[b] == kOther) {
                if (near == 0)
                    near = probes.size();
                if (b * kJudged - probes.back() > kWidestGap)
                    break;
            }
        std::vector<std::uint64_t> miss;
        std::size_t row = 0;
        std::uint64_t much = 0;
        const auto look = [&](std::vector<std::size_t> places) {
            if (const std::size_t many = places.size(); many > 16) {
                for (std::size_t k = 0; k < 16; ++k)
                    places[k] = places[k * (many - 1) / 15];
                places.resize(16);
            }
            miss.clear();
            row = 0;
            for (std::size_t r = kMinRow; r <= kMaxRow / 2 && r <= places.back(); ++r) {
                std::uint64_t n = 0;
                for (const std::size_t p : places)
                    n += unlike(input, p, r);
                miss.push_back(n);
                if (row == 0 || n < miss[row - kMinRow])
                    row = r;
            }
            if (row == 0)
                return false;
            std::vector<std::uint64_t> sorted = miss;
            std::nth_element(sorted.begin(), sorted.begin() + static_cast<std::ptrdiff_t>(sorted.size() / 2), sorted.end());
            much = sorted[sorted.size() / 2] * 3 / 5;
            return miss[row - kMinRow] <= much;
        };
        if (probes.size() < 2)
            continue;
        constexpr std::size_t kLeastNear = 4;
        if (!(near >= kLeastNear && near < probes.size() && look({probes.begin(), probes.begin() + static_cast<std::ptrdiff_t>(near)})) && !look(probes)) {
            if (row != 0)
                first += ++failures / kFailuresPerSkip;
            continue;
        }
        // A pattern may repeat after several rows. One row is the shortest part
        // of that length that fits, and better than up to three bytes less or more.
        const auto shorten = [&] {
            for (std::size_t parts = row / (kMinRow + 3); parts > 1; --parts)
                if (row % parts == 0) {
                    const auto m = miss.begin() + static_cast<std::ptrdiff_t>(row / parts - kMinRow);
                    if (*m <= much && std::min_element(m - 3, m + 4) == m && *m < m[-1] && *m < m[1]) {
                        row /= parts;
                        break;
                    }
                }
        };
        shorten();
        // Whether a place goes on with the picture: it is more like what lies
        // one to six rows before (the dots of a halftone repeat after several)
        // than what lies half a row off that; or, with `ahead`, after.
        const auto fits = [&](std::uint64_t place, std::size_t size, std::size_t step, bool ahead = false, std::size_t most_rows = 6) {
            const auto at = static_cast<std::size_t>(place);
            std::uint64_t rows_off = UINT64_MAX, between = UINT64_MAX;
            for (std::size_t k = 1; k <= most_rows && (ahead ? at + k * row + size <= input.size() : k * row <= at); ++k) {
                const std::size_t far = k * row, off = far - row / 2 - 1;
                rows_off = std::min(rows_off, unlike(input, ahead ? at + far : at, far, size, step));
                between = std::min(between, unlike(input, ahead ? at + off : at, off, size, step));
            }
            return rows_off != UINT64_MAX && rows_off * 5 <= between * 3;
        };
        // After a gap, whether a block goes on with the picture: it fits the
        // next row, or one of six and the blocks from it on tell no other
        // length of a row, as that of another picture may be half as long again.
        const auto fits_after_gap = [&](std::size_t b) {
            if (fits(b * kJudged, kJudged, 40, false, 1))
                return true;
            if (!fits(b * kJudged, kJudged, 40))
                return false;
            std::vector<std::size_t> after;
            for (std::size_t c = b; c < blocks && c < b + 6 && (c + 1) * kJudged <= to; ++c)
                if (kind[c] != kPlain)
                    after.push_back(c * kJudged);
            const std::size_t own = row;
            const bool told = look(after);
            if (told)
                shorten();
            const std::size_t other = std::exchange(row, own);
            return !told || other % own == 0;
        };
        std::size_t last = first;  // block that does
        for (std::size_t b = first + 1; b < blocks && (b + 1) * kJudged <= to && (b - last) * kJudged <= kWidestGap; ++b)
            if (kind[b] == kPlain ? b == last + 1 : b == last + 1 ? fits(b * kJudged, kJudged, 40) : fits_after_gap(b))
                last = b;
        // Then row by row at both ends, while a row is like the one beside it,
        // or some rows together are more like that than like others.
        const auto alike = [&](std::uint64_t a, std::uint64_t b) {
            std::uint64_t differ = 0, mixed = 0;
            for (std::size_t i = 0; i < row; ++i) {
                const std::uint8_t p = input[static_cast<std::size_t>(a) + i];
                differ += static_cast<std::uint64_t>(std::popcount(static_cast<std::uint8_t>(p ^ input[static_cast<std::size_t>(b) + i])));
                mixed += !is_plain(p);
            }
            return differ <= row && mixed * 4 <= row * 3;
        };
        std::uint64_t begin = first * kJudged, end = (last + 1) * kJudged;
        // The last block may hold what follows, too.
        while (end >= std::max<std::uint64_t>(begin + 8 * row, last * kJudged) && !alike(end - row, end - 2 * row) && !fits(end - 4 * row, 4 * row, 8))
            end -= row;
        // Up to three rows that are not are passed over.
        for (std::uint64_t k = 1; k <= 4 && begin >= from + k * row;)
            if (alike(begin - k * row, begin - (k - 1) * row) || (k == 4 && fits(begin - 4 * row, 4 * row, 8, true))) {
                begin -= k * row;
                k = 1;
            } else {
                ++k;
            }
        for (std::uint64_t k = 1; k <= 4 && end + k * row <= to;)
            if (alike(end + (k - 1) * row, end + k * row - 2 * row) || (k == 4 && fits(end, 4 * row, 8))) {
                end += k * row;
                k = 1;
            } else {
                ++k;
            }
        // A row may start in the middle of a block, so the first of the
        // picture starts where the bytes before stop being paper or those of
        // the next row.
        for (std::size_t k = 1; k < row && begin > from && (is_plain(input[static_cast<std::size_t>(begin) - 1]) || input[static_cast<std::size_t>(begin) - 1] == input[static_cast<std::size_t>(begin) - 1 + row]); ++k)
            --begin;
        const std::uint64_t rows = std::min(end - begin, kMaxBytes) / row;
        if (rows * row < kLeastBytes || rows < 16)
            continue;
        Bitmap p;
        p.begin = begin;
        p.row = row;
        p.rows = static_cast<std::size_t>(std::min<std::uint64_t>(rows + ((end - begin) % row != 0 && begin + (rows + 1) * row <= to && (rows + 1) * row <= kMaxBytes ? 1 : 0), kMaxBytes / row));
        found.push_back(p);
        free_from = begin + p.bytes();
        failures /= 2;
    }
    return found;
}

// The pictures of `input` in a fax code, in order; none reaches across one of `cuts`.
inline std::vector<bitmap_detail::Bitmap> find_fax_bitmaps(std::span<const std::uint8_t> input, const std::vector<std::uint64_t>& cuts)
{
    using namespace bitmap_detail;
    constexpr std::size_t kLeastFax = 64;  // bytes
    std::vector<FaxPlace> places;
    std::size_t from = 0;
    for (std::size_t k = 0; k <= cuts.size(); ++k) {
        const std::size_t to = k < cuts.size() ? static_cast<std::size_t>(cuts[k]) : input.size();
        for (FaxPlace& p : find_faxes(input, from, to))
            if (p.limit - p.begin >= kLeastFax && p.form.columns <= 8 * kMaxRow)
                places.push_back(std::move(p));
        from = to;
    }
    std::vector<Bitmap> all(places.size()), found;
    for_each_bitmap(places.size(), kBitmapThreads, [&](std::size_t k) {
        const FaxPlace& place = places[k];
        Bitmap& p = all[k];
        p.begin = place.begin;
        p.row = (std::size_t{place.form.columns} + 7) / 8;
        const FaxPicture read = read_fax(input.subspan(place.begin, place.limit - place.begin), place.form, static_cast<std::size_t>(kMaxBytes / p.row));
        p.rows = read.rows;
        p.fax_bytes = read.bytes;
        p.fax = read.form;
    });
    for (Bitmap& p : all)
        if (p.rows != 0 && p.fax_bytes >= kLeastFax)
            found.push_back(std::move(p));
    return found;
}

namespace bitmap_detail {

// The rows of a picture of `input`.
inline std::vector<std::uint8_t> rows_of(const Bitmap& p, std::span<const std::uint8_t> input)
{
    const std::span<const std::uint8_t> there = input.subspan(static_cast<std::size_t>(p.begin), static_cast<std::size_t>(p.in_input()));
    if (p.fax_bytes == 0)
        return {there.begin(), there.end()};
    FaxForm form;
    form.columns = p.fax.columns;
    form.aligned = p.fax.aligned;
    form.reversed = p.fax.reversed;
    return read_fax(there, form, p.rows).pixels;
}

// Pictures [first, last) that are coded as one, `all` of them together.
struct Sheet {
    std::size_t first = 0, last = 0;
    Bitmap all;
};
inline std::vector<Sheet> sheets_of(const std::vector<Bitmap>& pictures)
{
    std::vector<Sheet> sheets;
    for (std::size_t k = 0; k < pictures.size(); ++k)
        if (k != 0 && pictures[k].follows) {
            sheets.back().last = k + 1;
            sheets.back().all.rows += pictures[k].rows;
        } else {
            Sheet s;
            s.first = k;
            s.last = k + 1;
            s.all.row = pictures[k].row;
            s.all.rows = pictures[k].rows;
            s.all.ones = pictures[k].ones;
            s.all.steps = pictures[k].steps;
            sheets.push_back(s);
        }
    return sheets;
}

}  // namespace bitmap_detail

// Leaves out the fax codes whose rows go past the limit for an input of `size` bytes.
inline void bound_faxes(std::vector<bitmap_detail::Bitmap>& pictures, std::uint64_t size)
{
    std::uint64_t rows = 0;
    std::erase_if(pictures, [&](const bitmap_detail::Bitmap& p) {
        if (p.fax_bytes == 0)
            return false;
        if (rows + p.held() > bitmap_detail::most_fax_rows(size))
            return true;
        rows += p.held();
        return false;
    });
}

// Joins pictures that lie one after the other into sheets.
inline void join_bitmaps(std::vector<bitmap_detail::Bitmap>& pictures)
{
    std::uint64_t sheet = 0;
    for (std::size_t k = 0; k < pictures.size(); ++k) {
        const std::uint64_t bytes = pictures[k].bytes();
        pictures[k].follows = k != 0 && pictures[k].row == pictures[k - 1].row && pictures[k].ones == pictures[k - 1].ones && sheet + bytes <= bitmap_detail::kMaxSheet;
        sheet = pictures[k].follows ? sheet + bytes : bytes;
    }
}

// An input with its pictures taken out.
struct BitmapTransform {
    std::vector<bitmap_detail::Bitmap> pictures;
    std::vector<std::vector<std::uint8_t>> codes;  // per sheet
    std::vector<std::uint64_t> pixels;             // per sheet, those that are a decision of their own
    std::vector<std::uint8_t> rest;
    std::vector<std::uint64_t> member_starts;  // the starts of the joined files, in the rest
};

// Codes the pictures of `t`, and takes them out of `input`.
inline void take_bitmaps(std::span<const std::uint8_t> input, const std::vector<std::uint64_t>& member_starts, std::size_t at_once, BitmapTransform& t)
{
    using namespace bitmap_detail;
    std::vector<Sheet> sheets = sheets_of(t.pictures);
    t.codes.assign(sheets.size(), {});
    t.pixels.assign(sheets.size(), 0);
    for_each_bitmap(sheets.size(), at_once, [&](std::size_t k) {
        Sheet& s = sheets[k];
        std::vector<std::uint8_t> joined;
        const std::uint8_t* rows = input.data() + t.pictures[s.first].begin;
        if (s.last - s.first > 1 || t.pictures[s.first].fax_bytes != 0) {
            for (std::size_t p = s.first; p < s.last; ++p) {
                const std::vector<std::uint8_t> one = rows_of(t.pictures[p], input);
                joined.insert(joined.end(), one.begin(), one.end());
            }
            rows = joined.data();
        }
        look_at(s.all, rows);
        t.codes[k] = encode_bitmap(s.all, rows, &t.pixels[k]);
        for (std::size_t p = s.first; p < s.last; ++p) {
            t.pictures[p].ones = s.all.ones;
            t.pictures[p].steps = s.all.steps;
        }
    });
    std::size_t at = 0;
    for (const Bitmap& p : t.pictures) {
        t.rest.insert(t.rest.end(), input.begin() + static_cast<std::ptrdiff_t>(at), input.begin() + static_cast<std::ptrdiff_t>(p.begin));
        at = static_cast<std::size_t>(p.begin + p.in_input());
    }
    t.rest.insert(t.rest.end(), input.begin() + static_cast<std::ptrdiff_t>(at), input.end());
    // No picture reaches across the start of a file.
    std::uint64_t taken = 0;
    std::size_t next = 0;
    for (const std::uint64_t start : member_starts) {
        for (; next < t.pictures.size() && t.pictures[next].begin < start; ++next)
            taken += t.pictures[next].in_input();
        t.member_starts.push_back(start - taken);
    }
}

// Appends the table of `t` to `out`; `at_once` sheets may be unpacked at the same time.
inline void write_bitmap_table(std::vector<std::uint8_t>& out, const BitmapTransform& t, std::size_t at_once)
{
    using namespace bitmap_detail;
    out.push_back(static_cast<std::uint8_t>(at_once));
    write_varint(out, t.pictures.size());
    std::uint64_t end = 0;
    std::size_t sheet = 0;
    for (const Bitmap& p : t.pictures) {
        const bool fax = p.fax_bytes != 0;
        write_varint(out, p.begin - end);
        out.push_back(static_cast<std::uint8_t>((p.ones ? kPaperOnes : 0) | (p.follows ? kFollows : 0) | (!fax ? 0 : kFax | (p.fax.aligned ? kFaxAligned : 0) | (p.fax.reversed ? kFaxReversed : 0) |
                                                                                                                   (p.fax.end_mark ? kFaxEndMark : 0) | (!p.fax.others.empty() ? kFaxOthers : 0))));
        write_varint(out, fax ? p.fax.columns : p.row);
        write_varint(out, p.rows);
        if (fax) {
            write_varint(out, p.fax_bytes);
            out.push_back(p.fax.last);
            if (!p.fax.others.empty()) {
                write_varint(out, p.fax.others.size());
                for (const std::uint64_t other : p.fax.others)
                    write_varint(out, other);
            }
        }
        if (!p.follows) {
            for (const Offset& o : p.steps) {
                out.push_back(static_cast<std::uint8_t>(o.right + kMostRight));
                out.push_back(static_cast<std::uint8_t>(o.up));
            }
            write_varint(out, t.codes[sheet++].size());
        }
        end = p.begin + p.in_input();
    }
    for (const std::vector<std::uint8_t>& code : t.codes)
        out.insert(out.end(), code.begin(), code.end());
}

struct BitmapTable {
    std::size_t at_once = 1;
    std::vector<bitmap_detail::Bitmap> pictures;
    std::vector<bitmap_detail::Sheet> sheets;
    std::vector<std::span<const std::uint8_t>> codes;  // per sheet
    std::uint64_t rest_size = 0;
};

// Reads a table at `at` for an input of `output_size` bytes and moves `at`
// past it; false for one that is truncated or impossible.
inline bool read_bitmap_table(std::span<const std::uint8_t> in, std::size_t& at, std::uint64_t output_size, BitmapTable& t)
{
    using namespace bitmap_detail;
    std::uint64_t count = 0;
    if (at >= in.size() || in[at] == 0 || in[at] > kBitmapThreads)
        return false;
    t.at_once = in[at++];
    // A picture takes four bytes of the table or more.
    if (!read_varint(in, at, count) || count == 0 || count > (in.size() - at) / 4)
        return false;
    std::vector<std::uint64_t> sizes;
    std::uint64_t end = 0, sheet = 0, fax_rows = 0;
    t.rest_size = output_size;
    for (std::uint64_t k = 0; k < count; ++k) {
        std::uint64_t gap = 0, width = 0, rows = 0, size = 0;
        if (!read_varint(in, at, gap) || gap > output_size - end || at >= in.size())
            return false;
        const std::uint8_t flags = in[at++];
        const bool fax = (flags & kFax) != 0;
        if (flags > (fax ? 127 : kPaperOnes | kFollows) || !read_varint(in, at, width) || width == 0 || width > (fax ? 8 * kMaxRow : kMaxRow) || !read_varint(in, at, rows) || rows == 0)
            return false;
        Bitmap p;
        p.begin = end + gap;
        p.row = static_cast<std::size_t>(fax ? (width + 7) / 8 : width);
        p.ones = (flags & kPaperOnes) != 0;
        p.follows = (flags & kFollows) != 0;
        if (rows > kMaxBytes / p.row || (!fax && (p.row < kMinRow || rows > (output_size - p.begin) / p.row)))
            return false;
        p.rows = static_cast<std::size_t>(rows);
        if (fax) {
            // A row of the code takes a bit or more.
            if (!read_varint(in, at, p.fax_bytes) || p.fax_bytes > output_size - p.begin || (rows + 7) / 8 > p.fax_bytes || at >= in.size() || in[at] > 127)
                return false;
            if ((fax_rows += p.held()) > most_fax_rows(output_size))
                return false;
            p.fax.columns = static_cast<std::uint32_t>(width);
            p.fax.aligned = (flags & kFaxAligned) != 0;
            p.fax.reversed = (flags & kFaxReversed) != 0;
            p.fax.end_mark = (flags & kFaxEndMark) != 0;
            p.fax.last = in[at++];
            std::uint64_t others = 0;
            if ((flags & kFaxOthers) != 0 && (!read_varint(in, at, others) || others == 0 || others > in.size() - at))
                return false;
            p.fax.others.resize(static_cast<std::size_t>(others));
            for (std::uint64_t& other : p.fax.others)
                if (!read_varint(in, at, other))
                    return false;
        }
        if (p.follows) {
            if (k == 0 || p.row != t.pictures.back().row || p.ones != t.pictures.back().ones || (sheet += p.bytes()) > kMaxBytes)
                return false;
        } else {
            if (in.size() - at < 4)
                return false;
            for (Offset& o : p.steps) {
                o = {in[at] - kMostRight, in[at + 1]};
                at += 2;
                if (o.right > kMostRight || o.up > kMostUp || (o.up == 0 && o.right > 0))
                    return false;
            }
            if (!read_varint(in, at, size))
                return false;
            sizes.push_back(size);
            sheet = p.bytes();
        }
        end = p.begin + p.in_input();
        t.rest_size -= p.in_input();
        t.pictures.push_back(std::move(p));
    }
    for (const std::uint64_t size : sizes) {
        if (size > in.size() - at)
            return false;
        t.codes.push_back(in.subspan(at, static_cast<std::size_t>(size)));
        at += static_cast<std::size_t>(size);
    }
    t.sheets = sheets_of(t.pictures);
    return true;
}

// Writes the pictures of `t` to their places in `output`; false for a fax code
// that does not come out as long as the table says.
inline bool put_bitmaps(const BitmapTable& t, std::span<std::uint8_t> output)
{
    using namespace bitmap_detail;
    std::atomic<bool> good{true};
    for_each_bitmap(t.sheets.size(), t.at_once, [&](std::size_t k) {
        const Sheet& s = t.sheets[k];
        if (s.last - s.first == 1 && t.pictures[s.first].fax_bytes == 0) {
            if (!decode_bitmap(s.all, t.codes[k], output.data() + t.pictures[s.first].begin))
                good = false;
            return;
        }
        std::vector<std::uint8_t> rows(static_cast<std::size_t>(s.all.bytes()));
        if (!decode_bitmap(s.all, t.codes[k], rows.data())) {
            good = false;
            return;
        }
        const std::uint8_t* from = rows.data();
        for (std::size_t i = s.first; i < s.last; ++i) {
            const Bitmap& p = t.pictures[i];
            if (p.fax_bytes == 0) {
                std::copy_n(from, static_cast<std::size_t>(p.bytes()), output.data() + p.begin);
            } else if (const std::vector<std::uint8_t> code = write_fax(p.fax, from, p.rows); code.size() == p.fax_bytes) {
                std::copy(code.begin(), code.end(), output.data() + p.begin);
            } else {
                good = false;
            }
            from += p.bytes();
        }
    });
    return good;
}
// And the rest around them; false when it does not fit.
inline bool put_around_bitmaps(const BitmapTable& t, std::span<const std::uint8_t> rest, std::span<std::uint8_t> output)
{
    if (rest.size() != t.rest_size)
        return false;
    std::size_t at = 0, from = 0;
    for (const bitmap_detail::Bitmap& p : t.pictures) {
        const std::size_t gap = static_cast<std::size_t>(p.begin) - at;
        std::copy_n(rest.begin() + static_cast<std::ptrdiff_t>(from), gap, output.begin() + static_cast<std::ptrdiff_t>(at));
        from += gap;
        at = static_cast<std::size_t>(p.begin + p.in_input());
    }
    std::copy(rest.begin() + static_cast<std::ptrdiff_t>(from), rest.end(), output.begin() + static_cast<std::ptrdiff_t>(at));
    return true;
}

}  // namespace flz::detail
