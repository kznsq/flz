// Lossless coding of the arrays of binary numbers inside an input: the
// samples of uncompressed sound, the pixels of uncompressed pictures, tables
// of numbers of 8, 16, 24 and 32 bits and of 32-bit floats, whatever file
// format holds them (WAV, AIFF, BMP, TIFF, PPM, arrays saved as they are,
// archives of such files). A general coder takes such an array byte by byte;
// but its numbers follow each other: a sample of a sound lies near the line
// through the samples before it, a pixel near the pixels beside and above
// it. Here every array leaves the input and is coded sample by sample, by
// how far each sample is from what its neighbours predict. No file format is
// read: the arrays are found by what they cost.
//
// Everything in this file is computed in whole numbers: the search for the
// arrays, the predictions and the code, floats included, which are taken
// apart by their bits. The same input gives the same output on every
// machine.
//
// A stretch is a run of samples: where it starts, the width of a sample (1
// to 4 bytes), its byte order, whether it is signed, the number of channels
// (samples that take turns, 1 to 4), the number of frames (one sample of
// every channel), and the row: the frames in a row of a picture, or 0 for
// samples that have no rows. What is left of the input once its stretches
// are taken out, the rest, is packed like any other input.
//
// The value of a sample is what is predicted and coded. Up to three bytes it
// is the sample. Of a whole number of four bytes it is the top three bytes,
// and the last byte follows it in the code. Of a float of 32 bits it is the
// number in steps of 2^-23, rounded towards 0, for floats of 2^-23 to under
// 4 in size: a value of up to 26 bits, followed in the code by the bits of
// the float's fraction that those steps leave out. Any other float (0, the
// very small and the large ones, infinities, bits that are no number) has
// the value 0 and follows as it is. Where the low bits of every value of a
// stretch are 0 (a sound of 16 bits stored in 24, or turned into floats),
// the stretch says how many, and the values are coded without them.
//
// A stretch of samples of one or two bytes in rows may instead be coded by
// the picture coder (image_coding.hpp), as the pixels of a PNG file are:
// whole rows, a frame for a pixel. Where unpacking has to be fast, the quick
// picture coder (quick_picture.hpp) takes such rows, and only so many arrays
// are taken as unpack in the time there is (unpack_time.hpp).
//
// Finding (the encoder's choice alone; the decoder only reads stretches).
// The input is judged in blocks of kSampleBlock bytes, each by its first
// kSampleProbe bytes. A block is priced as bytes, at 7/8 of their entropy
// and at most 7 bits each, and as samples of each kind: a width, a byte
// order, and a place in the input a sample starts at. The price of a kind is
// what its values cost by the cheapest of three plain predictions per
// channel (the sample before, the line through two, the curve through
// three), at the sizes of the misses plus the entropy of those sizes, for
// the best number of channels and without the low bits that are 0 in all of
// them; samples of four bytes are priced as whole numbers and as floats, and
// only where the byte that leads them is steadier than another. The cheapest
// way through the blocks, where changing the kind costs kChange, gives the
// stretches: runs of kMinBlocks blocks or more of one kind, whose two ends
// are then looked for 512 bytes at a time around the first and the last
// block. A stretch is signed if its samples jump less often read that way.
// Its stride, the distance at which samples are nearest to each other again,
// gives a picture's row. How it is coded is settled by coding a part from
// its middle each way and keeping the smallest code: with 1 to 4 channels,
// with and without the row, frames that start at each sample of the part
// (the samples of a frame belong together), as whole numbers and as floats,
// and for rows of samples of one or two bytes by the picture coder, from
// each sample of a pixel on. The stretch is taken only if that code is at
// most 15/16 of what the general coder makes of the same part (and of a
// rough size of that part, which spares asking the coder about arrays it
// clearly packs better); a picture with trained filters needs 63/64 only. Of the runs of each width the four longest are
// judged first, and the others only if one of those is taken. A part shows
// nothing of bytes that come again far away, which a general coder gets
// for next to nothing. So nothing is taken where the stretches are expected
// to save less than a fiftieth of the input, or less than a twentieth while
// what one of them holds comes again far away; and where they are expected
// to save less than a twentieth, or what one holds comes again, the encoder
// also packs the input as it is and keeps the smaller.
//
// Predictions of a value, within its channel: the value before; the line
// through the two before and the curve through the three before; in a
// picture the value above, the plane through the values before, above and
// above-before, their median, and the median moved by what the channel
// before missed at this pixel; the value before moved by the step the
// channel before took here; and two adaptive weighted sums. The first sum
// weighs steps from value to value: those before in the channel (kOwn of
// them, kOwnPicture in a picture), kCross of the neighbouring channel, and in
// a picture kAbove around the same place in the row above. The second weighs
// the last kSecond misses of the first. After each sample every weight moves
// by the miss times its input, divided by the power of two above the sum of
// the inputs' squares and by 2^kRate. The prediction whose misses were the
// smallest lately in the channel is the one used.
//
// Coding, by an adaptive binary range coder (model.hpp): the miss of the
// prediction used, taken around the circle of the values so that it fits
// their bits. First its size (its bit length) through a tree, in the
// context of the misses around (in a picture those before, above and beside
// the one above; else the mean of the channel's latest misses), of the miss
// before and of the miss of the channel before at this place; then its
// sign, its two bits under the leading one, and the rest as they are. Then
// what the value leaves out of a sample of four bytes.
//
// Pieces. A stretch may have a code of its own, with a model of its own, so
// that such stretches are coded and decoded side by side on all threads.
// The encoder cuts every array into pieces of about 1 MiB (whole frames,
// and whole rows where it has rows), each a stretch with a code of its own.
// A piece after the first follows the first: its model and its channels'
// weights, scores and mean misses start as the first piece left them, their
// histories empty; that costs a few thousandths of the code where starting
// afresh costs up to a fiftieth. A picture's pieces are pictures of their
// own. The stretches without a code of their own (none in what this encoder
// writes) share one code and one model, in order, their weights and
// histories starting afresh with every stretch.
//
// Trained pictures. Where unpacking may take longer, an array coded as a
// picture is coded once more, whole, with filters trained on it
// (trained_picture.hpp), and the smaller of that code and its pieces' is
// kept.
//
// Table, after a code region table whose one region, of kind kSamples,
// covers the whole input: a varint with the size of the rest; a varint with
// the number of stretches; per stretch a varint with the bytes of the rest
// between the stretch before (or the start) and this one, a varint with its
// frames, a byte (bits 0-1: the width less one; bit 2: the most significant
// byte comes first; bit 3: signed; bits 4-5: the channels less one; bit 6:
// coded by the picture coder; bit 7: floats), a byte (bits 0-5: the number
// of low bits left out of every value; bit 7: the stretch has a code of its
// own, and a picture is the quick coder's; bit 6: it follows the latest
// stretch before it that has a code of its own and follows none, which is of
// the same kind, and a picture, which has not bit 7 too, is one coded with
// trained filters), a varint with its row,
// and for a picture or a stretch with a code of its own a varint with the
// size of that code; a varint with the size of the code the other stretches
// share, and that code; then the stretches' own codes, in order. Then, unless the
// rest is empty, the packed stream of the rest, with its own byte 0; it may hold the table of numerals coded as
// numbers but never that of another transform of the whole input.
#pragma once

#include <algorithm>
#include <array>
#include <atomic>
#include <bit>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <functional>
#include <future>
#include <memory>
#include <span>
#include <thread>
#include <vector>

#include "code_filter.hpp"
#include "image_coding.hpp"
#include "model.hpp"
#include "quick_picture.hpp"
#include "trained_picture.hpp"
#include "unpack_memory.hpp"
#include "unpack_time.hpp"

namespace flz::detail {

namespace sample_detail {

inline constexpr int kMaxWidth = 4;     // bytes of a sample
inline constexpr int kMaxChannels = 4;
inline constexpr std::uint32_t kMinRow = 8;                        // frames of the shortest row that is used
inline constexpr std::uint32_t kMaxRow = std::uint32_t{1} << 17;   // and of the longest

inline constexpr std::size_t kSampleBlock = 16384;  // the input is judged block by block,
inline constexpr std::size_t kSampleProbe = 4096;   // by the first bytes of each block
inline constexpr std::size_t kMinBlocks = 4;  // blocks of the shortest stretch
inline constexpr std::uint64_t kChange = 2 * 64;  // the price of changing kind: two bits per byte of a block

// The first weighted sum's inputs: steps before in the channel, steps of the
// neighbouring channel, steps of the row above; and the second's: misses of
// the first.
inline constexpr int kOwn = 32;
inline constexpr int kOwnPicture = 8;
inline constexpr int kCross = 8;
inline constexpr int kAbove = 12;
inline constexpr int kFirst = kOwn + kCross + kAbove;
inline constexpr int kSecond = 16;
inline constexpr int kRate = 4;  // the sums learn by 1/2^kRate of the normalized miss
inline constexpr int kPredictions = 12;

struct Stretch {
    std::uint64_t begin = 0;   // in the input
    std::uint64_t frames = 0;  // samples of each channel
    int width = 1;             // bytes of a sample
    bool big = false;          // the most significant byte comes first
    bool is_signed = false;
    int channels = 1;
    std::uint32_t row = 0;  // frames in a row; 0: no rows
    bool picture = false;   // coded by the picture coder (image_coding.hpp): whole rows of samples of 1 or 2 bytes
    bool is_float = false;  // samples of 4 bytes read as floating-point numbers of 32 bits
    int shift = 0;          // the low bits of every value that are 0 and left out of the code
    bool own = false;       // no picture, and its code is its own: one that no other stretch's samples run through
    bool trained = false;   // a picture coded with filters trained on it (trained_picture.hpp)
    bool follows = false;   // with a code of its own: starts from what the stretch it follows had learned at its end
    std::uint64_t saved = 0;    // for the encoder only: the bytes its code is expected to save against the general coder
    std::uint64_t general = 0;  // and the bytes that coder is expected to make of it

    // Coded by the quick picture coder (quick_picture.hpp): a picture with
    // a code of its own in the table.
    bool quick() const { return picture && own; }
    std::uint64_t bytes() const { return frames * static_cast<std::uint64_t>(width) * static_cast<std::uint64_t>(channels); }
};

inline int bit_length(std::uint32_t x)
{
    return static_cast<int>(std::bit_width(x));
}

inline std::uint32_t size_of(std::int64_t x)
{
    return static_cast<std::uint32_t>(x < 0 ? -x : x);
}

inline std::int32_t read_sample(const std::uint8_t* p, int width, bool big, bool is_signed)
{
    if (width == 1)
        return is_signed ? static_cast<std::int8_t>(p[0]) : p[0];
    if (width == 2) {
        const std::uint32_t v = big ? static_cast<std::uint32_t>(p[0]) << 8 | p[1] : static_cast<std::uint32_t>(p[1]) << 8 | p[0];
        return is_signed ? static_cast<std::int16_t>(v) : static_cast<std::int32_t>(v);
    }
    // Of four bytes the top three.
    const std::uint32_t v = width == 4 ? (big ? static_cast<std::uint32_t>(p[0]) << 16 | static_cast<std::uint32_t>(p[1]) << 8 | p[2]
                                              : static_cast<std::uint32_t>(p[3]) << 16 | static_cast<std::uint32_t>(p[2]) << 8 | p[1])
                            : big ? static_cast<std::uint32_t>(p[0]) << 16 | static_cast<std::uint32_t>(p[1]) << 8 | p[2]
                                  : static_cast<std::uint32_t>(p[2]) << 16 | static_cast<std::uint32_t>(p[1]) << 8 | p[0];
    return is_signed && (v & 0x800000) ? static_cast<std::int32_t>(v) - (1 << 24) : static_cast<std::int32_t>(v);
}

inline void write_sample(std::uint8_t* p, int width, bool big, std::int32_t v)
{
    const auto u = static_cast<std::uint32_t>(v);
    for (int i = 0; i < width; ++i)
        p[big ? width - 1 - i : i] = static_cast<std::uint8_t>(u >> (8 * i));
}

// The four bytes of a sample as one number.
inline std::uint32_t read_word(const std::uint8_t* p, bool big)
{
    return big ? static_cast<std::uint32_t>(p[0]) << 24 | static_cast<std::uint32_t>(p[1]) << 16 | static_cast<std::uint32_t>(p[2]) << 8 | p[3]
               : static_cast<std::uint32_t>(p[3]) << 24 | static_cast<std::uint32_t>(p[2]) << 16 | static_cast<std::uint32_t>(p[1]) << 8 | p[0];
}

inline void write_word(std::uint8_t* p, bool big, std::uint32_t u)
{
    for (int i = 0; i < 4; ++i)
        p[big ? 3 - i : i] = static_cast<std::uint8_t>(u >> (8 * i));
}

// The bits by which samples of a width are predicted: all of them up to
// three bytes; of four bytes the top three, or for floats 26.
inline int value_bits(int width, bool is_float)
{
    return width < 4 ? 8 * width : is_float ? 26 : 24;
}

// A floating-point number of 32 bits, given as its bits, taken apart with
// whole-number operations only: its value in steps of 2^-23, rounded towards
// 0 (from -2^25 to 2^25, so for numbers under 4 in size); the bits of its
// fraction that those steps leave out, and how many they are. Numbers of
// 2^-23 and more in size give a value other than 0. `special`: any other
// bits (0, numbers under 2^-23 or of 4 and more in size, infinities, bits
// that are no number), which have the value 0.
struct FloatParts {
    std::int32_t value = 0;
    std::uint32_t spare = 0;
    int spare_bits = 0;
    bool special = false;
};

inline FloatParts split_float(std::uint32_t word)
{
    FloatParts parts;
    const std::uint32_t exponent = word >> 23 & 255;
    if (exponent < 104 || exponent > 128) {
        parts.special = true;
        return parts;
    }
    const std::uint32_t fraction = (word & 0x7FFFFF) | 0x800000;  // 24 bits, the leading one set
    const int shift = 127 - static_cast<int>(exponent);            // -1 to 23
    const std::uint32_t size = shift >= 0 ? fraction >> shift : fraction << 1;
    parts.value = word >> 31 ? -static_cast<std::int32_t>(size) : static_cast<std::int32_t>(size);
    parts.spare_bits = std::max(shift, 0);
    parts.spare = fraction & ((std::uint32_t{1} << parts.spare_bits) - 1);
    return parts;
}

// The bits a value other than 0 leaves out of its float's fraction.
inline int spare_bits_of(std::int32_t value)
{
    return std::max(24 - bit_length(size_of(value)), 0);
}

// The bits of the float that split_float takes apart into `value` (not 0)
// and `spare`; false when no float has that value.
inline bool join_float(std::int32_t value, std::uint32_t spare, std::uint32_t& word)
{
    const std::uint32_t size = size_of(value);
    const int shift = 24 - bit_length(size);  // -1 to 23 for the values of floats
    if (shift < -1 || (shift < 0 && (size & 1)))
        return false;
    const std::uint32_t fraction = shift >= 0 ? size << shift | spare : size >> 1;
    word = (value < 0 ? 0x80000000u : 0) | static_cast<std::uint32_t>(127 - shift) << 23 | (fraction & 0x7FFFFF);
    return true;
}

// An adaptive probability of a one, as the mean of a fast and a slow count.
struct Bit {
    std::uint16_t fast = 32768, slow = 32768;

    int p() const { return std::clamp((fast + slow) >> 5, 1, kProbabilityOne - 1); }

    void update(int bit)
    {
        if (bit) {
            fast = static_cast<std::uint16_t>(fast + ((65535 - fast) >> 4));
            slow = static_cast<std::uint16_t>(slow + ((65535 - slow) >> 7));
        } else {
            fast = static_cast<std::uint16_t>(fast - (fast >> 4));
            slow = static_cast<std::uint16_t>(slow - (slow >> 7));
        }
    }
};

// The logarithm of x in half steps: 0, 1, then two values per bit length.
inline int half_log(std::uint32_t x)
{
    if (x < 2)
        return static_cast<int>(x);
    const int n = bit_length(x);
    return 2 * (n - 1) + static_cast<int>((x >> (n - 2)) & 1);
}

struct Model {
    static constexpr int kAround = 54, kSizes = 26, kChannelSizes = 8;

    // The size of a miss, through a tree of 32: by the misses around, the
    // miss before and the miss of the channel before.
    std::vector<Bit> size = std::vector<Bit>(std::size_t{kAround} * kSizes * kChannelSizes * 32);
    std::array<Bit, 9> sign;              // by the sign of the miss before and of the channel before's
    std::array<Bit, 32 * 4> top;          // the two bits under the leading one, by the size and the first of them
    // For samples of four bytes: the last byte of a whole number, through a
    // tree of 256; whether a float's value leaves bits out that are not all
    // 0, by their number and by what the sample before said; whether a
    // float of value 0 is other bits than those of 0, by the same.
    std::array<Bit, 256> last_byte;
    std::array<Bit, 24 * 2> spare;
    std::array<Bit, 2> special;

    template <class Coder>
    int bit(Coder& c, Bit& b, int value)
    {
        const int coded = c.bit(value, b.p());
        b.update(coded);
        return coded;
    }
};

// What one channel keeps while a stretch is coded.
struct Lane {
    std::array<std::uint16_t, kPredictions> score{};
    std::array<std::int32_t, kFirst> first{};    // weights, in 65536ths
    std::array<std::int32_t, kSecond> second{};
    std::int32_t last_miss = 0;
    std::uint32_t mean = 0;  // the decayed mean size of the misses, in 16ths
    bool tidy = true;        // of floats: the sample before left no bits out but zeros and was no special one
    // The latest samples, coded misses, steps from sample to sample and
    // misses of the first sum, each in a ring.
    std::vector<std::int32_t> value, miss, step, first_miss;
};

// The weighted sum of `n` inputs, in the inputs' unit, and the sum of their
// squares plus one.
inline std::int64_t weigh(const std::int32_t* weight, const std::int32_t* input, int n, std::uint64_t& energy)
{
    std::int64_t sum = 0, squares = 1;
    for (int t = 0; t < n; ++t) {
        sum += static_cast<std::int64_t>(weight[t]) * input[t];
        squares += static_cast<std::int64_t>(input[t]) * input[t];
    }
    energy = static_cast<std::uint64_t>(squares);
    return sum >> 16;
}

// Moves the weights towards what would have missed less: each by the miss
// times its input, over the power of two above `energy` and over 2^kRate.
inline void learn(std::int32_t* weight, const std::int32_t* input, int n, std::uint64_t energy, std::int32_t miss)
{
    if (miss == 0)
        return;
    constexpr std::int64_t kLimit = std::int64_t{1} << 22;
    const int shift = static_cast<int>(std::bit_width(energy)) + kRate - 16;
    if (shift >= 0) {
        for (int t = 0; t < n; ++t)
            weight[t] = static_cast<std::int32_t>(std::clamp<std::int64_t>(weight[t] + ((static_cast<std::int64_t>(miss) * input[t]) >> shift), -kLimit, kLimit));
    } else {
        const std::int64_t scale = std::int64_t{1} << -shift;
        for (int t = 0; t < n; ++t)
            weight[t] = static_cast<std::int32_t>(std::clamp<std::int64_t>(weight[t] + static_cast<std::int64_t>(miss) * input[t] * scale, -kLimit, kLimit));
    }
}

// Codes the samples of a stretch: an encoder reads them at `source`, a
// decoder writes them at `target`. False when a decoder reads a miss no
// sample of the stretch can have.
// With `from`, the channels start from what another stretch of the same
// kind had learned (its weights, its scores, the mean of its misses), their
// histories empty; with `to`, what this stretch has learned is left there.
template <class Coder>
bool code_stretch(Coder& c, Model& m, const std::uint8_t* source, std::uint8_t* target, const Stretch& s, const std::vector<Lane>* from = nullptr,
                  std::vector<Lane>* to = nullptr)
{
    // Samples of four bytes are predicted and coded as a value of 24 or 26
    // bits; what the value leaves out of them follows it in the code.
    // Where the low bits of every value are 0, the value is counted without
    // them.
    const int bits = value_bits(s.width, s.is_float) - s.shift;
    const bool wide = s.width == 4, is_signed = s.is_signed || s.is_float;
    const std::int32_t half = std::int32_t{1} << (bits - 1), full = std::int32_t{1} << bits;
    const std::int32_t lowest = is_signed ? -half : 0, highest = is_signed ? half - 1 : full - 1;
    const std::int64_t far = std::int64_t{4} * full;  // no step and no miss of a sum is kept larger than this
    const auto channels = static_cast<std::size_t>(s.channels);
    const auto width = static_cast<std::size_t>(s.width);
    const std::size_t count = static_cast<std::size_t>(s.frames) * channels;
    const std::size_t row = s.row;
    const int own = row != 0 ? kOwnPicture : kOwn;
    std::size_t keep = 64;  // what a ring holds: two rows and a little more
    while (keep < 2 * row + 4)
        keep <<= 1;
    const std::size_t mask = keep - 1;
    std::vector<Lane> lanes = from ? *from : std::vector<Lane>(channels);
    for (Lane& lane : lanes) {
        if (!from) {
            lane.score.fill(8 * 64);
            lane.first[0] = 65536;  // starts as the line through the two samples before
        }
        lane.last_miss = 0;
        lane.value.assign(keep, 0);
        lane.miss.assign(keep, 0);
        lane.step.assign(keep, 0);
        lane.first_miss.assign(keep, 0);
    }
    std::array<std::int32_t, kMaxChannels> plain{};  // each channel's prediction at this frame without the sums
    // A value brought around the circle of sample values into half a circle
    // either side of 0.
    const auto wrap = [&](std::int64_t x) { return static_cast<std::int32_t>(((x + half) & (static_cast<std::int64_t>(full) - 1)) - half); };
    for (std::size_t k = 0; k < count; ++k) {
        const std::size_t ch = k % channels, i = k / channels;  // the channel, and the frame
        Lane& lane = lanes[ch];
        const Lane* before = ch > 0 ? &lanes[ch - 1] : nullptr;
        const auto at = [&](std::size_t back) -> std::int64_t { return i >= back ? lane.value[(i - back) & mask] : 0; };
        const auto miss_at = [&](std::size_t back) -> std::uint32_t { return i >= back ? size_of(lane.miss[(i - back) & mask]) : 0; };
        const std::int64_t a = at(1), b = at(2), d = at(3);
        const bool rows = row != 0 && i >= row + 1;
        const std::int64_t before_now = before ? before->value[i & mask] : 0;
        std::array<std::int64_t, kPredictions> guess;
        std::array<std::int32_t, kFirst> input;
        std::array<std::int32_t, kSecond> input2;
        std::uint64_t energy = 1, energy2 = 1;
        guess[0] = a;
        guess[1] = 2 * a - b;
        guess[2] = 3 * a - 3 * b + d;
        guess[11] = 0;
        // The first weighted sum: of the steps before in this channel, of
        // the steps of the neighbouring channel (this frame's too when that
        // channel comes first), and in a picture of the steps of the row
        // above around this place and of the step down to the sample before.
        int inputs = 0;
        for (std::size_t t = 0; t < static_cast<std::size_t>(own); ++t)
            input[static_cast<std::size_t>(inputs++)] = i >= t + 2 ? lane.step[(i - 1 - t) & mask] : 0;
        if (const Lane* other = before ? before : channels > 1 ? &lanes[channels - 1] : nullptr) {
            const std::size_t lag = before ? 0 : 1;
            for (std::size_t t = 0; t < kCross; ++t)
                input[static_cast<std::size_t>(inputs++)] = i >= t + lag + 1 ? other->step[(i - lag - t) & mask] : 0;
        }
        if (rows) {
            for (std::size_t t = 0; t + 1 < kAbove; ++t)
                input[static_cast<std::size_t>(inputs++)] = i + t >= row + 6 ? lane.step[(i + t - row - 5) & mask] : 0;
            input[static_cast<std::size_t>(inputs++)] = static_cast<std::int32_t>(a - at(row + 1));
        }
        const std::int64_t first = std::clamp<std::int64_t>(weigh(lane.first.data(), input.data(), inputs, energy), -far, far);
        // The second: of what the first missed before.
        for (std::size_t t = 0; t < kSecond; ++t)
            input2[t] = i >= t + 1 ? lane.first_miss[(i - 1 - t) & mask] : 0;
        const std::int64_t second = std::clamp<std::int64_t>(weigh(lane.second.data(), input2.data(), kSecond, energy2), -far, far);
        guess[8] = a + first;
        guess[10] = a + first + second;
        if (rows) {
            const std::int64_t n = at(row), nw = at(row + 1);
            const std::int64_t plane = a + n - nw;
            const std::int64_t median = nw >= std::max(a, n) ? std::min(a, n) : nw <= std::min(a, n) ? std::max(a, n) : plane;
            guess[3] = n;
            guess[4] = plane;
            guess[5] = median;
            guess[6] = (a + n) / 2;
            guess[7] = before ? median + before_now - plain[ch - 1] : median;
            guess[9] = before ? before_now + a - before->value[(i - 1) & mask] : a;
            plain[ch] = static_cast<std::int32_t>(std::clamp<std::int64_t>(median, lowest, highest));
        } else {
            guess[3] = (a + b) / 2;
            guess[4] = guess[5] = guess[6] = guess[9] = a;
            guess[7] = before && i >= 1 ? a + before->step[i & mask] : guess[1];
            plain[ch] = static_cast<std::int32_t>(std::clamp<std::int64_t>(guess[1], lowest, highest));
        }
        std::size_t best = 0;
        for (std::size_t j = 0; j < kPredictions; ++j) {
            guess[j] = std::clamp<std::int64_t>(guess[j], lowest, highest);
            if (lane.score[j] < lane.score[best])
                best = j;
        }

        // The miss: its size, its sign, two bits under the leading one, the rest.
        std::int32_t sample = 0;
        std::uint32_t word = 0, spare = 0;  // of four bytes: the bytes as one number, and what the value leaves out of it
        if (Coder::kEncodes) {
            if (!wide) {
                sample = read_sample(source + k * width, s.width, s.big, s.is_signed);
            } else if (s.is_float) {
                word = read_word(source + k * width, s.big);
                const FloatParts parts = split_float(word);
                sample = parts.value;
                spare = parts.spare;
            } else {
                word = read_word(source + k * width, s.big);
                sample = read_sample(source + k * width, 4, s.big, s.is_signed);
                spare = word & 255;
            }
            sample >>= s.shift;
        }
        std::int32_t r = Coder::kEncodes ? wrap(static_cast<std::int64_t>(sample) - guess[best]) : 0;
        const std::uint32_t around = rows ? (2 * miss_at(1) + 2 * miss_at(row) + miss_at(row + 1) + miss_at(row - 1)) * 8 / 3 : lane.mean;
        const std::int32_t before_miss = before ? before->miss[i & mask] : 0;
        const std::size_t context = (static_cast<std::size_t>(std::min(Model::kAround - 1, half_log(around))) * Model::kSizes +
                                     static_cast<std::size_t>(std::min(Model::kSizes - 1, bit_length(miss_at(1))))) * Model::kChannelSizes +
                                    static_cast<std::size_t>(std::min(Model::kChannelSizes - 1, bit_length(size_of(before_miss)) / 2));
        Bit* tree = m.size.data() + context * 32;
        const std::uint32_t r_size = static_cast<std::uint32_t>(bit_length(size_of(r)));
        std::size_t node = 1;
        for (int t = 4; t >= 0; --t)
            node = node << 1 | static_cast<std::size_t>(m.bit(c, tree[node], static_cast<int>((r_size >> t) & 1)));
        const int size = static_cast<int>(node - 32);
        if (size > bits)
            return false;
        if (size > 0) {
            const std::size_t state = lane.last_miss > 0 ? 1 : lane.last_miss < 0 ? 2 : 0;
            const int below = m.bit(c, m.sign[state * 3 + (before_miss > 0 ? 1 : before_miss < 0 ? 2 : 0)], r < 0 ? 1 : 0);
            const std::uint32_t magnitude = size_of(r);
            std::uint32_t low = 0;
            int left = size - 1;
            for (std::size_t t = 0; t < 2 && left > 0; ++t) {
                --left;
                Bit& slot = m.top[static_cast<std::size_t>(size) * 4 + (t == 0 ? 0 : 2 + (low & 1))];
                low = low << 1 | static_cast<std::uint32_t>(m.bit(c, slot, static_cast<int>((magnitude >> left) & 1)));
            }
            while (left > 0) {
                const int now = std::min(left, 16);
                left -= now;
                low = low << now | c.plain(magnitude >> left, now);
            }
            const std::uint32_t whole = std::uint32_t{1} << (size - 1) | low;
            r = below ? -static_cast<std::int32_t>(whole) : static_cast<std::int32_t>(whole);
        } else {
            r = 0;
        }
        if (!Coder::kEncodes)  // back onto the circle of sample values
            sample = static_cast<std::int32_t>(((guess[best] + r - lowest) & (static_cast<std::int64_t>(full) - 1)) + lowest);
        const std::int32_t value = sample * (std::int32_t{1} << s.shift);  // with its low bits again
        if (!wide) {
            if (!Coder::kEncodes)
                write_sample(target + k * width, s.width, s.big, value);
        } else {
            if (!s.is_float) {
                // The last byte of a whole number.
                std::size_t leaf = 1;
                for (int t = 7; t >= 0; --t)
                    leaf = leaf << 1 | static_cast<std::size_t>(m.bit(c, m.last_byte[leaf], static_cast<int>((spare >> t) & 1)));
                if (!Coder::kEncodes)
                    word = static_cast<std::uint32_t>(value) << 8 | static_cast<std::uint32_t>(leaf - 256);
            } else if (value == 0) {
                // A float of value 0: the bits of 0, or any others, which
                // follow as they are.
                if (m.bit(c, m.special[lane.tidy ? 1 : 0], word != 0 ? 1 : 0)) {
                    const std::uint32_t high = c.plain(word >> 16, 16);
                    word = high << 16 | c.plain(word, 16);
                    lane.tidy = false;
                } else {
                    word = 0;
                    lane.tidy = true;
                }
            } else {
                // The bits of the fraction that the value leaves out: all 0, or as they are.
                int left = spare_bits_of(value);
                bool zeros = true;
                if (left > 0 && m.bit(c, m.spare[static_cast<std::size_t>(left) * 2 + (lane.tidy ? 1 : 0)], spare != 0 ? 1 : 0)) {
                    zeros = false;
                    std::uint32_t read = 0;
                    while (left > 0) {
                        const int now = std::min(left, 16);
                        left -= now;
                        read = read << now | c.plain(spare >> left, now);
                    }
                    spare = read;
                } else {
                    spare = 0;
                }
                lane.tidy = zeros;
                if (!Coder::kEncodes && !join_float(value, spare, word))
                    return false;
            }
            if (!Coder::kEncodes)
                write_word(target + k * width, s.big, word);
        }

        // Learn: the scores of the predictions, the weights of the sums, the histories.
        for (std::size_t j = 0; j < kPredictions; ++j) {
            const auto cost = static_cast<std::uint16_t>(64 * bit_length(size_of(wrap(static_cast<std::int64_t>(sample) - guess[j]))));
            lane.score[j] = static_cast<std::uint16_t>(lane.score[j] - (lane.score[j] >> 3) + (cost >> 3));
        }
        const std::int64_t step = static_cast<std::int64_t>(sample) - a;
        const auto first_miss = static_cast<std::int32_t>(std::clamp<std::int64_t>(step - first, -far, far));
        learn(lane.first.data(), input.data(), inputs, energy, first_miss);
        learn(lane.second.data(), input2.data(), kSecond, energy2, static_cast<std::int32_t>(std::clamp<std::int64_t>(first_miss - second, -far, far)));
        lane.first_miss[i & mask] = first_miss;
        lane.step[i & mask] = static_cast<std::int32_t>(step);
        lane.miss[i & mask] = r;
        lane.value[i & mask] = sample;
        lane.last_miss = r;
        lane.mean = lane.mean - (lane.mean >> 4) + size_of(r);
    }
    if (to)
        *to = std::move(lanes);
    return true;
}

// The logarithm to base 2 of x (1 or more), in 65536ths, rounded down: the
// bit length, then sixteen more bits, each found by squaring what is left.
inline std::uint32_t log2_16(std::uint32_t x)
{
    const int whole = bit_length(x) - 1;
    std::uint64_t left = static_cast<std::uint64_t>(x) << (31 - whole);  // from 1 up to 2, as 2^31ths
    std::uint32_t part = 0;
    for (int i = 0; i < 16; ++i) {
        left = (left * left) >> 31;
        part <<= 1;
        if (left >> 32) {
            part |= 1;
            left >>= 1;
        }
    }
    return static_cast<std::uint32_t>(whole) << 16 | part;
}

// The entropy of `bytes` bytes (1 to 2^24) of which `count` holds how many
// have each value, in 64ths of a bit per byte.
inline std::uint64_t entropy_of(const std::array<std::uint32_t, 256>& count, std::size_t bytes)
{
    // The bytes times their logarithm, less the same of every count; the
    // logarithms are rounded down, so the difference is kept from falling
    // below 0.
    const std::uint64_t all = static_cast<std::uint64_t>(bytes) * log2_16(static_cast<std::uint32_t>(bytes));
    std::uint64_t parts = 0;
    for (const std::uint32_t n : count)
        if (n)
            parts += static_cast<std::uint64_t>(n) * log2_16(n);
    return (all > parts ? all - parts : 0) / bytes / 1024;
}

// The entropy of the bytes of `data` (at most 2^24 of them), in 64ths of a
// bit per byte.
inline std::uint64_t byte_cost(const std::uint8_t* data, std::size_t bytes)
{
    if (bytes == 0)
        return 0;
    std::array<std::uint32_t, 256> count{};
    for (std::size_t i = 0; i < bytes; ++i)
        ++count[data[i]];
    return entropy_of(count, bytes);
}

// What coding `count` samples costs with `channels` channels taking turns,
// in 64ths of a bit per sample: per channel the cheapest of three plain
// predictions (the sample before in the channel, the line through the two
// before, the curve through the three before), each at the sizes of its
// misses plus the entropy of those sizes. `full` is the number of values a
// sample has.
inline std::uint64_t lane_cost(const std::int32_t* sample, std::size_t count, std::int32_t full, int channels)
{
    const auto lanes = static_cast<std::size_t>(channels);
    if (count <= 4 * lanes)
        return ~std::uint64_t{0};
    const std::int32_t half = full / 2;
    const auto size = [&](std::int64_t miss) { return static_cast<std::size_t>(bit_length(size_of(((miss + half) & (full - 1)) - half))); };
    constexpr std::size_t kSizes = 28;
    std::array<std::array<std::array<std::uint32_t, kSizes>, 3>, kMaxChannels> seen{};
    for (std::size_t k = 3 * lanes; k < count; ++k) {
        const std::int64_t x = sample[k], a = sample[k - lanes], b = sample[k - 2 * lanes], d = sample[k - 3 * lanes];
        auto& lane = seen[k % lanes];
        ++lane[0][size(x - a)];
        ++lane[1][size(x - 2 * a + b)];
        ++lane[2][size(x - 3 * a + 3 * b - d)];
    }
    std::uint64_t total = 0;  // in 65536ths of a bit
    for (std::size_t lane = 0; lane < lanes; ++lane) {
        std::uint64_t cheapest = ~std::uint64_t{0};
        for (const auto& sizes : seen[lane]) {
            std::uint64_t n = 0, bits = 0, parts = 0;
            for (std::size_t z = 0; z < kSizes; ++z)
                if (sizes[z]) {
                    n += sizes[z];
                    bits += static_cast<std::uint64_t>(sizes[z]) * z << 16;
                    parts += static_cast<std::uint64_t>(sizes[z]) * log2_16(sizes[z]);
                }
            if (n == 0)
                continue;
            const std::uint64_t all = n * log2_16(static_cast<std::uint32_t>(n));
            cheapest = std::min(cheapest, bits + (all > parts ? all - parts : 0));
        }
        if (cheapest != ~std::uint64_t{0})
            total += cheapest;
    }
    return total / 1024 / (count - 3 * lanes);
}

// What coding `count` samples costs in a picture whose sample above each is
// `stride` samples before it, in 64ths of a bit per sample: the cheapest of
// the sample above, the mean of it and the sample before in the channel, and
// the plane through both, for up to kMaxChannels channels, each at the sizes
// of its misses plus the entropy of those sizes. `at(i)` gives sample i, down
// to -stride - kMaxChannels.
template <class F> std::uint64_t row_cost(F&& at, std::size_t count, std::size_t stride)
{
    if (count == 0)
        return ~std::uint64_t{0};
    constexpr std::size_t kSizes = 28, kWays = 1 + 2 * static_cast<std::size_t>(kMaxChannels);
    std::array<std::array<std::uint32_t, kSizes>, kWays> seen{};
    const auto size = [](std::int64_t miss) { return static_cast<std::size_t>(bit_length(size_of(miss))); };
    const auto up = static_cast<std::ptrdiff_t>(stride);
    for (std::ptrdiff_t i = 0; i < static_cast<std::ptrdiff_t>(count); ++i) {
        const std::int64_t x = at(i), above = at(i - up);
        ++seen[0][size(x - above)];
        for (std::ptrdiff_t c = 1; c <= kMaxChannels; ++c) {
            const std::int64_t before = at(i - c);
            ++seen[static_cast<std::size_t>(2 * c - 1)][size(x - (before + above) / 2)];
            ++seen[static_cast<std::size_t>(2 * c)][size(x - before - above + at(i - up - c))];
        }
    }
    std::uint64_t cheapest = ~std::uint64_t{0};
    const std::uint64_t all = count * std::uint64_t{log2_16(static_cast<std::uint32_t>(count))};
    for (const auto& sizes : seen) {
        std::uint64_t bits = 0, parts = 0;  // in 65536ths of a bit
        for (std::size_t z = 0; z < kSizes; ++z)
            if (sizes[z]) {
                bits += std::uint64_t{sizes[z]} * z << 16;
                parts += std::uint64_t{sizes[z]} * log2_16(sizes[z]);
            }
        cheapest = std::min(cheapest, bits + (all > parts ? all - parts : 0));
    }
    return cheapest / 1024 / count;
}

// The distance, in samples of any channel, at which the samples of a
// stretch are nearest to each other again: the length of a picture's row. 0
// when no distance comes within a bit of the nearest samples. `data` holds
// `count` samples.
inline std::uint32_t find_stride(const std::uint8_t* data, std::size_t count, const Stretch& s)
{
    if (count < 16384)
        return 0;
    const auto width = static_cast<std::size_t>(s.width);
    const std::size_t limit = std::min<std::size_t>(count / 6, kMaxRow);
    const auto sample = [&](std::size_t i) { return static_cast<std::int64_t>(read_sample(data + i * width, s.width, s.big, s.is_signed)); };
    const auto place = [&](std::size_t p, std::size_t probes) { return limit + (count - limit - 1) * p / probes; };
    // A first look from kFew places at every distance, then a close look at
    // the kKept best: from so few places the true distance is among the best,
    // seldom the best, above all where much of a picture is dark.
    constexpr std::size_t kFew = 256, kMany = 3000, kKept = 512, kNearest = 5;
    std::vector<std::uint32_t> sum(limit + 1, 0);
    for (std::size_t p = 0; p < kFew; ++p) {
        const std::size_t i = place(p, kFew);
        const std::int64_t here = sample(i);
        for (std::size_t r = kNearest; r <= limit; ++r)
            sum[r] += static_cast<std::uint32_t>(bit_length(size_of(here - sample(i - r))));
    }
    const auto cost = [&](std::size_t r) {
        std::uint64_t total = 0;
        for (std::size_t p = 0; p < kMany; ++p) {
            const std::size_t i = place(p, kMany);
            total += static_cast<std::uint64_t>(bit_length(size_of(sample(i) - sample(i - r))));
        }
        return total * 64 / kMany;
    };
    std::uint64_t near = ~std::uint64_t{0};
    for (std::size_t r = 1; r <= kMaxChannels; ++r)
        near = std::min(near, cost(r));
    std::vector<std::uint32_t> kept;
    for (std::size_t r = kNearest; r <= limit; ++r)
        kept.push_back(static_cast<std::uint32_t>(r));
    const auto first = [&](std::uint32_t x, std::uint32_t y) { return sum[x] != sum[y] ? sum[x] < sum[y] : x < y; };
    if (kept.size() > kKept) {
        std::nth_element(kept.begin(), kept.begin() + kKept, kept.end(), first);
        kept.resize(kKept);
    }
    std::uint64_t best = near + 64;
    std::uint32_t stride = 0;
    for (const std::uint32_t r : kept) {
        const std::uint64_t c = cost(r);
        if (c < best || (c == best && r < stride)) {
            best = c;
            stride = r;
        }
    }
    return stride;
}

// The row of a stretch in frames, given its stride in samples and its number
// of channels: of the stride and the strides a frame shorter and longer, the
// one at which the plane through the neighbours fits best, so that the pixel
// above is taken and not one beside it. 0 when that is not a whole number of
// frames or not a row the coder takes. `data` holds `count` samples.
inline std::uint32_t row_of(const std::uint8_t* data, std::size_t count, const Stretch& s, std::uint32_t stride)
{
    const auto width = static_cast<std::size_t>(s.width), channels = static_cast<std::size_t>(s.channels);
    if (stride <= 2 * channels || count < 4 * static_cast<std::size_t>(stride))
        return 0;
    const auto sample = [&](std::size_t i) { return static_cast<std::int64_t>(read_sample(data + i * width, s.width, s.big, s.is_signed)); };
    constexpr std::size_t kMany = 3000;
    std::size_t best = 0;
    std::uint64_t fit = ~std::uint64_t{0};
    for (std::size_t r = stride - channels; r <= stride + channels; r += channels) {
        std::uint64_t total = 0;
        for (std::size_t p = 0; p < kMany; ++p) {
            const std::size_t i = 2 * stride + (count - 2 * stride - 1) * p / kMany;
            total += static_cast<std::uint64_t>(bit_length(size_of(sample(i) - sample(i - channels) - sample(i - r) + sample(i - r - channels))));
        }
        if (total < fit) {
            fit = total;
            best = r;
        }
    }
    const std::size_t row = best / channels;
    return best % channels == 0 && row >= kMinRow && row <= kMaxRow ? static_cast<std::uint32_t>(row) : 0;
}

// How the picture coder sees a stretch of whole rows: a row is a line of
// pixels, a frame a pixel.
inline ImageLayout picture_layout(const Stretch& s)
{
    ImageLayout layout;
    layout.width = s.row;
    layout.height = static_cast<std::uint32_t>(s.frames / s.row);
    layout.channels = static_cast<std::uint8_t>(s.channels);
    layout.depth = static_cast<std::uint8_t>(8 * s.width);
    return layout;
}

// The samples of a picture at `data`, counted from 0: signed ones are moved
// up by half their range.
inline std::int32_t lowest_sample(const Stretch& s)
{
    return s.is_signed ? -(std::int32_t{1} << (8 * s.width - 1)) : 0;
}
inline std::vector<std::uint16_t> picture_samples(const std::uint8_t* data, const Stretch& s)
{
    const auto width = static_cast<std::size_t>(s.width);
    const std::int32_t lowest = lowest_sample(s);
    std::vector<std::uint16_t> samples(static_cast<std::size_t>(s.frames) * static_cast<std::size_t>(s.channels));
    for (std::size_t k = 0; k < samples.size(); ++k)
        samples[k] = static_cast<std::uint16_t>(read_sample(data + k * width, s.width, s.big, s.is_signed) - lowest);
    return samples;
}

// Writes samples of a picture at `target`.
inline void write_picture(const std::vector<std::uint16_t>& samples, const Stretch& s, std::uint8_t* target)
{
    const auto width = static_cast<std::size_t>(s.width);
    const std::int32_t lowest = lowest_sample(s);
    for (std::size_t k = 0; k < samples.size(); ++k)
        write_sample(target + k * width, s.width, s.big, static_cast<std::int32_t>(samples[k]) + lowest);
}

// The code the picture coder makes of a stretch of whole rows at `data`.
// Pictures of 8 bits are coded with the pixel networks, as those of PNG
// files are.
inline std::vector<std::uint8_t> code_picture(const std::uint8_t* data, const Stretch& s)
{
    return encode_image(picture_samples(data, s), picture_layout(s), s.width == 1);
}

// Writes at `target` the stretch whose picture code is given; false when
// the code does not fit it.
inline bool restore_picture(std::span<const std::uint8_t> code, const Stretch& s, std::uint8_t* target)
{
    std::vector<std::uint16_t> samples(static_cast<std::size_t>(s.frames) * static_cast<std::size_t>(s.channels));
    if (!decode_image(code, picture_layout(s), samples, s.width == 1))
        return false;
    write_picture(samples, s, target);
    return true;
}

// How the quick picture coder sees a stretch of whole rows: the low bits
// left out are no part of its samples.
inline QuickLayout quick_layout(const Stretch& s)
{
    return {s.row, static_cast<std::uint32_t>(s.frames / s.row), s.channels, 8 * s.width - s.shift};
}

// The code the quick picture coder makes of a stretch of whole rows at `data`.
inline std::vector<std::uint8_t> code_quick_picture(const std::uint8_t* data, const Stretch& s)
{
    const std::size_t line = static_cast<std::size_t>(s.row) * static_cast<std::size_t>(s.channels), width = static_cast<std::size_t>(s.width);
    const std::int32_t half = std::int32_t{1} << (8 * s.width - 1 - s.shift), lowest = s.is_signed ? -(half * (std::int32_t{1} << s.shift)) : 0;
    return encode_quick(quick_layout(s), [&](std::size_t y, std::int16_t* row) {
        const std::uint8_t* from = data + y * line * width;
        if (s.width == 1 && s.shift == 0 && !s.is_signed) {
            for (std::size_t i = 0; i < line; ++i)
                row[i] = static_cast<std::int16_t>(from[i] - 128);
            return;
        }
        for (std::size_t i = 0; i < line; ++i)
            row[i] = static_cast<std::int16_t>(((read_sample(from + i * width, s.width, s.big, s.is_signed) - lowest) >> s.shift) - half);
    });
}

// Writes at `target` the stretch whose quick code is given; false when the
// code does not fit it.
inline bool restore_quick_picture(std::span<const std::uint8_t> code, const Stretch& s, std::uint8_t* target)
{
    const std::size_t line = static_cast<std::size_t>(s.row) * static_cast<std::size_t>(s.channels), width = static_cast<std::size_t>(s.width);
    const std::int32_t half = std::int32_t{1} << (8 * s.width - 1 - s.shift), lowest = s.is_signed ? -(half * (std::int32_t{1} << s.shift)) : 0;
    return decode_quick(code, quick_layout(s), [&](std::size_t y, const std::int16_t* row) {
        std::uint8_t* to = target + y * line * width;
        if (s.width == 1 && s.shift == 0 && !s.is_signed) {
            for (std::size_t i = 0; i < line; ++i)
                to[i] = static_cast<std::uint8_t>(row[i] + 128);
            return;
        }
        for (std::size_t i = 0; i < line; ++i)
            write_sample(to + i * width, s.width, s.big, (row[i] + half) * (std::int32_t{1} << s.shift) + lowest);
    });
}

// A rough size, in bytes, of what a general coder makes of `bytes` bytes (at
// most 2^24): each repeat of four bytes or more, found through a table of
// the last place of every four bytes, costs three bytes, and the bytes
// between cost their entropy. A general coder is expected to do at least
// as well, so samples that do not beat this size are not worth asking the
// coder about.
inline std::uint64_t rough_size(const std::uint8_t* data, std::size_t bytes)
{
    if (bytes < 8)
        return bytes;
    std::vector<std::uint32_t> last(std::size_t{1} << 16, 0);
    std::vector<std::uint8_t> between;
    between.reserve(bytes);
    std::uint64_t repeats = 0;
    std::size_t i = 0;
    while (i + 4 <= bytes) {
        const std::uint32_t four = static_cast<std::uint32_t>(data[i]) | static_cast<std::uint32_t>(data[i + 1]) << 8 |
                                   static_cast<std::uint32_t>(data[i + 2]) << 16 | static_cast<std::uint32_t>(data[i + 3]) << 24;
        std::uint32_t& slot = last[(four * 2654435761u) >> 16];
        const std::size_t from = slot;
        slot = static_cast<std::uint32_t>(i + 1);
        std::size_t length = 0;
        if (from != 0)
            while (i + length < bytes && data[from - 1 + length] == data[i + length])
                ++length;
        if (length >= 4) {
            ++repeats;
            i += length;
        } else {
            between.push_back(data[i++]);
        }
    }
    between.insert(between.end(), data + i, data + bytes);
    return repeats * 3 + byte_cost(between.data(), between.size()) * between.size() / (64 * 8);
}

// The size of the code of a stretch, in bytes: found by coding it with a
// model of its own.
inline std::size_t trial(const std::uint8_t* data, const Stretch& s)
{
    RangeEncoder coder;
    const auto model = std::make_unique<Model>();
    code_stretch(coder, *model, data, nullptr, s);
    return coder.finish().size();
}

}  // namespace sample_detail

// A part of an input, from `begin` up to `end`.
struct SampleRange {
    std::uint64_t begin = 0, end = 0;
};

// Whether pictures are coded with trained filters too, and with how much:
// with `widest`, once more with many filters of many taps, and in larger
// bands, which take longer. The unpacking may take `memory` bytes, 0: any.
struct TrainedPictures {
    bool tried = false, widest = false;
    std::uint64_t memory = 0;
};

namespace sample_detail {

// How a picture is coded with trained filters, its bands, and whether it may
// be, with the memory there is.
struct TrainedWay {
    trained_detail::Training how;
    trained_detail::Bands bands;
    bool possible = false;
};
inline TrainedWay trained_way(const Stretch& s, const TrainedPictures& pictures)
{
    TrainedWay way;
    way.how.band_bits = (s.channels > 1 ? 21 : 20) + (pictures.widest ? 2 : 0);
    if (!pictures.tried || !s.picture || s.bytes() > UINT32_MAX)
        return way;
    const ImageLayout layout = picture_layout(s);  // only pictures have rows
    if (!trained_detail::takes(layout))
        return way;
    way.bands = trained_detail::bands_of(layout, way.how.band_bits);
    way.possible = pictures.memory == 0 || unpack_memory::samples(s.bytes()) + unpack_memory::trained(way.bands.count, std::uint64_t{way.bands.rows} * layout.width * layout.channels, layout.channels) <= pictures.memory;
    return way;
}

// Rows of fewer samples may be those of a table of records, not of a picture.
inline constexpr std::size_t kLeastStride = 128;

// What `rows` rows at `at` cost as rows of a picture's, the row above them
// at hand, in 64ths of a bit per byte.
inline std::uint64_t rows_cost(std::span<const std::uint8_t> input, std::uint64_t at, std::uint64_t rows, const Stretch& s)
{
    const std::uint8_t* const p = input.data() + at;
    const std::size_t line = static_cast<std::size_t>(s.row) * static_cast<std::size_t>(s.channels);
    const std::ptrdiff_t first = -static_cast<std::ptrdiff_t>(at / static_cast<std::uint64_t>(s.width));
    const auto sample = [&](std::ptrdiff_t i) { return i < first ? 0 : read_sample(p + i * s.width, s.width, s.big, s.is_signed); };
    return row_cost(sample, static_cast<std::size_t>(rows) * line, line) / static_cast<std::uint64_t>(s.width);
}

// Lets the pictures among `found` reach further. Noise hides a picture from
// a look at single blocks, whose bytes seem cheap; next to a known picture
// it is enough that the rows go on. A picture takes the picture after it,
// of the same width of samples and row, which is a part of it that was seen
// in another byte order or step. Then its rows are made to start at the
// picture's own left edge, where the largest steps lie. Pictures stay
// outside the ranges of `skip` and the other stretches.
inline void grow_pictures(std::span<const std::uint8_t> input, const std::vector<SampleRange>& skip, std::vector<Stretch>& found)
{
    std::vector<std::size_t> order;
    for (std::size_t k = 0; k < found.size(); ++k)
        if (found[k].picture)
            order.push_back(k);
    std::stable_sort(order.begin(), order.end(), [&](std::size_t x, std::size_t y) { return found[x].saved > found[y].saved; });
    for (const std::size_t k : order) {
        Stretch& s = found[k];
        if (s.frames == 0 || s.shift != 0 || s.row * static_cast<std::size_t>(s.channels) < kLeastStride)
            continue;
        const std::uint64_t line = std::uint64_t{s.row} * static_cast<std::uint64_t>(s.channels) * static_cast<std::uint64_t>(s.width), before = s.bytes();
        const std::uint64_t step = std::max<std::uint64_t>(16384 / line, 1);
        std::uint64_t lower = 0, upper = input.size();
        for (const SampleRange& range : skip) {
            if (range.end <= s.begin)
                lower = std::max(lower, range.end);
            else if (range.begin >= s.begin)
                upper = std::min(upper, range.begin);
        }
        std::uint64_t begin = s.begin, end = s.begin + s.bytes();
        // Of samples of two bytes one step off, in the other byte order, the
        // cost along rows may be the same where noise fills the low byte:
        // both are coded, on rows from the middle.
        if (s.width == 2) {
            Stretch part = s;
            part.trained = part.own = false;
            const std::uint64_t rows = std::min<std::uint64_t>(s.frames / s.row - 1, std::max<std::uint64_t>((std::uint64_t{1} << 19) / line, 8));
            if (rows >= 2) {
                part.frames = rows * s.row;
                const std::uint64_t at = begin + (s.frames / s.row - rows) / 2 * line;
                const std::size_t as_it_is = code_picture(input.data() + at, part).size();
                part.big = !part.big;
                if (code_picture(input.data() + at + 1, part).size() < as_it_is) {
                    s.big = !s.big;
                    if (end < upper && (k + 1 >= found.size() || end < found[k + 1].begin)) {
                        ++begin;
                        ++end;
                    } else {
                        ++begin;
                        end -= line - 1;
                    }
                }
            }
        }
        // Whether `rows` rows at `at` go on with those above them: they cost
        // no more than their bytes do by how often each comes, and what this
        // plain look at the rows falls short of the coder by; and less than
        // random bytes.
        const std::uint64_t slack = 40 / static_cast<std::uint64_t>(s.width);
        const auto goes_on = [&](std::uint64_t at, std::uint64_t rows) {
            return rows_cost(input, at, rows, s) <= std::min<std::uint64_t>(byte_cost(input.data() + at, static_cast<std::size_t>(rows * line)) + slack, 15 * 32);
        };
        std::size_t next = k + 1;
        for (std::uint64_t rows = step; rows != 0;) {
            while (next < found.size() && found[next].frames == 0)
                ++next;
            const std::uint64_t limit = next < found.size() ? std::min(upper, found[next].begin) : upper;
            if (limit - end >= rows * line && goes_on(end, rows)) {
                end += rows * line;
                continue;
            }
            rows = rows > 1 ? rows / 2 : 0;
            if (rows == 0 && next < found.size() && found[next].begin - end < line) {
                // The next picture, if it is a part of this one.
                const Stretch& other = found[next];
                const std::uint64_t there = end + line, count = (other.begin + other.bytes() - there) / line;
                if (other.picture && other.width == s.width && other.row * static_cast<std::uint32_t>(other.channels) == s.row * static_cast<std::uint32_t>(s.channels) &&
                    other.begin + other.bytes() <= upper && count >= 2) {
                    const std::uint64_t some = std::min<std::uint64_t>(count - 1, 4 * step);
                    std::uint64_t own = 0, others = 0;
                    for (std::uint64_t part = 0; part < 8; ++part) {
                        const std::uint64_t row = (count - some) * part / 8;
                        own += rows_cost(input, there + row * line, some, s);
                        others += rows_cost(input, there + row * line + (other.begin + line - there % line) % line, some > 1 ? some - 1 : 1, other);
                    }
                    if (own * 64 <= others * 65) {
                        end = there + count * line;
                        found[next].frames = 0;
                        rows = step;
                    }
                }
            }
        }
        std::size_t previous = k;
        while (previous > 0 && found[previous - 1].frames == 0)
            --previous;
        if (previous > 0)
            lower = std::max(lower, found[previous - 1].begin + found[previous - 1].bytes());
        for (std::uint64_t rows = step; rows != 0;) {
            // Backwards, whether the rows known so far go on with these.
            if (begin - lower >= rows * line && goes_on(begin - (rows - 1) * line, rows))
                begin -= rows * line;
            else
                rows /= 2;
        }
        // The left edge: the place in the row with the largest steps from
        // the sample before, if they are larger by a bit than most.
        const std::uint64_t rows = (end - begin) / line, looked = std::min<std::uint64_t>(rows, 256);
        const auto unit = static_cast<std::uint64_t>(s.width) * static_cast<std::uint64_t>(s.channels);
        std::vector<std::uint32_t> steps(s.row, 0);
        for (std::uint64_t y = 0; y < looked; ++y) {
            const std::uint8_t* const row = input.data() + begin + rows * y / looked * line;
            for (std::uint32_t x = y == 0 ? 1 : 0; x < s.row; ++x) {
                const std::uint8_t* const p = row + x * unit;
                steps[x] += static_cast<std::uint32_t>(bit_length(size_of(std::int64_t{read_sample(p, s.width, s.big, s.is_signed)} - read_sample(p - unit, s.width, s.big, s.is_signed))));
            }
        }
        const auto edge = static_cast<std::uint32_t>(std::max_element(steps.begin(), steps.end()) - steps.begin());
        std::vector<std::uint32_t> sorted = steps;
        std::nth_element(sorted.begin(), sorted.begin() + s.row / 2, sorted.end());
        if (edge != 0 && steps[edge] > sorted[s.row / 2] + looked) {
            const std::uint64_t limit = next < found.size() ? std::min(upper, found[next].begin) : upper;
            begin += edge * unit;
            if (begin - lower >= line)
                begin -= line;
            if (limit - end >= edge * unit)
                end += edge * unit;
            end = begin + (end - begin) / line * line;
        }
        s.begin = begin;
        s.frames = (end - begin) / unit;
        s.saved = s.saved * (s.bytes() / 1024) / (before / 1024);
        s.general = s.general * (s.bytes() / 1024) / (before / 1024);
    }
    found.erase(std::remove_if(found.begin(), found.end(), [](const Stretch& s) { return s.frames == 0; }), found.end());
}

}  // namespace sample_detail

// The size in bytes of what the general coder makes of some bytes.
using GeneralSize = std::function<std::size_t(std::span<const std::uint8_t>)>;

// The time there is to unpack the arrays in, in nanoseconds (unpack_time.hpp).
using TimeLeft = std::function<std::int64_t()>;

// The stretches of samples of `input` worth coding as samples, in order:
// none inside the ranges of `skip` (in increasing order), and each one's
// trial code at most 15/16 of what `general` makes of the same bytes. With
// `quick`, pictures are tried with the quick picture coder, not with the
// adaptive one, and rows of samples go to it unless the sample coder makes
// them a tenth smaller or more. Where pictures are `trained` on, samples of
// one or two bytes are looked for by what lies above them in a picture too:
// it takes longer, and finds pictures whose noise hides them from a look
// along the row; and with `quick`, a stretch that is worth taking only with
// trained filters is marked so.
inline std::vector<sample_detail::Stretch> find_sample_stretches(std::span<const std::uint8_t> input, const std::vector<SampleRange>& skip,
                                                                 const GeneralSize& general, bool quick = false, const TrainedPictures& trained = {})
{
    using namespace sample_detail;
    const bool by_rows = trained.tried;
    std::vector<Stretch> found;
    const std::size_t blocks = input.size() / kSampleBlock;
    if (blocks < kMinBlocks)
        return found;
    // The kinds of samples: a width, a byte order, and where in the input a
    // sample starts, as the remainder of its place by the width. Kind 0: not
    // samples.
    struct Kind {
        int width = 0, phase = 0;
        bool big = false;
    };
    std::vector<Kind> kinds(1);
    for (int width = 1; width <= kMaxWidth; ++width)
        for (int big = 0; big < (width > 1 ? 2 : 1); ++big)
            for (int phase = 0; phase < width; ++phase)
                kinds.push_back({width, phase, big != 0});
    const std::size_t states = kinds.size();
    // What each block costs as each kind, in 64ths of a bit per byte. A block
    // that touches a range to skip is not samples.
    constexpr std::uint32_t kNever = std::uint32_t{1} << 24;
    std::vector<std::uint32_t> cost(blocks * states);
    std::vector<std::int32_t> probe(kSampleProbe), probe_float(kSampleProbe / 4);
    // The rows that parts of the input have as samples of each kind of one or
    // two bytes, in samples, 0 where none of kLeastStride or more is seen.
    constexpr std::size_t kLook = std::size_t{1} << 20, kMostParts = 32;
    struct Look {
        int width = 1;
        bool big = false;
        std::size_t part = 0, stride = 0;
    };
    std::vector<Look> looks;
    const std::size_t part_size = std::max<std::size_t>(input.size() / kMostParts + 1, 2 * kLook);
    if (by_rows)
        for (std::size_t part = 0; part * part_size < input.size(); ++part)
            for (int way = 0; way < 3; ++way)
                looks.push_back({way == 0 ? 1 : 2, way == 2, part, 0});
    sensor_detail::for_each_band(by_rows ? looks.size() : 0, [&](std::size_t k) {
        Look& l = looks[k];
        const std::size_t begin = l.part * part_size, size = std::min(part_size, input.size() - begin), seen = std::min(size, kLook);
        Stretch s;
        s.width = l.width;
        s.big = l.big;
        const std::size_t stride = find_stride(input.data() + begin + (size - seen) / 2 / 2 * 2, seen / static_cast<std::size_t>(l.width), s);
        l.stride = stride >= kLeastStride ? stride : 0;
    });
    // The price of `bytes` bytes at `at` as plain bytes and as samples of a
    // kind, for the best number of channels.
    const auto as_bytes = [&](std::size_t at, std::size_t bytes) { return std::min<std::uint64_t>(byte_cost(input.data() + at, bytes) * 7 / 8, 7 * 64); };
    const auto as_samples = [&](std::size_t at, std::size_t bytes, const Kind& kind) -> std::uint64_t {
        constexpr std::uint64_t kDear = 32 * 64;  // per sample: more than any sample costs
        const auto width = static_cast<std::size_t>(kind.width);
        const std::size_t start = (static_cast<std::size_t>(kind.phase) + width - at % width) % width;
        const std::size_t count = bytes > start ? (bytes - start) / width : 0;
        const std::uint8_t* p = input.data() + at + start;
        // The cheapest number of channels for samples of `bits` bits,
        // counted without the low bits that are 0 in all of them.
        const auto cheapest = [&](std::int32_t* sample, int bits) {
            std::uint32_t low = 0;
            for (std::size_t i = 0; i < count && (low & 1) == 0; ++i)
                low |= static_cast<std::uint32_t>(sample[i]);
            if (const int zeros = low == 0 ? 0 : std::min(std::countr_zero(low), bits - 1)) {
                for (std::size_t i = 0; i < count; ++i)
                    sample[i] >>= zeros;
                bits -= zeros;
            }
            std::uint64_t best = kDear;
            for (int channels = 1; channels <= kMaxChannels; ++channels)
                best = std::min(best, lane_cost(sample, count, std::int32_t{1} << bits, channels));
            return best;
        };
        if (kind.width < 4) {
            for (std::size_t i = 0; i < count; ++i)
                probe[i] = read_sample(p + i * width, kind.width, kind.big, false);
            std::uint64_t by_row = kDear;
            if (kind.width <= 2 && !looks.empty()) {
                const std::size_t stride = looks[at / part_size * 3 + (kind.width == 1 ? 0 : kind.big ? 2 : 1)].stride;
                if (stride != 0 && at + start >= (stride + kMaxChannels) * width)
                    by_row = row_cost([&](std::ptrdiff_t i) { return read_sample(p + i * static_cast<std::ptrdiff_t>(width), kind.width, kind.big, false); }, count, stride);
            }
            return std::min(by_row, cheapest(probe.data(), 8 * kind.width)) / width;
        }
        // Samples of four bytes are priced only where the byte that leads a
        // sample is steadier, by a bit of entropy, than one of the other
        // three: so it is with whole numbers and with floats, and seldom
        // with text or with bytes that are packed already.
        if (count < 16)
            return kDear / width;
        std::array<std::array<std::uint32_t, 256>, 4> seen{};
        for (std::size_t i = 0; i < count; ++i)
            for (std::size_t j = 0; j < 4; ++j)
                ++seen[j][p[4 * i + j]];
        std::array<std::uint64_t, 4> entropy;
        for (std::size_t j = 0; j < 4; ++j)
            entropy[j] = entropy_of(seen[j], count);
        const std::size_t lead = kind.big ? 0 : 3;
        if (*std::max_element(entropy.begin(), entropy.end()) < entropy[lead] + 64)
            return kDear / width;
        // As whole numbers: the top three bytes as samples, the last byte
        // at its entropy. As floats: their values as samples, 33 bits for
        // each special one other than 0, and the bits left out of the
        // others where those are not all 0; not at all when more than an
        // eighth are special.
        std::uint64_t spare = 0;
        std::size_t special = 0;
        for (std::size_t i = 0; i < count; ++i) {
            const std::uint32_t word = read_word(p + 4 * i, kind.big);
            probe[i] = static_cast<std::int32_t>(word >> 8);
            const FloatParts parts = split_float(word);
            probe_float[i] = parts.value;
            if (parts.special) {
                special += word != 0;
                spare += word != 0 ? 33 * 64 : 4;
            } else if (parts.spare_bits > 0) {
                spare += parts.spare != 0 ? static_cast<std::uint64_t>(parts.spare_bits + 1) * 64 : 4;
            }
        }
        const std::uint64_t whole = cheapest(probe.data(), 24) + entropy[kind.big ? 3 : 0];
        const std::uint64_t floats = special * 8 > count ? kDear : cheapest(probe_float.data(), 26) + spare / count;
        return std::min(whole, floats) / width;
    };
    std::vector<std::uint8_t> barred(blocks + 1, 0);  // per block, and for the bytes after the last one
    std::size_t skipped = 0;
    for (std::size_t b = 0; b <= blocks; ++b) {
        while (skipped < skip.size() && skip[skipped].end <= b * kSampleBlock)
            ++skipped;
        barred[b] = skipped < skip.size() && skip[skipped].begin < (b + 1) * kSampleBlock;
    }
    for (std::size_t b = 0; b < blocks; ++b) {
        cost[b * states] = static_cast<std::uint32_t>(as_bytes(b * kSampleBlock, kSampleProbe));
        for (std::size_t k = 1; k < states; ++k) {
            // A 64th more for each byte a sample is narrower than the
            // widest: where two widths cost nearly the same, the wider one
            // is taken.
            const std::uint64_t per_byte = barred[b] ? 0 : as_samples(b * kSampleBlock, kSampleProbe, kinds[k]);
            cost[b * states + k] = barred[b] ? kNever : static_cast<std::uint32_t>(per_byte + per_byte * static_cast<std::uint64_t>(kMaxWidth - kinds[k].width) / 64);
        }
    }
    // The cheapest way through the blocks.
    std::vector<std::uint64_t> total(states), next(states);
    std::vector<std::uint8_t> came_from(blocks * states);
    for (std::size_t k = 0; k < states; ++k)
        total[k] = cost[k];
    for (std::size_t b = 1; b < blocks; ++b) {
        std::size_t cheapest = 0;
        for (std::size_t k = 1; k < states; ++k)
            if (total[k] < total[cheapest])
                cheapest = k;
        for (std::size_t k = 0; k < states; ++k) {
            const bool stay = total[k] <= total[cheapest] + kChange;
            next[k] = (stay ? total[k] : total[cheapest] + kChange) + cost[b * states + k];
            came_from[b * states + k] = static_cast<std::uint8_t>(stay ? k : cheapest);
        }
        total.swap(next);
    }
    std::vector<std::uint8_t> kind_of(blocks);
    std::size_t state = 0;
    for (std::size_t k = 1; k < states; ++k)
        if (total[k] < total[state])
            state = k;
    for (std::size_t b = blocks; b-- > 0;) {
        kind_of[b] = static_cast<std::uint8_t>(state);
        state = came_from[b * states + state];
    }
    // Where bytes of one kind give way to bytes of another between `from`
    // and `to`, to kChunk bytes: the cut that leaves the cheapest whole, with
    // `before` up to it and `after` from it on. Where a cut changes nothing,
    // samples reach further than other bytes.
    constexpr std::size_t kChunk = 512;
    const auto border = [&](std::size_t from, std::size_t to, const Kind& before, const Kind& after) {
        const std::size_t chunks = std::max<std::size_t>((to - from) / kChunk, 1);
        const auto price = [&](std::size_t at, std::size_t bytes, const Kind& kind) {
            return static_cast<std::int64_t>(kind.width == 0 ? as_bytes(at, bytes) : as_samples(at, bytes, kind)) * static_cast<std::int64_t>(bytes);
        };
        std::size_t cut = 0;
        std::int64_t most = 0, sum = 0;  // what the chunks up to the cut save as `before`
        for (std::size_t n = 1; n <= chunks; ++n) {
            const std::size_t at = from + (n - 1) * kChunk, bytes = n == chunks ? to - at : kChunk;
            sum += price(at, bytes, after) - price(at, bytes, before);
            if (before.width != 0 ? sum >= most : sum > most) {
                most = sum;
                cut = n;
            }
        }
        return cut == chunks ? to : from + cut * kChunk;
    };
    // Runs of kMinBlocks blocks or more of one kind of samples. The two ends
    // of each are looked for in its first and last block and in the blocks
    // beside them: against the bytes there that are not samples, or against
    // the run that follows at once.
    struct Run {
        Stretch s;                         // its width, byte order and start
        std::uint64_t whole = 0;           // its bytes: a whole number of frames for any number of channels
        std::size_t kind = 0, b = 0, e = 0;  // its kind and its blocks
        std::size_t first = 0, last = 0;   // its bytes
    };
    std::vector<Run> runs;
    for (std::size_t b = 0, e = 0; b < blocks; b = e) {
        e = b + 1;
        while (e < blocks && kind_of[e] == kind_of[b])
            ++e;
        if (kinds[kind_of[b]].width != 0 && e - b >= kMinBlocks) {
            Run run;
            run.kind = kind_of[b];
            run.b = b;
            run.e = e;
            runs.push_back(run);
        }
    }
    const Kind none;
    for (std::size_t k = 0; k < runs.size(); ++k) {
        Run& run = runs[k];
        const Kind& kind = kinds[run.kind];
        const std::size_t b = run.b, e = run.e;
        if (k > 0 && runs[k - 1].e == b) {
            run.first = runs[k - 1].last;
        } else {
            const bool room = b > 0 && kind_of[b - 1] == 0 && !barred[b - 1];
            run.first = border((room ? b - 1 : b) * kSampleBlock, (b + 1) * kSampleBlock, none, kind);
            if (k > 0)
                run.first = std::max(run.first, runs[k - 1].last);
        }
        if (k + 1 < runs.size() && runs[k + 1].b == e) {
            run.last = border((e - 1) * kSampleBlock, (e + 1) * kSampleBlock, kind, kinds[runs[k + 1].kind]);
        } else {
            const bool room = e == blocks ? !barred[blocks] : kind_of[e] == 0 && !barred[e];
            run.last = border((e - 1) * kSampleBlock, room ? std::min(input.size(), (e + 1) * kSampleBlock) : e * kSampleBlock, kind, none);
        }
        run.s.width = kind.width;
        run.s.big = kind.big;
        const auto width = static_cast<std::uint64_t>(kind.width);
        run.s.begin = run.first + (static_cast<std::uint64_t>(kind.phase) + width - run.first % width) % width;
        run.whole = run.last >= run.s.begin + 2 * kSampleBlock ? (run.last - run.s.begin) / (12 * width) * (12 * width) : 0;
    }
    runs.erase(std::remove_if(runs.begin(), runs.end(), [](const Run& run) { return run.whole == 0; }), runs.end());
    // Whether a run is worth taking, and how: on return its stretch has its
    // sign, channels, row and frames, or no frames when it is not taken. With
    // `at_once` the codings that are tried run on threads of their own.
    const auto judge = [&](Run& run, bool at_once) {
        Stretch& s = run.s;
        const auto width = static_cast<std::uint64_t>(s.width);
        const std::uint8_t* data = input.data() + s.begin;
        const auto count = static_cast<std::size_t>(run.whole / width);
        // Signed if the samples jump less often that way.
        std::uint64_t jumps[2] = {0, 0};
        const std::int32_t quarter = std::int32_t{1} << (value_bits(s.width, false) - 2);
        for (std::size_t k = kMaxChannels; k < count; k += 1 + count / 200000) {
            const std::uint8_t* q = data + k * static_cast<std::size_t>(s.width);
            std::int32_t near[2] = {4 * quarter, 4 * quarter};
            for (std::size_t back = 1; back <= kMaxChannels; ++back)
                for (int is_signed = 0; is_signed < 2; ++is_signed)
                    near[is_signed] = std::min(near[is_signed], std::abs(read_sample(q, s.width, s.big, is_signed != 0) -
                                                                         read_sample(q - back * static_cast<std::size_t>(s.width), s.width, s.big, is_signed != 0)));
            jumps[0] += near[0] > quarter;
            jumps[1] += near[1] > quarter;
        }
        s.is_signed = jumps[1] < jumps[0];
        // The number of channels and the row: by coding a part from the
        // middle each way; the general coder packs the same part.
        const std::uint32_t stride = find_stride(data, count, s);
        const std::uint64_t part = std::min<std::uint64_t>({run.whole, std::uint64_t{1} << 19, std::max<std::uint64_t>(std::uint64_t{1} << 18, 6 * stride * width)}) /
                                   (12 * width) * (12 * width);
        if (part == 0)
            return;
        const std::uint64_t middle = (run.whole - part) / 2 / (12 * width) * (12 * width);
        // Samples of four bytes are tried as whole numbers and, unless
        // more than an eighth of the part's are special ones, as floats.
        bool floats = s.width == 4;
        if (floats) {
            std::size_t special = 0;
            const auto words = static_cast<std::size_t>(part / 4);
            for (std::size_t k = 0; k < words; ++k) {
                const std::uint32_t word = read_word(data + middle + 4 * k, s.big);
                special += word != 0 && split_float(word).special;
            }
            floats = special * 8 <= words;
        }
        // The low bits that are 0 in every value of the part, for whole
        // numbers and for floats, are left out of the code. They are 0 in
        // the samples before and after the part too, as far as `first` and
        // `last` (in samples of the run); unless that is seven eighths of
        // the run or more, the bits stay in and the whole run is taken.
        struct Extent {
            int shift = 0;
            std::size_t first = 0, last = 0;
        };
        Extent extent[2];
        for (int is_float = 0; is_float < (floats ? 2 : 1); ++is_float) {
            const auto value = [&](std::size_t k) {
                const std::uint8_t* q = data + k * static_cast<std::size_t>(s.width);
                return static_cast<std::uint32_t>(is_float ? split_float(read_word(q, s.big)).value : read_sample(q, s.width, s.big, false));
            };
            Extent& e = extent[is_float];
            e.last = count;
            const auto from = static_cast<std::size_t>(middle / width), to = static_cast<std::size_t>((middle + part) / width);
            std::uint32_t low = 0;  // the low bits seen set in any value
            for (std::size_t k = from; k < to && (low & 1) == 0; ++k)
                low |= value(k);
            const int zeros = low == 0 ? 0 : std::min(std::countr_zero(low), value_bits(s.width, is_float != 0) - 1);
            if (zeros == 0)
                continue;
            const std::uint32_t mask = (std::uint32_t{1} << zeros) - 1;
            std::size_t first = from, last = to;
            while (first > 0 && (value(first - 1) & mask) == 0)
                --first;
            while (last < count && (value(last) & mask) == 0)
                ++last;
            if ((last - first) / 7 >= count / 8)
                e = {zeros, first, last};
        }
        // A way to code the part: its stretch, the bytes of the part before
        // it, and the size of its code.
        struct Way {
            Stretch t;
            std::uint64_t skip = 0;
            std::size_t size = 0;
        };
        std::vector<Way> ways;
        // The sizes of the ways from `from` on; with `at_once`, each on a
        // thread of its own.
        const auto try_from = [&](std::size_t from) {
            const auto size_of_code = [data, middle](const Way& w) {
                return w.t.quick()     ? code_quick_picture(data + middle + w.skip, w.t).size()
                       : w.t.trained ? encode_trained(picture_samples(data + middle + w.skip, w.t), picture_layout(w.t), {}).size()
                       : w.t.picture ? code_picture(data + middle + w.skip, w.t).size()
                                     : trial(data + middle + w.skip, w.t);
            };
            if (at_once) {
                std::vector<std::future<std::size_t>> trials;
                for (std::size_t k = from; k < ways.size(); ++k)
                    trials.push_back(std::async(std::launch::async, size_of_code, ways[k]));
                for (std::size_t k = from; k < ways.size(); ++k)
                    ways[k].size = trials[k - from].get();
            } else {
                for (std::size_t k = from; k < ways.size(); ++k)
                    ways[k].size = size_of_code(ways[k]);
            }
        };
        // A code's size counted for the bytes of the whole part.
        const auto counted = [&](const Way& w) { return (static_cast<std::uint64_t>(w.size) * part + w.t.bytes() - 1) / w.t.bytes(); };
        const auto rival = [&] { return general(input.subspan(static_cast<std::size_t>(s.begin + middle), static_cast<std::size_t>(part))); };
        std::future<std::size_t> packed;
        if (at_once)
            packed = std::async(std::launch::async, rival);
        // First every number of channels from the start of the part, without
        // a row and with the row the stride gives.
        for (int is_float = 0; is_float < (floats ? 2 : 1); ++is_float)
            for (int channels = 1; channels <= kMaxChannels; ++channels) {
                Way w;
                w.t = s;
                w.t.is_float = is_float != 0;
                w.t.is_signed = s.is_signed || w.t.is_float;
                w.t.shift = extent[is_float].shift;
                w.t.channels = channels;
                w.t.frames = part / (width * static_cast<std::uint64_t>(channels));
                ways.push_back(w);
                w.t.row = row_of(data, count, w.t, stride);
                if (w.t.row != 0 && w.t.row <= w.t.frames)
                    ways.push_back(w);
            }
        try_from(0);
        const std::size_t first_ways = ways.size();
        // Where the smallest of these codes is twice a rough size of the
        // part as bytes or more, no other way will beat the general coder:
        // the run is given up without trying them.
        const std::uint64_t rough = rough_size(data + middle, static_cast<std::size_t>(part));
        {
            std::uint64_t smallest = ~std::uint64_t{0};
            for (const Way& w : ways)
                smallest = std::min(smallest, counted(w));
            if (smallest >= 2 * rough) {
                if (at_once)
                    packed.wait();
                return;
            }
        }
        // Then, for the two smallest codes of two channels or more (the
        // smaller of each number of channels, of whole numbers or floats),
        // the frames that start at the second sample of the part and at each
        // one after: the samples of a frame belong together, and the part
        // need not start with a frame.
        {
            std::vector<std::size_t> picked;
            for (std::size_t k = 0; k < first_ways; ++k)
                if (ways[k].t.channels > 1)
                    picked.push_back(k);
            std::sort(picked.begin(), picked.end(), [&](std::size_t x, std::size_t y) { return ways[x].size != ways[y].size ? ways[x].size < ways[y].size : x < y; });
            std::vector<std::size_t> kept;
            for (const std::size_t k : picked) {
                const bool same = std::any_of(kept.begin(), kept.end(), [&](std::size_t q) {
                    return ways[q].t.channels == ways[k].t.channels && ways[q].t.is_float == ways[k].t.is_float;
                });
                if (!same && kept.size() < 2)
                    kept.push_back(k);
            }
            for (const std::size_t k : kept)
                for (int turn = 1; turn < ways[k].t.channels; ++turn) {
                    Way w = ways[k];
                    w.skip = static_cast<std::uint64_t>(turn) * width;
                    w.t.frames = (part - w.skip) / (width * static_cast<std::uint64_t>(w.t.channels));
                    ways.push_back(w);
                }
            try_from(first_ways);
        }
        // Samples of one or two bytes in rows may be a picture, which the
        // picture coder takes: it is tried on the whole rows of the part,
        // for the two ways with a row whose sample codes are the smallest,
        // and from each sample of the first frame on, as the coder takes
        // the second sample of a pixel of three or four for the green one.
        if (s.width <= 2) {
            const std::size_t sample_ways = ways.size();
            std::vector<std::size_t> rows;
            for (std::size_t k = 0; k < first_ways; ++k)
                if (ways[k].t.row != 0)
                    rows.push_back(k);
            std::sort(rows.begin(), rows.end(), [&](std::size_t x, std::size_t y) { return ways[x].size != ways[y].size ? ways[x].size < ways[y].size : x < y; });
            rows.resize(std::min<std::size_t>(rows.size(), 2));
            for (const std::size_t k : rows)
                for (int turn = 0; turn < ways[k].t.channels; ++turn) {
                    Way w = ways[k];
                    w.t.picture = true;
                    w.t.own = quick;
                    w.t.shift = quick ? std::min(w.t.shift, 8 * s.width - 2) : 0;
                    w.skip = static_cast<std::uint64_t>(turn) * width;
                    w.t.frames = (part - w.skip) / (width * static_cast<std::uint64_t>(w.t.channels)) / w.t.row * w.t.row;
                    if (w.t.frames >= 2 * static_cast<std::uint64_t>(w.t.row))
                        ways.push_back(w);
                }
            try_from(sample_ways);
            // The smallest of these with trained filters too.
            const std::size_t picture_ways = ways.size();
            if (by_rows && picture_ways > sample_ways) {
                Way w = *std::min_element(ways.begin() + static_cast<std::ptrdiff_t>(sample_ways), ways.end(),
                                          [&](const Way& x, const Way& y) { return counted(x) < counted(y); });
                w.t.trained = true;
                w.t.own = false;
                w.t.shift = 0;
                Stretch all = w.t;
                all.frames = run.whole / (width * static_cast<std::uint64_t>(w.t.channels)) / w.t.row * w.t.row;
                if (trained_way(all, trained).possible) {
                    ways.push_back(w);
                    try_from(picture_ways);
                }
            }
        }
        // The smallest code. Samples that do not beat a rough size of the
        // part as bytes are not taken: the general coder need not be asked.
        const auto smaller = [&](const Way& x, const Way& y) { return counted(x) < counted(y); };
        // Of quick pictures and the rest, the quickest unless it is larger
        // by more than a ninth.
        const auto rank = [&](const Way& x, const Way& y) { return x.t.quick() != y.t.quick() ? x.t.quick() : smaller(x, y); };
        const Way* const trial = by_rows && ways.back().t.trained ? &ways.back() : nullptr;  // the one with trained filters
        const Way& least = *std::min_element(ways.begin(), ways.end(), smaller);
        const Way& quickest = *std::min_element(ways.begin(), ways.end(), rank);
        const Way* chosen = quickest.t.quick() && counted(quickest) * 9 <= counted(least) * 10 ? &quickest : &least;
        const auto beats = [&](const Way& w, std::uint64_t size) {
            const std::uint64_t parts = w.t.trained ? 64 : 16;  // smaller by one of these, or not taken
            return counted(w) * parts <= size * (parts - 1);
        };
        const std::size_t waited = at_once ? packed.get() : 0;
        if (!beats(*chosen, rough))
            chosen = trial;
        if (chosen == nullptr || !beats(*chosen, rough))
            return;
        const std::uint64_t rival_size = at_once ? waited : rival();
        if (!beats(*chosen, rival_size))
            chosen = trial;
        if (chosen == nullptr || !beats(*chosen, rival_size))
            return;
        const Way& best = *chosen;
        const std::uint64_t smallest = counted(best);
        // Whole frames, in step with those of the way, as far as the
        // samples reach (those with their low bits 0, where the way leaves
        // bits out); a picture is whole rows. The bytes before and after
        // stay in the rest.
        const Extent& reach = extent[best.t.shift != 0 ? (best.t.is_float ? 1 : 0) : 0];
        const std::uint64_t unit = width * static_cast<std::uint64_t>(best.t.channels);
        const std::uint64_t from = best.t.shift != 0 ? reach.first * width : 0, to = best.t.shift != 0 ? reach.last * width : run.whole;
        const std::uint64_t start = middle + best.skip - (middle + best.skip - from) / unit * unit;
        const std::uint64_t frames = (to - start) / unit;
        const std::uint64_t begin = s.begin + start;
        s = best.t;
        s.begin = begin;
        s.trained = best.t.trained && quick;  // elsewhere decided for the whole array
        s.own = s.own || s.trained;
        s.frames = s.picture ? frames / s.row * s.row : frames;
        s.saved = (rival_size - smallest) * s.bytes() / part;
        s.general = rival_size * s.bytes() / part;
    };
    // One or two runs are judged one after the other, each with its trials
    // at once; more of them at once, up to eight, each with its trials one
    // after the other. The result is the same either way. Of the runs of
    // each width the four longest are judged first, and the others only if
    // one of those is taken: an input with many arrays that the general
    // coder packs better is not asked about every one of them.
    const auto judge_all = [&](const std::vector<std::size_t>& which) {
        if (which.size() <= 2) {
            for (const std::size_t k : which)
                judge(runs[k], true);
            return;
        }
        std::atomic<std::size_t> waiting{0};  // the first of them nobody has taken yet
        const std::size_t workers = std::min<std::size_t>({which.size(), 8, std::max<std::size_t>(std::thread::hardware_concurrency(), 1)});
        std::vector<std::future<void>> busy;
        for (std::size_t w = 0; w < workers; ++w)
            busy.push_back(std::async(std::launch::async, [&] {
                for (std::size_t k = waiting++; k < which.size(); k = waiting++)
                    judge(runs[which[k]], false);
            }));
        for (std::future<void>& f : busy)
            f.get();
    };
    constexpr std::size_t kFirstJudged = 4;
    std::vector<std::size_t> order(runs.size());
    for (std::size_t k = 0; k < order.size(); ++k)
        order[k] = k;
    std::sort(order.begin(), order.end(), [&](std::size_t x, std::size_t y) {
        if (runs[x].s.width != runs[y].s.width)
            return runs[x].s.width < runs[y].s.width;
        return runs[x].whole != runs[y].whole ? runs[x].whole > runs[y].whole : x < y;
    });
    std::vector<std::size_t> first, others;
    std::array<std::size_t, kMaxWidth + 1> of_width{};
    for (const std::size_t k : order)
        (of_width[static_cast<std::size_t>(runs[k].s.width)]++ < kFirstJudged ? first : others).push_back(k);
    judge_all(first);
    std::array<bool, kMaxWidth + 1> pays{};
    for (const std::size_t k : first)
        if (runs[k].s.frames != 0)
            pays[static_cast<std::size_t>(runs[k].s.width)] = true;
    std::vector<std::size_t> rest;
    for (const std::size_t k : others)
        if (pays[static_cast<std::size_t>(runs[k].s.width)])
            rest.push_back(k);
    judge_all(rest);
    for (const Run& run : runs)
        if (run.s.frames != 0)
            found.push_back(run.s);
    if (by_rows)
        grow_pictures(input, skip, found);
    return found;
}

// Whether what a stretch holds comes again in the input, far away: a general
// coder would name such bytes by where they stood before, at next to no
// cost, which the trial of a part does not show. The windows of 48 bytes
// whose hash ends a set way, about one in 1024, are looked up as the input
// is walked; true when, for some stretch, four or more of its windows and
// at least one in 32 stand again 64 KiB or more away, or stood there before.
inline bool come_again(std::span<const std::uint8_t> input, const std::vector<sample_detail::Stretch>& stretches)
{
    constexpr std::size_t kWindow = 48, kFar = std::size_t{1} << 16;
    constexpr std::uint32_t kTimes = 0x9E3779B1u;
    if (input.size() <= kWindow || stretches.empty())
        return false;
    std::uint32_t leaving = 1;  // what the byte that leaves a window was multiplied by
    for (std::size_t i = 1; i < kWindow; ++i)
        leaving *= kTimes;
    std::size_t slots = 1024;
    while (slots < input.size() / 256)
        slots *= 2;
    struct Seen {
        std::uint32_t hash = 0;
        std::uint64_t place = 0;  // the latest window with that hash, plus one; 0: none
    };
    std::vector<Seen> seen(slots);
    std::vector<std::uint64_t> windows(stretches.size(), 0), again(stretches.size(), 0);
    // The stretch that holds a place, or the number of stretches.
    const auto stretch_of = [&](std::uint64_t place) {
        const auto after = std::upper_bound(stretches.begin(), stretches.end(), place, [](std::uint64_t p, const sample_detail::Stretch& s) { return p < s.begin; });
        if (after == stretches.begin() || place >= (after - 1)->begin + (after - 1)->bytes())
            return stretches.size();
        return static_cast<std::size_t>(after - 1 - stretches.begin());
    };
    std::uint32_t hash = 0, last = 1;
    for (std::size_t i = 0; i < kWindow; ++i)
        hash = hash * kTimes + input[i];
    for (std::size_t p = 0;; ++p) {
        if (hash >> 22 == 0 && hash != last) {
            last = hash;  // one window of a run of equal ones
            const std::size_t here = stretch_of(p);
            if (here < stretches.size())
                ++windows[here];
            std::size_t slot = (hash ^ hash >> 15) * 0x85EBCA6Bu & (slots - 1);
            while (seen[slot].place != 0 && seen[slot].hash != hash)
                slot = (slot + 1) & (slots - 1);
            if (seen[slot].place != 0) {
                const auto before = static_cast<std::size_t>(seen[slot].place - 1);
                if (p - before >= kFar && std::equal(input.begin() + static_cast<std::ptrdiff_t>(p), input.begin() + static_cast<std::ptrdiff_t>(p + kWindow),
                                                     input.begin() + static_cast<std::ptrdiff_t>(before))) {
                    if (here < stretches.size())
                        ++again[here];
                    if (const std::size_t there = stretch_of(before); there < stretches.size() && there != here)
                        ++again[there];
                }
            }
            seen[slot] = {hash, p + 1};
        }
        if (p + kWindow >= input.size())
            break;
        hash = (hash - input[p] * leaving) * kTimes + input[p + kWindow];
    }
    for (std::size_t k = 0; k < stretches.size(); ++k)
        if (again[k] >= 4 && again[k] * 32 >= windows[k])
            return true;
    return false;
}

// An input whose arrays of samples are taken out and coded.
struct SampleTransform {
    std::vector<sample_detail::Stretch> stretches;  // empty: nothing is taken, and the rest is empty too
    std::vector<std::uint8_t> rest;                 // the input without its stretches
    std::vector<std::uint8_t> code;                // one code of the stretches that are no pictures and have none of their own, in order
    std::vector<std::vector<std::uint8_t>> codes;  // per stretch its own code: of the picture coder, or of its samples; empty for the others
    std::vector<std::uint64_t> member_starts;         // the starts of the joined files, in the rest
    // The stretches are expected to save less than a twentieth of the input,
    // or what one of them holds comes again far away in the input: packing
    // the input as it is may come out smaller, and the encoder does both.
    bool doubtful = false;
    // With a limited time: what the stretches take of it, and whether some
    // were left out because they did not fit.
    std::int64_t time = 0;
    bool left_out = false;
};

namespace sample_detail {

// The pieces a stretch is cut into: how many, of how many frames each (the
// last may hold fewer, or up to half as many more). With `quick` an array is
// cut in kCores pieces or more if it can be, so that it unpacks on as many
// cores; a quick picture's pieces hold 32 rows or more, as its first row,
// which has none above, packs worse.
struct Cut {
    std::uint64_t count = 1, each = 0;
};
inline Cut cut_of(const Stretch& s, bool quick)
{
    constexpr std::uint64_t kPiece = std::uint64_t{1} << 20, kLeastPiece = std::uint64_t{1} << 17, kLeastPicture = std::uint64_t{1} << 18;
    const std::uint64_t unit = static_cast<std::uint64_t>(s.width) * static_cast<std::uint64_t>(s.channels), line = s.row ? s.row : 1;
    std::uint64_t piece = kPiece;
    if (s.quick())
        piece = std::max(std::clamp(s.bytes() / static_cast<std::uint64_t>(unpack_time::kCores), kLeastPicture, kPiece), 32 * line * unit);
    else if (quick)
        piece = std::clamp(s.bytes() / static_cast<std::uint64_t>(unpack_time::kCores), kLeastPiece, kPiece);
    Cut cut;
    cut.count = std::max<std::uint64_t>((s.bytes() + piece / 2) / piece, 1);
    cut.each = ((s.frames + cut.count - 1) / cut.count + line - 1) / line * line;
    return cut;
}

// Keeps of `stretches` those that unpack in the time `spare`, the ones that
// save the most for their time first, and returns the time they take. The
// time the general coder would need for them counts as gained.
inline std::int64_t keep_in_time(std::vector<Stretch>& stretches, std::int64_t spare, const TrainedPictures& trained)
{
    struct Work {
        std::size_t index = 0;
        std::int64_t all = 0, largest = 0, gained = 0;
    };
    std::vector<Work> works;
    for (std::size_t k = 0; k < stretches.size(); ++k) {
        const Stretch& s = stretches[k];
        const auto sample = s.trained   ? unpack_time::kTrainedSample
                            : s.quick() ? unpack_time::kQuickSample : s.is_float ? unpack_time::kFloatSample : unpack_time::kLaneSample;
        Work w;
        w.index = k;
        w.all = static_cast<std::int64_t>(s.frames) * s.channels * sample;
        w.largest = static_cast<std::int64_t>(std::min(s.trained ? std::uint64_t{trained_way(s, trained).bands.rows} * s.row : cut_of(s, true).each, s.frames)) * s.channels * sample;
        w.gained = unpack_time::byte_codes(s.general, s.bytes());
        works.push_back(w);
    }
    std::stable_sort(works.begin(), works.end(), [&](const Work& x, const Work& y) {
        // Bytes saved for the time, compared without dividing.
        return stretches[x.index].saved / 16 * static_cast<std::uint64_t>(y.all / 1024 + 1) > stretches[y.index].saved / 16 * static_cast<std::uint64_t>(x.all / 1024 + 1);
    });
    std::vector<char> kept(stretches.size(), 0);
    std::int64_t all = 0, largest = 0, gained = 0;
    for (const Work& w : works) {
        const std::int64_t needed = unpack_time::spread(all + w.all, std::max(largest, w.largest)) - gained - w.gained;
        if (needed > spare)
            continue;
        kept[w.index] = 1;
        all += w.all;
        largest = std::max(largest, w.largest);
        gained += w.gained;
    }
    std::vector<Stretch> left;
    for (std::size_t k = 0; k < stretches.size(); ++k)
        if (kept[k])
            left.push_back(stretches[k]);
    stretches = std::move(left);
    return unpack_time::spread(all, largest) - gained;
}

}  // namespace sample_detail

namespace sample_detail {

// Codes again, with trained filters, those of the arrays that are pictures
// and whose pieces, pieces[k] to pieces[k + 1], lie one after another in
// `out`; one whose code is smaller that way becomes one stretch. With
// `spare` only where the longer time fits.
inline void train_pictures(std::span<const std::uint8_t> input, const std::vector<Stretch>& arrays, const std::vector<std::size_t>& pieces,
                           const TrainedPictures& how, const TimeLeft* spare, SampleTransform& out)
{
    std::vector<Stretch> stretches;
    std::vector<std::vector<std::uint8_t>> codes;
    std::int64_t left = spare != nullptr ? (*spare)() - out.time : 0;
    for (std::size_t k = 0; k < arrays.size(); ++k) {
        Stretch s = arrays[k];
        const bool counted = s.trained;  // its time is
        s.own = false;
        s.shift = 0;
        TrainedWay way = trained_way(s, how);
        std::vector<std::uint8_t> best;
        std::int64_t time = 0;
        if (way.possible) {
            if (spare != nullptr && !counted) {
                const auto samples = static_cast<std::int64_t>(s.frames) * s.channels, band = static_cast<std::int64_t>(way.bands.rows) * s.row * s.channels;
                time = unpack_time::spread(samples * unpack_time::kTrainedSample, band * unpack_time::kTrainedSample);
            }
            if (time <= left || spare == nullptr || counted) {
                const std::vector<std::uint16_t> picture = picture_samples(input.data() + s.begin, s);
                const ImageLayout layout = picture_layout(s);
                best = encode_trained(picture, layout, way.how);
                if (how.widest) {
                    way.how.filters = 24;
                    way.how.taps = 112;
                    way.how.samples = std::uint64_t{1} << 23;
                    std::vector<std::uint8_t> wide = encode_trained(picture, layout, way.how);
                    if (wide.size() < best.size())
                        best = std::move(wide);
                }
            }
        }
        std::size_t size = 0;
        for (std::size_t j = pieces[k]; j < pieces[k + 1]; ++j)
            size += out.codes[j].size() + 6;  // and its entry in the table
        if (!best.empty() && best.size() < size) {
            s.trained = true;
            stretches.push_back(s);
            codes.push_back(std::move(best));
            left -= time;
            out.time += time;
            continue;
        }
        for (std::size_t j = pieces[k]; j < pieces[k + 1]; ++j) {
            stretches.push_back(out.stretches[j]);
            codes.push_back(std::move(out.codes[j]));
        }
    }
    out.stretches = std::move(stretches);
    out.codes = std::move(codes);
}

}  // namespace sample_detail

// Takes the arrays of samples out of `input`; `skip` and `general` as for
// find_sample_stretches, `member_starts` as in CompressOptions. With `spare`,
// which is asked when there are any, those only that unpack in so much time
// (unpack_time.hpp), pictures by the quick picture coder, or with trained
// filters where `trained` says so and the time that is left allows it.
inline SampleTransform transform_samples(std::span<const std::uint8_t> input, const std::vector<std::uint64_t>& member_starts,
                                         const std::vector<SampleRange>& skip, const GeneralSize& general, const TimeLeft* spare = nullptr,
                                         const TrainedPictures& trained = {})
{
    using namespace sample_detail;
    SampleTransform out;
    out.stretches = find_sample_stretches(input, skip, general, spare != nullptr, trained);
    const std::size_t found = out.stretches.size();
    const std::int64_t time = spare != nullptr && found != 0 ? keep_in_time(out.stretches, (*spare)(), trained) : 0;
    out.left_out = out.stretches.size() < found;
    if (out.stretches.empty())
        return out;
    // Stretches expected to save less than a fiftieth of the input are not
    // worth taking; nor those that save less than a twentieth where what
    // they hold comes again far away.
    std::uint64_t saved = 0;
    for (const Stretch& s : out.stretches)
        saved += s.saved;
    const bool again = come_again(input, out.stretches);
    if (saved < input.size() / 50 || (again && saved < input.size() / 20)) {
        out.stretches.clear();
        return out;
    }
    out.doubtful = again || saved < input.size() / 20;
    out.time = time;
    // Each array is cut into pieces of about kPiece bytes, of whole frames
    // and, where it has rows, whole rows, every piece a stretch with a code
    // of its own: the pieces are coded here, and decoded later, on all
    // threads at once. A piece after the first starts from what the first
    // had learned at its end, which costs far less than starting afresh. A
    // picture's pieces are pictures of their own.
    std::vector<Stretch> pieces;
    std::vector<std::size_t> first_piece{0};
    for (const Stretch& s : out.stretches) {
        const std::uint64_t unit = static_cast<std::uint64_t>(s.width) * static_cast<std::uint64_t>(s.channels), line = s.row ? s.row : 1;
        const std::uint64_t each = cut_of(s, spare != nullptr).each;
        for (std::uint64_t at = 0; at < s.frames;) {
            // What would be left for a last piece of less than half the others goes with this one.
            const std::uint64_t left = s.frames - at;
            const std::uint64_t frames = left < each + std::max(each / 2, line) ? left : each;
            Stretch piece = s;
            piece.begin = s.begin + at * unit;
            piece.frames = frames;
            piece.own = !s.picture || s.quick();
            piece.follows = !s.picture && at != 0;
            piece.trained = false;
            pieces.push_back(piece);
            at += frames;
        }
        first_piece.push_back(pieces.size());
    }
    const std::vector<Stretch> arrays = std::move(out.stretches);
    out.stretches = std::move(pieces);
    const std::size_t n = out.stretches.size();
    std::size_t at = 0;
    for (const Stretch& s : out.stretches) {
        const auto begin = static_cast<std::size_t>(s.begin);
        out.rest.insert(out.rest.end(), input.begin() + static_cast<std::ptrdiff_t>(at), input.begin() + static_cast<std::ptrdiff_t>(begin));
        at = begin + static_cast<std::size_t>(s.bytes());
    }
    out.rest.insert(out.rest.end(), input.begin() + static_cast<std::ptrdiff_t>(at), input.end());
    // First the pictures and the first piece of every array, then the pieces
    // that follow them.
    out.codes.resize(n);
    std::vector<std::unique_ptr<Model>> models(n);
    std::vector<std::vector<Lane>> learned(n);
    std::vector<std::size_t> first, others, leader(n, 0);
    for (std::size_t k = 0, last = 0; k < n; ++k) {
        if (!out.stretches[k].follows) {
            last = k;
            first.push_back(k);
        } else {
            leader[k] = last;
            others.push_back(k);
        }
    }
    sensor_detail::for_each_band(first.size(), [&](std::size_t i) {
        const std::size_t k = first[i];
        const Stretch& s = out.stretches[k];
        if (s.picture) {
            out.codes[k] = s.quick() ? code_quick_picture(input.data() + s.begin, s) : code_picture(input.data() + s.begin, s);
            return;
        }
        RangeEncoder coder;
        models[k] = std::make_unique<Model>();
        code_stretch(coder, *models[k], input.data() + s.begin, nullptr, s, nullptr, &learned[k]);
        out.codes[k] = coder.finish();
    });
    sensor_detail::for_each_band(others.size(), [&](std::size_t i) {
        const std::size_t k = others[i];
        const Stretch& s = out.stretches[k];
        RangeEncoder coder;
        const auto model = std::make_unique<Model>(*models[leader[k]]);
        code_stretch(coder, *model, input.data() + s.begin, nullptr, s, &learned[leader[k]]);
        out.codes[k] = coder.finish();
    });
    if (trained.tried)
        train_pictures(input, arrays, first_piece, trained, spare, out);
    // Where each joined file starts in the rest: its start less the bytes
    // taken before it. One that starts inside a stretch starts where the
    // stretch stood.
    std::uint64_t taken = 0;
    std::size_t next = 0;
    for (const std::uint64_t start : member_starts) {
        for (; next < out.stretches.size() && out.stretches[next].begin + out.stretches[next].bytes() <= start; ++next)
            taken += out.stretches[next].bytes();
        const bool inside = next < out.stretches.size() && out.stretches[next].begin < start;
        out.member_starts.push_back((inside ? out.stretches[next].begin : start) - taken);
    }
    return out;
}

// Appends the table of the stretches of `t` to `out`.
inline void write_sample_table(std::vector<std::uint8_t>& out, const SampleTransform& t)
{
    write_varint(out, t.rest.size());
    write_varint(out, t.stretches.size());
    std::uint64_t end = 0;
    for (std::size_t k = 0; k < t.stretches.size(); ++k) {
        const sample_detail::Stretch& s = t.stretches[k];
        write_varint(out, s.begin - end);
        write_varint(out, s.frames);
        out.push_back(static_cast<std::uint8_t>((s.width - 1) | (s.big ? 4 : 0) | (s.is_signed ? 8 : 0) | (s.channels - 1) << 4 | (s.picture ? 64 : 0) |
                                                (s.is_float ? 128 : 0)));
        out.push_back(static_cast<std::uint8_t>(s.shift | (s.follows || s.trained ? 64 : 0) | (s.own ? 128 : 0)));
        write_varint(out, s.row);
        if (s.picture || s.own)
            write_varint(out, t.codes[k].size());
        end = s.begin + s.bytes();
    }
    write_varint(out, t.code.size());
    out.insert(out.end(), t.code.begin(), t.code.end());
    for (const std::vector<std::uint8_t>& code : t.codes)
        out.insert(out.end(), code.begin(), code.end());
}

// The table of the stretches of an input, as read.
struct SampleTable {
    std::uint64_t rest_size = 0;
    std::vector<sample_detail::Stretch> stretches;
    std::span<const std::uint8_t> code;                // of the stretches that are no pictures and have no code of their own
    std::vector<std::span<const std::uint8_t>> codes;  // per stretch its own code; empty for the others
    std::vector<std::size_t> leader;                   // per stretch that follows another, which one
};

// Reads the table at `at` of an input of `output_size` bytes and moves `at`
// past it; false when it is not a valid one. The stretches lie in order
// inside the input without touching bytes twice, and with the rest they
// make up the input exactly; a row is 0 or kMinRow..kMaxRow frames and no
// longer than its stretch.
inline bool read_sample_table(std::span<const std::uint8_t> packed, std::size_t& at, std::size_t output_size, SampleTable& t)
{
    using namespace sample_detail;
    std::uint64_t count = 0, code_size = 0;
    // A stretch takes five bytes of the table or more.
    if (!read_varint(packed, at, t.rest_size) || t.rest_size > output_size || !read_varint(packed, at, count) || count == 0 ||
        count > (packed.size() - at) / 5)
        return false;
    std::uint64_t end = 0, taken = 0;
    t.stretches.clear();
    t.stretches.reserve(static_cast<std::size_t>(count));
    std::vector<std::uint64_t> sizes;
    t.leader.clear();
    std::size_t leads = 0;  // the latest stretch with a code of its own that follows no other, plus one
    for (std::uint64_t k = 0; k < count; ++k) {
        Stretch s;
        std::uint64_t gap = 0, row = 0, size = 0;
        if (!read_varint(packed, at, gap) || gap > output_size - end || !read_varint(packed, at, s.frames) || at >= packed.size())
            return false;
        const std::uint8_t flags = packed[at++];
        s.begin = end + gap;
        s.width = (flags & 3) + 1;
        s.big = (flags & 4) != 0;
        s.is_signed = (flags & 8) != 0;
        s.channels = (flags >> 4 & 3) + 1;
        const std::uint64_t unit = static_cast<std::uint64_t>(s.width) * static_cast<std::uint64_t>(s.channels);
        s.picture = (flags & 64) != 0;
        s.is_float = (flags & 128) != 0;
        // Floats are signed samples of four bytes. A value keeps a bit or
        // more.
        if ((s.big && s.width == 1) || (s.is_float && (s.width != 4 || !s.is_signed)) || s.frames == 0 || s.frames > (output_size - s.begin) / unit ||
            at >= packed.size() || (packed[at] & 63) >= value_bits(s.width, s.is_float))
            return false;
        s.shift = packed[at] & 63;
        s.follows = (packed[at] & 64) != 0;
        s.own = (packed[at++] & 128) != 0;
        if (!read_varint(packed, at, row) || (row != 0 && (row < kMinRow || row > kMaxRow || row > s.frames)))
            return false;
        s.row = static_cast<std::uint32_t>(row);
        // A stretch follows one of the same kind, the latest that has a
        // code of its own and follows no other; a picture does neither. A
        // picture marked as having its own code is the quick coder's, one
        // marked as following is one with trained filters.
        s.trained = s.picture && s.follows;
        if (s.trained)
            s.follows = false;
        if ((s.follows && !s.own) || (s.trained && (s.own || !row || s.bytes() > UINT32_MAX || !trained_detail::takes(picture_layout(s)))))
            return false;
        if (s.follows) {
            if (leads == 0)
                return false;
            const Stretch& led = t.stretches[leads - 1];
            if (led.width != s.width || led.big != s.big || led.is_signed != s.is_signed || led.is_float != s.is_float || led.shift != s.shift ||
                led.channels != s.channels || led.row != s.row)
                return false;
        }
        t.leader.push_back(s.follows ? leads - 1 : 0);
        if (s.own && !s.follows && !s.picture)
            leads = t.stretches.size() + 1;
        // A picture is whole rows of samples of one or two bytes, with all
        // their bits; the quick coder takes samples of two bits or more.
        if (s.picture && (s.width > 2 || (s.shift != 0 && !s.own) || s.shift > 8 * s.width - 2 || row == 0 || s.frames % row != 0))
            return false;
        if ((s.picture || s.own) && !read_varint(packed, at, size))
            return false;
        end = s.begin + s.bytes();
        taken += s.bytes();
        t.stretches.push_back(s);
        sizes.push_back(size);
    }
    if (output_size - taken != t.rest_size || !read_varint(packed, at, code_size) || code_size > packed.size() - at)
        return false;
    t.code = packed.subspan(at, static_cast<std::size_t>(code_size));
    at += static_cast<std::size_t>(code_size);
    t.codes.clear();
    for (const std::uint64_t size : sizes) {
        if (size > packed.size() - at)
            return false;
        t.codes.push_back(packed.subspan(at, static_cast<std::size_t>(size)));
        at += static_cast<std::size_t>(size);
    }
    return true;
}

// Writes into `output` the input whose rest and table of stretches are
// given; false when they do not fit it.
inline bool restore_samples(const SampleTable& t, std::span<const std::uint8_t> rest, std::span<std::uint8_t> output)
{
    using namespace sample_detail;
    if (rest.size() != t.rest_size)
        return false;
    const std::size_t n = t.stretches.size();
    if (t.codes.size() != n || t.leader.size() != n)
        return false;
    // The bytes of the rest go between the stretches.
    std::size_t at = 0, from = 0;
    for (const Stretch& s : t.stretches) {
        const auto begin = static_cast<std::size_t>(s.begin), bytes = static_cast<std::size_t>(s.bytes());
        if (begin < at || begin - at > rest.size() - from || bytes > output.size() - begin)
            return false;
        std::copy_n(rest.begin() + static_cast<std::ptrdiff_t>(from), begin - at, output.begin() + static_cast<std::ptrdiff_t>(at));
        from += begin - at;
        at = begin + bytes;
    }
    if (rest.size() - from != output.size() - at)
        return false;
    std::copy(rest.begin() + static_cast<std::ptrdiff_t>(from), rest.end(), output.begin() + static_cast<std::ptrdiff_t>(at));
    // The stretches without a code of their own, in order, through one code
    // and one model; that code is empty where there are none.
    {
        bool any = false;
        RangeDecoder coder(t.code);
        const auto model = std::make_unique<Model>();
        for (const Stretch& s : t.stretches)
            if (!s.picture && !s.own) {
                any = true;
                if (!code_stretch(coder, *model, nullptr, output.data() + s.begin, s))
                    return false;
            }
        if (any ? coder.overrun() != 0 : !t.code.empty())
            return false;
    }
    // The others on all threads: first the pictures, those with trained
    // filters band by band, and the stretches that follow no other, then
    // those that follow them.
    struct Work {
        std::size_t stretch = 0, band = 0;
    };
    std::vector<Work> first;
    std::vector<std::size_t> others;
    std::vector<TrainedCode> trained(n);
    for (std::size_t k = 0; k < n; ++k)
        if (t.stretches[k].trained) {
            if (!trained[k].read(t.codes[k], picture_layout(t.stretches[k])))
                return false;
            for (std::size_t b = 0; b < trained[k].bands(); ++b)
                first.push_back({k, b});
        } else if (t.stretches[k].follows) {
            others.push_back(k);
        } else if (t.stretches[k].picture || t.stretches[k].own) {
            first.push_back({k, 0});
        }
    std::vector<std::unique_ptr<Model>> models(n);
    std::vector<std::vector<Lane>> learned(n);
    std::atomic<bool> good{true};
    sensor_detail::for_each_band(first.size(), [&](std::size_t i) {
        const std::size_t k = first[i].stretch;
        const Stretch& s = t.stretches[k];
        if (s.trained) {
            std::vector<std::uint16_t> samples;
            if (good && trained[k].decode(first[i].band, samples))
                write_picture(samples, s, output.data() + s.begin + trained[k].band_begin(first[i].band) * static_cast<std::size_t>(s.width));
            else
                good = false;
            return;
        }
        if (s.picture) {
            if (!(s.quick() ? restore_quick_picture(t.codes[k], s, output.data() + s.begin) : restore_picture(t.codes[k], s, output.data() + s.begin)))
                good = false;
            return;
        }
        RangeDecoder coder(t.codes[k]);
        models[k] = std::make_unique<Model>();
        if (!code_stretch(coder, *models[k], nullptr, output.data() + s.begin, s, nullptr, &learned[k]) || coder.overrun() != 0)
            good = false;
    });
    if (!good)
        return false;
    sensor_detail::for_each_band(others.size(), [&](std::size_t i) {
        const std::size_t k = others[i], led = t.leader[k];
        const Stretch& s = t.stretches[k];
        if (led >= n || !models[led] || learned[led].size() != static_cast<std::size_t>(s.channels)) {
            good = false;
            return;
        }
        RangeDecoder coder(t.codes[k]);
        const auto model = std::make_unique<Model>(*models[led]);
        if (!code_stretch(coder, *model, nullptr, output.data() + s.begin, s, &learned[led]) || coder.overrun() != 0)
            good = false;
    });
    return good;
}

}  // namespace flz::detail
