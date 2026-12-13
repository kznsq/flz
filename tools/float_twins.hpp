// Twins of 32-bit floating point data, for archives (archive.hpp).
//
// A neural network is often shipped twice: with 32-bit weights and with the
// same weights rounded to 16 bits. The two files share no bytes, so no match
// finder sees that one holds the other. Rewriting each run of 32-bit floats
// as its 16-bit roundings followed by what the rounding dropped makes the
// first half of the run a byte-for-byte repeat of the 16-bit copy; only the
// dropped bits (about 13 per weight) are left to code.
//
// A run of n words at `offset` becomes, in place: n 16-bit roundings (2 bytes
// each, little-endian), then n low bytes and n high bytes of the remainders.
// The remainder of a word is its bits minus the bits of its rounding taken
// back to 32 bits, plus kRemainderBias; it lies in 0..2 * kRemainderBias when
// the rounding is a normal 16-bit number. Any other word (zero, too small or
// too large for a normal 16-bit number, infinite or not a number) is an
// exception: its rounding stays in place, its remainder is 0, and its bits
// are kept in a list beside the data.
//
// Everything here works on integers, so the result is the same on every
// machine.
#pragma once

#include <algorithm>
#include <bit>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <span>
#include <stdexcept>
#include <vector>

namespace flz_archive {

inline constexpr std::uint32_t kRemainderBias = 4096;

// IEEE binary32 bits to the bits of the nearest binary16 value, ties to even.
// Values of magnitude 65520 and more become infinity; a NaN stays a NaN.
constexpr std::uint16_t half_of(std::uint32_t u)
{
    const std::uint32_t sign = (u >> 16) & 0x8000u;
    const std::uint32_t a = u & 0x7FFFFFFFu;
    if (a >= 0x7F800000u)
        return static_cast<std::uint16_t>(a == 0x7F800000u ? sign | 0x7C00u : sign | 0x7E00u | ((a >> 13) & 0x3FFu));
    if (a >= 0x477FF000u)  // 65520: halfway between 65504 and the next power of two
        return static_cast<std::uint16_t>(sign | 0x7C00u);
    if (a >= 0x38800000u) {  // 2^-14 and up: a normal 16-bit number (or the carry into one)
        const std::uint32_t mantissa = a & 0x7FFFFFu;
        std::uint32_t h = (((a >> 23) - 112u) << 10) | (mantissa >> 13);
        const std::uint32_t rest = mantissa & 0x1FFFu;
        if (rest > 0x1000u || (rest == 0x1000u && (h & 1u) != 0))
            ++h;
        return static_cast<std::uint16_t>(sign | h);
    }
    if (a < 0x33000000u)  // below 2^-25, half the smallest 16-bit number: zero
        return static_cast<std::uint16_t>(sign);
    // A 16-bit subnormal: the value in units of 2^-24, rounded.
    const std::uint32_t mantissa = (a & 0x7FFFFFu) | 0x800000u;
    const std::uint32_t shift = 126u - (a >> 23);  // 14..24
    std::uint32_t h = mantissa >> shift;
    const std::uint32_t rest = mantissa & ((1u << shift) - 1u), half = 1u << (shift - 1u);
    if (rest > half || (rest == half && (h & 1u) != 0))
        ++h;
    return static_cast<std::uint16_t>(sign | h);
}

// IEEE binary16 bits to the binary32 bits of the same value.
constexpr std::uint32_t single_of(std::uint16_t h)
{
    const std::uint32_t sign = static_cast<std::uint32_t>(h & 0x8000u) << 16;
    const std::uint32_t exponent = (h >> 10) & 0x1Fu;
    std::uint32_t mantissa = h & 0x3FFu;
    if (exponent == 31)
        return sign | 0x7F800000u | (mantissa << 13);
    if (exponent != 0)
        return sign | ((exponent + 112u) << 23) | (mantissa << 13);
    if (mantissa == 0)
        return sign;
    std::uint32_t e = 113;
    while ((mantissa & 0x400u) == 0) {
        mantissa <<= 1;
        --e;
    }
    return sign | (e << 23) | ((mantissa & 0x3FFu) << 13);
}

// The remainder of a word under its rounding, or a value above
// 2 * kRemainderBias when the word is an exception.
constexpr std::uint32_t remainder_of(std::uint32_t u, std::uint16_t h)
{
    const std::uint32_t exponent = (h >> 10) & 0x1Fu;
    if (exponent == 0 || exponent == 31)
        return ~0u;
    const std::int64_t d = static_cast<std::int64_t>(u) - static_cast<std::int64_t>(single_of(h));
    if (d < -static_cast<std::int64_t>(kRemainderBias) || d > static_cast<std::int64_t>(kRemainderBias))
        return ~0u;
    return static_cast<std::uint32_t>(d + kRemainderBias);
}

struct FloatRun {
    std::uint64_t offset = 0;  // in bytes, any alignment
    std::uint64_t words = 0;
};

struct FloatException {
    std::uint64_t word = 0;    // index among the words of all runs, in order
    std::uint32_t value = 0;   // the word's bits
};

inline std::uint32_t load32(const std::uint8_t* p)
{
    return static_cast<std::uint32_t>(p[0]) | static_cast<std::uint32_t>(p[1]) << 8 |
           static_cast<std::uint32_t>(p[2]) << 16 | static_cast<std::uint32_t>(p[3]) << 24;
}

// Runs of at least kMinRunWords 4-byte words, at any of the four alignments,
// in which at least kDenseWords of every kWindowWords words look like network
// weights: zero, or of magnitude 2^-30 up to 2^16. In order, never
// overlapping; where runs at two alignments overlap, the longer one is kept.
inline constexpr std::size_t kWindowWords = 64, kDenseWords = 60, kMinRunWords = 256;

inline bool weight_like(std::uint32_t u)
{
    const std::uint32_t exponent = (u >> 23) & 0xFFu;
    return (u & 0x7FFFFFFFu) == 0 || (exponent >= 97 && exponent <= 142);
}

inline std::vector<FloatRun> find_float_runs(std::span<const std::uint8_t> data)
{
    std::vector<FloatRun> found;
    for (std::size_t align = 0; align < 4 && align + 4 <= data.size(); ++align) {
        const std::size_t words = (data.size() - align) / 4;
        if (words < kMinRunWords)
            continue;
        std::vector<std::uint8_t> like(words);
        for (std::size_t i = 0; i < words; ++i)
            like[i] = weight_like(load32(data.data() + align + 4 * i)) ? 1 : 0;
        // Windows [i, i + kWindowWords) that are dense, merged into stretches.
        std::size_t count = 0;
        std::size_t start = 0;
        bool open = false;
        for (std::size_t i = 0; i < words; ++i) {
            count += like[i];
            if (i >= kWindowWords)
                count -= like[i - kWindowWords];
            const bool dense = i + 1 >= kWindowWords && count >= kDenseWords;
            const std::size_t window_start = i + 1 - std::min(i + 1, kWindowWords);
            if (dense && !open) {
                open = true;
                start = window_start;
            }
            if ((!dense || i + 1 == words) && open) {
                open = false;
                std::size_t s = start, e = dense ? words : i;  // [s, e): the dense windows cover up to the last word before i
                while (s < e && !like[s])
                    ++s;
                while (e > s && !like[e - 1])
                    --e;
                if (e - s >= kMinRunWords)
                    found.push_back({align + 4 * static_cast<std::uint64_t>(s), e - s});
            }
        }
    }
    std::sort(found.begin(), found.end(), [](const FloatRun& a, const FloatRun& b) {
        return a.words != b.words ? a.words > b.words : a.offset < b.offset;
    });
    std::vector<FloatRun> kept;
    for (const FloatRun& r : found) {
        const std::uint64_t end = r.offset + 4 * r.words;
        bool clear = true;
        for (const FloatRun& k : kept)
            if (r.offset < k.offset + 4 * k.words && k.offset < end) {
                clear = false;
                break;
            }
        if (clear)
            kept.push_back(r);
    }
    std::sort(kept.begin(), kept.end(), [](const FloatRun& a, const FloatRun& b) { return a.offset < b.offset; });
    return kept;
}

// Rewrites the runs in place; returns the exceptions, in order.
inline std::vector<FloatException> split_runs(std::span<std::uint8_t> data, const std::vector<FloatRun>& runs)
{
    std::vector<FloatException> exceptions;
    std::vector<std::uint8_t> out;
    std::uint64_t index = 0;
    for (const FloatRun& r : runs) {
        const std::size_t n = static_cast<std::size_t>(r.words);
        std::uint8_t* p = data.data() + r.offset;
        out.assign(4 * n, 0);
        for (std::size_t i = 0; i < n; ++i) {
            const std::uint32_t u = load32(p + 4 * i);
            const std::uint16_t h = half_of(u);
            std::uint32_t rest = remainder_of(u, h);
            if (rest > 2 * kRemainderBias) {
                exceptions.push_back({index + i, u});
                rest = 0;
            }
            out[2 * i] = static_cast<std::uint8_t>(h);
            out[2 * i + 1] = static_cast<std::uint8_t>(h >> 8);
            out[2 * n + i] = static_cast<std::uint8_t>(rest);
            out[3 * n + i] = static_cast<std::uint8_t>(rest >> 8);
        }
        std::memcpy(p, out.data(), out.size());
        index += n;
    }
    return exceptions;
}

// Undoes split_runs for one run of `words` words: reads its 4 * words bytes
// at `src` and writes the 32-bit words to `dst` (another buffer of that size).
// `first_word` is the index of its first word among the words of all runs, and
// `next` the first of `exceptions` not yet used, which this advances. Throws
// std::runtime_error when the bytes cannot have come from split_runs.
inline void join_run(const std::uint8_t* src, std::uint8_t* dst, std::uint64_t words, std::uint64_t first_word,
                     std::span<const FloatException> exceptions, std::size_t& next)
{
    const std::size_t n = static_cast<std::size_t>(words);
    for (std::size_t i = 0; i < n; ++i) {
        const auto h = static_cast<std::uint16_t>(src[2 * i] | src[2 * i + 1] << 8);
        const std::uint32_t rest = static_cast<std::uint32_t>(src[2 * n + i]) | static_cast<std::uint32_t>(src[3 * n + i]) << 8;
        std::uint32_t u;
        if (next < exceptions.size() && exceptions[next].word == first_word + i) {
            u = exceptions[next++].value;
            if (half_of(u) != h || rest != 0)
                throw std::runtime_error("float exception does not fit its run");
        } else {
            if (rest > 2 * kRemainderBias || ((h >> 10) & 0x1Fu) == 0 || ((h >> 10) & 0x1Fu) == 31)
                throw std::runtime_error("corrupt float run");
            u = single_of(h) + rest - kRemainderBias;
            if (half_of(u) != h)
                throw std::runtime_error("corrupt float run");
        }
        dst[4 * i] = static_cast<std::uint8_t>(u);
        dst[4 * i + 1] = static_cast<std::uint8_t>(u >> 8);
        dst[4 * i + 2] = static_cast<std::uint8_t>(u >> 16);
        dst[4 * i + 3] = static_cast<std::uint8_t>(u >> 24);
    }
}

// Undoes split_runs on a whole file in memory. Throws std::runtime_error when
// the data cannot have come from split_runs with these runs and exceptions.
inline void join_runs(std::span<std::uint8_t> data, const std::vector<FloatRun>& runs,
                      const std::vector<FloatException>& exceptions)
{
    std::vector<std::uint8_t> out;
    std::uint64_t index = 0;
    std::size_t next = 0;
    for (const FloatRun& r : runs) {
        if (r.offset > data.size() || r.words > (data.size() - r.offset) / 4)
            throw std::runtime_error("float run outside its file");
        out.resize(static_cast<std::size_t>(4 * r.words));
        join_run(data.data() + r.offset, out.data(), r.words, index, exceptions, next);
        std::memcpy(data.data() + r.offset, out.data(), out.size());
        index += r.words;
    }
    if (next != exceptions.size())
        throw std::runtime_error("float exception outside the runs");
}

// Content-defined anchors: a polynomial hash of every kAnchorBytes bytes,
// kept where its top kAnchorBits bits are all zero (one position in 4096 on
// average). The same bytes give the same anchors wherever they lie, so
// anchors shared between two files show that one repeats the other.
inline constexpr std::size_t kAnchorBytes = 32;
inline constexpr int kAnchorBits = 12;
inline constexpr std::uint64_t kAnchorFactor = 0x100000001B3ull;

class AnchorHash {
public:
    AnchorHash()
    {
        std::uint64_t p = 1;
        for (std::size_t i = 1; i < kAnchorBytes; ++i)
            p *= kAnchorFactor;
        top_ = p;
    }
    // Feeds one byte; calls `found(hash)` at each anchor.
    template <class F>
    void feed(std::uint8_t b, F&& found)
    {
        if (filled_ == kAnchorBytes)
            hash_ -= top_ * window_[at_];
        else
            ++filled_;
        hash_ = hash_ * kAnchorFactor + b + 1u;
        window_[at_] = static_cast<std::uint16_t>(b + 1u);
        at_ = (at_ + 1) % kAnchorBytes;
        if (filled_ == kAnchorBytes && (hash_ >> (64 - kAnchorBits)) == 0)
            found(hash_);
    }
    void reset()
    {
        hash_ = 0;
        filled_ = 0;
        at_ = 0;
    }

private:
    std::uint64_t top_ = 0, hash_ = 0;
    std::size_t filled_ = 0, at_ = 0;
    // Each byte plus 1, which takes 9 bits: without the 1, a run of zero bytes
    // would hash to 0, an anchor at every position.
    std::uint16_t window_[kAnchorBytes]{};
};

// The anchors of the 16-bit roundings of the runs, as split_runs would write
// them, computed without changing the data.
inline std::vector<std::uint64_t> rounding_anchors(std::span<const std::uint8_t> data, const std::vector<FloatRun>& runs)
{
    std::vector<std::uint64_t> anchors;
    AnchorHash hash;
    for (const FloatRun& r : runs) {
        hash.reset();
        const std::uint8_t* p = data.data() + r.offset;
        for (std::uint64_t i = 0; i < r.words; ++i) {
            const std::uint16_t h = half_of(load32(p + 4 * i));
            hash.feed(static_cast<std::uint8_t>(h), [&](std::uint64_t a) { anchors.push_back(a); });
            hash.feed(static_cast<std::uint8_t>(h >> 8), [&](std::uint64_t a) { anchors.push_back(a); });
        }
    }
    std::sort(anchors.begin(), anchors.end());
    anchors.erase(std::unique(anchors.begin(), anchors.end()), anchors.end());
    return anchors;
}

}  // namespace flz_archive
