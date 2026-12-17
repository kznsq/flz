// Sony's compressed ARW data (compression 32767, one byte per sample): each
// row of `width` bytes holds blocks of 16 bytes, each with 16 samples of 11
// bits of one colour: a block for the even columns of 32, then one for the
// odd columns.
//
// A block starts with a little-endian 32-bit word: the largest sample (11
// bits), the smallest (11 bits), the place of the largest (4 bits) and of the
// smallest (4 bits); 14 deltas of 7 bits follow from bit 30, one per other
// place in order. The shift is the smallest of 0 to 4 with 0x80 << shift above
// the largest less the smallest; each other sample is its delta shifted up by
// the shift plus the smallest, at most 0x7FF.
//
// The samples do not always say which block made them: two places may hold
// the largest or the smallest value, a delta rounded up may give a sample
// above the largest, a sample at 0x7FF may come from any of several deltas.
// Writing a block from its samples takes the first pair of places, the
// largest's from the largest value down (of equal values the last place
// first), the smallest's from the smallest value up (the first place first),
// with which every other sample is its delta exactly. A block that does not
// come out the same is written with the places it names (listed with them by
// its number among the region's blocks) or, when that does not come out the
// same either, kept as it is.
#pragma once

#include <algorithm>
#include <array>
#include <atomic>
#include <cstdint>
#include <span>
#include <utility>
#include <vector>

#include "sensor_coding.hpp"

namespace flz::detail {

namespace sony_detail {

inline constexpr std::size_t kBlockBytes = 16, kBlockSamples = 16;

// The samples of one block.
inline std::array<std::uint16_t, kBlockSamples> decode_block(const std::uint8_t* b)
{
    const std::uint32_t head = std::uint32_t{b[0]} | std::uint32_t{b[1]} << 8 | std::uint32_t{b[2]} << 16 | std::uint32_t{b[3]} << 24;
    const std::uint32_t high = head & 0x7FF, low = head >> 11 & 0x7FF, at_high = head >> 22 & 15, at_low = head >> 26 & 15;
    std::uint32_t shift = 0;
    while (shift < 4 && (0x80u << shift) <= high - low && high >= low)
        ++shift;
    std::array<std::uint16_t, kBlockSamples> s{};
    std::size_t bit = 30;
    for (std::uint32_t i = 0; i < kBlockSamples; ++i) {
        if (i == at_high) {
            s[i] = static_cast<std::uint16_t>(high);
        } else if (i == at_low) {
            s[i] = static_cast<std::uint16_t>(low);
        } else {
            const std::uint32_t pair = std::uint32_t{b[bit >> 3]} | (bit / 8 + 1 < kBlockBytes ? std::uint32_t{b[bit / 8 + 1]} << 8 : 0);
            const std::uint32_t delta = pair >> (bit & 7) & 0x7F;
            s[i] = static_cast<std::uint16_t>(std::min<std::uint32_t>((delta << shift) + low, 0x7FF));
            bit += 7;
        }
    }
    return s;
}

// The block written from its samples with the largest at place `at_high`
// and the smallest at `at_low`; false when the other samples are not exactly
// their deltas.
inline bool encode_block(const std::array<std::uint16_t, kBlockSamples>& s, std::uint32_t at_high, std::uint32_t at_low, std::uint8_t* b)
{
    if (at_high == at_low || at_high >= kBlockSamples || at_low >= kBlockSamples)
        return false;
    const std::uint32_t high = s[at_high], low = s[at_low];
    if (high > 0x7FF || low > high)
        return false;
    std::uint32_t shift = 0;
    while (shift < 4 && (0x80u << shift) <= high - low)
        ++shift;
    const std::uint32_t head = high | low << 11 | at_high << 22 | at_low << 26;
    std::array<std::uint8_t, kBlockBytes> out{};
    out[0] = static_cast<std::uint8_t>(head);
    out[1] = static_cast<std::uint8_t>(head >> 8);
    out[2] = static_cast<std::uint8_t>(head >> 16);
    out[3] = static_cast<std::uint8_t>(head >> 24);
    std::size_t bit = 30;
    for (std::uint32_t i = 0; i < kBlockSamples; ++i) {
        if (i == at_high || i == at_low)
            continue;
        if (s[i] < low)
            return false;
        const std::uint32_t delta = (s[i] - low) >> shift;
        if (delta > 0x7F || (delta << shift) + low != s[i])
            return false;
        for (std::uint32_t k = 0; k < 7; ++k, ++bit)
            if ((delta >> k & 1) != 0)
                out[bit >> 3] = static_cast<std::uint8_t>(out[bit >> 3] | 1u << (bit & 7));
    }
    std::copy(out.begin(), out.end(), b);
    return true;
}

// The block written from its samples alone (see the top of the file); false
// when no pair of places makes one.
inline bool encode_block(const std::array<std::uint16_t, kBlockSamples>& s, std::uint8_t* b)
{
    std::array<std::uint32_t, kBlockSamples> down{}, up{};
    for (std::uint32_t i = 0; i < kBlockSamples; ++i)
        down[i] = up[i] = i;
    std::stable_sort(down.begin(), down.end(), [&](std::uint32_t x, std::uint32_t y) { return s[x] > s[y] || (s[x] == s[y] && x > y); });
    std::stable_sort(up.begin(), up.end(), [&](std::uint32_t x, std::uint32_t y) { return s[x] < s[y]; });
    for (const std::uint32_t high : down)
        for (const std::uint32_t low : up)
            if (low != high && s[low] <= s[high] && encode_block(s, high, low, b))
                return true;
    return false;
}

// Where sample i of block k of a row lies: its column.
inline std::size_t column_of(std::size_t k, std::size_t i) { return k / 2 * 32 + (k & 1) + 2 * i; }

// Rows that are read or written on one thread: no block needs another.
inline constexpr std::uint64_t kBandRows = 64;

}  // namespace sony_detail

// The samples of Sony's compressed data `data` (width x height, width a
// multiple of 32) into `out`; the blocks written with the places they name,
// by number among the region's blocks, into `named` with the places as
// at_high << 4 | at_low; the blocks kept, by number into `kept` with their 16
// bytes appended to `kept_bytes`. False when the data is too short.
inline bool decode_sony(std::span<const std::uint8_t> data, std::uint64_t width, std::uint64_t height, std::vector<std::uint16_t>& out,
                        std::vector<std::pair<std::uint64_t, std::uint8_t>>& named, std::vector<std::uint64_t>& kept,
                        std::vector<std::uint8_t>& kept_bytes)
{
    using namespace sony_detail;
    if (width == 0 || width % 32 != 0 || data.size() / width < height)
        return false;
    out.assign(static_cast<std::size_t>(width * height), 0);
    named.clear();
    kept.clear();
    kept_bytes.clear();
    const std::size_t blocks = static_cast<std::size_t>(width / kBlockBytes);
    struct Lists {
        std::vector<std::pair<std::uint64_t, std::uint8_t>> named;
        std::vector<std::uint64_t> kept;
        std::vector<std::uint8_t> bytes;
    };
    std::vector<Lists> lists(static_cast<std::size_t>((height + kBandRows - 1) / kBandRows));
    sensor_detail::for_each_band(lists.size(), [&](std::size_t band) {
        for (std::uint64_t y = band * kBandRows; y < std::min((band + 1) * kBandRows, height); ++y)
            for (std::size_t k = 0; k < blocks; ++k) {
                const std::uint8_t* b = data.data() + y * width + k * kBlockBytes;
                const std::array<std::uint16_t, kBlockSamples> s = decode_block(b);
                for (std::size_t i = 0; i < kBlockSamples; ++i)
                    out[static_cast<std::size_t>(y * width) + column_of(k, i)] = s[i];
                std::array<std::uint8_t, kBlockBytes> again{};
                if (encode_block(s, again.data()) && std::equal(again.begin(), again.end(), b))
                    continue;
                const std::uint32_t at_high = std::uint32_t{b[2]} >> 6 | (std::uint32_t{b[3]} & 3) << 2, at_low = std::uint32_t{b[3]} >> 2 & 15;
                if (encode_block(s, at_high, at_low, again.data()) && std::equal(again.begin(), again.end(), b)) {
                    lists[band].named.emplace_back(y * blocks + k, static_cast<std::uint8_t>(at_high << 4 | at_low));
                    continue;
                }
                lists[band].kept.push_back(y * blocks + k);
                lists[band].bytes.insert(lists[band].bytes.end(), b, b + kBlockBytes);
            }
    });
    for (const Lists& l : lists) {
        named.insert(named.end(), l.named.begin(), l.named.end());
        kept.insert(kept.end(), l.kept.begin(), l.kept.end());
        kept_bytes.insert(kept_bytes.end(), l.bytes.begin(), l.bytes.end());
    }
    return true;
}

// Undoes decode_sony into `out` (width x height bytes); false when a block
// cannot be written from its samples, or the lists do not fit.
inline bool encode_sony(const std::vector<std::uint16_t>& samples, std::uint64_t width, std::uint64_t height,
                        const std::vector<std::pair<std::uint64_t, std::uint8_t>>& named, const std::vector<std::uint64_t>& kept,
                        std::span<const std::uint8_t> kept_bytes, std::span<std::uint8_t> out)
{
    using namespace sony_detail;
    if (width == 0 || width % 32 != 0 || out.size() / width < height || samples.size() != width * height ||
        kept_bytes.size() != kept.size() * kBlockBytes)
        return false;
    const std::size_t blocks = static_cast<std::size_t>(width / kBlockBytes);
    // Where the blocks from number n on begin in the lists, which are in order.
    const auto named_from = [&](std::uint64_t n) {
        return static_cast<std::size_t>(std::lower_bound(named.begin(), named.end(), n, [](const auto& e, std::uint64_t v) { return e.first < v; }) - named.begin());
    };
    const auto kept_from = [&](std::uint64_t n) { return static_cast<std::size_t>(std::lower_bound(kept.begin(), kept.end(), n) - kept.begin()); };
    if (named_from(height * blocks) != named.size() || kept_from(height * blocks) != kept.size())
        return false;
    std::atomic<bool> good{true};
    sensor_detail::for_each_band(static_cast<std::size_t>((height + kBandRows - 1) / kBandRows), [&](std::size_t band) {
        const std::uint64_t end = std::min((band + 1) * kBandRows, height);
        std::size_t next_named = named_from(band * kBandRows * blocks), next_kept = kept_from(band * kBandRows * blocks);
        for (std::uint64_t y = band * kBandRows; y < end; ++y)
            for (std::size_t k = 0; k < blocks; ++k) {
                const std::uint64_t n = y * blocks + k;
                std::uint8_t* b = out.data() + y * width + k * kBlockBytes;
                if (next_kept < kept.size() && kept[next_kept] == n) {
                    std::copy(kept_bytes.begin() + static_cast<std::ptrdiff_t>(next_kept * kBlockBytes),
                              kept_bytes.begin() + static_cast<std::ptrdiff_t>((next_kept + 1) * kBlockBytes), b);
                    ++next_kept;
                    continue;
                }
                std::array<std::uint16_t, kBlockSamples> s{};
                for (std::size_t i = 0; i < kBlockSamples; ++i)
                    s[i] = samples[static_cast<std::size_t>(y * width) + column_of(k, i)];
                if (next_named < named.size() && named[next_named].first == n) {
                    const std::uint8_t places = named[next_named++].second;
                    if (!encode_block(s, places >> 4, places & 15u, b))
                        good = false;
                    continue;
                }
                if (!encode_block(s, b))
                    good = false;
            }
        if (next_named != named_from(end * blocks) || next_kept != kept_from(end * blocks))
        good = false;
    });
    return good;
}

}  // namespace flz::detail
