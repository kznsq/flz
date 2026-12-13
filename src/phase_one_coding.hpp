// Phase One's compressed IIQ data, format 3 ("IIQ L"): each row is coded on
// its own, in 32-bit little-endian words whose bits are taken from the most
// significant on.
//
// In each group of 8 samples, each colour (even and odd place) first gets a
// length of the bits per difference: a 1 bit keeps the length of the group
// before; else, after k 0 bits and a 1 (k = 1 to 4; or five 0 bits for k =
// 5), a bit b picks 8, 7, 6, 9, 11, 10, 5, 12, 14 or 13, the (2(k - 1) + b)th.
// Each sample is then its colour's last value (0 at the start of the row)
// plus its bits less 2^(length - 1) less 1, or, with a length of 14, 16 bits
// that are the value itself; so are the samples past the last whole group.
//
// The samples do not always say which length the camera wrote. Writing them
// takes the smallest length L whose differences 1 - 2^(L-1) to 2^(L-1) - 1
// hold the group's four (14 when none does), and keeps the length when it is
// the one before; the groups that the camera wrote otherwise are listed with
// what it wrote.
#pragma once

#include <algorithm>
#include <array>
#include <cstdint>
#include <span>
#include <utility>
#include <vector>

namespace flz::detail {

namespace phase_one_detail {

inline constexpr std::array<int, 10> kLengths = {8, 7, 6, 9, 11, 10, 5, 12, 14, 13};
inline constexpr std::uint8_t kKeep = 10;  // a decision that keeps the length

// The decision the rule takes for a group's four samples of one colour,
// `previous` the length before and `last` the value before them.
inline std::uint8_t rule(const std::uint16_t* s, int last, int previous)
{
    int smallest = 14;
    for (const int length : {5, 6, 7, 8, 9, 10, 11, 12, 13}) {
        bool fits = true;
        int before = last;
        for (int k = 0; k < 4 && fits; ++k) {
            const int d = s[2 * k] - before;
            fits = d >= 1 - (1 << (length - 1)) && d <= (1 << (length - 1)) - 1;
            before = s[2 * k];
        }
        if (fits) {
            smallest = length;
            break;
        }
    }
    if (smallest == previous)
        return kKeep;
    for (std::uint8_t i = 0; i < 10; ++i)
        if (kLengths[i] == smallest)
            return i;
    return kKeep;
}

}  // namespace phase_one_detail

// Decodes one row of `width` samples from `data` into `out`; each group's
// decisions (two per group, 0 to 9 for a length, kKeep to keep it) that the
// rule would not take go to `exceptions` as (group * 2 + colour, decision),
// numbered from `first_group`. False when the data runs out or a length is
// kept at the start of the row.
inline bool decode_phase_one_row(std::span<const std::uint8_t> data, std::uint64_t width, std::uint16_t* out, std::uint64_t first_group,
                                 std::vector<std::pair<std::uint64_t, std::uint8_t>>& exceptions)
{
    using namespace phase_one_detail;
    std::size_t at = 0;
    std::uint64_t buffer = 0;
    int count = 0;
    bool overrun = false;
    const auto bits = [&](int n) -> std::uint32_t {
        if (n == 0)
            return 0;
        if (count < n) {
            std::uint32_t word = 0;
            if (at + 4 <= data.size())
                word = std::uint32_t{data[at]} | std::uint32_t{data[at + 1]} << 8 | std::uint32_t{data[at + 2]} << 16 |
                       std::uint32_t{data[at + 3]} << 24;
            else
                overrun = true;
            at += 4;
            buffer = buffer << 32 | word;
            count += 32;
        }
        count -= n;
        return static_cast<std::uint32_t>(buffer >> count) & ((1u << n) - 1);
    };
    std::array<int, 2> length{0, 0}, value{0, 0};
    const std::uint64_t whole = width & ~std::uint64_t{7};
    for (std::uint64_t x = 0; x < width; ++x) {
        const std::size_t c = static_cast<std::size_t>(x & 1);
        if (x >= whole) {
            length = {14, 14};
        } else if ((x & 7) == 0) {
            for (std::size_t i = 0; i < 2; ++i) {
                int k = 0;
                while (k < 5 && bits(1) == 0)
                    ++k;
                std::uint8_t decision = kKeep;
                if (k == 0) {
                    if (x == 0)
                        return false;
                } else {
                    decision = static_cast<std::uint8_t>(2 * (k - 1) + static_cast<int>(bits(1)));
                    length[i] = kLengths[decision];
                }
                // The rule needs the group's samples: noted now, checked below.
                exceptions.emplace_back(first_group + x / 8 * 2 + i, decision);
            }
        }
        if (length[c] == 14)
            value[c] = static_cast<int>(bits(16));
        else
            value[c] += static_cast<int>(bits(length[c])) + 1 - (1 << (length[c] - 1));
        if (value[c] < 0 || value[c] > 0xFFFF)
            return false;
        out[x] = static_cast<std::uint16_t>(value[c]);
    }
    // Keep only the decisions the rule would not take.
    std::size_t kept = exceptions.size() - static_cast<std::size_t>(whole / 8 * 2), w = kept;
    std::array<int, 2> previous{0, 0};
    for (std::uint64_t g = 0; g < whole / 8; ++g)
        for (std::size_t i = 0; i < 2; ++i) {
            const std::uint64_t x = g * 8 + i;
            const auto [n, decision] = exceptions[kept + static_cast<std::size_t>(g * 2 + i)];
            const int last = x >= 2 ? out[x - 2] : 0;
            if (rule(out + x, last, previous[i]) != decision)
                exceptions[w++] = {n, decision};
            if (decision != kKeep)
                previous[i] = kLengths[decision];
        }
    exceptions.resize(w);
    return !overrun;
}

// Appends the codes of one row (`width` samples) to `out`, the whole words of
// them (the bits of a last word the codes do not fill are left out, as its
// padding is the file's; with `pad`, it is written padded with 0 bits);
// `exceptions` lists the decisions the rule does not take, from `next` on,
// which is moved past them. False when a sample cannot be coded with its
// length.
inline bool encode_phase_one_row(const std::uint16_t* s, std::uint64_t width, std::uint64_t first_group,
                                 const std::vector<std::pair<std::uint64_t, std::uint8_t>>& exceptions, std::size_t& next,
                                 std::vector<std::uint8_t>& out, bool pad = false)
{
    using namespace phase_one_detail;
    std::uint64_t buffer = 0;
    int count = 0;
    const auto put = [&](std::uint32_t v, int n) {
        buffer = buffer << n | v;
        count += n;
        if (count >= 32) {
            count -= 32;
            const auto word = static_cast<std::uint32_t>(buffer >> count);
            out.insert(out.end(), {static_cast<std::uint8_t>(word), static_cast<std::uint8_t>(word >> 8),
                                   static_cast<std::uint8_t>(word >> 16), static_cast<std::uint8_t>(word >> 24)});
        }
    };
    std::array<int, 2> length{0, 0}, value{0, 0};
    const std::uint64_t whole = width & ~std::uint64_t{7};
    for (std::uint64_t x = 0; x < width; ++x) {
        const std::size_t c = static_cast<std::size_t>(x & 1);
        if (x >= whole) {
            length = {14, 14};
        } else if ((x & 7) == 0) {
            for (std::size_t i = 0; i < 2; ++i) {
                const std::uint64_t n = first_group + x / 8 * 2 + i;
                std::uint8_t decision = 0;
                if (next < exceptions.size() && exceptions[next].first == n)
                    decision = exceptions[next++].second;
                else
                    decision = rule(s + x + i, x + i >= 2 ? s[x + i - 2] : 0, length[i]);
                if (decision == kKeep) {
                    if (x == 0)
                        return false;
                    put(1, 1);
                } else {
                    const int k = decision / 2 + 1;
                    if (k < 5)
                        put(1, k + 1);
                    else
                        put(0, 5);
                    put(decision & 1u, 1);
                    length[i] = kLengths[decision];
                }
            }
        }
        if (length[c] == 14) {
            put(s[x], 16);
        } else {
            const int bits = s[x] - value[c] - 1 + (1 << (length[c] - 1));
            if (bits < 0 || bits >= (1 << length[c]))
                return false;
            put(static_cast<std::uint32_t>(bits), length[c]);
        }
        value[c] = s[x];
    }
    if (pad && count > 0)
        put(0, 32 - count);
    return true;
}

}  // namespace flz::detail
