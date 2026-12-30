// Streams of bits, the most significant first in each byte, written in parts
// (on several cores) and joined.
#pragma once

#include <cstdint>
#include <span>
#include <vector>

#include "page_memory.hpp"

namespace flz::detail {

// Bits that end part-way through a byte: whole bytes, then `count` (0 to 7)
// bits more, the low ones of `last`.
struct BitRun {
    PageVector<std::uint8_t> bytes;
    std::uint32_t last = 0;
    int count = 0;

    // Appends `run`'s bits after these.
    void append(const BitRun& run)
    {
        if (count == 0) {
            bytes.insert(bytes.end(), run.bytes.begin(), run.bytes.end());
        } else {
            std::uint32_t held = last;
            const std::size_t at = bytes.size();
            bytes.resize(at + run.bytes.size());
            for (std::size_t i = 0; i < run.bytes.size(); ++i) {
                held = held << 8 | run.bytes[i];
                bytes[at + i] = static_cast<std::uint8_t>(held >> count);
                held &= (std::uint32_t{1} << count) - 1;
            }
            last = held;
        }
        last = last << run.count | run.last;
        count += run.count;
        if (count >= 8) {
            count -= 8;
            bytes.push_back(static_cast<std::uint8_t>(last >> count));
            last &= (std::uint32_t{1} << count) - 1;
        }
    }
};

// The bits of `runs` one after the other, as BitRun::append joins them;
// `each(n, fn)` runs fn(i) for i in [0, n), on several cores where it likes.
// Each run's whole bytes are placed by its own call, the few bytes shared by
// two runs after them.
template <class Each>
BitRun joined(std::span<const BitRun> runs, Each&& each)
{
    std::vector<std::uint64_t> at(runs.size() + 1, 0);  // in bits
    for (std::size_t i = 0; i < runs.size(); ++i)
        at[i + 1] = at[i] + runs[i].bytes.size() * 8 + static_cast<std::uint64_t>(runs[i].count);
    BitRun out;
    out.bytes.assign(static_cast<std::size_t>(at.back() / 8), 0);
    out.count = static_cast<int>(at.back() % 8);
    // Bit k of run r.
    const auto bit = [&](std::size_t r, std::uint64_t k) -> std::uint32_t {
        const BitRun& run = runs[r];
        const std::uint64_t whole = run.bytes.size() * 8;
        return k < whole ? (run.bytes[static_cast<std::size_t>(k / 8)] >> (7 - k % 8)) & 1u
                         : (run.last >> (run.count - 1 - static_cast<int>(k - whole))) & 1u;
    };
    each(runs.size(), [&](std::size_t r) {
        const BitRun& run = runs[r];
        const std::uint64_t first = (at[r] + 7) / 8, end = at[r + 1] / 8;  // the output bytes all of whose bits are this run's
        const unsigned shift = static_cast<unsigned>(at[r] % 8 == 0 ? 0 : 8 - at[r] % 8);  // bits of this run before byte `first`
        for (std::uint64_t k = first; k < end; ++k) {
            const std::uint64_t from = (k - first) * 8 + shift;  // the run's bit at the byte's start
            const auto q = static_cast<std::size_t>(from / 8);
            const unsigned sh = static_cast<unsigned>(from % 8);
            const std::uint32_t hi = q < run.bytes.size() ? run.bytes[q] : run.last << (8 - run.count);
            const std::uint32_t lo = q + 1 < run.bytes.size() ? run.bytes[q + 1]
                                     : q + 1 == run.bytes.size() && run.count > 0 ? (run.last << (8 - run.count)) & 0xFF
                                                                                    : 0;
            out.bytes[static_cast<std::size_t>(k)] = static_cast<std::uint8_t>(sh == 0 ? hi : (hi << sh | lo >> (8 - sh)));
        }
    });
    std::size_t r = 0;
    const auto put_byte = [&](std::uint64_t k, int bits) {
        std::uint32_t v = 0;
        for (int b = 0; b < bits; ++b) {
            const std::uint64_t pos = k * 8 + static_cast<std::uint64_t>(b);
            while (pos >= at[r + 1])
                ++r;
            v = v << 1 | bit(r, pos - at[r]);
        }
        return v;
    };
    // The bytes no run holds all of.
    for (std::size_t i = 0; i < runs.size(); ++i)
        for (std::uint64_t k = at[i] / 8; k < (at[i + 1] + 7) / 8 && k < out.bytes.size(); ++k)
            if (!(k * 8 >= at[i] && k * 8 + 8 <= at[i + 1])) {
                r = 0;
                out.bytes[static_cast<std::size_t>(k)] = static_cast<std::uint8_t>(put_byte(k, 8));
            }
    if (out.count > 0) {
        r = 0;
        out.last = put_byte(out.bytes.size(), out.count);
    }
    return out;
}

}  // namespace flz::detail
