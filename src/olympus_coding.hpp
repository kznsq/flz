// Olympus's compressed ORF data: an adaptive code of the difference of each
// sample from its prediction.
//
// The data starts with 7 bytes the coding does not use, then one stream of
// bits, the most significant first in each byte, with no byte stuffing. Rows
// of `width` samples follow each other; the samples of even and of odd
// columns each keep their own state of three numbers (a magnitude, a running
// correction and a count of small magnitudes), cleared at the start of each
// row. Per sample: three bits, a sign and the two low bits of the
// difference; then the magnitude's high part in unary (that many 0 bits and
// a 1), or, from 12 on, twelve 0 bits and the high part shifted up one in
// 16 - n bits, the bit below it the same in a whole file (1 in the files
// seen); then its n low bits, n growing with the state's magnitude.
// The difference is the magnitude (negated, less one, with the sign) plus the
// running correction, times four, plus the two low bits.
//
// The prediction: 0 for the first two columns of the first two rows, the
// sample two to the left in the first two rows, two above in the first two
// columns; elsewhere, from the samples two to the left (w), two above (n)
// and two above the left one (nw): when nw lies between w and n, w + n - nw
// if either differs from nw by more than 32, else their mean; otherwise
// whichever of w and n differs more from nw. Samples are 16 bits, the sums
// taken modulo 2^16.
#pragma once

#include "bit_run.hpp"
#include <array>
#include <cstdint>
#include <cstdlib>
#include <span>
#include <vector>

namespace flz::detail {

namespace olympus_detail {

inline constexpr std::size_t kSkipped = 7;  // bytes before the stream

struct State {
    std::int32_t magnitude = 0, correction = 0, small = 0;

    int low_bits() const
    {
        const int extra = small < 3 ? 2 : 0;
        int n = 2 + extra;
        while ((static_cast<std::uint16_t>(magnitude) >> (n + extra)) != 0)
            ++n;
        return n;
    }

    // Takes in a sample's magnitude and returns its difference.
    std::int32_t update(std::int32_t m, bool negative)
    {
        const std::int32_t d = (negative ? ~m : m) + correction;
        magnitude = m;
        correction = (d * 3 + correction) >> 5;
        small = m > 16 ? 0 : small + 1;
        return d;
    }
};

inline std::uint16_t predict(const std::uint16_t* s, std::uint64_t width, std::uint64_t x, std::uint64_t y)
{
    if (y < 2 && x < 2)
        return 0;
    if (y < 2)
        return s[-2];
    if (x < 2)
        return s[-2 * static_cast<std::ptrdiff_t>(width)];
    const int w = s[-2], n = s[-2 * static_cast<std::ptrdiff_t>(width)], nw = s[-2 * static_cast<std::ptrdiff_t>(width) - 2];
    if ((w < nw && nw < n) || (n < nw && nw < w))
        return static_cast<std::uint16_t>(std::abs(w - nw) > 32 || std::abs(n - nw) > 32 ? w + n - nw : (w + n) >> 1);
    return static_cast<std::uint16_t>(std::abs(w - nw) > std::abs(n - nw) ? w : n);
}

}  // namespace olympus_detail

// Decodes `width` x `height` samples from `data` (from its start, the 7
// unused bytes included) into `out`; false when the data runs out. `used` is
// set to the bytes the codes take, the 7 included.
inline bool decode_olympus(std::span<const std::uint8_t> data, std::uint64_t width, std::uint64_t height,
                           std::vector<std::uint16_t>& out, std::size_t& used)
{
    using namespace olympus_detail;
    if (data.size() < kSkipped)
        return false;
    out.assign(static_cast<std::size_t>(width * height), 0);
    std::size_t at = kSkipped;
    std::uint64_t buffer = 0;
    int count = 0;
    std::uint64_t taken = 0;  // bits
    const auto bits = [&](int n) -> std::uint32_t {
        if (n == 0)
            return 0;
        while (count < n) {
            buffer = buffer << 8 | (at < data.size() ? data[at] : 0);
            ++at;
            count += 8;
        }
        count -= n;
        taken += static_cast<std::uint64_t>(n);
        return static_cast<std::uint32_t>(buffer >> count) & ((std::uint32_t{1} << n) - 1);
    };
    for (std::uint64_t y = 0; y < height; ++y) {
        std::array<State, 2> states{};
        std::uint16_t* row = out.data() + y * width;
        for (std::uint64_t x = 0; x < width; ++x) {
            State& st = states[x & 1];
            const int n = st.low_bits();
            const std::uint32_t head = bits(3);
            std::int32_t high = 0;
            while (high < 12 && bits(1) == 0)
                ++high;
            if (high == 12)
                high = static_cast<std::int32_t>(bits(16 - n) >> 1);
            const std::int32_t m = static_cast<std::int32_t>((static_cast<std::uint32_t>(high) << n) | bits(n));
            const std::int32_t d = st.update(m, (head & 4) != 0);
            row[x] = static_cast<std::uint16_t>(predict(row + x, width, x, y) + d * 4 + static_cast<std::int32_t>(head & 3));
        }
    }
    used = kSkipped + static_cast<std::size_t>((taken + 7) / 8);
    return kSkipped * 8 + taken <= std::uint64_t{data.size()} * 8;
}

// Codes rows y0 to y1 of `samples` (width x height) into `run` (which is
// added to), with `escape_bit` below each high part after twelve 0 bits;
// false when a sample's difference cannot be coded. The rows are coded each
// on its own, so parts of the image can be coded apart and their bits joined.
inline bool encode_olympus_rows(const std::uint16_t* samples, std::uint64_t width, std::uint64_t y0, std::uint64_t y1, std::uint32_t escape_bit,
                                BitRun& run)
{
    using namespace olympus_detail;
    std::uint64_t buffer = run.last;
    int count = run.count;
    PageVector<std::uint8_t>& out = run.bytes;
    out.reserve(out.size() + static_cast<std::size_t>((y1 - y0) * width * 2));
    const auto put = [&](std::uint32_t v, int n) {
        buffer = buffer << n | v;
        count += n;
        while (count >= 8) {
            count -= 8;
            out.push_back(static_cast<std::uint8_t>(buffer >> count));
        }
    };
    bool ok = true;
    for (std::uint64_t y = y0; y < y1 && ok; ++y) {
        std::array<State, 2> states{};
        const std::uint16_t* row = samples + y * width;
        for (std::uint64_t x = 0; x < width; ++x) {
            State& st = states[x & 1];
            const int n = st.low_bits();
            // The difference modulo 2^16, taken in -32768..32767.
            const auto r = static_cast<std::int16_t>(static_cast<std::uint16_t>(row[x] - predict(row + x, width, x, y)));
            const std::int32_t d = r >> 2, low = r & 3;
            const std::int32_t rest = d - st.correction;
            const bool negative = rest < 0;
            const std::int32_t m = negative ? ~rest : rest;
            const std::int32_t high = m >> n;
            put(static_cast<std::uint32_t>((negative ? 4 : 0) | low), 3);
            if (high < 12) {
                put(1, high + 1);
            } else {
                if (16 - n - 1 <= 0 || high >= (std::int32_t{1} << (16 - n - 1))) {
                    ok = false;
                    break;
                }
                put(0, 12);
                put(static_cast<std::uint32_t>(high) << 1 | escape_bit, 16 - n);
            }
            put(static_cast<std::uint32_t>(m) & ((std::uint32_t{1} << n) - 1), n);
            st.update(m, negative);
        }
    }
    run.last = static_cast<std::uint32_t>(buffer & ((std::uint64_t{1} << count) - 1));
    run.count = count;
    return ok;
}

// Appends the codes of `samples` (width x height) to `out`, the whole bytes
// of them (a last byte the codes do not fill is left out, as the padding of
// that byte is the file's), without the 7 unused bytes before them, with
// `escape_bit` below each high part after twelve 0 bits (with `pad`, the
// last byte too, padded with 0 bits); false when a sample's difference cannot
// be coded.
inline bool encode_olympus(const std::uint16_t* samples, std::uint64_t width, std::uint64_t height, std::uint32_t escape_bit,
                           std::vector<std::uint8_t>& out, bool pad = false)
{
    BitRun run;
    const bool ok = encode_olympus_rows(samples, width, 0, height, escape_bit, run);
    if (pad && run.count > 0)
        run.bytes.push_back(static_cast<std::uint8_t>(run.last << (8 - run.count)));
    out.insert(out.end(), run.bytes.begin(), run.bytes.end());
    return ok;
}

}  // namespace flz::detail
