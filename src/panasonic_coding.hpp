// Panasonic's compressed RW2 data, raw format 4 (compression 34316): rows of
// `width` samples in groups of 14, coded in a stream of bits.
//
// The stream comes in blocks of 0x4000 bytes, each read as a buffer whose
// last 0x3FF8 bytes are the block's first, and whose first 0x2008 bytes are
// the block's last. Bits are taken n at a time from a counter that runs down
// from 0x20000 (each block starts it again): the 16 bits at byte
// (counter >> 3) ^ 0x3FF0 of the buffer, little-endian, shifted down by
// counter & 7.
//
// In each group, at the third, sixth, ninth and twelfth sample a 2-bit code
// gives the shift for that sample and the next two (0, 1, 2 or 4). Each
// colour (even and odd place) starts the group with no value: an 8-bit high
// part, and when that is not 0, or the sample is one of the last two of the
// group, 4 low bits, which make the value; else the value stays 0. After
// that, each sample of the colour is an 8-bit step j: 0 keeps the value;
// otherwise the value less 0x80 << shift (or, when that is below 0 or the
// shift is 4, its low `shift` bits) plus j << shift.
//
// The samples do not always say which codes made them: a larger shift than
// needed may have been used, and a step of 0 and of 0x80 may both keep a
// value. Writing the codes from the samples takes the smallest shift that
// makes the three samples, and to keep a value the step the formula gives
// (0x80, or value >> 4 with shift 4) when it can; the groups of three with
// another shift, and the samples kept with a step of 0 that the formula could
// give, are listed. The last block, which the codes fill only in
// part, is left to the caller.
#pragma once

#include <algorithm>
#include <array>
#include <cstdint>
#include <span>
#include <utility>
#include <vector>

namespace flz::detail {

struct PanasonicData {
    std::vector<std::pair<std::uint64_t, std::uint8_t>> shifts;  // groups of three by number, with their 2-bit code
    std::vector<std::uint64_t> kept_by_zero;                     // samples (by index) kept with a step of 0
    std::uint64_t blocks = 0;                                    // blocks the codes take, the last in part
};

namespace panasonic_detail {

inline constexpr std::size_t kBlock = 0x4000, kTurn = 0x2008;
inline constexpr std::uint32_t kGroup = 14;

inline std::uint32_t shift_of(std::uint32_t code) { return 4u >> (3 - code); }

// The value a step j makes from `value` with `shift`.
inline std::int64_t step(std::int64_t value, std::uint32_t j, std::uint32_t shift)
{
    if (j == 0)
        return value;
    std::int64_t v = value - (std::int64_t{0x80} << shift);
    if (v < 0 || shift == 4)
        v = value & ((std::int64_t{1} << shift) - 1);
    return v + (std::int64_t{j} << shift);
}

// The step that makes `next` from `value` with `shift`: the one the formula
// gives (0x80 keeps a value, or value >> 4 with shift 4), else 0 to keep a
// value, which is also taken when `zero`; -1 for none.
inline int step_for(std::int64_t value, std::int64_t next, std::uint32_t shift, bool zero)
{
    std::int64_t base = value - (std::int64_t{0x80} << shift);
    if (base < 0 || shift == 4)
        base = value & ((std::int64_t{1} << shift) - 1);
    const std::int64_t d = next - base;
    const bool fits = d > 0 && (d & ((std::int64_t{1} << shift) - 1)) == 0 && (d >> shift) <= 255;
    if (next == value && (zero || !fits))
        return 0;
    return fits ? static_cast<int>(d >> shift) : -1;
}

// The state of a group as the samples go: the value and whether it has
// started, per colour.
struct Group {
    std::array<std::int64_t, 2> value{};
    std::array<std::uint32_t, 2> started{};
};

// Whether samples s[0..n) at places i, i + 1, ... of a group, from state g,
// can be made with `shift` (steps only; starting samples do not use it).
inline bool fits(Group g, const std::uint16_t* s, std::uint32_t i, std::uint32_t n, std::uint32_t shift)
{
    for (std::uint32_t k = 0; k < n; ++k, ++i) {
        const std::uint32_t c = i & 1;
        if (g.started[c] != 0) {
            if (step_for(g.value[c], s[k], shift, false) < 0)
                return false;
            g.value[c] = s[k];
        } else if (s[k] >= 16 || i > 11) {
            g.started[c] = s[k] >> 4;
            if (s[k] > 0xFFF || (g.started[c] == 0 && i <= 11))
                return false;
            g.value[c] = s[k];
        } else if (s[k] != 0) {
            return false;
        }
    }
    return true;
}

inline std::uint32_t smallest_code(const Group& g, const std::uint16_t* s, std::uint32_t i, std::uint32_t n)
{
    for (std::uint32_t code = 0; code < 4; ++code)
        if (fits(g, s, i, n, shift_of(code)))
            return code;
    return 4;
}

}  // namespace panasonic_detail

namespace panasonic_detail {

// Bits in Panasonic's order (see the top of the file), read from `data`.
class Reader {
public:
    explicit Reader(std::span<const std::uint8_t> data) : data_(data) {}

    std::uint32_t bits(std::uint32_t n)
    {
        if (counter_ == 0) {
            if (pos_ >= data_.size())
                overrun_ = true;
            for (std::size_t k = 0; k < kBlock; ++k) {
                const std::size_t at = pos_ + k;
                buf_[k < kBlock - kTurn ? k + kTurn : k - (kBlock - kTurn)] = at < data_.size() ? data_[at] : 0;
            }
            pos_ += kBlock;
            ++blocks_;
        }
        counter_ = (counter_ - n) & 0x1FFFF;
        const std::size_t byte = (counter_ >> 3) ^ 0x3FF0;
        return ((std::uint32_t{buf_[byte]} | std::uint32_t{buf_[byte + 1]} << 8) >> (counter_ & 7)) & ((1u << n) - 1);
    }

    bool overrun() const { return overrun_; }
    std::uint64_t blocks() const { return blocks_; }

private:
    std::span<const std::uint8_t> data_;
    std::array<std::uint8_t, kBlock + 1> buf_{};
    std::uint32_t counter_ = 0;
    std::size_t pos_ = 0;
    std::uint64_t blocks_ = 0;
    bool overrun_ = false;
};

// Bits in Panasonic's order, written into blocks appended to `out`; a block
// is written out when the next one starts, the last by finish().
class Writer {
public:
    explicit Writer(std::vector<std::uint8_t>& out) : out_(out) {}

    void put(std::uint32_t v, std::uint32_t n)
    {
        if (counter_ == 0) {
            flush();
            started_ = true;
        }
        counter_ = (counter_ - n) & 0x1FFFF;
        const std::size_t byte = (counter_ >> 3) ^ 0x3FF0;
        const std::uint32_t w = v << (counter_ & 7);
        buf_[byte] = static_cast<std::uint8_t>(buf_[byte] | w);
        buf_[byte + 1] = static_cast<std::uint8_t>(buf_[byte + 1] | w >> 8);
        lost_ = lost_ || (byte + 1 == kBlock && (w >> 8) != 0);
    }

    // Leaves out the block in progress, the last, unless `last`; false when
    // bits fell outside a block.
    bool finish(bool last)
    {
        if (last)
            flush();
        return !lost_;
    }

    std::uint64_t blocks() const { return blocks_ + (started_ ? 1 : 0); }

private:
    void flush()
    {
        if (started_) {
            for (std::size_t k = 0; k < kBlock; ++k)
                out_.push_back(buf_[k < kBlock - kTurn ? k + kTurn : k - (kBlock - kTurn)]);
            ++blocks_;
        }
        buf_.fill(0);
    }

    std::vector<std::uint8_t>& out_;
    std::array<std::uint8_t, kBlock + 1> buf_{};
    std::uint32_t counter_ = 0;
    std::uint64_t blocks_ = 0;
    bool started_ = false, lost_ = false;
};

// Walks the samples of a region in coding order: calls code(number, i, g, s,
// n) at the start of each group of three (s: its n samples, g: the group's
// state before them), then sample(index, i, g) for each sample with the
// state before it, and moves the state on with the sample's value.
template <class Code, class Sample>
bool walk(const std::uint16_t* samples, std::uint64_t width, std::uint64_t height, Code&& code, Sample&& sample)
{
    std::uint64_t triple = 0;
    for (std::uint64_t y = 0; y < height; ++y) {
        Group g;
        const std::uint16_t* row = samples + y * width;
        for (std::uint64_t x = 0; x < width; ++x) {
            const auto i = static_cast<std::uint32_t>(x % kGroup);
            if (i == 0)
                g = Group{};
            if (i % 3 == 2) {
                const auto n = static_cast<std::uint32_t>(std::min<std::uint64_t>(std::min<std::uint64_t>(3, kGroup - i), width - x));
                if (!code(triple++, i, g, row + x, n))
                    return false;
            }
            if (!sample(y * width + x, i, g))
                return false;
            const std::uint32_t c = i & 1;
            if (g.started[c] != 0)
                g.value[c] = row[x];
            else if (row[x] >= 16 || i > 11) {
                g.started[c] = row[x] >> 4;
                g.value[c] = row[x];
            }
        }
    }
    return true;
}

}  // namespace panasonic_detail

// Decodes `width` x `height` samples from `data` into `out`, and fills `pd`
// with what writing them again needs (see the top of the file); false when
// the data runs out or a value does not fit 16 bits.
inline bool decode_panasonic(std::span<const std::uint8_t> data, std::uint64_t width, std::uint64_t height,
                             std::vector<std::uint16_t>& out, PanasonicData& pd)
{
    using namespace panasonic_detail;
    pd = PanasonicData{};
    out.assign(static_cast<std::size_t>(width * height), 0);
    Reader r(data);
    std::vector<std::uint8_t> codes;
    std::uint32_t shift = 0;
    for (std::uint64_t y = 0; y < height; ++y) {
        Group g;
        std::uint16_t* row = out.data() + y * width;
        for (std::uint64_t x = 0; x < width; ++x) {
            const auto i = static_cast<std::uint32_t>(x % kGroup);
            if (i == 0)
                g = Group{};
            const std::uint32_t c = i & 1;
            if (i % 3 == 2) {
                codes.push_back(static_cast<std::uint8_t>(r.bits(2)));
                shift = shift_of(codes.back());
            }
            if (g.started[c] != 0) {
                const std::uint32_t j = r.bits(8);
                if (j == 0 && step_for(g.value[c], g.value[c], shift, false) != 0)
                    pd.kept_by_zero.push_back(y * width + x);
                g.value[c] = step(g.value[c], j, shift);
            } else {
                g.started[c] = r.bits(8);
                if (g.started[c] != 0 || i > 11)
                    g.value[c] = std::int64_t{g.started[c]} << 4 | r.bits(4);
            }
            if (g.value[c] < 0 || g.value[c] > 0xFFFF)
                return false;
            row[x] = static_cast<std::uint16_t>(g.value[c]);
        }
    }
    if (r.overrun())
        return false;
    pd.blocks = r.blocks();
    // The groups of three whose code is not the smallest that makes them.
    (void)walk(out.data(), width, height,
               [&](std::uint64_t n, std::uint32_t i, const Group& g, const std::uint16_t* s, std::uint32_t count) {
                   if (smallest_code(g, s, i, count) != codes[static_cast<std::size_t>(n)])
                       pd.shifts.emplace_back(n, codes[static_cast<std::size_t>(n)]);
                   return true;
               },
               [](std::uint64_t, std::uint32_t, const Group&) { return true; });
    return true;
}

// Appends the codes of `samples` (width x height) to `out` as pd says, all
// blocks but the last; false when the samples cannot be coded or do not take
// pd.blocks blocks. With `last` (to make data, as a camera does), the last
// block too, padded with 0 bits, whatever pd.blocks says.
inline bool encode_panasonic(const std::uint16_t* samples, std::uint64_t width, std::uint64_t height, const PanasonicData& pd,
                             std::vector<std::uint8_t>& out, bool last = false)
{
    using namespace panasonic_detail;
    Writer w(out);
    std::size_t next_shift = 0, next_zero = 0;
    std::uint32_t shift = 0;
    const bool ok = walk(
        samples, width, height,
        [&](std::uint64_t n, std::uint32_t i, const Group& g, const std::uint16_t* s, std::uint32_t count) {
            std::uint32_t code = 0;
            if (next_shift < pd.shifts.size() && pd.shifts[next_shift].first == n)
                code = pd.shifts[next_shift++].second;
            else
                code = smallest_code(g, s, i, count);
            if (code > 3)
                return false;
            shift = shift_of(code);
            w.put(code, 2);
            return true;
        },
        [&](std::uint64_t index, std::uint32_t i, const Group& g) {
            const std::uint32_t c = i & 1;
            const std::int64_t v = samples[index];
            if (g.started[c] != 0) {
                const bool zero = next_zero < pd.kept_by_zero.size() && pd.kept_by_zero[next_zero] == index;
                next_zero += zero ? 1 : 0;
                const int j = step_for(g.value[c], v, shift, zero);
                if (j < 0)
                    return false;
                w.put(static_cast<std::uint32_t>(j), 8);
            } else if (v >= 16 || i > 11) {
                if (v > 0xFFF)
                    return false;
                w.put(static_cast<std::uint32_t>(v >> 4), 8);
                w.put(static_cast<std::uint32_t>(v & 15), 4);
            } else {
                if (v != 0)
                    return false;
                w.put(0, 8);
            }
            return true;
        });
    return ok && next_shift == pd.shifts.size() && next_zero == pd.kept_by_zero.size() && (last || w.blocks() == pd.blocks) &&
           w.finish(last);
}

}  // namespace flz::detail
