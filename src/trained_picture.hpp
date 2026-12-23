// Lossless coding of pictures with filters that the encoder trains on the
// picture itself: for pictures of 8 or 16 bits a sample, 1 to 4 channels, in
// rows, such as medical scans, scientific images and photographs stored as
// they are. Packs smaller than the general picture coder (image_coding.hpp)
// where a picture has a texture or a noise of its own, and unpacks slower.
//
// A filter says a sample from the samples around it that are already known,
// its taps: the nearest ones of its own channel, before it in its row and in
// the rows above, and the nearest of the other channels, those of the same
// pixel that came before it among them. What a tap gives is its difference
// from the sample to the left of it, in its channel; the sum of these, each
// times a weight, is added to the sample to the left.
//
// Training (the encoder's alone; the decoder reads the filters). The samples
// are sorted into as many groups as there are filters, first by how much
// changes around them; each group gets the filter that leaves the least of
// it, by weighted least squares, where a sample that a filter misses by far
// counts little, so that the sizes of the misses are made small rather than
// their squares; then every sample moves to the group whose filter does best
// around it, and all of that is done again. The sums of the least squares
// are exact, and their equations are solved with numbers of a type of this
// file (Real), so that a picture gives the same filters on every machine.
//
// Coding. Every filter says the sample; each counts by how small its misses
// were on the kNear samples around, known ones, that lie nearest: the cube
// of the least sum of squares over its own. To their mean is added what it
// has missed by on average in three kinds of surroundings (Drift). What is
// left of the sample is coded as the size of the miss, step by step, then its
// sign and its bits, each a binary decision whose chance is mixed from
// contexts: how large the misses were nearby and to which side, how far the
// filters disagree, how steep and how bright the picture is there, and which
// filter leads. One more input is how often the values that
// each outcome stands for have come in the picture so far: a picture whose
// values were spread by a tone curve has some that never come.
//
// The code: a byte with the number of filters per channel less one, a byte
// with the number of taps less one, a byte with the shift of the misses
// that are kept, a byte with the logarithm of the samples of a band; a varint
// with the size of the code of the filters, and that code (weights with
// kWeightBits fractional bits); then for every band but the last (band_rows)
// a varint with the size of its code; and the bands' codes. Bands are coded
// side by side, each from the start, with the same filters. Everything in
// this file is computed in whole numbers.
#pragma once

#include <algorithm>
#include <array>
#include <atomic>
#include <bit>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <span>
#include <utility>
#include <vector>

#include "code_filter.hpp"
#include "decision_coding.hpp"
#include "field_model.hpp"
#include "image_coding.hpp"
#include "sensor_coding.hpp"

namespace flz::detail {
namespace trained_detail {

inline constexpr int kReach = 9;       // a tap lies in this many rows and pixels at most, its own among them
inline constexpr int kWeightBits = 13;  // fractional bits of a weight
inline constexpr std::size_t kMaxFilters = 32, kMaxTaps = 128;
inline constexpr int kLeastBand = 16, kMostBand = 26;  // the logarithm of the samples of a band

// The filters of a picture, for every channel as many.
struct Filters {
    std::size_t channels = 1, filters = 0, taps = 0;
    int miss_shift = 0;                  // the bits left out of the misses that are kept
    int band_bits = 20;                  // a band holds about 2^band_bits samples
    std::vector<std::int16_t> weights;  // by channel, filter and tap; the taps filled up to a multiple of 8
    std::vector<std::int32_t> bias;     // by channel and filter, with 6 fractional bits

    std::size_t stride() const { return (taps + 7) & ~std::size_t{7}; }
    const std::int16_t* of(std::size_t channel, std::size_t filter) const { return weights.data() + (channel * filters + filter) * stride(); }
    std::int16_t* of(std::size_t channel, std::size_t filter) { return weights.data() + (channel * filters + filter) * stride(); }
};

// Where the taps of a channel lie, as distances in an array of rows of
// `stride` samples: the tap, and the sample to the left of it in its channel.
struct Tap {
    std::ptrdiff_t at = 0, left = 0;
};
inline std::vector<Tap> taps_of(std::size_t channels, std::size_t channel, std::size_t count, std::size_t stride)
{
    struct Place {
        int distance, row, column, channel;
    };
    std::vector<Place> places;
    for (int row = -kReach + 1; row <= 0; ++row)
        for (int column = -kReach + 1; column < kReach; ++column)
            for (int other = 0; other < static_cast<int>(channels); ++other) {
                const bool own = other == static_cast<int>(channel);
                const bool known = row < 0 || column < 0 || (column == 0 && other < static_cast<int>(channel));
                if (known && !(row == 0 && column == -1))  // the sample to the left differs from itself by nothing
                    places.push_back({own ? 4 * (row * row + column * column) : 8 * (row * row + column * column) + 3, row, column, other});
            }
    std::stable_sort(places.begin(), places.end(), [](const Place& a, const Place& b) { return a.distance < b.distance; });
    std::vector<Tap> taps;
    for (std::size_t j = 0; j < std::min(count, places.size()); ++j) {
        const Place& p = places[j];
        const std::ptrdiff_t to = p.channel - static_cast<std::ptrdiff_t>(channel), step = static_cast<std::ptrdiff_t>(channels);
        taps.push_back({p.row * static_cast<std::ptrdiff_t>(stride) + p.column * step + to, to - step});
    }
    return taps;
}

// Rows of a picture with room around them that the taps may reach: above the
// first row zeros, beside a row the first and the last pixel of the one above.
class Plane {
public:
    Plane(const ImageLayout& layout, std::size_t rows)
        : channels_(layout.channels), line_(std::size_t{layout.width} * layout.channels), stride_(line_ + 2 * kReach * channels_), data_(stride_ * (rows + kReach), 0)
    {
    }
    std::size_t stride() const { return stride_; }
    // The first sample of a row.
    std::uint16_t* row(std::size_t y) { return data_.data() + (y + kReach) * stride_ + kReach * channels_; }
    const std::uint16_t* row(std::size_t y) const { return data_.data() + (y + kReach) * stride_ + kReach * channels_; }
    // Fills the room beside row `y`; the row above must be known.
    void frame(std::size_t y)
    {
        if (y == 0)
            return;
        std::uint16_t* const now = row(y);
        const std::uint16_t* const above = row(y - 1);
        const std::size_t room = kReach * channels_;
        for (std::size_t k = 0; k < room; ++k) {
            *(now - room + k) = above[k % channels_];
            now[line_ + k] = above[line_ - channels_ + k % channels_];
        }
    }

private:
    std::size_t channels_, line_, stride_;
    std::vector<std::uint16_t> data_;
};

// The differences that the taps of the sample at `q` give.
FLZ_ALWAYS_INLINE void gather(const std::uint16_t* q, const std::vector<Tap>& taps, std::int16_t* v)
{
    for (std::size_t j = 0; j < taps.size(); ++j)
        v[j] = static_cast<std::int16_t>(std::clamp(std::int32_t{q[taps[j].at]} - q[taps[j].left], -32767, 32767));
}

// What a filter says of a sample, with 6 fractional bits. The sum is taken
// modulo 2^32: it is right wherever the filter says anything near the range
// of the samples, and the same on both sides everywhere.
FLZ_ALWAYS_INLINE std::int32_t say(const std::int16_t* w, const std::int16_t* v, std::size_t stride, std::int32_t left, std::int32_t bias, std::int32_t highest)
{
    std::uint32_t sum = 0;
    for (std::size_t j = 0; j < stride; ++j)
        sum += static_cast<std::uint32_t>(std::int32_t{w[j]} * v[j]);
    const std::int64_t said = std::int64_t{left} * 64 + bias + (static_cast<std::int32_t>(sum) >> (kWeightBits - 6));
    return static_cast<std::int32_t>(std::clamp<std::int64_t>(said, 0, std::int64_t{highest} * 64));
}

// ---- training ----

// A number m * 2^e, |m| in [2^61, 2^62) or 0. Its sums, products and quotients
// are cut at 62 bits, the same way everywhere.
class Real {
public:
    Real() = default;
    explicit Real(std::int64_t v) : m_(v) { normalize(); }

    bool positive() const { return m_ > 0; }
    friend Real operator*(Real a, Real b)
    {
        if (a.m_ == 0 || b.m_ == 0)
            return {};
        const std::uint64_t x = size(a.m_), y = size(b.m_);
        // The product's bits from 2^60 on.
        const std::uint64_t x0 = x & 0xFFFFFFFF, x1 = x >> 32, y0 = y & 0xFFFFFFFF, y1 = y >> 32;
        const std::uint64_t low = x0 * y0, a1 = x1 * y0, b1 = x0 * y1;
        const std::uint64_t middle = (low >> 32) + (a1 & 0xFFFFFFFF) + (b1 & 0xFFFFFFFF);
        const std::uint64_t high = x1 * y1 + (a1 >> 32) + (b1 >> 32) + (middle >> 32);
        return make((a.m_ < 0) != (b.m_ < 0), high << 2 | (middle & 0xFFFFFFFF) >> 30, a.e_ + b.e_ + 62);
    }
    friend Real operator/(Real a, Real b)
    {
        if (a.m_ == 0)
            return {};
        std::uint64_t x = size(a.m_), q = 0;
        const std::uint64_t y = size(b.m_);
        for (int k = 0; k < 62; ++k) {  // long division
            q <<= 1;
            if (x >= y) {
                x -= y;
                q |= 1;
            }
            x <<= 1;
        }
        return make((a.m_ < 0) != (b.m_ < 0), q, a.e_ - b.e_ - 61);
    }
    friend Real operator-(Real a, Real b)
    {
        if (b.m_ == 0)
            return a;
        if (a.m_ == 0 || a.e_ < b.e_) {  // a's bits below b's last are cut
            const int by = a.m_ == 0 ? 63 : std::min(b.e_ - a.e_, 63);
            Real r;
            r.m_ = (a.m_ >> by) - b.m_;
            r.e_ = b.e_;
            r.normalize();
            return r;
        }
        Real r;
        r.m_ = a.m_ - (b.m_ >> std::min(a.e_ - b.e_, 63));
        r.e_ = a.e_;
        r.normalize();
        return r;
    }
    // The number times 2^bits, to the nearest whole number within +-limit.
    std::int64_t rounded(int bits, std::int64_t limit) const
    {
        const int e = e_ + bits;
        if (m_ == 0 || e < -62)
            return 0;
        if (e >= 0)
            return m_ < 0 ? -limit : limit;
        return std::clamp<std::int64_t>(((m_ >> (-e - 1)) + 1) >> 1, -limit, limit);
    }

private:
    static std::uint64_t size(std::int64_t v) { return v < 0 ? 0 - static_cast<std::uint64_t>(v) : static_cast<std::uint64_t>(v); }
    static Real make(bool negative, std::uint64_t m, int e)
    {
        Real r;
        r.m_ = negative ? -static_cast<std::int64_t>(m) : static_cast<std::int64_t>(m);
        r.e_ = e;
        r.normalize();
        return r;
    }
    void normalize()
    {
        if (m_ == 0) {
            e_ = 0;
            return;
        }
        const int bits = std::bit_width(size(m_));
        if (bits > 62) {
            m_ /= std::int64_t{1} << (bits - 62);
            e_ += bits - 62;
        } else {
            m_ *= std::int64_t{1} << (62 - bits);
            e_ -= 62 - bits;
        }
    }

    std::int64_t m_ = 0;
    int e_ = 0;
};

// Solves the equations of `unknowns` unknowns whose upper triangle and right
// side stand in `a`, row by row, unknowns + 1 numbers each; false where they
// have no single solution.
inline bool solve(const std::vector<std::int64_t>& a, std::size_t unknowns, std::vector<Real>& x)
{
    const std::size_t width = unknowns + 1;
    std::vector<Real> u(a.begin(), a.end());
    for (std::size_t r = 0; r < unknowns; ++r) {
        Real* const row = u.data() + r * width;
        for (std::size_t q = 0; q < r; ++q) {
            const Real* const above = u.data() + q * width;
            const Real times = above[r] / above[q];
            for (std::size_t j = r; j < width; ++j)
                row[j] = row[j] - times * above[j];
        }
        if (!row[r].positive())
            return false;
    }
    x.assign(unknowns, Real{});
    for (std::size_t r = unknowns; r-- > 0;) {
        const Real* const row = u.data() + r * width;
        Real s = row[unknowns];
        for (std::size_t j = r + 1; j < unknowns; ++j)
            s = s - row[j] * x[j];
        x[r] = s / row[r];
    }
    return true;
}

// How a picture is to be trained on.
struct Training {
    std::size_t filters = 12, taps = 60;
    int rounds = 5;
    int band_bits = 20;
    std::uint64_t samples = std::uint64_t{1} << 22;  // learned from at most, over all channels, 2^23 or less
};

// Trains the filters of `channel` on a picture and writes them into `f`;
// returns the mean of the best filter's misses, with 4 fractional bits.
inline std::uint64_t train_channel(const Plane& plane, const ImageLayout& layout, std::size_t channel, const Training& how, Filters& f)
{
    const std::size_t width = layout.width, height = layout.height, channels = layout.channels, stride = plane.stride(), filters = how.filters;
    const std::vector<Tap> taps = taps_of(channels, channel, how.taps, stride);
    const std::size_t n = taps.size(), unknowns = n + 1, columns = n + 2, filled = f.stride();
    const auto highest = static_cast<std::int32_t>((std::uint32_t{1} << layout.depth) - 1);
    const auto step = static_cast<std::ptrdiff_t>(channels), up = static_cast<std::ptrdiff_t>(stride);
    // How much changes around a sample.
    const auto activity = [&](const std::uint16_t* q) {
        const auto apart = [&](std::ptrdiff_t a, std::ptrdiff_t b) { return static_cast<std::uint32_t>(std::abs(std::int32_t{q[a]} - q[b])); };
        return apart(-step, -up) + apart(-up, -up - step) + apart(-step, -2 * step) + apart(-up, -up + step);
    };
    // The rows learned from: all of them, or as many as Training::samples
    // holds, in strips that lie evenly.
    const std::size_t used = std::min<std::size_t>(height, std::max<std::size_t>(static_cast<std::size_t>(how.samples / channels / width), 16));
    const std::size_t chunks = std::clamp<std::size_t>(used / 16, 1, 32), rows = (used + chunks - 1) / chunks;
    const auto begin_of = [&](std::size_t chunk) { return used == height ? std::min(chunk * rows, height) : chunk * height / chunks; };
    const auto end_of = [&](std::size_t chunk) { return std::min(height, begin_of(chunk) + rows); };
    std::vector<std::uint8_t> group(chunks * rows * width);
    {
        std::vector<std::uint32_t> some;
        for (std::size_t y = 0; y < height; y += 3)
            for (std::size_t x = 0; x < width; x += 5)
                some.push_back(activity(plane.row(y) + x * channels + channel));
        std::sort(some.begin(), some.end());
        std::vector<std::uint32_t> bounds;
        for (std::size_t k = 1; k < filters; ++k)
            bounds.push_back(some[some.size() * k / filters]);
        sensor_detail::for_each_band(chunks, [&](std::size_t chunk) {
            std::uint8_t* to = group.data() + chunk * rows * width;
            for (std::size_t y = begin_of(chunk); y < end_of(chunk); ++y)
                for (std::size_t x = 0; x < width; ++x)
                    *to++ = static_cast<std::uint8_t>(std::lower_bound(bounds.begin(), bounds.end(), activity(plane.row(y) + x * channels + channel)) - bounds.begin());
        });
    }
    std::vector<std::int32_t> bias(filters, 0);
    std::uint64_t mean = 0;
    for (int pass = 0; pass < how.rounds; ++pass) {
        // What a sample counts: about one over the square of its activity at
        // first, then over its miss and its activity; the scale is one of its
        // group, by the mean logarithm.
        const auto price = [&](const std::uint16_t* q, const std::int16_t* v, std::size_t k) -> std::uint64_t {
            const std::uint64_t a = activity(q) / 2 + 4;
            if (pass == 0)
                return a * a;
            const std::int32_t said = say(f.of(channel, k), v, filled, q[-step], bias[k], highest);
            return (static_cast<std::uint64_t>(std::abs((said >> 2) - q[0] * 16)) + 24) * (a + 10);
        };
        // Whether a sample lies in a flat part, which says nothing.
        const auto flat = [&](const std::uint16_t* q, const std::int16_t* v) {
            bool same = q[0] == q[-step];
            for (std::size_t j = 0; j < std::min<std::size_t>(6, n) && same; ++j)
                same = v[j] == 0;
            return same;
        };
        const auto each_sample = [&](std::size_t chunk, auto&& take) {
            alignas(64) std::array<std::int16_t, kMaxTaps> v{};
            const std::uint8_t* own = group.data() + chunk * rows * width;
            for (std::size_t y = begin_of(chunk); y < end_of(chunk); ++y)
                for (std::size_t x = 0; x < width; ++x, ++own) {
                    const std::uint16_t* const q = plane.row(y) + x * channels + channel;
                    gather(q, taps, v.data());
                    if (!flat(q, v.data()))
                        take(q, v.data(), *own);
                }
        };
        std::vector<std::uint64_t> widths(chunks * filters, 0), counts(chunks * filters, 0);
        sensor_detail::for_each_band(chunks, [&](std::size_t chunk) {
            std::size_t turn = 0;
            each_sample(chunk, [&](const std::uint16_t* q, const std::int16_t* v, std::size_t k) {
                if (++turn % 8 != 0)
                    return;
                widths[chunk * filters + k] += static_cast<std::uint64_t>(std::bit_width(price(q, v, k)));
                ++counts[chunk * filters + k];
            });
        });
        std::vector<std::uint64_t> scale(filters, 1);
        for (std::size_t k = 0; k < filters; ++k) {
            std::uint64_t sum = 0, count = 0;
            for (std::size_t chunk = 0; chunk < chunks; ++chunk) {
                sum += widths[chunk * filters + k];
                count += counts[chunk * filters + k];
            }
            scale[k] = std::uint64_t{1} << std::min<std::uint64_t>(12 + (count != 0 ? sum / count : 0), 62);
        }
        std::vector<std::vector<std::int64_t>> sums(chunks);
        sensor_detail::for_each_band(chunks, [&](std::size_t chunk) {
            std::vector<std::int64_t>& a = sums[chunk];
            a.assign(filters * unknowns * columns, 0);
            std::array<std::int32_t, kMaxTaps + 2> wide{};
            each_sample(chunk, [&](const std::uint16_t* q, const std::int16_t* v, std::size_t k) {
                std::int32_t largest = 1;
                for (std::size_t j = 0; j < n; ++j) {
                    wide[j] = v[j];
                    largest = std::max(largest, std::abs(std::int32_t{v[j]}));
                }
                wide[n] = 1;
                wide[n + 1] = std::clamp(std::int32_t{q[0]} - q[-step], -32767, 32767);
                largest = std::max(largest, std::abs(wide[n + 1]));
                // Weight times value fits 31 bits and a product 2^39: 2^23 of them fit the sum.
                const std::uint64_t most = std::min((std::uint64_t{1} << 39) / static_cast<std::uint64_t>(std::int64_t{largest} * largest), std::uint64_t{1} << 20);
                const auto weight = static_cast<std::int32_t>(std::min(scale[k] / price(q, v, k), most));
                if (weight == 0)
                    return;
                std::int64_t* const own = a.data() + k * unknowns * columns;
                for (std::size_t r = 0; r < unknowns; ++r) {
                    const std::int32_t times = wide[r] * weight;
                    std::int64_t* const to = own + r * columns;
                    for (std::size_t c = r; c < columns; ++c)
                        to[c] += std::int64_t{times} * wide[c];
                }
            });
        });
        for (std::size_t chunk = 1; chunk < chunks; ++chunk)
            for (std::size_t j = 0; j < sums[0].size(); ++j)
                sums[0][j] += sums[chunk][j];
        sensor_detail::for_each_band(filters, [&](std::size_t k) {
            const auto from = sums[0].begin() + static_cast<std::ptrdiff_t>(k * unknowns * columns);
            std::vector<std::int64_t> a(from, from + static_cast<std::ptrdiff_t>(unknowns * columns));
            for (std::size_t r = 0; r < unknowns; ++r)  // a little more on the diagonal: no tap is needed at any price
                a[r * columns + r] += (a[r * columns + r] >> 20) + 4096;
            std::vector<Real> x;
            if (!solve(a, unknowns, x))
                return;  // keeps the filter it has
            for (std::size_t j = 0; j < n; ++j)
                f.of(channel, k)[j] = static_cast<std::int16_t>(x[j].rounded(kWeightBits, 32767));
            bias[k] = static_cast<std::int32_t>(x[n].rounded(6, 65535 * 64));
        });
        // Every sample to the filter that does best on the three rows of five around it.
        std::vector<std::uint64_t> misses(chunks, 0);
        const bool last = pass + 1 == how.rounds;
        sensor_detail::for_each_band(chunks, [&](std::size_t chunk) {
            const std::size_t begin = begin_of(chunk), end = end_of(chunk);
            std::uint8_t* own = group.data() + chunk * rows * width;
            std::array<std::vector<std::uint32_t>, 3> line;
            for (std::vector<std::uint32_t>& l : line)
                l.assign((width + 4) * filters, 0);
            alignas(64) std::array<std::int16_t, kMaxTaps> v{};
            const auto measure = [&](std::size_t y) {
                std::vector<std::uint32_t>& l = line[y % 3];
                if (y >= height) {
                    std::fill(l.begin(), l.end(), 0);
                    return;
                }
                for (std::size_t x = 0; x < width; ++x) {
                    const std::uint16_t* const q = plane.row(y) + x * channels + channel;
                    gather(q, taps, v.data());
                    for (std::size_t k = 0; k < filters; ++k)
                        l[(x + 2) * filters + k] =
                            static_cast<std::uint32_t>(std::abs((say(f.of(channel, k), v.data(), filled, q[-step], bias[k], highest) >> 2) - q[0] * 16));
                }
            };
            if (begin > 0)
                measure(begin - 1);
            measure(begin);
            std::vector<std::uint32_t> around((width + 4) * filters);
            for (std::size_t y = begin; y < end; ++y) {
                measure(y + 1);
                for (std::size_t j = 0; j < around.size(); ++j)
                    around[j] = line[0][j] + line[1][j] + line[2][j];
                for (std::size_t x = 0; x < width; ++x) {
                    std::uint32_t least = ~std::uint32_t{0};
                    std::size_t best = 0;
                    for (std::size_t k = 0; k < filters; ++k) {
                        std::uint32_t s = 0;
                        for (std::size_t d = 0; d < 5; ++d)
                            s += around[(x + d) * filters + k];
                        if (s < least) {
                            least = s;
                            best = k;
                        }
                    }
                    *own++ = static_cast<std::uint8_t>(best);
                    if (last)
                        misses[chunk] += line[y % 3][(x + 2) * filters + best];
                }
            }
        });
        for (const std::uint64_t m : misses)
            mean += m;
    }
    for (std::size_t k = 0; k < filters; ++k)
        f.bias[channel * filters + k] = bias[k];
    return mean / (width * used);
}

inline Filters train(const Plane& plane, const ImageLayout& layout, const Training& how)
{
    Filters f;
    f.channels = layout.channels;
    f.filters = how.filters;
    f.taps = how.taps;
    f.band_bits = how.band_bits;
    f.weights.assign(f.channels * f.filters * f.stride(), 0);
    f.bias.assign(f.channels * f.filters, 0);
    std::uint64_t mean = 0;
    for (std::size_t c = 0; c < f.channels; ++c)
        mean = std::max(mean, train_channel(plane, layout, c, how, f));
    // The misses are kept in 13 bits: 64 times their mean and more is one size.
    f.miss_shift = std::max(static_cast<int>(std::bit_width(mean)) - 7, 0);
    return f;
}

// ---- the filters in the code ----

// The filters through the binary coder: per weight its size, step by step, by
// how near its tap lies and by the size of the same tap's weight in the
// filter before; its sign; its first bit after the leading one; the rest as it is.
template <bool kDecode> bool code_filters(Filters& f, std::vector<std::uint8_t>* out, std::span<const std::uint8_t> in)
{
    field_detail::CodePort<kDecode> port(out, in);
    std::vector<std::uint32_t> slots(8 * 18 * 32 + 3 * 1024, 0);
    const auto decide = [&](std::size_t slot, int bit) {
        std::uint32_t& s = slots[slot];
        bit = port.code(bit, std::clamp(static_cast<int>((s >> 16) ^ 0x8000), 64, 65536 - 64));
        word_detail::slot_update(s, bit);
        return bit;
    };
    const auto number = [&](std::int32_t v, std::size_t near, int before) {
        const std::uint32_t mag = static_cast<std::uint32_t>(std::abs(v));
        const int size = static_cast<int>(std::bit_width(mag));
        int k = 0;
        while (k < 23 && decide((near * 18 + static_cast<std::size_t>(std::min(before, 17))) * 32 + static_cast<std::size_t>(k), size > k) != 0)
            ++k;
        if (k == 0)
            return 0;
        const std::size_t rest = 8 * 18 * 32;
        const bool minus = decide(rest + near, v < 0) != 0;
        std::uint32_t g = 1;
        for (int j = k - 2; j >= 0; --j) {
            const int bit = static_cast<int>(mag >> j & 1);
            g = g << 1 | static_cast<std::uint32_t>(j == k - 2 ? decide(rest + 1024 + static_cast<std::size_t>(k), bit) : port.code(bit, 32768));
        }
        return minus ? -static_cast<std::int32_t>(g) : static_cast<std::int32_t>(g);
    };
    for (std::size_t c = 0; c < f.channels; ++c)
        for (std::size_t k = 0; k < f.filters; ++k) {
            std::int16_t* const w = f.of(c, k);
            for (std::size_t j = 0; j < f.taps; ++j) {
                const int before = k > 0 ? std::bit_width(static_cast<std::uint32_t>(std::abs(std::int32_t{f.of(c, k - 1)[j]}))) : 17;
                const std::int32_t v = number(w[j], static_cast<std::size_t>(std::min(std::bit_width(j), 6)), before);
                if (v < -32767 || v > 32767)
                    return false;
                w[j] = static_cast<std::int16_t>(v);
            }
            std::int32_t& b = f.bias[c * f.filters + k];
            b = number(b, 7, k > 0 ? std::bit_width(static_cast<std::uint32_t>(std::abs(f.bias[c * f.filters + k - 1]))) : 17);
        }
    if constexpr (!kDecode)
        port.finish();
    return true;
}

// ---- the samples ----

// How often every value came, as sums over ranges (a Fenwick tree).
class Popular {
public:
    explicit Popular(int depth) : values_(std::uint32_t{1} << depth), tree_(values_ + 1, 0) {}
    void add(std::uint32_t v)
    {
        for (std::uint32_t i = v + 1; i <= values_; i += i & (0u - i))
            tree_[i] += kStep;
    }
    // Of the values from `a` up to `b`, never 0.
    std::int64_t in(std::int64_t a, std::int64_t b) const { return below(b) - below(a) + 1; }

private:
    static constexpr std::int64_t kFirst = 2;
    static constexpr std::uint32_t kStep = 8;
    std::int64_t below(std::int64_t v) const
    {
        v = std::clamp<std::int64_t>(v, 0, values_);
        std::int64_t s = v * kFirst;
        for (auto i = static_cast<std::uint32_t>(v); i != 0; i &= i - 1)
            s += tree_[i];
        return s;
    }
    std::uint32_t values_;
    std::vector<std::uint32_t> tree_;
};

// Logarithms: 256 times the natural one, from a table of 4096 steps.
class Logarithm {
public:
    static const Logarithm& get()
    {
        static const Logarithm table;
        return table;
    }
    // 256 ln(a / b), within +-2047; both 1 or more.
    int odds(std::int64_t a, std::int64_t b) const { return std::clamp(of(a) - of(b), -2047, 2047); }

private:
    Logarithm()
    {
        for (std::uint32_t i = 0; i < table_.size(); ++i) {
            // The logarithm of 1 + i / 4096 to base 2 with 20 fractional bits, by squaring.
            std::uint64_t m = std::uint64_t{4096 + i} << 19;  // 31 fractional bits
            std::uint32_t steps = 0;
            if (i == 4096) {
                steps = std::uint32_t{1} << 20;
            } else {
                for (int k = 0; k < 20; ++k) {
                    m = m * m >> 31;
                    steps <<= 1;
                    if (m >> 32 != 0) {
                        m >>= 1;
                        steps |= 1;
                    }
                }
            }
            table_[i] = static_cast<std::int16_t>((std::uint64_t{steps} * kOctave + (std::uint64_t{1} << 27)) >> 28);
        }
    }
    int of(std::int64_t v) const
    {
        const auto u = static_cast<std::uint64_t>(v);
        const int e = static_cast<int>(std::bit_width(u)) - 1;
        const std::uint64_t m = e >= 12 ? u >> (e - 12) : u << (12 - e);
        return static_cast<int>(static_cast<std::uint32_t>(e) * kOctave >> 8) + table_[static_cast<std::size_t>(m - 4096)];
    }
    static constexpr std::uint32_t kOctave = 45426;  // 256 ln 2, with 8 fractional bits
    std::array<std::int16_t, 4097> table_{};
};

// `steps` to a doubling of v + 1.
inline int log_step(std::uint64_t v, int steps)
{
    v += 1;
    const int e = static_cast<int>(std::bit_width(v)) - 1;
    const std::uint64_t m = e >= 8 ? v >> (e - 8) : v << (8 - e);
    return e * steps + static_cast<int>((m - 256) * static_cast<std::uint64_t>(steps) >> 8);
}

// The binary decisions on what is left of a sample: per context two chances,
// one that moves quickly and one that settles, mixed by five sets of weights
// on the finer scale (decision_coding.hpp), and two tables that map what the
// mixing says to what came true.
template <bool kDecode> class Decisions {
public:
    static constexpr std::array<std::size_t, 14> kStates{1024, 1024, 1024, 1024, 512, 1024, 256, 4096, 1296, 4096, 4096, 4096, 2048, 4096};
    static constexpr std::size_t kContexts = kStates.size(), kNodes = 64, kChoices = 64, kSets = 5, kSizes = 256, kPairs = 576;

    std::array<std::size_t, kContexts> context{};  // below kStates
    std::array<std::size_t, kSets> choice{};       // of weights, below kChoices
    std::size_t near = 0, pair = 0;                // the contexts of the two tables, below kSizes and kPairs

    Decisions() : slots_(kFirst[kContexts] * kNodes), last_(kNodes * kSets, 65536 / static_cast<std::int32_t>(kSets))
    {
        for (auto& w : weights_)
            w.set_up(kInputs, kChoices * kNodes, 292);
        by_near_.set_up(kSizes * kNodes);
        by_pair_.set_up(kPairs * kNodes);
    }
    static constexpr std::uint64_t bytes()
    {
        return kFirst[kContexts] * kNodes * sizeof(Slot) + kSets * kChoices * kNodes * (kInputs + 1) * sizeof(std::int16_t) +
               word_detail::FineRefiner::bytes((kSizes + kPairs) * kNodes);
    }
    // `popular`: the logarithm of the odds that the values so far give.
    int code(field_detail::CodePort<kDecode>& port, int bit, std::size_t node, int popular)
    {
        using namespace word_detail;
        alignas(64) std::array<std::int16_t, kInputs> x{};
        std::array<Slot*, kContexts> s;
        for (std::size_t i = 0; i < kContexts; ++i) {
            s[i] = &slots_[(kFirst[i] + context[i]) * kNodes + node];
            x[i * 2] = kStretch12[s[i]->quick >> 4];
            x[i * 2 + 1] = kStretch12[s[i]->slow >> 4];
        }
        x[kContexts * 2] = 256;
        x[kContexts * 2 + 1] = static_cast<std::int16_t>(popular);
        std::int32_t* const last = &last_[node * kSets];
        std::int32_t sum = 0;
        std::array<std::int32_t, kSets> said;
        for (std::size_t k = 0; k < kSets; ++k) {
            said[k] = weights_[k].template mix<kInputs, true>(x.data(), choice[k] * kNodes + node, k == 0 ? nullptr : &weights_[0]);
            sum += (last[k] >> 4) * said[k];
        }
        const int d = std::clamp(sum >> 12, -kFineMost, kFineMost), p = squash22(d);
        const int by_near = by_near_.refine(d, near * kNodes + node), by_pair = by_pair_.refine(d, pair * kNodes + node);
        bit = port.code(bit, std::clamp((p * 2 + by_near + by_pair) >> 8, kFineLeast, 65535 - kFineLeast));
        turn_ = static_cast<std::uint16_t>(turn_ + 0x9E37);
        const int error = bit * 65536 - (p >> 6);
        for (std::size_t k = 0; k < kSets; ++k) {
            weights_[k].template learn<kInputs, true>(x.data(), bit << 12, turn_);
            last[k] = std::clamp(last[k] + ((said[k] * error + 65536) >> 17), -(1 << 19), (1 << 19) - 1);
        }
        by_near_.learn(bit);
        by_pair_.learn(bit);
        const int goal = bit != 0 ? 65535 : 0;
        for (Slot* const q : s) {
            q->quick = static_cast<std::uint16_t>(q->quick + (((goal - q->quick) * kQuick[std::min<std::size_t>(q->seen, kQuick.size() - 1)]) >> 15));
            q->slow = static_cast<std::uint16_t>(q->slow + (((goal - q->slow) * kSlow[q->seen]) >> 15));
            q->seen = static_cast<std::uint16_t>(q->seen + (q->seen < kSlow.size() - 1));
        }
        return bit;
    }

private:
    static constexpr std::size_t kInputs = 32;
    static_assert(kContexts * 2 + 2 <= kInputs);
    static constexpr std::array<std::size_t, kContexts + 1> kFirst = [] {
        std::array<std::size_t, kContexts + 1> r{};
        for (std::size_t i = 0; i < kContexts; ++i)
            r[i + 1] = r[i] + kStates[i];
        return r;
    }();
    struct Slot {
        std::uint16_t quick = 32768, slow = 32768, seen = 0;
    };
    static constexpr std::array<std::int32_t, 61> kQuick = [] {
        std::array<std::int32_t, 61> r{};
        for (int n = 0; n < 61; ++n)
            r[static_cast<std::size_t>(n)] = 65536 / (n < 60 ? n + 3 : 64);
        return r;
    }();
    static constexpr std::array<std::int32_t, 1001> kSlow = [] {
        std::array<std::int32_t, 1001> r{};
        for (int n = 0; n < 1001; ++n)
            r[static_cast<std::size_t>(n)] = 32768 / (n + 2);
        return r;
    }();

    std::vector<Slot> slots_;
    std::array<field_detail::PacedWeights<6, 200>, kSets> weights_;
    std::vector<std::int32_t> last_;
    word_detail::FineRefiner by_near_, by_pair_;
    std::uint16_t turn_ = 0;
};

// What the filters' mean misses by on average, with 6 and 8 fractional bits:
// by which samples around are above it, by the signs of the misses around,
// and by the filter that leads and the brightness.
class Drift {
public:
    static constexpr std::size_t kAbove = 256, kSigns = 729, kSizes = 16, kLevels = 64;

    Drift() : means_(kAbove * kSizes + kSigns * kSizes + kMaxFilters * kLevels) {}
    static constexpr std::uint64_t bytes() { return (kAbove * kSizes + kSigns * kSizes + kMaxFilters * kLevels) * sizeof(Mean); }
    // What to add, with 6 fractional bits.
    std::int32_t look(std::size_t above, std::size_t signs, std::size_t size, std::size_t filter, std::size_t level)
    {
        now_ = {&means_[above * kSizes + size], &means_[(kAbove + signs) * kSizes + size], &means_[(kAbove + kSigns) * kSizes + filter * kLevels + level]};
        std::int64_t sum = 0;
        for (const Mean* const m : now_)
            sum += m->miss;
        return static_cast<std::int32_t>(sum * 43 >> 15);
    }
    void learn(std::int32_t miss)
    {
        const std::int32_t v = std::clamp(miss, -8192, 8191) * 256;
        for (Mean* const m : now_) {
            m->seen += m->seen < 255;
            m->miss += (v - m->miss) / (m->seen + 1);
        }
    }

private:
    struct Mean {
        std::int32_t miss = 0, seen = 0;
    };
    std::vector<Mean> means_;
    std::array<Mean*, 3> now_{};
};

// The samples around whose misses are looked at: rows and pixels away, and what they count.
struct Near {
    int row, column;
    std::uint32_t weight;
};
inline constexpr std::array<Near, 20> kNear{{{0, -1, 9}, {-1, 0, 9}, {-1, -1, 6}, {-1, 1, 6}, {0, -2, 5}, {-2, 0, 5}, {-1, -2, 4}, {-1, 2, 4}, {-2, -1, 4}, {-2, 1, 4},
                                             {-2, 2, 3}, {-2, -2, 3}, {0, -3, 3}, {-3, 0, 3}, {-1, -3, 2}, {-1, 3, 2}, {-3, -1, 2}, {-3, 1, 2}, {-2, -3, 1}, {-2, 3, 1}}};
inline constexpr std::uint32_t kNearWeight = [] {
    std::uint32_t sum = 0;
    for (const Near& n : kNear)
        sum += n.weight;
    return sum;
}();
inline constexpr std::int32_t kMostMiss = 7400;  // a miss is kept up to this: then the sum of the squares fits 32 bits
static_assert(std::uint64_t{kMostMiss} * kMostMiss * kNearWeight + 78 <= UINT32_MAX);

// Codes `rows` rows of samples, or fills them; false for a code that gives a
// sample out of its range.
template <bool kDecode>
bool code_band(const Filters& f, const ImageLayout& layout, std::uint16_t* samples, std::size_t rows, std::vector<std::uint8_t>* out, std::span<const std::uint8_t> in)
{
    constexpr std::size_t kRoom = 3;  // pixels beside a row of misses
    const std::size_t width = layout.width, channels = layout.channels, line = width * channels, filters = f.filters, stride = f.stride();
    const auto highest = static_cast<std::int32_t>((std::uint32_t{1} << layout.depth) - 1);
    const auto step = static_cast<std::ptrdiff_t>(channels);
    const Logarithm& logarithm = Logarithm::get();
    Plane plane(layout, rows);
    const auto up = static_cast<std::ptrdiff_t>(plane.stride());
    std::vector<std::vector<Tap>> taps;
    std::vector<Decisions<kDecode>> models(channels);
    std::vector<Popular> popular(channels, Popular(layout.depth));
    std::vector<Drift> drifts(channels);
    for (std::size_t c = 0; c < channels; ++c)
        taps.push_back(taps_of(channels, c, f.taps, plane.stride()));
    field_detail::CodePort<kDecode> port(out, in);
    // Of the last four rows: every filter's misses in 13 bits, and those of
    // all of them together, with 4 fractional bits.
    const std::size_t kept_line = (width + 2 * kRoom) * channels;
    std::vector<std::int16_t> kept(4 * kept_line * filters, 0);
    std::vector<std::int32_t> left(4 * kept_line, 0);
    alignas(64) std::array<std::int16_t, kMaxTaps> v{};
    std::array<std::int32_t, kMaxFilters> said{};
    alignas(64) std::array<std::uint32_t, kMaxFilters> energy{};
    const std::uint32_t ground = (77u >> (2 * std::min(f.miss_shift, 8))) + 1;
    for (std::size_t y = 0; y < rows; ++y) {
        plane.frame(y);
        std::uint16_t* const row = plane.row(y);
        std::array<std::int16_t*, 4> kept_row;  // this row, the one above, ...
        std::array<std::int32_t*, 4> left_row;
        for (std::size_t d = 0; d < 4; ++d) {
            kept_row[d] = kept.data() + (((y + 4 - d) & 3) * kept_line + kRoom * channels) * filters;
            left_row[d] = left.data() + ((y + 4 - d) & 3) * kept_line + kRoom * channels;
        }
        std::fill_n(kept_row[0] - kRoom * channels * filters, kept_line * filters, std::int16_t{0});
        std::fill_n(left_row[0] - kRoom * channels, kept_line, 0);
        for (std::size_t i = 0; i < line; ++i) {
            const std::size_t c = i % channels;
            const std::uint16_t* const q = row + i;
            gather(q, taps[c], v.data());
            std::int32_t lowest_said = INT32_MAX, highest_said = INT32_MIN;
            for (std::size_t k = 0; k < filters; ++k) {
                said[k] = say(f.of(c, k), v.data(), stride, q[-step], f.bias[c * filters + k], highest);
                lowest_said = std::min(lowest_said, said[k]);
                highest_said = std::max(highest_said, said[k]);
            }
            // How well each did around.
            std::fill_n(energy.begin(), filters, ground);
            std::uint64_t near_misses = 0;
            for (const Near& n : kNear) {
                const std::ptrdiff_t at = static_cast<std::ptrdiff_t>(i) + n.column * step;
                const std::int16_t* const e = kept_row[static_cast<std::size_t>(-n.row)] + at * static_cast<std::ptrdiff_t>(filters);
                for (std::size_t k = 0; k < filters; ++k)
                    energy[k] += static_cast<std::uint32_t>(std::int32_t{e[k]} * e[k]) * n.weight;
                near_misses += static_cast<std::uint64_t>(std::abs(left_row[static_cast<std::size_t>(-n.row)][at])) * n.weight;
            }
            std::uint32_t least = energy[0];
            std::size_t best = 0;
            for (std::size_t k = 1; k < filters; ++k)
                if (energy[k] < least) {
                    least = energy[k];
                    best = k;
                }
            const int cut = std::max(static_cast<int>(std::bit_width(least)) - 20, 0);
            const std::uint32_t top = least >> cut << 12;
            std::int64_t weights = 0, sum = 0;
            for (std::size_t k = 0; k < filters; ++k) {
                const std::uint32_t r = top / (energy[k] >> cut);
                const std::int64_t w = (std::int64_t{r} * r >> 8) * r >> 12;
                weights += w;
                sum += w * said[k];
            }
            const std::int32_t together = std::min(static_cast<std::int32_t>((sum + weights / 2) / weights), highest * 64);
            // Contexts.
            const auto level = [](std::int64_t miss, int steps, int most) { return std::min(most, log_step(static_cast<std::uint64_t>(std::abs(miss)), steps)); };
            const auto at = [](int x) { return static_cast<std::size_t>(x); };
            const auto here = static_cast<std::ptrdiff_t>(i);
            const std::int32_t w = left_row[0][here - step], n = left_row[1][here], nw = left_row[1][here - step], ne = left_row[1][here + step];
            const std::int32_t ww = left_row[0][here - 2 * step], nn = left_row[2][here];
            const auto near_miss = static_cast<std::int64_t>(near_misses / kNearWeight / 2);
            std::size_t above = 0, signs = 0;
            for (const std::ptrdiff_t o : {-step, -up, -up - step, -up + step, -2 * step, -2 * up, -2 * up + step, -up + 2 * step})
                above = above * 2 + (q[o] > together >> 6 ? 1 : 0);
            for (const std::int32_t e : {w, n, nw, ne, ww, nn})
                signs = signs * 3 + (e < -8 ? 0u : e > 8 ? 2u : 1u);
            Drift& drift = drifts[c];
            const std::int32_t mean = std::clamp(together + drift.look(above, signs, at(level(near_miss, 2, 15)), best, at(level(together >> 6, 4, 63))), 0, highest * 64);
            const std::int32_t middle = std::min((mean + 32) >> 6, highest), part = ((mean + 32) & 63) >> 4, finer_part = ((mean + 32) & 63) >> 3;
            const int misses = level(near_miss, 4, 63), finer = level(near_miss, 16, 255), spread = level((highest_said - lowest_said) / 8, 2, 15);
            const int west = level(w / 4, 2, 23), north = level(n / 4, 2, 23);
            const int leads = level(static_cast<std::int64_t>((std::uint64_t{least} << (2 * f.miss_shift)) / 60), 2, 63);
            const int slope = level(std::abs(std::int32_t{q[-step]} - q[-up]) + std::abs(std::int32_t{q[-up]} - q[-up + step]), 4, 63);
            const bool dark = q[-step] == 0 && q[-up] == 0 && q[-up + step] == 0 && q[-up - step] == 0;
            const bool darker = dark && q[-2 * step] == 0 && q[-2 * up] == 0 && q[-up + 2 * step] == 0;
            const std::size_t zero = middle <= 1 ? 1u + (dark ? 1u : 0u) + (darker ? 1u : 0u) : 0u;
            Decisions<kDecode>& m = models[c];
            m.context = {at(misses * 4 + part) + zero * 256,
                         at(misses * 16 + spread),
                         zero != 0 ? 576 + (zero - 1) * 144 + at(std::min(west, 11) * 12 + std::min(north, 11)) : at(west * 24 + north),
                         at(misses / 2 * 32) + (c == 0 ? best : at(level(left_row[0][i - 1] / 4, 2, 31))),
                         at(leads * 4 + part) + (c == 0 ? 0u : 256u),
                         at(level(middle, 2, 31) * 32 + misses / 2),
                         at(slope * 4 + part),
                         at(finer * 8 + finer_part) + (zero != 0 ? 2048u : 0u),
                         signs / 9 * 16 + at(std::min(misses / 3, 15)),
                         at(level(nw / 4, 2, 15) * 256 + level(ne / 4, 2, 15) * 16 + std::min(west, 15)),
                         at(level(ww / 4, 2, 15) * 256 + level(nn / 4, 2, 15) * 16 + std::min(misses / 3, 15)),
                         at(leads * 64 + misses),
                         at(level(middle, 8, 127) * 16 + spread),
                         at(slope * 64 + leads)};
            m.choice = {0, zero != 0 ? 60 + zero : at(std::min(misses, 60)), at(leads), at(std::min(west, 7) * 8 + std::min(north, 7)), at(spread * 4 + part)};
            m.near = at(finer);
            m.pair = at(west * 24 + north);
            // What is left of the sample: its size step by step, its sign, its bits under the leading one.
            std::int32_t miss = kDecode ? 0 : std::int32_t{samples[y * line + i]} - middle;
            const auto size_now = static_cast<std::uint32_t>(std::abs(miss));
            const int size = static_cast<int>(std::bit_width(size_now));
            Popular& values = popular[c];
            int k = 0;
            std::int64_t inside = values.in(middle, middle + 1), inside_wide = 1;
            while (k < layout.depth) {
                const std::int64_t a = std::int64_t{1} << k, b = 2 * a;  // the sizes from a up to b
                int hint = 0;
                std::int64_t next = 0;
                if (k < 12) {
                    next = values.in(middle - b + 1, middle - a + 1) + values.in(middle + a, middle + b);
                    hint = logarithm.odds(next * inside_wide, inside * b);
                }
                if (m.code(port, size > k, static_cast<std::size_t>(k), hint) == 0)
                    break;
                ++k;
                inside = next;
                inside_wide = b;
            }
            if (k > 0) {
                const std::int64_t a = std::int64_t{1} << (k - 1), b = 2 * a;
                const bool minus =
                    m.code(port, miss < 0, 18 + at(std::min(k, 6)), logarithm.odds(values.in(middle - b + 1, middle - a + 1), values.in(middle + a, middle + b))) != 0;
                std::uint32_t g = 1;
                for (int j = k - 2; j >= 0; --j) {
                    const int deep = k - 2 - j;
                    const std::size_t node = deep == 0   ? 25 + at(std::min(k, 10))
                                             : deep == 1 ? 36 + at(std::min(k, 9)) * 2 + (g & 1)
                                                         : 58 + at(std::min(deep, 7) - 2);
                    const std::int64_t from = std::int64_t{g} << (j + 1), half = from + (std::int64_t{1} << j), to = half + (std::int64_t{1} << j);
                    const int hint = minus ? logarithm.odds(values.in(middle - to + 1, middle - half + 1), values.in(middle - half + 1, middle - from + 1))
                                           : logarithm.odds(values.in(middle + half, middle + to), values.in(middle + from, middle + half));
                    g = g << 1 | static_cast<std::uint32_t>(m.code(port, static_cast<int>(size_now >> j & 1), node, hint));
                }
                if constexpr (kDecode)
                    miss = minus ? -static_cast<std::int32_t>(g) : static_cast<std::int32_t>(g);
            }
            const std::int32_t value = middle + miss;
            if constexpr (kDecode) {
                if (value < 0 || value > highest)
                    return false;
                samples[y * line + i] = static_cast<std::uint16_t>(value);
            }
            row[i] = static_cast<std::uint16_t>(value);
            values.add(static_cast<std::uint32_t>(value));
            drift.learn(value * 64 - together);
            left_row[0][i] = mean / 4 - value * 16;
            std::int16_t* const own = kept_row[0] + i * filters;
            for (std::size_t j = 0; j < filters; ++j)
                own[j] = static_cast<std::int16_t>(std::clamp(((said[j] >> 2) - value * 16) >> f.miss_shift, -kMostMiss, kMostMiss));
        }
    }
    if constexpr (!kDecode)
        port.finish();
    return true;
}

// The bands of a picture, and the rows of each; the last may have fewer.
struct Bands {
    std::size_t count = 1, rows = 0;
};
constexpr Bands bands_of(const ImageLayout& layout, int band_bits)
{
    const std::uint64_t samples = std::uint64_t{layout.width} * layout.height * layout.channels, one = std::uint64_t{1} << band_bits;
    const std::uint64_t bands = std::clamp<std::uint64_t>((samples + one / 2) / one, 1, layout.height), rows = (layout.height + bands - 1) / bands;
    return {static_cast<std::size_t>((layout.height + rows - 1) / rows), static_cast<std::size_t>(rows)};
}

// Whether a picture is one that filters are trained for.
inline bool takes(const ImageLayout& layout)
{
    return (layout.depth == 8 || layout.depth == 16) && layout.channels >= 1 && layout.channels <= 4 && layout.width >= 8 && layout.height >= 1 &&
           std::uint64_t{layout.width} * layout.height * layout.channels < std::uint64_t{1} << 31;
}

}  // namespace trained_detail

// The code of an image's samples (as those of encode_image).
inline std::vector<std::uint8_t> encode_trained(std::span<const std::uint16_t> samples, const ImageLayout& layout, const trained_detail::Training& how)
{
    using namespace trained_detail;
    const std::size_t line = std::size_t{layout.width} * layout.channels;
    Filters f;
    {
        Plane plane(layout, layout.height);
        for (std::size_t y = 0; y < layout.height; ++y) {
            std::copy_n(samples.data() + y * line, line, plane.row(y));
            plane.frame(y);
        }
        f = train(plane, layout, how);
    }
    std::vector<std::uint8_t> filters;
    (void)code_filters<false>(f, &filters, {});
    const Bands bands = bands_of(layout, f.band_bits);
    std::vector<std::vector<std::uint8_t>> codes(bands.count);
    sensor_detail::for_each_band(bands.count, [&](std::size_t b) {
        const std::size_t from = b * bands.rows, rows = std::min<std::size_t>(bands.rows, layout.height - from);
        std::vector<std::uint16_t> own(samples.begin() + static_cast<std::ptrdiff_t>(from * line), samples.begin() + static_cast<std::ptrdiff_t>((from + rows) * line));
        (void)code_band<false>(f, layout, own.data(), rows, &codes[b], {});
    });
    std::vector<std::uint8_t> out{static_cast<std::uint8_t>(f.filters - 1), static_cast<std::uint8_t>(f.taps - 1), static_cast<std::uint8_t>(f.miss_shift),
                                  static_cast<std::uint8_t>(f.band_bits)};
    write_varint(out, filters.size());
    out.insert(out.end(), filters.begin(), filters.end());
    for (std::size_t b = 0; b + 1 < bands.count; ++b)
        write_varint(out, codes[b].size());
    for (const std::vector<std::uint8_t>& code : codes)
        out.insert(out.end(), code.begin(), code.end());
    return out;
}

// A code of encode_trained as read: its bands can be decoded in any order,
// side by side.
class TrainedCode {
public:
    // False when the code does not fit the layout.
    bool read(std::span<const std::uint8_t> code, const ImageLayout& layout)
    {
        using namespace trained_detail;
        if (!takes(layout) || code.size() < 5 || code[0] >= kMaxFilters || code[1] >= kMaxTaps || code[2] > 12 || code[3] < kLeastBand || code[3] > kMostBand)
            return false;
        layout_ = layout;
        filters_.channels = layout.channels;
        filters_.filters = std::size_t{code[0]} + 1;
        filters_.taps = std::size_t{code[1]} + 1;
        filters_.miss_shift = code[2];
        filters_.band_bits = code[3];
        filters_.weights.assign(filters_.channels * filters_.filters * filters_.stride(), 0);
        filters_.bias.assign(filters_.channels * filters_.filters, 0);
        std::size_t at = 4;
        std::uint64_t size = 0;
        if (!read_varint(code, at, size) || size > code.size() - at || !code_filters<true>(filters_, nullptr, code.subspan(at, static_cast<std::size_t>(size))))
            return false;
        at += static_cast<std::size_t>(size);
        bands_ = bands_of(layout, filters_.band_bits);
        if (bands_.count - 1 > code.size() - at)
            return false;
        std::vector<std::uint64_t> sizes(bands_.count, 0);
        std::uint64_t all = 0;
        for (std::size_t b = 0; b + 1 < bands_.count; ++b) {
            if (!read_varint(code, at, sizes[b]) || sizes[b] > code.size())
                return false;
            all += sizes[b];
        }
        if (all > code.size() - at)
            return false;
        sizes.back() = code.size() - at - all;
        codes_.clear();
        for (const std::uint64_t s : sizes) {
            codes_.push_back(code.subspan(at, static_cast<std::size_t>(s)));
            at += static_cast<std::size_t>(s);
        }
        return true;
    }
    std::size_t bands() const { return bands_.count; }
    // The samples of a band, and the place of its first sample in the picture.
    std::size_t band_begin(std::size_t band) const { return band * bands_.rows * line(); }
    bool decode(std::size_t band, std::vector<std::uint16_t>& samples) const
    {
        const std::size_t rows = std::min<std::size_t>(bands_.rows, layout_.height - band * bands_.rows);
        samples.assign(rows * line(), 0);
        return trained_detail::code_band<true>(filters_, layout_, samples.data(), rows, nullptr, codes_[band]);
    }

private:
    std::size_t line() const { return std::size_t{layout_.width} * layout_.channels; }

    ImageLayout layout_;
    trained_detail::Filters filters_;
    trained_detail::Bands bands_;
    std::vector<std::span<const std::uint8_t>> codes_;
};

}  // namespace flz::detail
