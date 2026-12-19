// Lossless coding of camera sensor data: 16-bit samples behind a colour filter
// mosaic, either Bayer (2x2 cells, two diagonal cells green) or any pattern of
// red, green and blue repeating every 2 to 8 samples both ways (X-Trans: 6).
//
// The samples are coded row by row. Each sample is predicted from samples
// already coded, by sub-predictions blended with weights that fall with the
// square of each one's errors at the neighbours of the same colour. For Bayer
// (BayerCoder): greens from the nearest greens (the two diagonal neighbours
// above, the greens two places left and up, and blends of them), the other
// colours from the nearest samples of their own colour, alone and corrected by
// the change of the greens beside them. For other patterns (PatternCoder):
// from the nearest samples of the same colour already coded, which differ
// from one place in the pattern to the next: the nearest ones, their means,
// least-squares planes through the nearest 4, 6 and 10, a parallelogram, and
// for red and blue the nearest one corrected by the change of the greens.
// The residual, corrected by the running bias of its context, is coded through
// the range coder of model.hpp: its magnitude through a ValueModel and its sign
// through a counter keyed by the sign before, or, for Bayer with
// kSensorNetworks, with small neural networks (sensor_network.hpp). The
// context is the colour (and for Bayer the row parity, for other patterns
// whether a green has a green beside it), the predicted value in half octaves,
// and the size of the residuals at the neighbours.
//
// A region is cut into bands of whole rows (a multiple of the pattern's
// period) that are coded independently, so both directions run on several
// threads; the bands depend only on the size and the period, so the output
// does not depend on the number of threads.
//
// Stream: a varint with the number of bands, a varint per band with the size
// of its range code, then the range codes in band order.
//
// With SensorLayout::quick the samples are coded by the quick picture coder
// instead (quick_picture.hpp), as a mosaic: a byte with the bits of a sample,
// for each band but the last a varint with the size of its code, then the
// codes. The bands are of two rows or more and of about kQuickBandSamples.
#pragma once

#include <algorithm>
#include <array>
#include <atomic>
#include <bit>
#include <cstdint>
#include <cstdlib>
#include <exception>
#include <future>
#include <span>
#include <thread>
#include <vector>

#include "code_filter.hpp"
#include "model.hpp"
#include "quick_picture.hpp"
#include "sensor_network.hpp"

namespace flz::detail {

// Bits of the layout byte that follows the width of a sensor region in the
// stream. With kSensorPattern, kSensorGreenDiagonal is clear and the period
// and the colours of the pattern follow. With kSensorFuji the region holds
// Fujifilm's lossless compressed data (fuji_coding.hpp) and kSensorBigEndian is
// clear; its header and placing pattern follow. With kSensorCodec the region
// holds data packed or compressed otherwise (raw_codecs.hpp), kSensorBigEndian
// and kSensorFuji are clear, and the codec's byte and its parameters follow.
// With kSensorQuick the samples are coded by the quick picture coder, and
// kSensorPattern is clear and the width even.
// kSensorNetworks, which the encoder sets for every region not coded by the
// quick picture coder and which excludes kSensorQuick, has the residuals coded
// with sensor_network.hpp: by a pair of networks for Bayer and another for
// other patterns.
inline constexpr std::uint8_t kSensorBigEndian = 1;
inline constexpr std::uint8_t kSensorGreenDiagonal = 2;
inline constexpr std::uint8_t kSensorPattern = 4;
inline constexpr std::uint8_t kSensorFuji = 8;
inline constexpr std::uint8_t kSensorCodec = 16;
inline constexpr std::uint8_t kSensorQuick = 32;
inline constexpr std::uint8_t kSensorNetworks = 64;
inline constexpr std::uint32_t kMinPeriod = 2, kMaxPeriod = 8;

struct SensorLayout {
    std::uint64_t width = 0;      // samples per row
    std::uint64_t height = 0;     // rows
    bool big_endian = false;      // byte order of the samples
    bool green_diagonal = false;  // Bayer: greens at (0,0) and (1,1) of each cell; else at (0,1) and (1,0)
    bool pattern = false;         // another pattern: `period` and `colours` say which
    std::uint32_t period = 2;
    std::array<std::uint8_t, kMaxPeriod * kMaxPeriod> colours{};  // row by row: 0 red, 1 green, 2 blue
    bool quick = false;           // coded by the quick picture coder
    bool networks = false;        // Bayer: the residuals are coded with the networks of sensor_network.hpp
};

// Whether the quick picture coder takes a sensor's samples: cells of two by
// two colours, or a pattern of 6 by 6 (X-Trans).
inline bool quick_takes(const SensorLayout& layout)
{
    if (layout.pattern)
        return layout.period == 6 && layout.width / 6 <= UINT32_MAX / 8;
    return layout.width % 2 == 0 && layout.width / 2 <= UINT32_MAX / 4;
}

namespace sensor_detail {

inline constexpr int kPredictors = 10;
static_assert(kPredictors == sensor_network::kPredictions);
inline constexpr int kActivityBuckets = 20;
inline constexpr int kLevels = 12;   // half octaves of the predicted value, the top 12 of 32
inline constexpr int kClasses = 4;   // BayerCoder uses 3, PatternCoder 4 (see their colour classes)
inline constexpr std::size_t kContexts = static_cast<std::size_t>(kClasses) * kLevels * kActivityBuckets;
inline constexpr int kSampleBits = 16;
inline constexpr std::uint64_t kBandSamples = std::uint64_t{1} << 21;  // samples per band, at least
inline constexpr std::uint64_t kMaxBands = 64;

// Buckets of a sum of absolute residuals, about two per octave.
inline int activity_bucket(std::uint32_t a)
{
    int b = 0;
    while (a > 1 && b < kActivityBuckets - 1) {
        a = (a * 181) >> 8;
        ++b;
    }
    return b;
}

// The predicted value in half octaves, the highest kLevels of them.
inline int level_bucket(std::int64_t prediction)
{
    const auto v = static_cast<std::uint64_t>(std::max<std::int64_t>(prediction, 1));
    const int width = std::bit_width(v);
    const int half = width >= 2 ? static_cast<int>((v >> (width - 2)) & 1) : 0;
    return std::clamp(2 * width + half - (2 * kSampleBits - kLevels), 0, kLevels - 1);
}

// Codes the residuals of one band of Bayer samples with adaptive counters
// alone; sensor_network::Residuals does it with the networks.
class CountedResiduals {
public:
    CountedResiduals(std::size_t, std::size_t contexts) : magnitudes_(contexts), signs_(contexts * 3, 255) {}

    template <class Coder>
    bool code(Coder& coder, const sensor_network::Site& site, std::int32_t& residual)
    {
        const std::uint32_t magnitude = magnitudes_.code(coder, site.context, kSampleBits, static_cast<std::uint32_t>(std::abs(residual)));
        if (magnitude == ValueModel::kInvalid)
            return false;
        if (magnitude != 0) {
            const std::size_t s = site.context * 3 + static_cast<std::size_t>(sign_before_);
            const int negative = coder.bit(residual < 0 ? 1 : 0, std::clamp(signs_.p(s), 1, kProbabilityOne - 1));
            signs_.update(s, negative);
            residual = negative ? -static_cast<std::int32_t>(magnitude) : static_cast<std::int32_t>(magnitude);
            sign_before_ = negative ? 2 : 1;
        } else {
            residual = 0;
            sign_before_ = 0;
        }
        return true;
    }

private:
    ValueModel magnitudes_;
    Counters signs_;
    int sign_before_ = 0;
};

// Codes one band of Bayer samples: `rows` rows of `width` samples at
// `samples` (the rows the band holds, read when encoding, written when
// decoding). Returns false when a decoded value does not fit 16 bits.
// Residuals is CountedResiduals or sensor_network::Residuals.
template <class Residuals>
class BayerCoder {
public:
    BayerCoder(std::size_t width, bool green_diagonal)
        : width_(width), green_(green_diagonal ? 1 : 0), coded_(width, kContexts), bias_(kContexts), residuals_(3 * width)
    {
        for (std::vector<std::uint16_t>& e : errors_)
            e.assign(3 * width, 0);
    }

    template <class Coder>
    bool code(Coder& coder, std::uint16_t* samples, std::size_t rows)
    {
        const std::size_t w = width_;
        const auto at = [&](std::size_t y, std::size_t x) -> std::int32_t { return samples[y * w + x]; };
        for (std::size_t y = 0; y < rows; ++y) {
            const std::size_t row = (y % 3) * w, up1 = ((y + 2) % 3) * w, up2 = ((y + 1) % 3) * w;
            for (std::size_t x = 0; x < w; ++x) {
                const bool green = ((x + y + static_cast<std::size_t>(green_)) & 1) == 1;
                const int colour = green ? 0 : 1 + static_cast<int>(y & 1);
                std::array<std::int32_t, kPredictors> p;
                std::int64_t prediction;
                std::uint32_t activity;
                if (y < 2 || x < 4 || x + 3 >= w) {
                    // The edges: the nearest sample of the same colour.
                    prediction = x >= 2 ? at(y, x - 2) : (y >= 2 ? at(y - 2, x) : 0);
                    activity = kActivityBuckets * 4;
                    p.fill(static_cast<std::int32_t>(prediction));
                } else {
                    const std::int32_t w2 = at(y, x - 2), n2 = at(y - 2, x);
                    std::size_t a, b;  // the two diagonal neighbours of the same colour, above
                    if (green) {
                        const std::int32_t nw = at(y - 1, x - 1), ne = at(y - 1, x + 1);
                        p[0] = (nw + ne + 1) >> 1;
                        p[1] = w2;
                        p[2] = n2;
                        p[3] = nw + ne - n2;
                        p[4] = w2 + ne - nw;
                        p[5] = (w2 + n2 + nw + ne + 2) >> 2;
                        p[6] = at(y, x - 1) + w2 - at(y, x - 3);
                        p[7] = y >= 3 ? at(y - 1, x) + n2 - at(y - 3, x) : n2;
                        const std::int32_t eight =
                            nw + ne + w2 + n2 + at(y - 2, x - 2) + at(y - 2, x + 2) + at(y - 1, x - 3) + at(y - 1, x + 3);
                        p[8] = (eight + 4) >> 3;
                        p[9] = (2 * (nw + ne) + w2 + n2 + 3) / 6;
                        a = up1 + x - 1;
                        b = up1 + x + 1;
                    } else {
                        const std::int32_t nw2 = at(y - 2, x - 2), ne2 = at(y - 2, x + 2);
                        // Twice the green here and at the neighbours, from the greens left of and above each.
                        const std::int32_t g = at(y, x - 1) + at(y - 1, x);
                        const std::int32_t gw = at(y, x - 3) + at(y - 1, x - 2);
                        const std::int32_t gn = y >= 3 ? at(y - 2, x - 1) + at(y - 3, x) : g;
                        const std::int32_t gne = y >= 3 ? at(y - 2, x + 1) + at(y - 3, x + 2) : g;
                        const std::int32_t gnw = y >= 3 ? at(y - 2, x - 3) + at(y - 3, x - 2) : g;
                        const std::int32_t w4 = at(y, x - 4), n4 = y >= 4 ? at(y - 4, x) : n2;
                        p[0] = w2 + ((g - gw) >> 1);
                        p[1] = n2 + ((g - gn) >> 1);
                        p[2] = w2;
                        p[3] = n2;
                        p[4] = w2 + n2 - nw2;
                        p[5] = (w2 + ne2 + 1) >> 1;
                        p[6] = ne2 + ((g - gne) >> 1);
                        p[7] = nw2 + ((g - gnw) >> 1);
                        p[8] = (w2 + n2 + nw2 + ne2 + 2) >> 2;
                        p[9] = (2 * (w2 + n2) + nw2 + ne2 + w4 + n4 + 4) >> 3;
                        a = up2 + x - 2;
                        b = up2 + x + 2;
                    }
                    const std::size_t left = row + x - 2, above = up2 + x;
                    std::int64_t sum = 0, total = 0;
                    for (int k = 0; k < kPredictors; ++k) {
                        const std::vector<std::uint16_t>& e = errors_[static_cast<std::size_t>(k)];
                        const std::int64_t error = 1 + e[left] + e[above] + ((e[a] + e[b]) >> 1);
                        const std::int64_t weight = (std::int64_t{1} << 40) / (error * error);
                        sum += weight * p[static_cast<std::size_t>(k)];
                        total += weight;
                    }
                    prediction = (sum + total / 2) / total;
                    activity = 4 * (std::uint32_t{residuals_[left]} + residuals_[above]) +
                               2 * (std::uint32_t{residuals_[a]} + residuals_[b]);
                }
                const std::size_t context =
                    (static_cast<std::size_t>(colour) * kLevels + static_cast<std::size_t>(level_bucket(prediction))) *
                        kActivityBuckets +
                    static_cast<std::size_t>(activity_bucket(activity));
                Bias& bias = bias_[context];
                const std::int64_t corrected =
                    std::clamp<std::int64_t>(prediction + (bias.count != 0 ? bias.sum / bias.count : 0), 0, 65535);
                std::int32_t value = 0, residual = 0;
                if constexpr (Coder::kEncodes) {
                    value = at(y, x);
                    residual = value - static_cast<std::int32_t>(corrected);
                }
                if (!coded_.code(coder, {samples + y * w + x, y, x, colour, context, p.data(), static_cast<std::int32_t>(corrected), activity}, residual))
                    return false;
                if constexpr (!Coder::kEncodes) {
                    value = static_cast<std::int32_t>(corrected) + residual;
                    if (value < 0 || value > 65535)
                        return false;
                    samples[y * w + x] = static_cast<std::uint16_t>(value);
                }
                bias.sum += residual;
                if (++bias.count == 64) {
                    bias.sum /= 2;
                    bias.count = 32;
                }
                for (std::size_t k = 0; k < kPredictors; ++k)
                    errors_[k][row + x] = static_cast<std::uint16_t>(std::min<std::int32_t>(std::abs(value - p[k]), 65535));
                residuals_[row + x] = static_cast<std::uint16_t>(std::min<std::int32_t>(std::abs(residual), 65535));
            }
        }
        return true;
    }

private:
    struct Bias {
        std::int32_t sum = 0, count = 0;
    };

    std::size_t width_;
    int green_;  // 1 when the greens are the cells whose coordinates sum to an even number
    Residuals coded_;
    std::vector<Bias> bias_;
    std::array<std::vector<std::uint16_t>, kPredictors> errors_;  // each sub-prediction's error, three rows
    std::vector<std::uint16_t> residuals_;                          // magnitude of each residual, three rows
};

inline constexpr int kRadius = 6;          // reach of the same-colour neighbours of PatternCoder
inline constexpr int kMargin = kRadius + 1;  // and of the greens beside them
inline constexpr std::size_t kNeighbours = 12;
inline constexpr std::size_t kPlaneNeighbours = 10;  // the neighbours a sample needs to be away from the edges
inline constexpr int kWeightBits = 12;

struct Offset {
    int dy = 0, dx = 0;
};

// Fixed-point weights (summing to 1 << kWeightBits) of the least-squares plane
// through the first `k` offsets, taken at (0, 0); exact integer arithmetic, so
// both directions get the same weights on any machine. The mean when the
// offsets lie on a line.
inline std::vector<std::int64_t> plane_weights(const std::vector<Offset>& s, std::size_t k)
{
    k = std::min(k, s.size());
    std::vector<std::int64_t> w(k, 0);
    if (k == 0)
        return w;
    std::int64_t m[3][3] = {};  // normal matrix of the columns 1, dy, dx
    for (std::size_t i = 0; i < k; ++i) {
        const std::int64_t r[3] = {1, s[i].dy, s[i].dx};
        for (int a = 0; a < 3; ++a)
            for (int b = 0; b < 3; ++b)
                m[a][b] += r[a] * r[b];
    }
    // Row 0 of the inverse of the symmetric matrix: its cofactors over the determinant.
    const std::int64_t c0 = m[1][1] * m[2][2] - m[1][2] * m[2][1];
    const std::int64_t c1 = m[1][2] * m[2][0] - m[1][0] * m[2][2];
    const std::int64_t c2 = m[1][0] * m[2][1] - m[1][1] * m[2][0];
    const std::int64_t det = m[0][0] * c0 + m[0][1] * c1 + m[0][2] * c2;
    const std::int64_t one = std::int64_t{1} << kWeightBits;
    if (k < 3 || det == 0) {
        for (std::int64_t& x : w)
            x = one / static_cast<std::int64_t>(k);
        w[0] += one - one / static_cast<std::int64_t>(k) * static_cast<std::int64_t>(k);
        return w;
    }
    std::int64_t total = 0;
    std::size_t largest = 0;
    for (std::size_t i = 0; i < k; ++i) {
        const std::int64_t n = (c0 + c1 * s[i].dy + c2 * s[i].dx) * one;
        w[i] = n >= 0 ? (n + det / 2) / det : -((-n + det / 2) / det);
        total += w[i];
        if (std::abs(w[i]) > std::abs(w[largest]))
            largest = i;
    }
    w[largest] += one - total;
    return w;
}

// What a place in the pattern knows of its neighbourhood.
struct Phase {
    int colour = 1;
    int colour_class = 0;  // red, blue, green with a green beside it, other green
    std::vector<Offset> same;  // the nearest samples of the same colour already coded, nearest first
    std::vector<std::int64_t> plane4, plane6, plane10;
    int corner = -1;            // index in `same` of same[0] + same[1], when there
    std::vector<Offset> greens;  // greens left, above left, above, above right
};

inline std::vector<Phase> make_phases(const SensorLayout& layout)
{
    const int n = static_cast<int>(layout.period);
    const auto colour_at = [&](int y, int x) {
        return static_cast<int>(layout.colours[static_cast<std::size_t>(((y % n + n) % n) * n + (x % n + n) % n)]);
    };
    std::vector<Phase> phases(static_cast<std::size_t>(n * n));
    for (int py = 0; py < n; ++py)
        for (int px = 0; px < n; ++px) {
            Phase& ph = phases[static_cast<std::size_t>(py * n + px)];
            ph.colour = colour_at(py, px);
            std::vector<std::pair<int, Offset>> found;
            for (int dy = -kRadius; dy <= 0; ++dy)
                for (int dx = -kRadius; dx <= kRadius; ++dx)
                    if ((dy < 0 || dx < 0) && colour_at(py + dy, px + dx) == ph.colour)
                        found.push_back({dy * dy + dx * dx, Offset{dy, dx}});
            std::stable_sort(found.begin(), found.end(), [](const auto& a, const auto& b) { return a.first < b.first; });
            for (std::size_t i = 0; i < found.size() && i < kNeighbours; ++i)
                ph.same.push_back(found[i].second);
            ph.plane4 = plane_weights(ph.same, 4);
            ph.plane6 = plane_weights(ph.same, 6);
            ph.plane10 = plane_weights(ph.same, kPlaneNeighbours);
            if (ph.same.size() >= 2) {
                const Offset c{ph.same[0].dy + ph.same[1].dy, ph.same[0].dx + ph.same[1].dx};
                for (std::size_t i = 0; i < ph.same.size(); ++i)
                    if (ph.same[i].dy == c.dy && ph.same[i].dx == c.dx)
                        ph.corner = static_cast<int>(i);
            }
            for (const Offset o : {Offset{0, -1}, Offset{-1, -1}, Offset{-1, 0}, Offset{-1, 1}})
                if (colour_at(py + o.dy, px + o.dx) == 1)
                    ph.greens.push_back(o);
            const bool beside = !ph.same.empty() && ph.same[0].dy * ph.same[0].dy + ph.same[0].dx * ph.same[0].dx == 1;
            ph.colour_class = ph.colour == 0 ? 0 : ph.colour == 2 ? 1 : beside ? 2 : 3;
        }
    return phases;
}

// The samples the networks see around each place in a pattern, like the
// windows of sensor_network::Residuals for Bayer: the nearest ones of its own
// colour already coded, 25 around a green and 23 around a red or blue, then
// those of the other two colours (around a green 12 reds and 12 blues, around
// a red or blue 18 greens and 8 of the third colour), all within 6 rows above,
// 8 columns to the left and 7 to the right. Where a colour has too few, the
// nearest one stands in for the missing ones.
inline std::vector<sensor_network::Residuals::Window> pattern_windows(const SensorLayout& layout)
{
    using Window = sensor_network::Residuals::Window;
    const int n = static_cast<int>(layout.period);
    const auto colour_at = [&](int y, int x) {
        return static_cast<int>(layout.colours[static_cast<std::size_t>(((y % n + n) % n) * n + (x % n + n) % n)]);
    };
    std::vector<Window> windows(static_cast<std::size_t>(n * n));
    for (int py = 0; py < n; ++py)
        for (int px = 0; px < n; ++px) {
            std::array<std::vector<std::pair<int, sensor_network::Residuals::Offset>>, 3> near;
            for (int dy = -6; dy <= 0; ++dy)
                for (int dx = -8; dx <= 7; ++dx)
                    if (dy < 0 || dx < 0)
                        near[static_cast<std::size_t>(colour_at(py + dy, px + dx))].push_back({dy * dy + dx * dx, {dy, dx}});
            for (auto& list : near)
                std::stable_sort(list.begin(), list.end(), [](const auto& a, const auto& b) { return a.first < b.first; });
            const int colour = colour_at(py, px);
            Window& w = windows[static_cast<std::size_t>(py * n + px)];
            std::size_t k = 0;
            const auto take = [&](int c, std::size_t count) {
                const auto& list = near[static_cast<std::size_t>(c)];
                for (std::size_t i = 0; i < count; ++i)
                    w.offsets[k++] = list.empty() ? sensor_network::Residuals::Offset{0, -1} : list[std::min(i, list.size() - 1)].second;
            };
            if (colour == 1) {
                w.own = 25;
                w.first = {12, 2};
                w.second = {12, 2};
                take(1, 25);
                take(0, 12);
                take(2, 12);
            } else {
                w.own = 23;
                w.first = {18, 3};
                w.second = {8, 2};
                take(colour, 23);
                take(1, 18);
                take(2 - colour, 8);
            }
        }
    return windows;
}

// Codes one band of samples behind any pattern, like BayerCoder; the band
// starts on a row that is a multiple of the period. Residuals is
// CountedResiduals or sensor_network::Residuals.
template <class Residuals>
class PatternCoder {
public:
    PatternCoder(std::size_t width, const SensorLayout& layout)
        : width_(width), period_(layout.period), phases_(make_phases(layout)), coded_(width, kContexts), bias_(kContexts),
          residuals_(static_cast<std::size_t>(kRadius + 1) * width)
    {
        for (std::vector<std::uint16_t>& e : errors_)
            e.assign(static_cast<std::size_t>(kRadius + 1) * width, 0);
        if constexpr (std::is_same_v<Residuals, sensor_network::Residuals>)
            coded_.use_pattern(pattern_windows(layout));
    }

    template <class Coder>
    bool code(Coder& coder, std::uint16_t* samples, std::size_t rows)
    {
        const std::size_t w = width_;
        const auto at = [&](std::size_t y, std::size_t x, const Offset o) -> std::int32_t {
            return samples[(y + static_cast<std::size_t>(static_cast<std::ptrdiff_t>(o.dy))) * w + x + static_cast<std::size_t>(static_cast<std::ptrdiff_t>(o.dx))];
        };
        const auto ring = [&](std::size_t y, std::size_t x, const Offset o) {
            return ((y + kRadius + 1 + static_cast<std::size_t>(static_cast<std::ptrdiff_t>(o.dy))) % (kRadius + 1)) * w + x +
                   static_cast<std::size_t>(static_cast<std::ptrdiff_t>(o.dx));
        };
        const std::size_t margin = kMargin;
        for (std::size_t y = 0; y < rows; ++y) {
            const std::size_t py = y % period_;
            for (std::size_t x = 0; x < w; ++x) {
                const Phase& ph = phases_[py * period_ + x % period_];
                std::array<std::int32_t, kPredictors> p;
                std::int64_t prediction = 0;
                std::uint32_t activity;
                if (y < margin || x < margin || x + margin >= w || ph.same.size() < kPlaneNeighbours) {
                    // The edges: the nearest sample of the same colour inside the band.
                    for (const Offset o : ph.same)
                        if (static_cast<std::ptrdiff_t>(y) + o.dy >= 0 && static_cast<std::ptrdiff_t>(x) + o.dx >= 0 &&
                            static_cast<std::ptrdiff_t>(x) + o.dx < static_cast<std::ptrdiff_t>(w)) {
                            prediction = at(y, x, o);
                            break;
                        }
                    activity = kActivityBuckets * 4;
                    p.fill(static_cast<std::int32_t>(prediction));
                } else {
                    std::array<std::int32_t, kNeighbours> v{};
                    for (std::size_t i = 0; i < ph.same.size(); ++i)
                        v[i] = at(y, x, ph.same[i]);
                    const auto plane = [&](const std::vector<std::int64_t>& weights) {
                        std::int64_t sum = 0;
                        for (std::size_t i = 0; i < weights.size(); ++i)
                            sum += weights[i] * v[i];
                        return static_cast<std::int32_t>((sum + (std::int64_t{1} << (kWeightBits - 1))) >> kWeightBits);
                    };
                    p[0] = v[0];
                    p[1] = v[1];
                    p[2] = (v[0] + v[1] + 1) >> 1;
                    p[3] = (v[0] + v[1] + v[2] + v[3] + 2) >> 2;
                    p[4] = (v[0] + v[1] + v[2] + v[3] + v[4] + v[5] + v[6] + v[7] + 4) >> 3;
                    p[5] = plane(ph.plane4);
                    p[6] = plane(ph.plane6);
                    p[7] = plane(ph.plane10);
                    p[8] = ph.corner >= 0 ? v[0] + v[1] - v[static_cast<std::size_t>(ph.corner)] : p[2];
                    if (ph.colour != 1 && !ph.greens.empty()) {
                        // The greens beside this sample and beside the nearest one, at the same offsets.
                        std::int32_t g = 0, g0 = 0;
                        for (const Offset o : ph.greens) {
                            g += at(y, x, o);
                            g0 += at(y, x, Offset{ph.same[0].dy + o.dy, ph.same[0].dx + o.dx});
                        }
                        p[9] = v[0] + (g - g0) / static_cast<std::int32_t>(ph.greens.size());
                    } else {
                        p[9] = (v[0] + p[5] + 1) >> 1;
                    }
                    const std::size_t i0 = ring(y, x, ph.same[0]), i1 = ring(y, x, ph.same[1]);
                    const std::size_t i2 = ring(y, x, ph.same[2]), i3 = ring(y, x, ph.same[3]);
                    std::int64_t sum = 0, total = 0;
                    for (std::size_t k = 0; k < kPredictors; ++k) {
                        const std::vector<std::uint16_t>& e = errors_[k];
                        const std::int64_t error = 1 + e[i0] + e[i1] + ((e[i2] + e[i3]) >> 1);
                        const std::int64_t weight = (std::int64_t{1} << 40) / (error * error);
                        sum += weight * p[k];
                        total += weight;
                    }
                    prediction = (sum + total / 2) / total;
                    activity = 4 * (std::uint32_t{residuals_[i0]} + residuals_[i1]) + 2 * (std::uint32_t{residuals_[i2]} + residuals_[i3]);
                }
                const std::size_t context =
                    (static_cast<std::size_t>(ph.colour_class) * kLevels + static_cast<std::size_t>(level_bucket(prediction))) *
                        kActivityBuckets +
                    static_cast<std::size_t>(activity_bucket(activity));
                Bias& bias = bias_[context];
                const std::int64_t corrected =
                    std::clamp<std::int64_t>(prediction + (bias.count != 0 ? bias.sum / bias.count : 0), 0, 65535);
                std::int32_t value = 0, residual = 0;
                if constexpr (Coder::kEncodes) {
                    value = samples[y * w + x];
                    residual = value - static_cast<std::int32_t>(corrected);
                }
                const int colour = ph.colour == 1 ? 0 : ph.colour == 0 ? 1 : 2;  // as Site has them: green first
                if (!coded_.code(coder,
                                 {samples + y * w + x, y, x, colour, context, p.data(), static_cast<std::int32_t>(corrected), activity,
                                  static_cast<int>(py * period_ + x % period_)},
                                 residual))
                    return false;
                if constexpr (!Coder::kEncodes) {
                    value = static_cast<std::int32_t>(corrected) + residual;
                    if (value < 0 || value > 65535)
                        return false;
                    samples[y * w + x] = static_cast<std::uint16_t>(value);
                }
                bias.sum += residual;
                if (++bias.count == 64) {
                    bias.sum /= 2;
                    bias.count = 32;
                }
                const std::size_t here = ring(y, x, Offset{});
                for (std::size_t k = 0; k < kPredictors; ++k)
                    errors_[k][here] = static_cast<std::uint16_t>(std::min<std::int32_t>(std::abs(value - p[k]), 65535));
                residuals_[here] = static_cast<std::uint16_t>(std::min<std::int32_t>(std::abs(residual), 65535));
            }
        }
        return true;
    }

private:
    struct Bias {
        std::int32_t sum = 0, count = 0;
    };

    std::size_t width_, period_;
    std::vector<Phase> phases_;
    Residuals coded_;
    std::vector<Bias> bias_;
    std::array<std::vector<std::uint16_t>, kPredictors> errors_;  // each sub-prediction's error, kRadius + 1 rows
    std::vector<std::uint16_t> residuals_;                          // magnitude of each residual, kRadius + 1 rows
};

// The first row of each band: bands of at least kBandSamples samples, a
// multiple of `period` rows each, at most kMaxBands.
inline std::vector<std::uint64_t> band_starts(std::uint64_t width, std::uint64_t height, std::uint64_t period)
{
    const std::uint64_t samples = width * height;
    const std::uint64_t bands = std::clamp<std::uint64_t>(samples / kBandSamples, 1, kMaxBands);
    std::uint64_t rows = (height + bands - 1) / bands;
    rows += (period - rows % period) % period;
    std::vector<std::uint64_t> starts;
    for (std::uint64_t y = 0; y < height; y += rows)
        starts.push_back(y);
    return starts;
}

// Runs fn(i) for i in [0, n) on up to the machine's number of threads. When
// fn throws, the other threads stop taking new work, every thread is waited
// for, and the first exception is thrown again.
template <class F>
void for_each_band(std::size_t n, F&& fn)
{
    const std::size_t threads = std::clamp<std::size_t>(std::thread::hardware_concurrency(), 1, std::max<std::size_t>(n, 1));
    std::atomic<std::size_t> next{0};
    std::vector<std::future<void>> workers;
    for (std::size_t t = 0; t < threads; ++t)
        workers.push_back(std::async(std::launch::async, [&] {
            try {
                for (std::size_t i = next++; i < n; i = next++)
                    fn(i);
            } catch (...) {
                next = n;
                throw;
            }
        }));
    std::exception_ptr error;
    for (std::future<void>& f : workers) {
        try {
            f.get();
        } catch (...) {
            if (!error)
                error = std::current_exception();
        }
    }
    if (error)
        std::rethrow_exception(error);
}

inline std::vector<std::uint16_t> read_samples(std::span<const std::uint8_t> data, bool big_endian)
{
    std::vector<std::uint16_t> samples(data.size() / 2);
    for (std::size_t i = 0; i < samples.size(); ++i) {
        const std::uint8_t a = data[2 * i], b = data[2 * i + 1];
        samples[i] = static_cast<std::uint16_t>(big_endian ? a << 8 | b : b << 8 | a);
    }
    return samples;
}

inline std::uint64_t period_of(const SensorLayout& layout) { return layout.pattern ? layout.period : 2; }

// Codes `rows` rows of one band with the coder of the layout.
template <class Coder>
bool code_band(Coder& coder, const SensorLayout& layout, std::uint16_t* samples, std::size_t rows)
{
    if (layout.pattern) {
        const auto code = [&]<class Residuals>() {
            PatternCoder<Residuals> band(static_cast<std::size_t>(layout.width), layout);
            return band.code(coder, samples, rows);
        };
        return layout.networks ? code.template operator()<sensor_network::Residuals>() : code.template operator()<CountedResiduals>();
    }
    const auto code = [&]<class Residuals>() {
        BayerCoder<Residuals> band(static_cast<std::size_t>(layout.width), layout.green_diagonal);
        return band.code(coder, samples, rows);
    };
    return layout.networks ? code.template operator()<sensor_network::Residuals>() : code.template operator()<CountedResiduals>();
}

// Sum of the absolute differences between samples and the nearest sample of
// the same colour already coded, over every 16th row: small when the layout
// matches the pattern of the data.
inline std::uint64_t alignment_cost(std::span<const std::uint16_t> samples, const SensorLayout& layout)
{
    SensorLayout l = layout;
    if (!l.pattern) {
        l.pattern = true;
        l.period = 2;
        l.colours = {};
        l.colours[0] = l.colours[3] = l.green_diagonal ? 1 : 0;
        l.colours[1] = l.colours[2] = l.green_diagonal ? 0 : 1;
        l.colours[l.green_diagonal ? 1 : 0] = 0;
        l.colours[l.green_diagonal ? 2 : 3] = 2;
    }
    const std::vector<Phase> phases = make_phases(l);
    const std::size_t w = static_cast<std::size_t>(l.width), n = l.period;
    std::uint64_t cost = 0;
    for (std::size_t y = kMargin; y < l.height; y += 16)
        for (std::size_t x = kMargin; x + kMargin < w; ++x) {
            const Phase& ph = phases[(y % n) * n + x % n];
            if (ph.same.empty())
                continue;
            const Offset o = ph.same[0];
            const std::int32_t a = samples[y * w + x];
            const std::int32_t b = samples[(y + static_cast<std::size_t>(static_cast<std::ptrdiff_t>(o.dy))) * w + x +
                                           static_cast<std::size_t>(static_cast<std::ptrdiff_t>(o.dx))];
            cost += static_cast<std::uint64_t>(std::abs(a - b));
        }
    return cost;
}

}  // namespace sensor_detail

// Chooses how the pattern lies on the data: for Bayer which diagonal is green,
// for other patterns the shift (and whether the pattern is turned half way
// round) under which the samples look most like their nearest neighbours of
// the same colour. Files describe their pattern in more than one way; this
// makes the description only a starting point.
inline void align_layout(std::span<const std::uint16_t> samples, SensorLayout& layout)
{
    using namespace sensor_detail;
    SensorLayout best = layout;
    std::uint64_t best_cost = alignment_cost(samples, layout);
    if (!layout.pattern) {
        SensorLayout other = layout;
        other.green_diagonal = !layout.green_diagonal;
        if (alignment_cost(samples, other) < best_cost)
            best = other;
        layout = best;
        return;
    }
    const std::uint32_t n = layout.period;
    for (int turn = 0; turn < 2; ++turn)
        for (std::uint32_t sy = 0; sy < n; ++sy)
            for (std::uint32_t sx = 0; sx < n; ++sx) {
                SensorLayout c = layout;
                for (std::uint32_t y = 0; y < n; ++y)
                    for (std::uint32_t x = 0; x < n; ++x) {
                        std::uint32_t yy = (y + sy) % n, xx = (x + sx) % n;
                        if (turn != 0) {
                            yy = n - 1 - yy;
                            xx = n - 1 - xx;
                        }
                        c.colours[y * n + x] = layout.colours[yy * n + xx];
                    }
                if (c.colours == best.colours)
                    continue;
                const std::uint64_t cost = alignment_cost(samples, c);
                if (cost < best_cost) {
                    best_cost = cost;
                    best = c;
                }
            }
    layout = best;
}

// The same for samples of 2 bytes in the layout's byte order.
inline void align_layout(std::span<const std::uint8_t> data, SensorLayout& layout)
{
    align_layout(sensor_detail::read_samples(data, layout.big_endian), layout);
}

namespace sensor_detail {

inline constexpr std::uint64_t kQuickBandSamples = std::uint64_t{1} << 20;

inline std::vector<std::uint64_t> quick_band_starts(const SensorLayout& layout)
{
    const std::uint64_t bands = std::clamp<std::uint64_t>(layout.width * layout.height / kQuickBandSamples, 1, kMaxBands);
    const std::uint64_t rows = std::max<std::uint64_t>((layout.height + bands - 1) / bands, 1);
    std::vector<std::uint64_t> starts;
    const std::uint64_t period = layout.pattern ? layout.period : 2;
    for (std::uint64_t y = 0; y < layout.height; y += (rows + period - 1) / period * period)
        starts.push_back(y);
    return starts;
}

// The quick coder's picture of `rows` rows of a sensor's samples.
inline QuickLayout quick_layout(const SensorLayout& layout, std::uint64_t rows, int bits)
{
    if (layout.pattern)
        return {static_cast<std::uint32_t>((layout.width + 5) / 6), static_cast<std::uint32_t>(rows), 6, bits, false, layout.colours.data()};
    return {static_cast<std::uint32_t>(layout.width / 2), static_cast<std::uint32_t>(rows), 2, bits, true};
}

inline std::vector<std::uint8_t> encode_quick_samples(const std::vector<std::uint16_t>& samples, const SensorLayout& layout)
{
    const std::vector<std::uint64_t> starts = quick_band_starts(layout);
    const auto width = static_cast<std::size_t>(layout.width);
    const std::size_t padded = layout.pattern ? (width + 5) / 6 * 6 : width;
    std::uint16_t all = 0;
    for (const std::uint16_t v : samples)
        all |= v;
    const int bits = std::max(std::bit_width(static_cast<unsigned>(all)), 2);
    const std::int32_t half = std::int32_t{1} << (bits - 1);
    std::vector<std::vector<std::uint8_t>> codes(starts.size());
    for_each_band(starts.size(), [&](std::size_t i) {
        const std::uint64_t end = i + 1 < starts.size() ? starts[i + 1] : layout.height;
        codes[i] = encode_quick(quick_layout(layout, end - starts[i], bits), [&](std::size_t y, std::int16_t* row) {
            const std::uint16_t* from = samples.data() + (static_cast<std::size_t>(starts[i]) + y) * width;
            for (std::size_t k = 0; k < width; ++k)
                row[k] = static_cast<std::int16_t>(from[k] - half);
            // A pattern's rows end on a whole pixel: copies of the last sample.
            for (std::size_t k = width; k < padded; ++k)
                row[k] = row[width - 1];
        });
    });
    std::vector<std::uint8_t> out{static_cast<std::uint8_t>(bits)};
    for (std::size_t i = 0; i + 1 < codes.size(); ++i)
        write_varint(out, codes[i].size());
    for (const std::vector<std::uint8_t>& code : codes)
        out.insert(out.end(), code.begin(), code.end());
    return out;
}

inline bool decode_quick_samples(std::span<const std::uint8_t> packed, const SensorLayout& layout, std::vector<std::uint16_t>& samples)
{
    if (!quick_takes(layout) || packed.empty() || packed[0] < 2 || packed[0] > 16)
        return false;
    const int bits = packed[0];
    const std::int32_t half = std::int32_t{1} << (bits - 1);
    const std::vector<std::uint64_t> starts = quick_band_starts(layout);
    std::size_t at = 1;
    std::vector<std::uint64_t> sizes(starts.size() - 1);
    for (std::uint64_t& s : sizes)
        if (!read_varint(packed, at, s) || s > packed.size())
            return false;
    std::vector<std::span<const std::uint8_t>> codes;
    for (const std::uint64_t s : sizes) {
        if (s > packed.size() - at)
            return false;
        codes.push_back(packed.subspan(at, static_cast<std::size_t>(s)));
        at += static_cast<std::size_t>(s);
    }
    codes.push_back(packed.subspan(at));
    const auto width = static_cast<std::size_t>(layout.width);
    samples.assign(width * static_cast<std::size_t>(layout.height), 0);
    std::atomic<bool> good{true};
    for_each_band(starts.size(), [&](std::size_t i) {
        const std::uint64_t end = i + 1 < starts.size() ? starts[i + 1] : layout.height;
        if (!decode_quick(codes[i], quick_layout(layout, end - starts[i], bits),
                          [&](std::size_t y, const std::int16_t* row) {
                              std::uint16_t* to = samples.data() + (static_cast<std::size_t>(starts[i]) + y) * width;
                              for (std::size_t k = 0; k < width; ++k)
                                  to[k] = static_cast<std::uint16_t>(row[k] + half);
                          }))
            good = false;
    });
    return good;
}

}  // namespace sensor_detail

// Codes layout.width * layout.height samples.
inline std::vector<std::uint8_t> encode_samples(std::vector<std::uint16_t> samples, const SensorLayout& layout)
{
    using namespace sensor_detail;
    if (layout.quick)
        return encode_quick_samples(samples, layout);
    const std::vector<std::uint64_t> starts = band_starts(layout.width, layout.height, period_of(layout));
    std::vector<std::vector<std::uint8_t>> bands(starts.size());
    for_each_band(starts.size(), [&](std::size_t i) {
        const std::uint64_t end = i + 1 < starts.size() ? starts[i + 1] : layout.height;
        RangeEncoder coder;
        (void)code_band(coder, layout, samples.data() + starts[i] * layout.width, static_cast<std::size_t>(end - starts[i]));
        bands[i] = coder.finish();
    });
    std::vector<std::uint8_t> out;
    write_varint(out, bands.size());
    for (const std::vector<std::uint8_t>& b : bands)
        write_varint(out, b.size());
    for (const std::vector<std::uint8_t>& b : bands)
        out.insert(out.end(), b.begin(), b.end());
    return out;
}

// Codes `data`, layout.width * layout.height samples of 2 bytes.
inline std::vector<std::uint8_t> encode_sensor(std::span<const std::uint8_t> data, const SensorLayout& layout)
{
    return encode_samples(sensor_detail::read_samples(data, layout.big_endian), layout);
}

// Decodes a stream of encode_samples into `samples` (layout.width *
// layout.height); false when the stream does not fit the layout.
inline bool decode_samples(std::span<const std::uint8_t> packed, const SensorLayout& layout, std::vector<std::uint16_t>& samples)
{
    using namespace sensor_detail;
    if (layout.quick)
        return decode_quick_samples(packed, layout, samples);
    const std::vector<std::uint64_t> starts = band_starts(layout.width, layout.height, period_of(layout));
    std::size_t at = 0;
    std::uint64_t count = 0;
    if (!read_varint(packed, at, count) || count != starts.size())
        return false;
    std::vector<std::span<const std::uint8_t>> codes;
    std::vector<std::uint64_t> sizes(starts.size());
    for (std::uint64_t& s : sizes)
        if (!read_varint(packed, at, s) || s > packed.size())
            return false;
    for (const std::uint64_t s : sizes) {
        if (s > packed.size() - at)
            return false;
        codes.push_back(packed.subspan(at, static_cast<std::size_t>(s)));
        at += static_cast<std::size_t>(s);
    }
    if (at != packed.size())
        return false;
    samples.assign(static_cast<std::size_t>(layout.width * layout.height), 0);
    std::vector<char> ok(starts.size(), 0);
    for_each_band(starts.size(), [&](std::size_t i) {
        const std::uint64_t end = i + 1 < starts.size() ? starts[i + 1] : layout.height;
        RangeDecoder coder(codes[i]);
        ok[i] = code_band(coder, layout, samples.data() + starts[i] * layout.width, static_cast<std::size_t>(end - starts[i])) &&
                coder.overrun() == 0;
    });
    return std::find(ok.begin(), ok.end(), 0) == ok.end();
}

// Decodes a stream of encode_sensor into `out` (layout.width * layout.height
// samples of 2 bytes); false when the stream does not fit the layout.
inline bool decode_sensor(std::span<const std::uint8_t> packed, const SensorLayout& layout, std::span<std::uint8_t> out)
{
    std::vector<std::uint16_t> samples;
    if (!decode_samples(packed, layout, samples))
        return false;
    for (std::size_t i = 0; i < samples.size(); ++i) {
        const std::uint16_t v = samples[i];
        out[2 * i] = static_cast<std::uint8_t>(layout.big_endian ? v >> 8 : v);
        out[2 * i + 1] = static_cast<std::uint8_t>(layout.big_endian ? v : v >> 8);
    }
    return true;
}

}  // namespace flz::detail
