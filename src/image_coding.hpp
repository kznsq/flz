// Lossless coding of images of 1 to 4 channels (grey, grey and alpha, RGB,
// RGBA) with 8- or 16-bit samples, stored pixel by pixel, channel by channel.
//
// Pixels are coded row by row; within a pixel the first channel is green for
// colour images (grey otherwise), then the others in their order. Each
// sample is predicted from the samples of its channel already coded by 12
// sub-predictions blended with weights that fall with the square of each
// one's errors at the neighbours (as for sensor data, sensor_coding.hpp): the
// neighbours left, above, above left and above right, gradients and means of
// them, and for the channels after the first the same neighbours corrected by
// how the first channel changes from them to this pixel. The prediction is
// corrected by the running bias of its context; the residual is coded through
// the range coder of model.hpp: its bit width in unary and the first three
// bits below the leading one, each bit's probability mixed from three
// contexts (the size of the residuals at the neighbours with the texture of
// the neighbours; the residuals left, above and diagonally apart; the spread
// of the sub-predictions with the predicted value; for the channels after
// the first, each with the size of the first channel's residual at this
// pixel), the other bits at even odds, and its sign through a counter keyed by
// the sign before.
//
// For 8-bit images the coder can also take the predictions of the pixel
// networks (pixel_network.hpp) for the first three channels in coding order
// (the first only for grey): each network gives a distribution of the
// sample, and from it the probability of every bit of the residual's code
// (each unary step of the bit width, each of the three modelled bits below
// the leading one, the sign) joins the probabilities mixed for that bit as
// one more input. Other channels (alpha) and 16-bit images are coded as
// above.
//
// Images drawn on a computer repeat small patterns, so a table remembers the
// pixel that last followed each combination of the four neighbours left,
// above left, above and above right. Once the same pixel has followed them
// twice, each of its samples is first offered with one bit, in a context of
// how often it followed them; a sample that differs is coded as above.
//
// An image is cut into bands of whole rows that are coded independently, so
// both directions run on several threads; the bands depend only on the size
// of the image, so the code does not depend on the number of threads.
//
// Code: a varint with the number of bands, a varint per band with the size of
// its range code, then the range codes in band order.
#pragma once

#include <algorithm>
#include <array>
#include <atomic>
#include <cstdint>
#include <cstdlib>
#include <optional>
#include <span>
#include <vector>

#include "code_filter.hpp"
#include "model.hpp"
#include "pixel_network.hpp"
#include "sensor_coding.hpp"

namespace flz::detail {

struct ImageLayout {
    std::uint32_t width = 0, height = 0;
    std::uint8_t channels = 1;  // 1 to 4
    std::uint8_t depth = 8;     // 8 or 16 bits per sample
};

namespace image_detail {

inline constexpr int kPredictors = 12;
inline constexpr int kActivityBuckets = 16;
inline constexpr int kFirstBuckets = 8;    // of the first channel's residual at the pixel
inline constexpr int kTextureBuckets = 6;  // of the differences between the neighbours
inline constexpr std::size_t kContexts = std::size_t{4} * kActivityBuckets * kTextureBuckets * kFirstBuckets;
inline constexpr std::size_t kNeighbourContexts = std::size_t{4} * 8 * 8 * 4;
inline constexpr std::size_t kSpreadContexts = std::size_t{4} * 8 * 8 * kFirstBuckets;
inline constexpr std::size_t kSteps = 18;        // unary steps of a residual's bit width
inline constexpr std::size_t kMantissaNodes = 8;  // the first three bits below the leading one
inline constexpr std::uint64_t kBandSamples = std::uint64_t{1} << 21;       // samples per band, at least
inline constexpr std::uint64_t kMaxBands = 64;
// Small bands, for images of fewer than kSmallBandImage samples, which would
// get under four bands otherwise.
inline constexpr std::uint64_t kSmallBandSamples = std::uint64_t{1} << 19;
inline constexpr std::uint64_t kMaxSmallBands = 12;
inline constexpr std::uint64_t kSmallBandImage = std::uint64_t{1} << 23;

// The weight of a sub-prediction whose errors nearby sum to `error` (1 or
// more): 2^40 / error^2, from a table for the small errors that nearly all
// are.
inline constexpr std::array<std::int64_t, 1024> kWeight = [] {
    std::array<std::int64_t, 1024> w{};
    for (std::size_t e = 1; e < w.size(); ++e)
        w[e] = (std::int64_t{1} << 40) / static_cast<std::int64_t>(e * e);
    return w;
}();

inline std::int64_t weight_of(std::int64_t error)
{
    return error < static_cast<std::int64_t>(kWeight.size()) ? kWeight[static_cast<std::size_t>(error)] : (std::int64_t{1} << 40) / (error * error);
}

inline int activity_bucket(std::uint32_t a)
{
    int b = 0;
    while (a > 1 && b < kActivityBuckets - 1) {
        a = (a * 181) >> 8;
        ++b;
    }
    return b;
}

inline int first_bucket(std::uint32_t r)
{
    return r == 0 ? 0 : std::min(kFirstBuckets - 1, std::bit_width(r));
}

inline int texture_bucket(std::uint32_t t)
{
    return t == 0 ? 0 : std::min(kTextureBuckets - 1, (std::bit_width(t) + 1) / 2);
}

// The order in which a pixel's channels are coded: green first for colour.
inline std::array<std::uint8_t, 4> channel_order(int channels)
{
    if (channels >= 3)
        return {1, 0, 2, 3};
    return {0, 1, 2, 3};
}

// Codes one band of an image: `rows` rows at `samples` (read when encoding,
// written when decoding). Returns false when a decoded value does not fit.
class ImageCoder {
public:
    // `network`: the pixel networks take part (8-bit images only).
    ImageCoder(const ImageLayout& layout, bool network)
        : width_(layout.width), channels_(layout.channels), max_(layout.depth == 16 ? 65535 : 255), bits_(layout.depth),
          network_channels_(network && layout.depth == 8 ? (layout.channels >= 3 ? pixel_network::kChannels : 1) : 0),
          unary_{Counters(kContexts * kSteps, 255), Counters(kNeighbourContexts * kSteps, 255), Counters(kSpreadContexts * kSteps, 255)},
          mantissa_{Counters(kContexts * kSteps * kMantissaNodes, 255), Counters(kNeighbourContexts * kSteps * kMantissaNodes, 255),
                    Counters(kSpreadContexts * kSteps * kMantissaNodes, 255)},
          unary_mix_(4 * kSteps * 4), mantissa_mix_(4 * kSteps * kMantissaNodes), unary_net_mix_(4 * kSteps * 4),
          mantissa_net_mix_(4 * kSteps * kMantissaNodes), sign_net_mix_(4 * 3), signs_(kContexts * 3, 255), matches_(4 * 16 * 4, 255),
          bias_(kContexts)
    {
        const std::size_t row = std::size_t{width_} * channels_;
        for (std::vector<std::uint16_t>& e : errors_)
            e.assign(2 * row, 0);
        residuals_.assign(2 * row, 0);
    }

    template <class Coder>
    bool code(Coder& coder, std::uint16_t* samples, std::size_t rows)
    {
        const std::size_t w = width_, c = channels_, stride = w * c;
        // A table of about one entry per two pixels of the band.
        {
            int bits = 12;
            while (bits < 20 && (std::size_t{1} << bits) < rows * w / 2)
                ++bits;
            seen_.assign(std::size_t{1} << bits, Seen{});
            seen_shift_ = 64 - bits;
        }
        const std::array<std::uint8_t, 4> order = channel_order(static_cast<int>(c));
        const std::size_t first = order[0];
        int sign_before = 0;
        for (std::size_t y = 0; y < rows; ++y) {
            const std::size_t row = (y & 1) * stride, up = ((y + 1) & 1) * stride;
            std::uint16_t* line = samples + y * stride;
            const std::uint16_t* above = y > 0 ? line - stride : nullptr;
            const std::uint16_t* above2 = y > 1 ? line - 2 * stride : nullptr;
            for (std::size_t x = 0; x < w; ++x) {
                std::uint32_t first_residual = 0;
                // The pixel last seen after the same four neighbours (left,
                // above left, above, above right): its value is likely again.
                Seen* seen = nullptr;
                std::uint32_t check = 0;
                bool candidate = false;
                if (x > 0 && y > 0 && x + 1 < w) {
                    std::uint64_t h = 0;
                    for (const std::uint16_t* q : {static_cast<const std::uint16_t*>(line + (x - 1) * c), above + (x - 1) * c, above + x * c, above + (x + 1) * c})
                        for (std::size_t i = 0; i < c; ++i)
                            h = (h + q[i] + 1) * 0x9E3779B97F4A7C15ull;
                    seen = &seen_[static_cast<std::size_t>(h >> seen_shift_)];
                    check = static_cast<std::uint32_t>(h) | 1;
                    candidate = seen->check == check && seen->state > 0;
                }
                bool inputs_started = false;  // the pixel networks' inputs for this pixel
                for (std::size_t k = 0; k < c; ++k) {
                    const std::size_t ch = order[k];
                    // The neighbours, those outside the image taken from the nearest inside.
                    const auto sample = [&](const std::uint16_t* l, std::size_t xx, std::size_t cc) -> std::int32_t { return l[xx * c + cc]; };
                    const auto neighbours = [&](std::size_t cc, std::int32_t& W, std::int32_t& N, std::int32_t& NW, std::int32_t& NE,
                                                std::int32_t& WW, std::int32_t& NN, std::int32_t& NNE) {
                        W = x > 0 ? sample(line, x - 1, cc) : (above ? sample(above, x, cc) : 0);
                        N = above ? sample(above, x, cc) : W;
                        NW = above && x > 0 ? sample(above, x - 1, cc) : N;
                        NE = above && x + 1 < w ? sample(above, x + 1, cc) : N;
                        WW = x > 1 ? sample(line, x - 2, cc) : W;
                        NN = above2 ? sample(above2, x, cc) : N;
                        NNE = above2 && x + 1 < w ? sample(above2, x + 1, cc) : NE;
                    };
                    std::int32_t W, N, NW, NE, WW, NN, NNE;
                    neighbours(ch, W, N, NW, NE, WW, NN, NNE);
                    std::array<std::int32_t, kPredictors> p;
                    p[0] = W;
                    p[1] = N;
                    p[2] = W + N - NW;
                    p[3] = (W + NE + 1) >> 1;
                    p[4] = N + NE - NNE;
                    p[5] = W + NE - N;
                    {
                        const std::int32_t lo = std::min(W, N), hi = std::max(W, N);
                        p[6] = NW >= hi ? lo : NW <= lo ? hi : W + N - NW;
                    }
                    p[7] = (W + N + 1) >> 1;
                    if (k == 0) {
                        p[8] = 2 * N - NN;
                        p[9] = 2 * W - WW;
                        p[10] = (W + N + NW + NE + 2) >> 2;
                        p[11] = (3 * W + 3 * N - 2 * NW + NE - NNE + 2) >> 2;
                    } else {
                        // Corrected by the first channel's change to this pixel.
                        std::int32_t gW, gN, gNW, gNE, gWW, gNN, gNNE;
                        neighbours(first, gW, gN, gNW, gNE, gWW, gNN, gNNE);
                        const std::int32_t g = line[x * c + first];
                        p[8] = W + g - gW;
                        p[9] = N + g - gN;
                        p[10] = W + N - NW + g - (gW + gN - gNW);
                        p[11] = NE + g - gNE;
                    }
                    const std::size_t at = x * c + ch;
                    std::int64_t prediction;
                    if (y == 0 && x == 0) {
                        prediction = k == 0 ? (max_ + 1) / 2 : p[8];
                    } else {
                        const std::size_t left = row + (x > 0 ? at - c : at), top = up + at, top_left = up + (x > 0 ? at - c : at),
                                          top_right = up + (x + 1 < w ? at + c : at);
                        const bool has_top = y > 0;
                        std::int64_t sum = 0, total = 0;
                        for (std::size_t i = 0; i < static_cast<std::size_t>(kPredictors); ++i) {
                            const std::vector<std::uint16_t>& e = errors_[i];
                            const std::int64_t error = 1 + (x > 0 ? e[left] : 0) +
                                                       (has_top ? e[top] + ((e[top_left] + e[top_right]) >> 1) : 0);
                            const std::int64_t weight = weight_of(error);
                            sum += weight * p[i];
                            total += weight;
                        }
                        prediction = (sum + total / 2) / total;
                    }
                    std::uint32_t activity = 0;
                    if (y > 0 || x > 0) {
                        const std::size_t left = row + (x > 0 ? at - c : at), top = up + at;
                        activity = 2 * (x > 0 ? residuals_[left] : 0u) + 2 * (y > 0 ? residuals_[top] : 0u);
                        if (y > 0)
                            activity += residuals_[up + (x > 0 ? at - c : at)] + residuals_[up + (x + 1 < w ? at + c : at)];
                        if (x == 0 || y == 0)
                            activity *= 2;
                    } else {
                        activity = 1u << 12;
                    }
                    const auto texture = static_cast<std::uint32_t>(std::abs(W - NW) + std::abs(N - NW) + std::abs(N - NE));
                    const std::size_t context =
                        ((k * kActivityBuckets + static_cast<std::size_t>(activity_bucket(activity))) * kTextureBuckets +
                         static_cast<std::size_t>(texture_bucket(texture))) *
                            kFirstBuckets +
                        static_cast<std::size_t>(k == 0 ? 0 : first_bucket(first_residual));
                    Bias& bias = bias_[context];
                    const std::int64_t corrected = std::clamp<std::int64_t>(prediction + (bias.count != 0 ? bias.sum / bias.count : 0), 0, max_);
                    std::int32_t value = 0, residual = 0;
                    if constexpr (Coder::kEncodes) {
                        value = line[at];
                        residual = value - static_cast<std::int32_t>(corrected);
                    }
                    // The other two contexts: the residuals left, above and
                    // diagonally apart; the spread of the sub-predictions with
                    // the predicted value.
                    const auto r_at = [&](std::size_t pos) { return static_cast<std::uint32_t>(residuals_[pos]); };
                    const std::uint32_t rw = x > 0 ? r_at(row + at - c) : 0, rn = y > 0 ? r_at(up + at) : 0,
                                        rd = y > 0 ? r_at(up + (x > 0 ? at - c : at)) + r_at(up + (x + 1 < w ? at + c : at)) : 0;
                    const auto b8 = [](std::uint32_t v) { return static_cast<std::size_t>(std::min(7, std::bit_width(v))); };
                    std::int32_t lo = p[0], hi = p[0];
                    for (std::size_t i = 1; i < 8; ++i) {
                        lo = std::min(lo, p[i]);
                        hi = std::max(hi, p[i]);
                    }
                    const std::size_t neighbour_context = ((k * 8 + b8(rw)) * 8 + b8(rn)) * 4 + std::min<std::size_t>(b8(rd), 3);
                    const std::size_t spread_context =
                        ((k * 8 + b8(static_cast<std::uint32_t>(hi - lo))) * 8 + static_cast<std::size_t>(corrected * 8 / (max_ + 1))) * kFirstBuckets +
                        static_cast<std::size_t>(k == 0 ? 0 : first_bucket(first_residual));
                    // Whether the sample is the one the neighbourhood saw last.
                    bool matched = false;
                    if (candidate) {
                        const std::int32_t expected = (seen->pixel >> (16 * ch)) & 0xFFFF;
                        const std::size_t slot = (k * 16 + seen->state) * 4 + std::min<std::size_t>(static_cast<std::size_t>(activity_bucket(activity)) / 4, 3);
                        const int hit = coder.bit(Coder::kEncodes ? value == expected : 0, std::clamp(matches_.p(slot), 1, kProbabilityOne - 1));
                        matches_.update(slot, hit);
                        if (hit) {
                            matched = true;
                            value = expected;
                            residual = value - static_cast<std::int32_t>(corrected);
                            sign_before = residual < 0 ? 2 : residual > 0 ? 1 : 0;
                            if constexpr (!Coder::kEncodes)
                                line[at] = static_cast<std::uint16_t>(value);
                        } else {
                            candidate = false;
                        }
                    }
                    if (!matched) {
                        // The network's distribution of the sample, for the
                        // channels it predicts.
                        std::optional<pixel_network::Distribution> net;
                        if (k < network_channels_) {
                            if (!inputs_started) {
                                inputs_.start({line, above, above2, w, c, x}, order);
                                inputs_started = true;
                            }
                            std::int32_t reference = 0;
                            const std::int8_t* in = inputs_.get(static_cast<int>(k), reference);
                            net.emplace(pixel_network::predict(static_cast<int>(k), in, reference), static_cast<std::int32_t>(corrected), max_);
                        }
                        const std::uint32_t magnitude = this->magnitude(coder, k, static_cast<std::size_t>(activity_bucket(activity)),
                                                                        {context, neighbour_context, spread_context},
                                                                        static_cast<std::uint32_t>(std::abs(residual)), net ? &*net : nullptr);
                        if (magnitude != 0) {
                            const std::size_t s = context * 3 + static_cast<std::size_t>(sign_before);
                            int q = std::clamp(signs_.p(s), 1, kProbabilityOne - 1);
                            if (net) {
                                const std::uint64_t positive = net->value(magnitude), negative = net->value(-static_cast<std::int64_t>(magnitude));
                                q = sign_net_mix_.p(k * 3 + static_cast<std::size_t>(sign_before),
                                                    {q, pixel_network::probability(negative, positive + negative, kProbabilityOne)});
                            }
                            const int negative = coder.bit(residual < 0 ? 1 : 0, q);
                            if (net)
                                sign_net_mix_.update(negative);
                            signs_.update(s, negative);
                            residual = negative ? -static_cast<std::int32_t>(magnitude) : static_cast<std::int32_t>(magnitude);
                            sign_before = negative ? 2 : 1;
                        } else {
                            residual = 0;
                            sign_before = 0;
                        }
                        if constexpr (!Coder::kEncodes) {
                            value = static_cast<std::int32_t>(corrected) + residual;
                            if (value < 0 || value > max_)
                                return false;
                            line[at] = static_cast<std::uint16_t>(value);
                        }
                    }
                    bias.sum += residual;
                    if (++bias.count == 64) {
                        bias.sum /= 2;
                        bias.count = 32;
                    }
                    for (std::size_t i = 0; i < static_cast<std::size_t>(kPredictors); ++i)
                        errors_[i][row + at] = static_cast<std::uint16_t>(std::min<std::int32_t>(std::abs(value - p[i]), 65535));
                    const auto magnitude_now = static_cast<std::uint32_t>(std::abs(residual));
                    residuals_[row + at] = static_cast<std::uint16_t>(std::min<std::uint32_t>(magnitude_now, 65535));
                    if (k == 0)
                        first_residual = magnitude_now;
                }
                if (seen != nullptr) {
                    std::uint64_t pixel = 0;
                    for (std::size_t i = 0; i < c; ++i)
                        pixel |= std::uint64_t{line[x * c + i]} << (16 * i);
                    if (seen->check == check && seen->pixel == pixel) {
                        seen->state = static_cast<std::uint8_t>(std::min(seen->state + 1, 15));
                    } else {
                        seen->check = check;
                        seen->pixel = pixel;
                        seen->state = 0;
                    }
                }
            }
        }
        // The table belongs to the band; a coder that follows this one (a
        // copy of it) makes its own.
        seen_ = {};
        return true;
    }

private:
    struct Bias {
        std::int32_t sum = 0, count = 0;
    };

    // Codes the magnitude of a residual: its bit width in unary, then the
    // bits below the leading one, the first three each mixed from the three
    // contexts (and the network's distribution `net` when there is one), the
    // rest at even odds.
    template <class Coder>
    std::uint32_t magnitude(Coder& coder, std::size_t k, std::size_t activity, const std::array<std::size_t, 3>& contexts, std::uint32_t value,
                            const pixel_network::Distribution* net)
    {
        const int width = std::bit_width(value);
        // With the network: P(|residual| >= 2^(e-1)) (all for e == 0) and
        // P(|residual| >= 2^e), out of 2^31.
        std::uint64_t here = std::uint64_t{1} << 31, wider = 0;
        bool stopped = false;
        int e = 0;
        for (; e < bits_; ++e) {
            const auto step = static_cast<std::size_t>(e);
            std::array<int, 3> p;
            for (std::size_t i = 0; i < 3; ++i)
                p[i] = unary_[i].p(contexts[i] * kSteps + step);
            const std::size_t set = (k * kSteps + step) * 4 + std::min<std::size_t>(activity / 4, 3);
            int q, bit;
            if (net != nullptr) {
                // P(width > e) given width >= e.
                wider = net->at_least(std::int64_t{1} << e);
                q = unary_net_mix_.p(set, {p[0], p[1], p[2], pixel_network::probability(wider, here, kProbabilityOne)});
                bit = coder.bit(width > e, q);
                unary_net_mix_.update(bit);
                if (bit)
                    here = wider;
            } else {
                q = unary_mix_.p(set, p);
                bit = coder.bit(width > e, q);
                unary_mix_.update(bit);
            }
            for (std::size_t i = 0; i < 3; ++i)
                unary_[i].update(contexts[i] * kSteps + step, bit);
            if (!bit) {
                stopped = true;
                break;
            }
        }
        if (e == 0)
            return 0;
        // With the network: P(|residual| >= the lowest magnitude left) and
        // P(|residual| > the highest), out of 2^31.
        std::uint64_t at_low = here, above_high = 0;
        if (net != nullptr)
            above_high = stopped ? wider : net->at_least(std::int64_t{1} << e);
        std::uint32_t v = 1;
        std::size_t node = 1;
        for (int i = e - 2; i >= 0; --i) {
            int bit;
            if (node < kMantissaNodes) {
                const std::size_t slot = static_cast<std::size_t>(e) * kMantissaNodes + node;
                std::array<int, 3> p;
                for (std::size_t j = 0; j < 3; ++j)
                    p[j] = mantissa_[j].p(contexts[j] * kSteps * kMantissaNodes + slot);
                const std::size_t set = (k * kSteps + static_cast<std::size_t>(e)) * kMantissaNodes + node;
                if (net != nullptr) {
                    // The magnitudes left are v followed by i + 1 more bits; a 1 bit keeps the upper half.
                    const std::uint64_t at_middle = net->at_least((std::int64_t{v} * 2 + 1) << i);
                    const int q = mantissa_net_mix_.p(set, {p[0], p[1], p[2], pixel_network::probability(at_middle - above_high, at_low - above_high, kProbabilityOne)});
                    bit = coder.bit(static_cast<int>((value >> i) & 1), q);
                    mantissa_net_mix_.update(bit);
                    (bit ? at_low : above_high) = at_middle;
                } else {
                    const int q = mantissa_mix_.p(set, p);
                    bit = coder.bit(static_cast<int>((value >> i) & 1), q);
                    mantissa_mix_.update(bit);
                }
                for (std::size_t j = 0; j < 3; ++j)
                    mantissa_[j].update(contexts[j] * kSteps * kMantissaNodes + slot, bit);
                node = node << 1 | static_cast<std::size_t>(bit);
            } else {
                bit = coder.bit(static_cast<int>((value >> i) & 1), kProbabilityOne / 2);
            }
            v = v << 1 | static_cast<std::uint32_t>(bit);
        }
        return v;
    }

    std::uint32_t width_, channels_;
    std::int32_t max_;
    int bits_;
    std::size_t network_channels_;  // channels in coding order the networks predict
    std::array<Counters, 3> unary_, mantissa_;
    Mixer<3> unary_mix_, mantissa_mix_;
    Mixer<4> unary_net_mix_, mantissa_net_mix_;  // with the network's probability
    Mixer<2> sign_net_mix_;
    pixel_network::Inputs inputs_;
    // A pixel seen after a neighbourhood: its samples, 16 bits each, a check
    // of the neighbourhood's hash, and how often it came again.
    struct Seen {
        std::uint64_t pixel = 0;
        std::uint32_t check = 0;
        std::uint8_t state = 0;
    };

    Counters signs_, matches_;
    std::vector<Seen> seen_;
    int seen_shift_ = 64;
    std::vector<Bias> bias_;
    std::array<std::vector<std::uint16_t>, kPredictors> errors_;  // each sub-prediction's error, two rows
    std::vector<std::uint16_t> residuals_;                          // magnitude of each residual, two rows
};

// The first row of each band: bands of at least kBandSamples samples, at
// most kMaxBands; or, with `small_bands`, of at least kSmallBandSamples, at
// most kMaxSmallBands. Small bands after the first follow the first: their
// models start as the first band left them (a copy of its coder), which
// keeps the cost of many bands in a small image low.
inline std::vector<std::uint32_t> band_starts(const ImageLayout& layout, bool small_bands)
{
    const std::uint64_t samples = std::uint64_t{layout.width} * layout.height * layout.channels;
    const std::uint64_t bands = std::clamp<std::uint64_t>(samples / (small_bands ? kSmallBandSamples : kBandSamples), 1,
                                                          std::min<std::uint64_t>(small_bands ? kMaxSmallBands : kMaxBands, layout.height));
    std::vector<std::uint32_t> starts;
    for (std::uint64_t i = 0; i < bands; ++i)
        starts.push_back(static_cast<std::uint32_t>(layout.height * i / bands));
    return starts;
}

}  // namespace image_detail

// Whether small bands give an image more bands: one of two bands or more and
// of fewer than kSmallBandImage samples.
inline bool takes_small_bands(const ImageLayout& layout)
{
    const std::uint64_t samples = std::uint64_t{layout.width} * layout.height * layout.channels;
    return samples < image_detail::kSmallBandImage && image_detail::band_starts(layout, true).size() > 1;
}

// The code of an image's samples (layout.width * layout.height *
// layout.channels of them, pixel by pixel); `network`: with the pixel
// networks; `small_bands`: in more and smaller bands that follow the first,
// which unpack faster on many threads (decode with the same choices).
inline std::vector<std::uint8_t> encode_image(std::span<const std::uint16_t> samples, const ImageLayout& layout, bool network, bool small_bands = false)
{
    using namespace image_detail;
    const std::vector<std::uint32_t> starts = band_starts(layout, small_bands);
    const std::size_t stride = std::size_t{layout.width} * layout.channels;
    std::vector<std::vector<std::uint8_t>> bands(starts.size());
    const auto code_band = [&](std::size_t i, ImageCoder band) {
        const std::uint32_t end = i + 1 < starts.size() ? starts[i + 1] : layout.height;
        RangeEncoder coder;
        (void)band.code(coder, const_cast<std::uint16_t*>(samples.data()) + starts[i] * stride, end - starts[i]);
        bands[i] = coder.finish();
        return band;
    };
    if (small_bands) {
        const ImageCoder first = code_band(0, ImageCoder(layout, network));
        sensor_detail::for_each_band(starts.size() - 1, [&](std::size_t i) { (void)code_band(i + 1, first); });
    } else {
        sensor_detail::for_each_band(starts.size(), [&](std::size_t i) { (void)code_band(i, ImageCoder(layout, network)); });
    }
    std::vector<std::uint8_t> out;
    write_varint(out, bands.size());
    for (const std::vector<std::uint8_t>& b : bands)
        write_varint(out, b.size());
    for (const std::vector<std::uint8_t>& b : bands)
        out.insert(out.end(), b.begin(), b.end());
    return out;
}

// Decodes a code of encode_image made with the same `network` and
// `small_bands` choices into `samples`; false when it does not fit.
inline bool decode_image(std::span<const std::uint8_t> code, const ImageLayout& layout, std::span<std::uint16_t> samples, bool network,
                         bool small_bands = false)
{
    using namespace image_detail;
    const std::vector<std::uint32_t> starts = band_starts(layout, small_bands);
    const std::size_t stride = std::size_t{layout.width} * layout.channels;
    if (samples.size() != stride * layout.height)
        return false;
    std::size_t at = 0;
    std::uint64_t count = 0;
    if (!read_varint(code, at, count) || count != starts.size())
        return false;
    std::vector<std::uint64_t> sizes(starts.size());
    for (std::uint64_t& s : sizes)
        if (!read_varint(code, at, s) || s > code.size())
            return false;
    std::vector<std::span<const std::uint8_t>> codes;
    for (const std::uint64_t s : sizes) {
        if (s > code.size() - at)
            return false;
        codes.push_back(code.subspan(at, static_cast<std::size_t>(s)));
        at += static_cast<std::size_t>(s);
    }
    if (at != code.size())
        return false;
    std::atomic<bool> good{true};
    const auto code_band = [&](std::size_t i, ImageCoder band) {
        const std::uint32_t end = i + 1 < starts.size() ? starts[i + 1] : layout.height;
        RangeDecoder coder(codes[i]);
        if (!band.code(coder, samples.data() + starts[i] * stride, end - starts[i]) || coder.overrun() != 0)
            good = false;
        return band;
    };
    if (small_bands) {
        const ImageCoder first = code_band(0, ImageCoder(layout, network));
        if (good)
            sensor_detail::for_each_band(starts.size() - 1, [&](std::size_t i) { (void)code_band(i + 1, first); });
    } else {
        sensor_detail::for_each_band(starts.size(), [&](std::size_t i) { (void)code_band(i, ImageCoder(layout, network)); });
    }
    return good;
}

}  // namespace flz::detail
