// Small neural networks that predict the samples of 8-bit images for the
// image model (image_coding.hpp), in integer arithmetic only, so that every
// machine computes the same probabilities.
//
// There is one network for each of the first three channels in coding order
// (green, red, blue; for grey images the first only). The inputs for the
// channel coded k-th (k = 0, 1, 2) are, all as integers clipped to -127..127:
// for each channel coded so far including this one, the 15 samples of the
// causal window minus that channel's reference at this pixel (0 for samples
// outside the band); the residuals of the channels before this one at this
// pixel (sample minus reference); this channel's reference minus 128; 64 on
// the first row of the band, else 0; 64 in the first column, else 0. The
// reference is the median edge predictor of the left, upper and upper-left
// samples (left missing: the upper one; upper missing: the left one; neither:
// 128). The window is the three samples to the left, the row above from three
// left to three right and the row two up from two left to two right.
//
// Each layer multiplies 8-bit inputs by int8 weights into 32-bit sums, adds a
// bias, scales each sum by an integer multiplier with 24 fractional bits and
// clamps it to 0..255 (the last layer keeps its two sums). Where the
// processor has 8-bit dot products (Arm NEON), the layers use them on inputs
// shifted to -128..127 with the biases corrected to match: the sums are the
// same integers as those of the plain loops, so the code is the same. The outputs are
// the mean of a logistic distribution of the sample, in sixteenths, and the
// index of its scale exp(index / 16 - 3). The probability of any range of
// values follows from the logistic table (linear between its points): the
// probability of value v is the difference of the distribution function at
// v + 1/2 and v - 1/2, with everything below 0 given to 0 and everything above
// the largest value to the largest value.
#pragma once

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <cstring>

#include "pixel_network_weights.hpp"

#if defined(__ARM_NEON) && defined(__ARM_FEATURE_DOTPROD)
#include <arm_neon.h>
#define FLZ_PIXEL_NETWORK_DOT 1
#endif

namespace flz::detail::pixel_network {

namespace w = pixel_network_weights;

inline constexpr int kChannels = 3;
inline constexpr int kWindow = 15;
inline constexpr std::array<std::array<int, 2>, kWindow> kWindowOffsets = {
    {{0, -1}, {0, -2}, {0, -3}, {-1, -3}, {-1, -2}, {-1, -1}, {-1, 0}, {-1, 1}, {-1, 2}, {-1, 3}, {-2, -2}, {-2, -1}, {-2, 0}, {-2, 1}, {-2, 2}}};
inline constexpr int kScales = 145;
inline constexpr int kMaxInputs = (kWindow * kChannels + kChannels - 1 + 3 + 3) / 4 * 4;
inline constexpr int kHidden0 = w::kHidden[0], kHidden1 = w::kHidden[1], kHidden2 = w::kHidden[2];
static_assert(sizeof(w::kHidden) / sizeof(w::kHidden[0]) == 3, "three hidden layers");

constexpr int input_count(int k) { return kWindow * (k + 1) + k + 3; }

// The prediction of a sample: mean in sixteenths, scale index.
struct Prediction {
    std::int32_t mean = 0;
    std::int32_t scale = 0;
};

inline constexpr int round4(int n) { return (n + 3) / 4 * 4; }

// A layer's weights and biases for the evaluation: In inputs (padded to a
// multiple of 4 with zero weights), Out outputs (padded likewise). With dot
// products the weights are grouped by four inputs and four outputs (16 bytes:
// output o's four weights, then output o + 1's, ...) and each bias includes
// 128 times the sum of its weights when the inputs are shifted 8-bit
// activations; otherwise the weights stay input by input.
template <int In, int Out>
struct Layer {
    static constexpr int kIn = round4(In), kOut = round4(Out);
    std::array<std::int8_t, static_cast<std::size_t>(kIn) * kOut> weights{};
    std::array<std::int32_t, kOut> bias{};
    std::array<std::int32_t, kOut> multiplier{};  // of the outputs of a hidden layer
};

template <int In, int Out>
constexpr Layer<In, Out> make_layer(const std::int8_t* weights, const std::int32_t* bias, const std::int64_t* multiplier, bool shifted_inputs)
{
    Layer<In, Out> l;
    for (int o = 0; o < Out && multiplier != nullptr; ++o) {
        if (multiplier[o] <= 0 || multiplier[o] >= (std::int64_t{1} << 24))
            throw "a multiplier does not fit 24 bits";  // stops the compilation of the constant
        l.multiplier[static_cast<std::size_t>(o)] = static_cast<std::int32_t>(multiplier[o]);
    }
    using L = Layer<In, Out>;
    for (int o = 0; o < Out; ++o) {
        std::int32_t sum = 0;
        for (int i = 0; i < In; ++i)
            sum += weights[i * Out + o];
#if FLZ_PIXEL_NETWORK_DOT
        l.bias[static_cast<std::size_t>(o)] = bias[o] + (shifted_inputs ? 128 * sum : 0);
#else
        (void)shifted_inputs;
        (void)sum;
        l.bias[static_cast<std::size_t>(o)] = bias[o];
#endif
    }
    for (int i = 0; i < In; ++i)
        for (int o = 0; o < Out; ++o) {
#if FLZ_PIXEL_NETWORK_DOT
            const int at = ((i / 4) * (L::kOut / 4) + o / 4) * 16 + (o % 4) * 4 + i % 4;
#else
            const int at = i * L::kOut + o;
#endif
            l.weights[static_cast<std::size_t>(at)] = weights[i * Out + o];
        }
    return l;
}

// The 32-bit sums of a layer for inputs `in` (Layer::kIn of them): the
// network inputs, or a hidden layer's activations (`hidden`), shifted by -128
// with dot products, else 0..255 in the int8 bit pattern.
template <int In, int Out>
inline void sums(const Layer<In, Out>& l, const std::int8_t* in, std::int32_t* out, bool hidden)
{
    using L = Layer<In, Out>;
#if FLZ_PIXEL_NETWORK_DOT
    std::array<int32x4_t, L::kOut / 4> acc;
    for (int b = 0; b < L::kOut / 4; ++b)
        acc[static_cast<std::size_t>(b)] = vld1q_s32(&l.bias[static_cast<std::size_t>(4 * b)]);
    for (int g = 0; g < L::kIn / 4; ++g) {
        std::int32_t four;
        std::memcpy(&four, in + 4 * g, 4);
        const int8x16_t a = vreinterpretq_s8_s32(vdupq_n_s32(four));
        const std::int8_t* w = &l.weights[static_cast<std::size_t>(g * (L::kOut / 4) * 16)];
        for (int b = 0; b < L::kOut / 4; ++b)
            acc[static_cast<std::size_t>(b)] = vdotq_s32(acc[static_cast<std::size_t>(b)], vld1q_s8(w + 16 * b), a);
    }
    for (int b = 0; b < L::kOut / 4; ++b)
        vst1q_s32(out + 4 * b, acc[static_cast<std::size_t>(b)]);
    (void)hidden;
#else
    for (int o = 0; o < L::kOut; ++o)
        out[o] = l.bias[static_cast<std::size_t>(o)];
    for (int i = 0; i < L::kIn; ++i) {
        const std::int32_t a = hidden ? std::int32_t{static_cast<std::uint8_t>(in[i])} : std::int32_t{in[i]};
        const std::int8_t* row = &l.weights[static_cast<std::size_t>(i * L::kOut)];
        for (int o = 0; o < L::kOut; ++o)
            out[o] += row[o] * a;
    }
#endif
}

// A hidden layer's outputs 0..255 from its sums, as inputs of the next layer
// (shifted by -128 with dot products, else 0..255 in the int8 bit pattern).
template <int Out>
inline void activations(const std::int32_t* sum, const std::int32_t* multiplier, std::int8_t* out)
{
#if FLZ_PIXEL_NETWORK_DOT
    // (sum * m + 2^23) >> 24 is the rounding doubling high half of sum times
    // m * 2^7: (2 * sum * m * 2^7 + 2^31) >> 32, exactly (m < 2^24).
    static_assert(Out % 8 == 0, "hidden layers of whole vectors");
    for (int o = 0; o < Out; o += 8) {
        int32x4_t v[2];
        for (int h = 0; h < 2; ++h) {
            const int32x4_t m = vshlq_n_s32(vld1q_s32(multiplier + o + 4 * h), 7);
            const int32x4_t scaled = vqrdmulhq_s32(vld1q_s32(sum + o + 4 * h), m);
            v[h] = vsubq_s32(vminq_s32(vmaxq_s32(scaled, vdupq_n_s32(0)), vdupq_n_s32(255)), vdupq_n_s32(128));
        }
        vst1_s8(out + o, vmovn_s16(vcombine_s16(vmovn_s32(v[0]), vmovn_s32(v[1]))));
    }
#else
    for (int o = 0; o < Out; ++o) {
        const std::int64_t v = (std::int64_t{sum[o]} * multiplier[o] + (std::int64_t{1} << 23)) >> 24;
        out[o] = static_cast<std::int8_t>(static_cast<std::uint8_t>(std::clamp<std::int64_t>(v, 0, 255)));
    }
#endif
}

template <int K>
struct Network {
    static constexpr int kIn = input_count(K);
    Layer<kIn, kHidden0> l0;
    Layer<kHidden0, kHidden1> l1;
    Layer<kHidden1, kHidden2> l2;
    Layer<kHidden2, 2> l3;
};

template <int K>
constexpr Network<K> make_network(const std::int8_t* w0, const std::int32_t* b0, const std::int64_t* m0, const std::int8_t* w1, const std::int32_t* b1,
                                  const std::int64_t* m1, const std::int8_t* w2, const std::int32_t* b2, const std::int64_t* m2, const std::int8_t* w3,
                                  const std::int32_t* b3)
{
    return {make_layer<input_count(K), kHidden0>(w0, b0, m0, false), make_layer<kHidden0, kHidden1>(w1, b1, m1, true),
            make_layer<kHidden1, kHidden2>(w2, b2, m2, true), make_layer<kHidden2, 2>(w3, b3, nullptr, true)};
}

inline constexpr Network<0> kNetwork0 = make_network<0>(w::kWeights0_0, w::kBias0_0, w::kMultiplier0_0, w::kWeights0_1, w::kBias0_1, w::kMultiplier0_1,
                                                        w::kWeights0_2, w::kBias0_2, w::kMultiplier0_2, w::kWeights0_3, w::kBias0_3);
inline constexpr Network<1> kNetwork1 = make_network<1>(w::kWeights1_0, w::kBias1_0, w::kMultiplier1_0, w::kWeights1_1, w::kBias1_1, w::kMultiplier1_1,
                                                        w::kWeights1_2, w::kBias1_2, w::kMultiplier1_2, w::kWeights1_3, w::kBias1_3);
inline constexpr Network<2> kNetwork2 = make_network<2>(w::kWeights2_0, w::kBias2_0, w::kMultiplier2_0, w::kWeights2_1, w::kBias2_1, w::kMultiplier2_1,
                                                        w::kWeights2_2, w::kBias2_2, w::kMultiplier2_2, w::kWeights2_3, w::kBias2_3);

template <int K>
inline Prediction evaluate(const Network<K>& n, const std::int8_t* in, std::int64_t mean_multiplier, std::int64_t scale_multiplier,
                           std::int64_t scale_offset, std::int32_t reference)
{
    alignas(16) std::array<std::int32_t, round4(kHidden0)> s;
    alignas(16) std::array<std::int8_t, round4(kHidden0)> a{};
    alignas(16) std::array<std::int8_t, round4(kHidden1)> b{};
    alignas(16) std::array<std::int8_t, round4(kHidden2)> c{};
    sums(n.l0, in, s.data(), false);
    activations<kHidden0>(s.data(), n.l0.multiplier.data(), a.data());
    sums(n.l1, a.data(), s.data(), true);
    activations<kHidden1>(s.data(), n.l1.multiplier.data(), b.data());
    sums(n.l2, b.data(), s.data(), true);
    activations<kHidden2>(s.data(), n.l2.multiplier.data(), c.data());
    sums(n.l3, c.data(), s.data(), true);
    Prediction p;
    p.mean = 16 * reference + static_cast<std::int32_t>((std::int64_t{s[0]} * mean_multiplier + (std::int64_t{1} << 23)) >> 24);
    p.mean = std::clamp(p.mean, -16 * 256, 16 * (256 + 256));
    p.scale = static_cast<std::int32_t>(std::clamp<std::int64_t>((std::int64_t{s[1]} * scale_multiplier + scale_offset) >> 24, 0, kScales - 1));
    return p;
}

// The prediction of the channel coded k-th from its inputs (round4 of
// input_count(k) of them, the padding 0) and its reference.
inline Prediction predict(int k, const std::int8_t* in, std::int32_t reference)
{
    switch (k) {
    case 0:
        return evaluate(kNetwork0, in, w::kMeanMultiplier0, w::kScaleMultiplier0, w::kScaleOffset0, reference);
    case 1:
        return evaluate(kNetwork1, in, w::kMeanMultiplier1, w::kScaleMultiplier1, w::kScaleOffset1, reference);
    default:
        return evaluate(kNetwork2, in, w::kMeanMultiplier2, w::kScaleMultiplier2, w::kScaleOffset2, reference);
    }
}

// A band's rows around the current pixel: the current row and the two
// above (null outside the band), samples interleaved by channel.
struct Rows {
    const std::uint16_t* line;
    const std::uint16_t* above;
    const std::uint16_t* above2;
    std::size_t width, channels, x;

    std::int32_t at(std::size_t cc, int dy, int dx) const
    {
        const std::uint16_t* row = dy == 0 ? line : dy == -1 ? above : above2;
        return row[(x + static_cast<std::size_t>(static_cast<std::ptrdiff_t>(dx))) * channels + cc];
    }
    bool inside(int dy, int dx) const
    {
        const std::ptrdiff_t xx = static_cast<std::ptrdiff_t>(x) + dx;
        return (dy == 0 || (dy == -1 ? above : above2) != nullptr) && xx >= 0 && xx < static_cast<std::ptrdiff_t>(width);
    }
};

// The median edge reference of channel cc at the current pixel.
inline std::int32_t reference(const Rows& r, std::size_t cc)
{
    const std::int32_t W = r.x > 0 ? r.at(cc, 0, -1) : r.above != nullptr ? r.at(cc, -1, 0) : 128;
    const std::int32_t N = r.above != nullptr ? r.at(cc, -1, 0) : W;
    const std::int32_t NW = r.above != nullptr && r.x > 0 ? r.at(cc, -1, -1) : N;
    const std::int32_t lo = std::min(W, N), hi = std::max(W, N);
    return NW >= hi ? lo : NW <= lo ? hi : W + N - NW;
}

inline std::int8_t clip(std::int32_t v) { return static_cast<std::int8_t>(std::clamp(v, -127, 127)); }

// The inputs of a pixel's networks. For each pixel call start(), then
// get(k) for any of the channels in coding order that need a prediction, in
// increasing k; the windows and references of the channels up to k are
// computed once each. The samples of the channels before k at this pixel must
// be in the current row already.
class Inputs {
public:
    void start(const Rows& r, const std::array<std::uint8_t, 4>& channels)
    {
        rows_ = r;
        channels_ = channels;
        done_ = 0;
        interior_ = r.above2 != nullptr && r.x >= 3 && r.x + 3 < r.width;
    }

    // The inputs of the channel coded k-th (round4(input_count(k)) of them;
    // those past input_count(k) meet zero weights) and its reference.
    const std::int8_t* get(int k, std::int32_t& ref)
    {
        for (; done_ <= k; ++done_)
            window(done_);
        switch (k) {
        case 0:
            return finish<0>(ref);
        case 1:
            return finish<1>(ref);
        default:
            return finish<2>(ref);
        }
    }

private:
    // Writes after the windows of the channels up to the K-th the residuals
    // of the channels before it at this pixel, its level and the edge flags.
    template <int K>
    const std::int8_t* finish(std::int32_t& ref)
    {
        static_assert(K < kChannels);
        std::size_t n = static_cast<std::size_t>(kWindow * (K + 1));
        for (std::size_t j = 0; j < static_cast<std::size_t>(K); ++j)
            in_[n++] = clip(rows_.at(channels_[j], 0, 0) - references_[j]);
        ref = references_[static_cast<std::size_t>(K)];
        in_[n++] = clip(ref - 128);
        in_[n++] = static_cast<std::int8_t>(rows_.above == nullptr ? 64 : 0);
        in_[n] = static_cast<std::int8_t>(rows_.x == 0 ? 64 : 0);
        return in_.data();
    }

    // The reference and window differences of the channel coded j-th, at
    // in_[15 * j ...]: they stay there for the channels after it.
    void window(int j)
    {
        const std::size_t cc = channels_[static_cast<std::size_t>(j)];
        const std::int32_t ref = reference(rows_, cc);
        references_[static_cast<std::size_t>(j)] = ref;
        std::int8_t* out = &in_[static_cast<std::size_t>(kWindow * j)];
        if (interior_) {
            const std::size_t c = rows_.channels, x = rows_.x * c + cc;
            const std::uint16_t *l = rows_.line, *a = rows_.above, *b = rows_.above2;
            const std::int32_t v[kWindow] = {l[x - c],     l[x - 2 * c], l[x - 3 * c], a[x - 3 * c], a[x - 2 * c], a[x - c], a[x],    a[x + c],
                                             a[x + 2 * c], a[x + 3 * c], b[x - 2 * c], b[x - c],     b[x],         b[x + c], b[x + 2 * c]};
            for (int i = 0; i < kWindow; ++i)
                out[i] = clip(v[i] - ref);
        } else {
            for (int i = 0; i < kWindow; ++i) {
                const std::array<int, 2>& o = kWindowOffsets[static_cast<std::size_t>(i)];
                out[i] = rows_.inside(o[0], o[1]) ? clip(rows_.at(cc, o[0], o[1]) - ref) : std::int8_t{0};
            }
        }
    }

    Rows rows_{};
    std::array<std::uint8_t, 4> channels_{};
    std::array<std::int32_t, kChannels> references_{};
    alignas(16) std::array<std::int8_t, kMaxInputs> in_{};
    int done_ = 0;
    bool interior_ = false;
};

// The distribution of a sample relative to a coded prediction c: the
// probabilities of residual ranges, as numbers out of 2^31 and more.
class Distribution {
public:
    Distribution(const Prediction& p, std::int32_t c, std::int32_t max) : mean_(p.mean), inverse_(w::kInverseScale[p.scale]), c_(c), max16_(16 * max) {}

    // P(residual == r) out of 2^31.
    std::uint64_t value(std::int64_t r) const { return cdf(16 * (c_ + r) + 8) - cdf(16 * (c_ + r) - 8); }
    // P(|residual| >= m) out of 2^31, m >= 1.
    std::uint64_t at_least(std::int64_t m) const { return (kOne - cdf(16 * (c_ + m) - 8)) + cdf(16 * (c_ - m) + 8); }

private:
    static constexpr std::uint64_t kOne = std::uint64_t{1} << 31;
    static constexpr std::int64_t kRange = std::int64_t{32} << 12;  // z from -32 to 32 with 12 fractional bits

    // The distribution function at x sixteenths.
    std::uint64_t cdf(std::int64_t x) const
    {
        if (x < 0)
            return 0;
        if (x > max16_)
            return kOne;
        const std::int64_t z = std::clamp<std::int64_t>(((x - mean_) * inverse_) >> 8, -kRange, kRange - 1) + kRange;
        const auto i = static_cast<std::size_t>(z >> 6);
        const std::int64_t lo = w::kLogistic[i], hi = w::kLogistic[i + 1];
        return static_cast<std::uint64_t>(lo + (((hi - lo) * (z & 63)) >> 6));
    }

    std::int64_t mean_, inverse_, c_, max16_;
};

// A probability of a 1 bit for the range coder (12 bits) from the
// probabilities of the 1 outcome and of both.
inline int probability(std::uint64_t one, std::uint64_t both, int probability_one)
{
    if (both == 0)
        return probability_one / 2;
    const auto p = static_cast<std::int64_t>((one * static_cast<std::uint64_t>(probability_one) + both / 2) / both);
    return static_cast<int>(std::clamp<std::int64_t>(p, 1, probability_one - 1));
}

}  // namespace flz::detail::pixel_network
