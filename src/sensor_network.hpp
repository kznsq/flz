// Neural networks in the sensor coders of sensor_coding.hpp.
//
// Two small networks, one for the greens and one for the reds and blues
// (a pair for Bayer mosaics and a pair for X-Trans and other patterns),
// refine FLZ's own prediction of a sample. Their inputs are differences between
// samples already coded and the prediction (or the mean of their own colour),
// what the prediction missed at the neighbours, all divided by the size the
// residual is expected to have, and the outputs of two linear predictors that
// learn while coding. Their outputs are a correction of the prediction, the
// spread and the share of the normal distribution in a mixture with a logistic
// one. The residual is then coded with the mixture's probabilities: its size in
// steps of a factor of two and its sign in a mix with adaptive counters, the
// digits of its size by them alone.
//
// Everything is computed in integers (int8 weights, 8-bit activations, as in
// pixel_network.hpp), so every machine gets the same numbers.
#pragma once

#include <algorithm>
#include <array>
#include <bit>
#include <cstdint>
#include <cstdlib>
#include <optional>
#include <vector>

#include "model.hpp"
#include "pixel_network.hpp"
#include "sensor_network_pattern_weights.hpp"
#include "sensor_network_weights.hpp"

namespace flz::detail::sensor_network {

namespace w = sensor_network_weights;
namespace pw = sensor_network_pattern_weights;
using pixel_network::activations;
using pixel_network::Layer;
using pixel_network::make_layer;
using pixel_network::round4;
using pixel_network::sums;

inline constexpr int kInputs = w::kInputs, kOutputs = 3;
inline constexpr int kHidden0 = w::kHidden[0], kHidden1 = w::kHidden[1], kHidden2 = w::kHidden[2];
static_assert(pw::kInputs == kInputs && pw::kHidden[0] == kHidden0 && pw::kHidden[1] == kHidden1 && pw::kHidden[2] == kHidden2);
inline constexpr int kDifferences = 76;     // the first inputs, which the linear predictors see
inline constexpr int kLinearPredictors = 2;

struct Network {
    Layer<kInputs, kHidden0> l0;
    Layer<kHidden0, kHidden1> l1;
    Layer<kHidden1, kHidden2> l2;
    Layer<kHidden2, kOutputs> l3;
};

constexpr Network make_network(const std::int8_t* w0, const std::int32_t* b0, const std::int64_t* m0, const std::int8_t* w1,
                               const std::int32_t* b1, const std::int64_t* m1, const std::int8_t* w2, const std::int32_t* b2,
                               const std::int64_t* m2, const std::int8_t* w3, const std::int32_t* b3)
{
    return {make_layer<kInputs, kHidden0>(w0, b0, m0, false), make_layer<kHidden0, kHidden1>(w1, b1, m1, true),
            make_layer<kHidden1, kHidden2>(w2, b2, m2, true), make_layer<kHidden2, kOutputs>(w3, b3, nullptr, true)};
}

// The networks of Bayer mosaics and of other patterns, each green, then red and blue.
inline constexpr Network kNetworks[2][2] = {
    {make_network(w::kWeights0_0, w::kBias0_0, w::kMultiplier0_0, w::kWeights0_1, w::kBias0_1, w::kMultiplier0_1, w::kWeights0_2,
                  w::kBias0_2, w::kMultiplier0_2, w::kWeights0_3, w::kBias0_3),
     make_network(w::kWeights1_0, w::kBias1_0, w::kMultiplier1_0, w::kWeights1_1, w::kBias1_1, w::kMultiplier1_1, w::kWeights1_2,
                  w::kBias1_2, w::kMultiplier1_2, w::kWeights1_3, w::kBias1_3)},
    {make_network(pw::kWeights0_0, pw::kBias0_0, pw::kMultiplier0_0, pw::kWeights0_1, pw::kBias0_1, pw::kMultiplier0_1, pw::kWeights0_2,
                  pw::kBias0_2, pw::kMultiplier0_2, pw::kWeights0_3, pw::kBias0_3),
     make_network(pw::kWeights1_0, pw::kBias1_0, pw::kMultiplier1_0, pw::kWeights1_1, pw::kBias1_1, pw::kMultiplier1_1, pw::kWeights1_2,
                  pw::kBias1_2, pw::kMultiplier1_2, pw::kWeights1_3, pw::kBias1_3)}};
inline constexpr const std::int64_t* kOutputMultipliers[2][2] = {{w::kOutputMultiplier0, w::kOutputMultiplier1},
                                                                  {pw::kOutputMultiplier0, pw::kOutputMultiplier1}};

// 8 log2(v), linear between the powers of two, for v >= 1.
inline int log8(std::uint64_t v)
{
    v |= v == 0;
    const int n = std::bit_width(v) - 1;
    return 8 * n + static_cast<int>((v << 3 >> n) & 7);
}

// The distribution of a sample around `centre`.
class Distribution {
public:
    static constexpr std::uint64_t kOne = std::uint64_t{1} << 31;

    Distribution(bool pattern, bool green, const std::int8_t* in, std::int32_t centre, std::int64_t scale16)
        : centre16_(16 * std::int64_t{centre})
    {
        const Network& n = kNetworks[pattern][green ? 0 : 1];
        const std::int64_t* m = kOutputMultipliers[pattern][green ? 0 : 1];
        alignas(16) std::array<std::int32_t, round4(std::max({kHidden0, kHidden1, kHidden2}))> s;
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
        constexpr std::int64_t kHalf = std::int64_t{1} << 23;
        const std::int64_t mean = std::clamp<std::int64_t>((s[0] * m[0] + kHalf) >> 24, -32768, 32767);
        mean16_ = centre16_ + ((mean * scale16 + 128) >> 8);
        const auto spread = std::clamp<std::int64_t>((s[1] * m[1] + (std::int64_t{96} << 24) + kHalf) >> 24, 0, 192);
        share_ = w::kShare[std::clamp<std::int64_t>((s[2] * m[2] + (std::int64_t{64} << 24) + kHalf) >> 24, 0, 128)];
        rate_ = ((std::int64_t{1} << 30) / scale16 * w::kInverseSpread[spread]) >> 18;
        level_ = log8(static_cast<std::uint64_t>(scale16)) + static_cast<int>(((spread - 96) * 185) >> 8);
    }

    int level() const { return level_; }  // 8 log2 of 32 times the spread

    // The probability, out of 2^31, that the sample is less than m away from the centre.
    std::uint64_t within(std::int64_t m) const
    {
        return m == 0 ? 0 : cdf(centre16_ + 16 * m - 8) - cdf(centre16_ - 16 * m + 8);
    }
    // That it is the centre plus r.
    std::uint64_t value(std::int64_t r) const { return cdf(centre16_ + 16 * r + 8) - cdf(centre16_ + 16 * r - 8); }

private:
    static constexpr std::int64_t kRange = std::int64_t{32} << 12;

    std::uint64_t cdf(std::int64_t x) const
    {
        if (x < 0)
            return 0;
        if (x > 16 * 65535)
            return kOne;
        const std::int64_t z = std::clamp<std::int64_t>(((x - mean16_) * rate_) >> 16, -kRange, kRange - 1) + kRange;
        const auto i = static_cast<std::size_t>(z >> 6);
        const std::int64_t f = z & 63;
        const auto at = [&](const std::uint32_t* table) {
            const std::int64_t lo = table[i], hi = table[i + 1];
            return lo + (((hi - lo) * f) >> 6);
        };
        const std::int64_t l = at(pixel_network_weights::kLogistic), g = at(w::kGauss);
        return static_cast<std::uint64_t>(l + (((g - l) * share_) >> 8));
    }

    std::int64_t centre16_, mean16_ = 0, rate_ = 0, share_ = 0;
    int level_ = 0;
};

// A linear predictor of the miss of FLZ's prediction, in sixteenths of its
// expected size, from the same differences as the networks; its weights
// follow the errors it makes.
class LinearPredictor {
public:
    std::int32_t predict(const std::int8_t* in) const
    {
        std::int32_t sum = 0;  // 76 products of 16 and 7 bits
        for (std::size_t i = 0; i < kDifferences; ++i)
            sum += static_cast<std::int16_t>(weights_[i] >> 10) * std::int32_t{in[i]};
        return std::clamp((sum + (1 << 9)) >> 10, -127, 127);
    }
    void learn(const std::int8_t* in, std::int64_t miss, std::int32_t predicted, int shift)
    {
        const auto e = static_cast<std::int16_t>(std::clamp<std::int64_t>(miss - predicted, -64, 64));
        const auto half = static_cast<std::int16_t>(1 << (shift - 1));
        for (std::size_t i = 0; i < kDifferences; ++i) {
            const auto step = static_cast<std::int16_t>(static_cast<std::int16_t>(e * in[i] + half) >> shift);
            weights_[i] = std::clamp(weights_[i] + step, -kLimit, kLimit);
        }
    }

private:
    static constexpr std::int32_t kLimit = (1 << 25) - 1;
    std::array<std::int32_t, kDifferences> weights_{};  // 20 fractional bits
};

// A sample about to be coded, as the Bayer coder sees it.
struct Site {
    const std::uint16_t* sample;      // in its row; the rows above lie before it
    std::size_t y, x;
    int colour;                       // 0 green, 1 and 2 the others
    std::size_t context;              // of the coder's counters
    const std::int32_t* predictions;  // its kPredictions sub-predictions
    std::int32_t corrected;           // its prediction
    std::uint32_t activity;           // 12 times the size of the neighbours' residuals
    int phase = -1;                   // its place in the pattern of Residuals::use_pattern, -1 for Bayer
};

inline constexpr std::size_t kPredictions = 10;

// Codes the residuals of one band with the networks.
class Residuals {
public:
    struct Offset {
        int dy, dx;
    };
    static constexpr std::size_t kSamples = 49;

    // The samples around one of a colour that the networks see: `own` of its
    // own colour, `first` and `second` of the two others (around a green those
    // of its row and of its column; around a red or blue the greens and the
    // third colour).
    struct Window {
        struct Other {
            std::size_t count;
            int shift;  // 1 << shift of them, the nearest ones in front, make the mean
        };
        std::array<Offset, kSamples> offsets;
        std::size_t own;
        Other first, second;
    };
    // Windows for each place in a pattern other than Bayer (Site::phase).
    void use_pattern(const std::vector<Window>& windows)
    {
        pattern_ = windows;
        pattern_steps_.clear();
        for (const Window& w : pattern_)
            pattern_steps_.push_back(steps(w, width_));
    }

    Residuals(std::size_t width, std::size_t contexts)
        : width_(width), green_steps_(steps(kGreenWindow, width)), other_steps_(steps(kOtherWindow, width)), sizes_(contexts),
          misses_(kRows * width), edges_(kSizes), exponents_(contexts * kNodes, 255), signs_(contexts * 3, 255),
          exponent_mix_(3 * kNodes), sign_mix_(9)
    {
    }

    // Codes the residual of the sample, value - s.corrected, through a
    // RangeEncoder or a RangeDecoder; false when the decoded one is invalid.
    template <class Coder>
    bool code(Coder& coder, const Site& s, std::int32_t& residual)
    {
        if (s.x == 0)
            for (std::size_t k = 0; k < kRows; ++k)
                miss_rows_[k] = misses_.data() + ((s.y + kRows - k) % kRows) * width_;
        Size& size = sizes_[s.context];
        // The size the residual is expected to have, in sixteenths: the mean of
        // its context, with a little of the neighbours'.
        const std::int64_t scale16 = std::max<std::int64_t>((16 * size.sum + std::int64_t{s.activity} * 16 / 3) / (size.count + 4), 4);
        const std::int64_t inverse = (std::int64_t{1} << 30) / scale16;
        const auto colour = static_cast<std::size_t>(s.colour);
        const bool inside = s.y >= 6 && s.x >= 8 && s.x + 7 < width_;
        alignas(16) std::array<std::int8_t, round4(kInputs)> in{};
        std::array<std::int32_t, kLinearPredictors> linear{};
        std::optional<Distribution> net;
        std::uint32_t magnitude = static_cast<std::uint32_t>(std::abs(residual));
        if (inside) {
            inputs(s, scale16, static_cast<std::int32_t>(inverse), in.data());
            for (std::size_t l = 0; l < linear.size(); ++l) {
                linear[l] = linear_[l * 3 + colour].predict(in.data());
                in[static_cast<std::size_t>(kDifferences) + l] = static_cast<std::int8_t>(linear[l]);
            }
            net.emplace(s.phase >= 0, s.colour == 0, in.data(), s.corrected, scale16);
            magnitude = code_magnitude(coder, s, *net, magnitude);
        } else {
            const int quarters = std::min(log8(static_cast<std::uint64_t>(scale16)) / 2, kSizes - 1);
            magnitude = edges_.code(coder, static_cast<std::size_t>(quarters), kSampleBits, magnitude);
        }
        if (magnitude == ValueModel::kInvalid)
            return false;
        if (magnitude != 0) {
            const std::size_t slot = s.context * 3 + static_cast<std::size_t>(sign_before_);
            const int counted = clamped(signs_.p(slot));
            int negative;
            if (net) {
                const std::uint64_t below = net->value(-static_cast<std::int64_t>(magnitude));
                const int q = sign_mix_.p(colour * 3 + static_cast<std::size_t>(sign_before_),
                                          {counted, pixel_network::probability(below, below + net->value(magnitude), kProbabilityOne)});
                negative = coder.bit(residual < 0 ? 1 : 0, q);
                sign_mix_.update(negative);
            } else {
                negative = coder.bit(residual < 0 ? 1 : 0, counted);
            }
            signs_.update(slot, negative);
            residual = negative ? -static_cast<std::int32_t>(magnitude) : static_cast<std::int32_t>(magnitude);
            sign_before_ = negative ? 2 : 1;
        } else {
            residual = 0;
            sign_before_ = 0;
        }
        size.sum += magnitude;
        if (++size.count == 256) {
            size.sum /= 2;
            size.count = 128;
        }
        if (inside) {
            const std::int64_t miss = (residual * inverse + (1 << 21)) >> 22;
            for (std::size_t l = 0; l < linear.size(); ++l)
                linear_[l * 3 + colour].learn(in.data(), miss, linear[l], l == 0 ? 3 : 6);
        }
        miss_rows_[0][s.x] = residual;
        return true;
    }

private:
    static constexpr int kSampleBits = 16;
    static constexpr std::size_t kRows = 7;    // rows of misses kept
    static constexpr int kSizes = 64;          // quarter octaves of the expected size
    static constexpr std::size_t kNodes = 64;  // three kinds of decision for each exponent
    static constexpr int kDigits = 4;

    struct Size {
        std::int64_t sum = 0;
        std::int32_t count = 0;
    };
    static constexpr Window kGreenWindow = {
        {{{-1, -1}, {-1, 1},  {0, -2},  {-2, 0},  {-2, -2}, {-2, 2}, {-1, -3}, {-1, 3}, {0, -4},  {-3, -1}, {-3, 1}, {-4, 0}, {-2, -4},
          {-2, 4},  {-3, -3}, {-3, 3},  {-4, -2}, {-4, 2},  {-1, -5}, {-1, 5}, {0, -6}, {-5, -1}, {-5, 1},  {-2, 6}, {-2, -6},
          {0, -1},  {0, -3},  {-2, -1}, {-2, 1},  {-2, -3}, {-2, 3}, {0, -5},  {-4, -1}, {-4, 1}, {-2, 5},  {-2, -5}, {0, -7},
          {-1, 0},  {-1, -2}, {-1, 2},  {-3, 0},  {-1, 4},  {-3, -2}, {-3, 2}, {-1, -4}, {-5, 0}, {-3, 4},  {-3, -4}, {-1, 6}}},
        25, {12, 2}, {12, 2}};
    static constexpr Window kOtherWindow = {
        {{{0, -2},  {-2, 0},  {-2, -2}, {-2, 2},  {0, -4},  {-4, 0}, {-2, -4}, {-2, 4}, {-4, -2}, {-4, 2},  {0, -6},  {-4, -4},
          {-4, 4},  {-2, -6}, {-2, 6},  {-6, 0},  {-6, -2}, {-6, 2}, {-4, 6},  {-4, -6}, {0, -8}, {-6, 4},  {-6, -4},
          {0, -1},  {-1, 0},  {0, -3},  {-1, -2}, {-1, 2},  {-2, -1}, {-2, 1}, {-3, 0}, {-2, 3},  {-2, -3}, {0, -5},  {-1, -4},
          {-1, 4},  {-3, -2}, {-3, 2},  {-4, -1}, {-4, 1},  {-2, 5},
          {-1, -1}, {-1, 1},  {-1, -3}, {-1, 3},  {-3, -1}, {-3, 1}, {-3, 3},  {-3, -3}}},
        23, {18, 3}, {8, 2}};
    // The neighbours whose residuals the networks see, and those whose sizes
    // are summed, at four distances (4, 4, 8 and 8 of them).
    static constexpr std::array<Offset, 17> kMisses = {{{0, -1}, {-1, 0}, {-1, -1}, {-1, 1}, {0, -2}, {-2, 0}, {-2, -2}, {-2, 2}, {-1, 2},
                                                        {0, -3}, {-1, -2}, {-1, 3}, {-2, -1}, {-2, 1}, {-3, 0}, {0, -4}, {-1, -3}}};
    static constexpr std::array<Offset, 24> kDistances = {{{0, -1}, {-1, 0}, {-1, -1}, {-1, 1}, {0, -2}, {-2, 0}, {-2, -2}, {-2, 2},
                                                           {0, -3}, {0, -4}, {-1, -2}, {-1, 2}, {-1, 3}, {-2, -1}, {-2, 1}, {-3, 0},
                                                           {-3, -1}, {-3, 1}, {-3, 2}, {-3, -2}, {-4, 0}, {-4, -2}, {-4, 2}, {-2, 4}}};
    static_assert(kPredictions + kSamples + kMisses.size() == kDifferences);

    // How far each sample of a window lies from the one in its middle.
    static std::array<std::ptrdiff_t, kSamples> steps(const Window& window, std::size_t width)
    {
        std::array<std::ptrdiff_t, kSamples> s{};
        for (std::size_t k = 0; k < kSamples; ++k)
            s[k] = window.offsets[k].dy * static_cast<std::ptrdiff_t>(width) + window.offsets[k].dx;
        return s;
    }

    static int clamped(int p) { return std::clamp(p, 1, kProbabilityOne - 1); }

    // Writes the inputs of the networks but the linear predictors' outputs.
    void inputs(const Site& s, std::int64_t scale16, std::int32_t inverse, std::int8_t* in) const
    {
        const auto phase = static_cast<std::size_t>(s.phase);
        const Window& window = s.phase >= 0 ? pattern_[phase] : s.colour == 0 ? kGreenWindow : kOtherWindow;
        const std::array<std::ptrdiff_t, kSamples>& steps = s.phase >= 0 ? pattern_steps_[phase] : s.colour == 0 ? green_steps_ : other_steps_;
        std::array<std::int32_t, kDifferences> d;
        std::size_t n = 0;
        for (; n < kPredictions; ++n)
            d[n] = s.predictions[n] - s.corrected;
        std::size_t k = 0;
        for (; k < window.own; ++k)
            d[n++] = s.sample[steps[k]] - s.corrected;
        // The samples of the other colours, each from the mean of its nearest 1 << shift ones.
        for (const auto& [count, shift] : {window.first, window.second}) {
            std::int32_t sum = 0;
            for (std::size_t i = 0; i < std::size_t{1} << shift; ++i)
                sum += s.sample[steps[k + i]];
            const std::int32_t mean = (sum + (1 << shift >> 1)) >> shift;
            for (const std::size_t end = k + count; k < end; ++k)
                d[n++] = s.sample[steps[k]] - mean;
        }
        for (const Offset o : kMisses)
            d[n++] = miss(s, o);
        // Sixteen times each difference over the expected size.
        for (std::size_t i = 0; i < d.size(); ++i)
            in[i] = static_cast<std::int8_t>(std::clamp<std::int64_t>((std::int64_t{d[i]} * inverse + (1 << 21)) >> 22, -127, 127));
        // Logarithms, eight to an octave: the sizes of the misses at four
        // distances against the expected size, that size, the prediction
        // against it; then whether the prediction is 0 and the row's parity.
        std::int8_t* level = in + kDifferences + kLinearPredictors;
        const auto put = [&](int v) { *level++ = static_cast<std::int8_t>(std::clamp(v, -127, 127)); };
        const int size = log8(static_cast<std::uint64_t>(scale16));
        std::size_t at = 0;
        for (const std::size_t count : {std::size_t{4}, std::size_t{4}, std::size_t{8}, std::size_t{8}}) {
            std::uint64_t sum = 0;
            for (const std::size_t end = at + count; at < end; ++at)
                sum += static_cast<std::uint64_t>(std::abs(miss(s, kDistances[at])));
            put(2 * (log8(16 / count * sum + 1) - size));
        }
        put(size - 64);
        put(log8(static_cast<std::uint64_t>(std::max(s.corrected, 1)) * 16) - size - 32);
        put(s.corrected == 0 ? 16 : 0);
        put(static_cast<int>(s.y & 1) * 16);
    }

    std::int32_t miss(const Site& s, Offset o) const { return miss_rows_[static_cast<std::size_t>(-o.dy)][static_cast<std::ptrdiff_t>(s.x) + o.dx]; }

    // Whether the magnitude reaches exponent e: a mix of a counter and of the
    // network's probability. `kind` says what is known of it already.
    template <class Coder>
    bool reaches(Coder& coder, bool reached, int e, std::size_t kind, const Site& s, const Distribution& net, std::uint64_t& low, std::uint64_t& high)
    {
        const std::uint64_t under = e > kSampleBits ? Distribution::kOne : std::clamp(net.within(std::int64_t{1} << (e - 1)), low, high);
        const std::size_t node = kind * 20 + static_cast<std::size_t>(e), slot = s.context * kNodes + node;
        const int q = exponent_mix_.p(static_cast<std::size_t>(s.colour) * kNodes + node,
                                      {clamped(exponents_.p(slot)), pixel_network::probability(high - under, high - low, kProbabilityOne)});
        const int b = coder.bit(reached ? 1 : 0, q);
        exponent_mix_.update(b);
        exponents_.update(slot, b);
        (b != 0 ? low : high) = under;
        return b != 0;
    }

    // The magnitude of a residual: its exponent (its bit width), starting at the
    // one residuals of this spread have most often and going up or down by one,
    // then the digits below the leading one, the first kDigits of them by the
    // network alone and the others at even odds.
    template <class Coder>
    std::uint32_t code_magnitude(Coder& coder, const Site& s, const Distribution& net, std::uint32_t value)
    {
        const int width = std::bit_width(value);
        // The probabilities that the magnitude is under the ends of the range it is known to lie in.
        std::uint64_t low = 0, high = Distribution::kOne;
        const int start = std::clamp((net.level() + 1) / 8 - 3, 1, kSampleBits);
        int exponent = start;
        if (reaches(coder, width >= start, start, 0, s, net, low, high)) {
            while (exponent <= kSampleBits && reaches(coder, width > exponent, exponent + 1, 1, s, net, low, high))
                ++exponent;
            if (exponent > kSampleBits)
                return ValueModel::kInvalid;
        } else {
            do {
                if (--exponent == 0)
                    return 0;
            } while (!reaches(coder, width >= exponent, exponent, 2, s, net, low, high));
        }
        std::uint32_t v = 1;
        int i = exponent - 2;
        for (const int end = std::max(i - kDigits, -1); i > end; --i) {
            const std::uint64_t under = std::clamp(net.within(static_cast<std::int64_t>(2 * v + 1) << i), low, high);
            const int b = coder.bit(static_cast<int>(value >> i) & 1, pixel_network::probability(high - under, high - low, kProbabilityOne));
            (b != 0 ? low : high) = under;
            v = v << 1 | static_cast<std::uint32_t>(b);
        }
        for (; i >= 0; --i)
            v = v << 1 | static_cast<std::uint32_t>(coder.bit(static_cast<int>(value >> i) & 1, kProbabilityOne / 2));
        return v;
    }

    std::size_t width_;
    std::array<std::ptrdiff_t, kSamples> green_steps_, other_steps_;
    std::vector<Size> sizes_;                       // of the residuals, per context
    std::vector<std::int32_t> misses_;              // the residuals of the last kRows rows
    std::array<std::int32_t*, kRows> miss_rows_{};  // where they are, from the current row up
    ValueModel edges_;                              // magnitudes of the samples without all their neighbours
    Counters exponents_, signs_;
    Mixer<2> exponent_mix_;
    Mixer<2> sign_mix_;
    std::array<LinearPredictor, kLinearPredictors * 3> linear_;
    std::vector<Window> pattern_;
    std::vector<std::array<std::ptrdiff_t, kSamples>> pattern_steps_;
    int sign_before_ = 0;
};

}  // namespace flz::detail::sensor_network
