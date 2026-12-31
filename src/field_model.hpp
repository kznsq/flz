// Codes the fields of anything that is taken apart into fields (machine
// code, records, pictures) bit by bit, from what contexts of the field say:
// the engine of instruction_coding.hpp, x86_coding.hpp, record_coding.hpp and
// palette_coding.hpp.
//
// A coder sets the contexts of a field (`context`), the values it may have
// with a class of trust for each (`expected`), and what else chooses among
// the weights (`kind`, `choice`), then has it coded. Per bit, every context
// gives the probability its slot learned, what usually follows the last bits
// that slot saw, and how sure it is; four to twelve sets of weights mix all
// of that and the expected values, a last one mixes them, and two tables
// refine the result. The model computes in whole numbers only.
//
// With the setting `at_once`, a field whose expected value is as good as
// certain takes one decision instead of one for each bit: whether it has that
// value (Favourite). About half the fields of machine code go this way, and
// more of the bytes of a table whose rows repeat, which is what makes the
// decoder faster. Only where that decision is lost are the
// bits coded, and they know then which value it is not.
//
// What it learns is of two kinds. The slots of the contexts tell of one
// input; the weights tell which contexts to trust for which field, and that
// is much alike from one input to the next. So a coder may start from weights
// that other inputs of its kind have left (`teach`), which saves a short
// input most of what the learning costs.
//
// Coders with the setting `fine` keep more bits of every probability, go
// nearer to certainty, and start weights that are used for the first time
// from the general ones; the others keep to coarser steps, which their
// formats are defined by.
//
// The full versions for machine code have the settings `runs` and `made`: what
// most contexts keep takes one word instead of a bucket of 16, so that the
// tables hold many more of them, and the model makes eight more contexts out
// of what the values were under others. They have functions of their own from
// code_ahead on, written for speed.
#pragma once

#include <algorithm>
#include <array>
#include <bit>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <span>
#include <type_traits>
#include <utility>
#include <vector>

#if defined(__SSE2__)
#include <emmintrin.h>
#elif defined(__aarch64__) && defined(__ARM_NEON)
#include <arm_neon.h>
#endif

#include "candidate_ranking.hpp"
#include "decision_coding.hpp"
#include "model.hpp"
#include "progress.hpp"

namespace flz::detail {
namespace field_detail {

using word_detail::kRate;
using word_detail::kStretch12;
using word_detail::slot_update;
using word_detail::slot_vote;
using word_detail::squash16;

// What differs between the models of the coders.
struct FieldSettings {
    std::size_t contexts = 16;          // a multiple of 8
    int last_pace = 24, first_pace = 200;  // how far weights move after many decisions, and how much farther at first (kPace)
    std::size_t node_fields = 32;       // weights by the bits of the field before: 0 none, 1 for all fields alike, 32 for each by itself
    bool by_choice = false;             // weights by `choice`
    bool by_agreeing = true;            // the last weights by which expected values still agree
    bool field_in_contexts = true;      // whether a context says something else for each field
    int refiner_bits = 12;
    bool fine = false;
    std::size_t others = 0;             // sets of weights by further choices (`others`), at most 6; fine only
    bool others_by_bit = false;         // each of those apart for the lowest three bits of what is left of the field as well
    int first_weight = 2560;            // that every weight starts at, with 13 fractional bits
    bool advised = false;               // the port has votes of its own on some decisions (`advice`), in place of the last two expected values
    bool taught = false;                // starts from what the coding of other inputs taught (`teach`); fine only
    bool at_once = false;               // a value that is as good as certain is one decision (Favourite), and weights that were as good as right stay; fine only
    int uncertain = 1300;               // with it: a favourite this likely to be wrong, of 65536, is not worth a decision on it alone
    std::uint32_t promising = 0;        // with it: the favourite is worked out only where a value was right this often, of 65536, by the trust in it
    bool counted = false;               // the fields may be the bytes of numbers of which each comes once (`left_over`)
    std::size_t expects = 6;            // how many values may be expected: 6 or 14
    bool ranked = false;                // the candidates for a value may be weighed against each other (`votes`)
    bool runs = false;                  // contexts that the same bits always followed take one word instead of a bucket, and all of the model is the form from code_ahead on; with fine and at_once
    bool made = false;                  // with it: eight more contexts, which the model makes of the values that the field had under others

    constexpr bool operator==(const FieldSettings&) const = default;
    constexpr std::size_t sets() const { return 4 + (node_fields != 0 ? 1 : 0) + (by_choice ? 1 : 0) + others; }
};

// Four 32-bit numbers written at once. The mixer reads its inputs back as
// vectors, which waits long for numbers written one by one.
#if defined(__GNUC__)
using Four = std::int32_t __attribute__((vector_size(16)));
using FourShort = std::int16_t __attribute__((vector_size(8)));
FLZ_ALWAYS_INLINE void store(std::int32_t* to, const std::array<std::int32_t, 4>& v)
{
    const Four f{v[0], v[1], v[2], v[3]};
    std::memcpy(to, &f, sizeof f);
}
FLZ_ALWAYS_INLINE void store(std::int16_t* to, const std::array<std::int32_t, 4>& v)
{
    const Four f{v[0], v[1], v[2], v[3]};
    const FourShort s = __builtin_convertvector(f, FourShort);
    std::memcpy(to, &s, sizeof s);
}
#else
template <class T> FLZ_ALWAYS_INLINE void store(T* to, const std::array<std::int32_t, 4>& v)
{
    for (std::size_t i = 0; i < 4; ++i)
        to[i] = static_cast<T>(v[i]);
}
#endif

// Eight 16-bit numbers written at once, as the mixer reads them.
#if defined(__GNUC__) && (defined(__clang__) || __GNUC__ >= 12)
FLZ_ALWAYS_INLINE void store(std::int16_t* to, const std::array<std::int32_t, 4>& v, const std::array<std::int32_t, 4>& more)
{
    const Four a{v[0], v[1], v[2], v[3]}, b{more[0], more[1], more[2], more[3]};
    const auto s = __builtin_shufflevector(__builtin_convertvector(a, FourShort), __builtin_convertvector(b, FourShort), 0, 1, 2, 3, 4, 5, 6, 7);
    std::memcpy(to, &s, sizeof s);
}
#else
FLZ_ALWAYS_INLINE void store(std::int16_t* to, const std::array<std::int32_t, 4>& v, const std::array<std::int32_t, 4>& more)
{
    store(to, v);
    store(to + 4, more);
}
#endif

// The sum of the products of kInputs numbers, a multiple of 8, in 32 bits; what does not fit wraps around.
template <std::size_t kInputs> FLZ_ALWAYS_INLINE std::int32_t sum_of_products(const std::int16_t* x, const std::int16_t* w)
{
    static_assert(kInputs % 8 == 0);
#if defined(__SSE2__)
    __m128i total = _mm_setzero_si128();
    for (std::size_t i = 0; i < kInputs; i += 8)
        total = _mm_add_epi32(total, _mm_madd_epi16(_mm_loadu_si128(reinterpret_cast<const __m128i*>(x + i)), _mm_loadu_si128(reinterpret_cast<const __m128i*>(w + i))));
    total = _mm_add_epi32(total, _mm_shuffle_epi32(total, 0x4e));
    return _mm_cvtsi128_si32(_mm_add_epi32(total, _mm_shuffle_epi32(total, 0xb1)));
#elif defined(__aarch64__) && defined(__ARM_NEON)
    int32x4_t low = vdupq_n_s32(0), high = low;
    for (std::size_t i = 0; i < kInputs; i += 8) {
        const int16x8_t a = vld1q_s16(x + i), b = vld1q_s16(w + i);
        low = vmlal_s16(low, vget_low_s16(a), vget_low_s16(b));
        high = vmlal_high_s16(high, a, b);
    }
    return vaddvq_s32(vaddq_s32(low, high));
#else
    std::uint32_t total = 0;
    for (std::size_t i = 0; i < kInputs; ++i)
        total += static_cast<std::uint32_t>(std::int32_t{x[i]} * w[i]);
    return static_cast<std::int32_t>(total);
#endif
}
// The same for kSets sets of weights at once, which reads the inputs only once.
template <std::size_t kInputs, std::size_t kSets> FLZ_ALWAYS_INLINE std::array<std::int32_t, kSets> sums_of_products(const std::int16_t* x, const std::array<std::int16_t*, kSets>& w)
{
    static_assert(kInputs % 8 == 0);
    std::array<std::int32_t, kSets> sums;
#if defined(__SSE2__)
    __m128i total[kSets];
    for (__m128i& t : total)
        t = _mm_setzero_si128();
    for (std::size_t i = 0; i < kInputs; i += 8) {
        const __m128i a = _mm_loadu_si128(reinterpret_cast<const __m128i*>(x + i));
        for (std::size_t s = 0; s < kSets; ++s)
            total[s] = _mm_add_epi32(total[s], _mm_madd_epi16(a, _mm_loadu_si128(reinterpret_cast<const __m128i*>(w[s] + i))));
    }
    for (std::size_t s = 0; s < kSets; ++s) {
        const __m128i two = _mm_add_epi32(total[s], _mm_shuffle_epi32(total[s], 0x4e));
        sums[s] = _mm_cvtsi128_si32(_mm_add_epi32(two, _mm_shuffle_epi32(two, 0xb1)));
    }
#elif defined(__aarch64__) && defined(__ARM_NEON)
    std::array<int32x4_t, kSets> low, high;  // two sums of each, as one would have to wait for itself
    low.fill(vdupq_n_s32(0));
    high.fill(vdupq_n_s32(0));
    for (std::size_t i = 0; i < kInputs; i += 8) {
        const int16x8_t a = vld1q_s16(x + i);
        for (std::size_t s = 0; s < kSets; ++s) {
            const int16x8_t b = vld1q_s16(w[s] + i);
            low[s] = vmlal_s16(low[s], vget_low_s16(a), vget_low_s16(b));
            high[s] = vmlal_high_s16(high[s], a, b);
        }
    }
    for (std::size_t s = 0; s < kSets; ++s)
        sums[s] = vaddvq_s32(vaddq_s32(low[s], high[s]));
#else
    for (std::size_t s = 0; s < kSets; ++s)
        sums[s] = sum_of_products<kInputs>(x, w[s]);
#endif
    return sums;
}
// Adds x * by / 32768, rounded to the nearest, to each of kInputs weights, a multiple of 8; what does not fit in 16 bits stays at the end of the scale.
template <std::size_t kInputs> FLZ_ALWAYS_INLINE void move_weights(std::int16_t* w, const std::int16_t* x, std::int16_t by)
{
    static_assert(kInputs % 8 == 0);
#if defined(__SSE2__)
    const __m128i b = _mm_set1_epi16(by), one = _mm_set1_epi16(1);
    for (std::size_t i = 0; i < kInputs; i += 8) {
        const __m128i a = _mm_loadu_si128(reinterpret_cast<const __m128i*>(x + i)), high = _mm_mulhi_epi16(a, b);
        const __m128i rest = _mm_srli_epi16(_mm_add_epi16(_mm_srli_epi16(_mm_mullo_epi16(a, b), 14), one), 1);  // what the low half adds to twice the high one
        __m128i* const to = reinterpret_cast<__m128i*>(w + i);
        _mm_storeu_si128(to, _mm_adds_epi16(_mm_loadu_si128(to), _mm_add_epi16(_mm_add_epi16(high, high), rest)));
    }
#elif defined(__aarch64__) && defined(__ARM_NEON)
    const int16x8_t b = vdupq_n_s16(by);
    for (std::size_t i = 0; i < kInputs; i += 8)
#if defined(__ARM_FEATURE_QRDMX)
        vst1q_s16(w + i, vqrdmlahq_s16(vld1q_s16(w + i), vld1q_s16(x + i), b));
#else
        vst1q_s16(w + i, vqaddq_s16(vld1q_s16(w + i), vqrdmulhq_s16(vld1q_s16(x + i), b)));
#endif
#else
    for (std::size_t i = 0; i < kInputs; ++i)
        w[i] = static_cast<std::int16_t>(std::clamp(w[i] + ((std::int32_t{x[i]} * by + (1 << 14)) >> 15), -32768, 32767));
#endif
}

// How far a set of weights moves after n decisions, with 5 fractional bits.
template <int kLast, int kFirst> inline constexpr std::array<std::int32_t, 4096> kPace = [] {
    std::array<std::int32_t, 4096> a{};
    for (int n = 0; n < 4096; ++n)
        a[static_cast<std::size_t>(n)] = kLast + kFirst * 512 / (512 + n);
    return a;
}();

// How much a slot seen n times counts by itself.
inline constexpr std::array<std::int32_t, 256> kSure = [] {
    constexpr std::int32_t first[16]{0, 4, 7, 10, 12, 14, 15, 16, 17, 18, 19, 20, 21, 22, 23, 24};
    std::array<std::int32_t, 256> a{};
    for (std::size_t i = 0; i < a.size(); ++i)
        a[i] = first[std::min<std::size_t>(i, 15)];
    return a;
}();

// Taught numbers are written as characters from ' ' to '~', kNoWeight for
// zero: weights in steps of 1/16, those of the last mixing in steps of 1/32.
inline constexpr int kNoWeight = 79, kWeightStep = 1 << 9, kLastStep = 1 << 11;
inline constexpr std::uint16_t kTaught = 300;

// Sets of 16-bit weights, with 13 fractional bits, for the same inputs.
template <int kLast, int kFirst> class PacedWeights {
public:
    static constexpr std::uint64_t bytes(std::uint64_t inputs, std::uint64_t sets) { return (inputs + 1) * sets * sizeof(std::int16_t); }
    void set_up(std::size_t inputs, std::size_t sets, int first = FieldSettings{}.first_weight)
    {
        weights_.assign(inputs * sets, static_cast<std::int16_t>(first));
        seen_.assign(sets, 0);
    }
    // The weighted sum of `x` under the weights of `set`, within +-2047, or
    // +-kFineMost with `kFine`. The sum is taken in 32 bits, and the format has
    // what it wraps around to. With `kFine`, weights not used yet start as those
    // that `heir_of` mixed with last.
    template <std::size_t kInputs, bool kFine = false> FLZ_ALWAYS_INLINE int mix(const std::int16_t* x, std::size_t set, const PacedWeights* heir_of = nullptr)
    {
        now_ = weights_.data() + set * kInputs;
        times_ = &seen_[set];
        if constexpr (kFine)
            if (*times_ == 0 && heir_of != nullptr)
                std::memcpy(now_, heir_of->now_, kInputs * sizeof(std::int16_t));
        const std::int32_t sum = sum_of_products<kInputs>(x, now_);
        if constexpr (kFine) {
            said_ = std::clamp(sum >> 13, -word_detail::kFineMost, word_detail::kFineMost);
            chance_ = word_detail::squash22(said_) >> 6;
        } else {
            said_ = std::clamp(sum >> 13, -2047, 2047);
            chance_ = squash16(said_) >> 4;
        }
        return said_;
    }
    // The same with `kFine` in two steps, for several of these at once: chooses
    // the set and returns its weights, and takes the sum of their products.
    template <std::size_t kInputs> FLZ_ALWAYS_INLINE std::int16_t* choose(std::size_t set, const PacedWeights& heir_of)
    {
        now_ = weights_.data() + set * kInputs;
        times_ = &seen_[set];
        if (*times_ == 0 && now_ != heir_of.now_)
            std::memcpy(now_, heir_of.now_, kInputs * sizeof(std::int16_t));
        return now_;
    }
    FLZ_ALWAYS_INLINE int take(std::int32_t sum)
    {
        said_ = std::clamp(sum >> 13, -word_detail::kFineMost, word_detail::kFineMost);
        chance_ = word_detail::squash22(said_) >> 6;
        return said_;
    }
    // Moves the weights mixed last towards `target`, 0 or 4096. `dither`, a
    // different number below 65536 each time, rounds steps smaller than a
    // unit up as often as they are large.
    // Errors up to `kNoError` leave the weights as they are.
    template <std::size_t kInputs, bool kFine = false, int kNoError = -1> FLZ_ALWAYS_INLINE void learn(const std::int16_t* x, int target, std::int32_t dither)
    {
        const std::int32_t pace = kPace<kLast, kFirst>[*times_];
        const auto error = static_cast<std::int16_t>(kFine ? std::clamp((target * 16 - chance_) * pace >> 9, -32767, 32767) : (target - chance_) * pace >> 5);
        *times_ = static_cast<std::uint16_t>(*times_ + (*times_ < kPace<kLast, kFirst>.size() - 1));
        if constexpr (kNoError >= 0)
            if (error >= -kNoError && error <= kNoError)
                return;
        std::int16_t* const w = now_;
#if defined(__clang__)
#pragma clang loop vectorize(assume_safety) vectorize_width(8) interleave_count(1)
#endif
        for (std::size_t i = 0; i < kInputs; ++i) {
            const auto step = static_cast<std::int16_t>((std::int32_t{x[i]} * error + dither) >> 16);
            w[i] = std::clamp<std::int16_t>(static_cast<std::int16_t>(w[i] + step), -24000, 24000);
        }
    }
    // For the settings with `runs`: by how much, of 32768, the inputs are to move the weights chosen last towards `target` (move_weights).
    FLZ_ALWAYS_INLINE std::int32_t error(int target)
    {
        const std::int32_t error = (target * 16 - chance_) * kPace<kLast, kFirst>[*times_] >> 10;
        *times_ = static_cast<std::uint16_t>(*times_ + (*times_ < kPace<kLast, kFirst>.size() - 1));
        return error;
    }
    int said() const { return said_; }
    // Sets the weights of `set` to those that `weights` holds, one character
    // each (FieldModel::teach), as if they had learned from kTaught decisions.
    void teach(std::size_t inputs, std::size_t set, const char* weights)
    {
        for (std::size_t i = 0; i < inputs; ++i)
            weights_[set * inputs + i] = static_cast<std::int16_t>((weights[i] - kNoWeight) * kWeightStep);
        seen_[set] = kTaught;
    }
    void start_input(std::size_t inputs, std::size_t which, std::int16_t weight)
    {
        for (std::size_t i = which; i < weights_.size(); i += inputs)
            weights_[i] = weight;
    }
    void copy(std::size_t inputs, std::size_t set, std::size_t from)
    {
        std::copy_n(weights_.begin() + static_cast<std::ptrdiff_t>(from * inputs), inputs, weights_.begin() + static_cast<std::ptrdiff_t>(set * inputs));
        seen_[set] = seen_[from];
    }

private:
    PageVector<std::int16_t> weights_;
    std::vector<std::uint16_t> seen_;
    std::int16_t* now_ = nullptr;
    std::uint16_t* times_ = nullptr;
    int said_ = 0, chance_ = 0;  // the latter of 4096, or of 65536 when fine
};

// What followed the last place that had the same `need` bytes before it. A
// place followed for long is kept over single differences.
class Match {
public:
    Match(std::size_t need, int bits) : need_(need), shift_(64 - bits), heads_(std::size_t{1} << bits) {}

    // After the byte before `here`, which the bytes of `data` before it are known up to.
    void next(const std::uint8_t* data, std::size_t here)
    {
        if (length_ > 0) {
            if (data[place_] == data[here - 1]) {
                ++length_;
                ++place_;
                if (missed_ != 0 && length_ % 16 == 0)
                    --missed_;
            } else if (length_ >= 32 && missed_ < 8) {
                ++missed_;
                ++place_;
                length_ = 8 + length_ / 4;
            } else {
                length_ = 0;
            }
        }
        if (here < need_)
            return;
        std::uint64_t h = 0;
        for (std::size_t k = 1; k <= need_; ++k)
            h = (h + data[here - k] + 1) * 0x9E3779B97F4A7C15ULL;
        std::uint32_t& head = heads_[static_cast<std::size_t>(((h ^ h >> 29) * 0xD6E8FEB86659FD93ULL) >> shift_)];
        if (length_ == 0 && head != 0) {
            const std::size_t place = head;
            std::uint32_t n = 0;
            while (n < kLongest && place > n && data[place - 1 - n] == data[here - 1 - n])
                ++n;
            if (n >= need_) {
                place_ = place;
                length_ = n;
                missed_ = 0;
            }
        }
        head = static_cast<std::uint32_t>(here);
    }
    bool found() const { return length_ > 0; }
    std::uint32_t length() const { return length_; }
    std::size_t place() const { return place_; }
    int trust() const
    {
        const std::uint32_t n = length_;
        const int c = n < 6 ? 0 : n < 8 ? 1 : n < 12 ? 2 : n < 16 ? 3 : n < 24 ? 4 : n < 32 ? 5 : n < 64 ? 6 : 7;
        return c * 4 + static_cast<int>(std::min<std::uint32_t>(missed_, 3));
    }

private:
    static constexpr std::uint32_t kLongest = 400;
    std::size_t need_;
    int shift_;
    PageVector<std::uint32_t> heads_;
    std::size_t place_ = 0;
    std::uint32_t length_ = 0, missed_ = 0;
};

// The class of a byte: zero, control, space, punctuation, digit, capital, small letter, above.
constexpr std::uint32_t class_of(std::uint64_t c)
{
    return c == 0 ? 0 : c < 32 ? 1 : c == 32 ? 2 : c < 48 ? 3 : c < 58 ? 4 : c < 65 ? 3 : c < 91 ? 5 : c < 97 ? 3 : c < 123 ? 6 : 7;
}

// Where a model's decisions go and come from: the arithmetic coder.
template <bool kDecode> class CodePort {
public:
    CodePort(std::vector<std::uint8_t>* out, std::span<const std::uint8_t> in) : encoder_(out != nullptr ? *out : unused_), decoder_(in) {}
    // Codes `bit`, or returns the bit that was coded.
    int code(int bit, int chance)
    {
        if constexpr (kDecode) {
            return decoder_.decode(chance);
        } else {
            encoder_.encode(bit, chance);
            return bit;
        }
    }
    void finish() { encoder_.finish(); }
    bool past_end() const { return decoder_.past_end(); }

private:
    std::vector<std::uint8_t> unused_;
    word_detail::BitEncoder encoder_;
    word_detail::BitDecoder decoder_;
};

// How likely a field has the value that is expected of it with the most trust.
// That is mixed from how often the classes of trust came true, those of the
// expected values that agree and of those that do not, and from what eight
// contexts of the field saw of the value.
template <std::size_t kExpected> class Favourite {
public:
    // For 2^bits values under each context.
    void set_up(std::size_t fields, int bits)
    {
        shift_ = 64 - bits;
        by_trust_.assign(fields * kExpected * kClasses, 0);
        together_.assign(std::size_t{1} << kTogetherBits, 0);
        by_context_.assign(kContexts.size() << bits, 0);
        weights_.set_up(kInputs, fields * 4, 1500);
    }
    static constexpr std::uint64_t bytes(std::size_t fields, int bits)
    {
        return (std::uint64_t{fields * kExpected * kClasses} + (std::uint64_t{1} << kTogetherBits) + (std::uint64_t{kContexts.size()} << bits)) * sizeof(std::uint32_t) +
               PacedWeights<24, 200>::bytes(kInputs, fields * 4);
    }

    // Chooses among the values that are `alive`; false when there are none that were right `kPromising` of 65536 times.
    template <std::uint32_t kPromising, std::size_t kAll> FLZ_ALWAYS_INLINE bool choose(std::size_t field, const std::array<Expected, kExpected>& expected, const std::array<bool, kExpected>& alive, const std::array<std::uint64_t, kAll>& context)
    {
        if (const std::uint32_t most = pick(field, expected, alive, context, std::max(kPromising, 1u)); most == 0)
            return false;
        weigh(field, expected, alive);
        return true;
    }
    // The first half of that: returns how often, of 65536, a value was right that is expected like the one chosen; 0 for less than `least`.
    template <std::size_t kAll> FLZ_ALWAYS_INLINE std::uint32_t pick(std::size_t field, const std::array<Expected, kExpected>& expected, const std::array<bool, kExpected>& alive, const std::array<std::uint64_t, kAll>& context, std::uint32_t least)
    {
        best_ = kExpected;
        std::uint32_t most = 0;
        for (std::size_t e = 0; e < kExpected; ++e) {
            votes_[e] = nullptr;
            if (!alive[e])
                continue;
            votes_[e] = &by_trust_[(field * kExpected + e) * kClasses + static_cast<std::size_t>(expected[e].trust)];
            if (const std::uint32_t p = chance_of(*votes_[e]); p > most) {
                most = p;
                best_ = e;
            }
        }
        if (best_ == kExpected || most < least)
            return 0;
        value_ = expected[best_].value;
        for (std::size_t c = 0; c < kContexts.size(); ++c) {
            const std::uint64_t z = (context[kContexts[c]] + (std::uint64_t{value_} << 8 | field)) * 0x9E3779B97F4A7C15ULL;
            seen_[c] = &by_context_[c << (64 - shift_) | static_cast<std::size_t>((z ^ z >> 29) * 0xD6E8FEB86659FD93ULL >> shift_)];
            prefetch(seen_[c]);
        }
        return most;
    }
    // The second half: how likely the value is.
    FLZ_ALWAYS_INLINE void weigh(std::size_t field, const std::array<Expected, kExpected>& expected, const std::array<bool, kExpected>& alive)
    {
        std::uint64_t who = best_;
        std::uint32_t second = 0;
        for (std::size_t e = 0; e < kExpected; ++e) {
            const bool agrees = alive[e] && expected[e].value == value_;
            who = who * 3 + (!alive[e] ? 0u : agrees ? 1u : 2u);
            const int vote = alive[e] ? word_detail::slot_vote(*votes_[e]) : 0;
            x_[e] = static_cast<std::int16_t>(agrees ? vote : -vote);
            if (agrees && e != best_)
                second = std::max(second, chance_of(*votes_[e]));
        }
        const std::size_t backed = second == 0 ? 0u : second <= 60000 ? 1u : second <= 65000 ? 2u : 3u;
        who = (who * kClasses + static_cast<std::uint64_t>(expected[best_].trust)) * 4 + backed;
        all_ = &together_[static_cast<std::size_t>((who * 32 + field) * 0x9E3779B97F4A7C15ULL >> (64 - kTogetherBits))];
        x_[kExpected] = static_cast<std::int16_t>(word_detail::slot_vote(*all_));
        for (std::size_t c = 0; c < kContexts.size(); ++c)
            x_[kExpected + 2 + c] = static_cast<std::int16_t>(word_detail::slot_vote(*seen_[c]));
        const int said = weights_.mix<kInputs, true>(x_.data(), field * 4 + backed);
        chance_ = std::clamp(word_detail::squash22(said) >> 6, word_detail::kFineLeast, 65535 - word_detail::kFineLeast);
    }
    std::uint32_t value() const { return value_; }
    std::size_t which() const { return best_; }  // of the expected values it is
    // Of 65536, that the field has the value.
    int chance() const { return chance_; }
    // The field had the value `was`.
    FLZ_ALWAYS_INLINE void learn(std::uint32_t was, const std::array<Expected, kExpected>& expected, std::int32_t dither)
    {
        const bool right = was == value_;
        weights_.learn<kInputs, true>(x_.data(), right ? 4096 : 0, dither);
        learn_trust(was, expected);
        word_detail::slot_update(*all_, right, 255);
        for (std::uint32_t* s : seen_)
            word_detail::slot_update(*s, right);
    }
    // The same where choose() was false.
    FLZ_ALWAYS_INLINE void learn_trust(std::uint32_t was, const std::array<Expected, kExpected>& expected)
    {
        for (std::size_t e = 0; e < kExpected; ++e)
            if (votes_[e] != nullptr)
                word_detail::slot_update(*votes_[e], expected[e].value == was, 255);
    }

private:
    static constexpr std::array<std::size_t, 8> kContexts{3, 5, 6, 8, 9, 10, 11, 14};  // of the field's
    static constexpr std::size_t kInputs = kExpected + 2 + kContexts.size(), kClasses = 32;
    static constexpr int kTogetherBits = 16;
    static std::uint32_t chance_of(std::uint32_t slot) { return (slot ^ 0x80000000u) >> 16; }

    int shift_ = 0;
    PageVector<std::uint32_t> by_trust_, together_, by_context_;  // slots (word_detail::slot_update)
    PacedWeights<24, 200> weights_;
    alignas(16) std::array<std::int16_t, kInputs> x_ = [] {
        std::array<std::int16_t, kInputs> a{};
        a[kExpected + 1] = 256;
        return a;
    }();
    std::array<std::uint32_t*, kExpected> votes_{};
    std::array<std::uint32_t*, kContexts.size()> seen_{};
    std::uint32_t* all_ = nullptr;
    std::size_t best_ = 0;
    std::uint32_t value_ = 0;
    int chance_ = 0;
};

inline constexpr std::int32_t kLimit = 250;  // a slot seen this often adapts no slower

// The arithmetic of the settings with `runs`: slots and histories in lanes of
// 16 bits, eight at a time. The two ways to write it give the same numbers.
//
// A slot (word_detail::slot_update) moves towards a bit by 1 / (n + 1.5) of
// the way when it has seen n. By that n: what stays of the distance, of
// 65536, above; and below it, how much the slot counts by itself (kSure).
inline constexpr std::array<std::uint32_t, 256> kOfTimes = [] {
    std::array<std::uint32_t, 256> a{};
    for (std::uint32_t n = 0; n < a.size(); ++n)
        a[n] = (65536 - 65536 * 2 / (2 * n + 3)) << 16 | static_cast<std::uint32_t>(kSure[n]) << 7;
    return a;
}();
// The vote of a slot, by its 12 highest bits.
inline constexpr std::array<std::int16_t, 4096> kStretchOfSlot = [] {
    std::array<std::int16_t, 4096> a{};
    for (std::size_t p = 0; p < a.size(); ++p)
        a[p] = kStretch12[p ^ 0x800];
    return a;
}();
// A slot after `bit`.
constexpr std::uint32_t moved_slot(std::uint32_t slot, std::uint32_t bit)
{
    const std::uint32_t n = slot & 255, seen = slot >> 8 & 255, flip = bit != 0 ? 0xffff : 0;
    const std::uint32_t p = ((slot >> 16 ^ 0x8000 ^ flip) * (kOfTimes[n] >> 16) >> 16) ^ flip;
    const std::uint32_t next = seen == 0 ? 2 | bit : ((seen << 1 | bit) & 255) | (seen & 128);
    return (p ^ 0x8000) << 16 | next << 8 | std::min<std::uint32_t>(n + 1, kLimit);
}
// What usually follows the last bits that a slot saw: a probability above, as
// in a slot, and the part of the way by which it moves, of 65536, which gets
// smaller each time.
inline constexpr std::uint32_t kFreshHistory = 0xb000, kSlowestHistory = 256;

#if defined(__GNUC__) && __BYTE_ORDER__ == __ORDER_LITTLE_ENDIAN__ && (defined(__clang__) || __GNUC__ >= 12)
using Halves = std::uint16_t __attribute__((vector_size(16)));
using SignedHalves = std::int16_t __attribute__((vector_size(16)));
using FourHalves = std::uint16_t __attribute__((vector_size(8)));
using FourWords = std::uint32_t __attribute__((vector_size(16)));
// The upper and the lower halves of eight words.
FLZ_ALWAYS_INLINE std::array<Halves, 2> apart(const std::uint32_t* words)
{
    Halves a, b;
    std::memcpy(&a, words, sizeof a);
    std::memcpy(&b, words + 4, sizeof b);
    return {__builtin_shufflevector(a, b, 1, 3, 5, 7, 9, 11, 13, 15), __builtin_shufflevector(a, b, 0, 2, 4, 6, 8, 10, 12, 14)};
}
FLZ_ALWAYS_INLINE void together(std::uint32_t* words, Halves upper, Halves lower)
{
    const Halves a = __builtin_shufflevector(lower, upper, 0, 8, 1, 9, 2, 10, 3, 11), b = __builtin_shufflevector(lower, upper, 4, 12, 5, 13, 6, 14, 7, 15);
    std::memcpy(words, &a, sizeof a);
    std::memcpy(words + 4, &b, sizeof b);
}
// The upper halves of the products.
FLZ_ALWAYS_INLINE Halves upper_products(Halves a, Halves b)
{
    const auto low = [](Halves v) { return __builtin_convertvector(FourHalves(__builtin_shufflevector(v, v, 0, 1, 2, 3)), FourWords); };
    const auto high = [](Halves v) { return __builtin_convertvector(FourHalves(__builtin_shufflevector(v, v, 4, 5, 6, 7)), FourWords); };
    return __builtin_shufflevector(Halves(low(a) * low(b)), Halves(high(a) * high(b)), 1, 3, 5, 7, 9, 11, 13, 15);
}
// The votes of kCount slots by how often each was seen, whose entries of kOfTimes are given; returns how many were seen at all.
template <std::size_t kCount> FLZ_ALWAYS_INLINE std::size_t weigh_certainty(const std::uint32_t* slots, const std::uint32_t* of_times, std::int16_t* votes)
{
    Halves unseen{};
    for (std::size_t i = 0; i < kCount; i += 8) {
        const auto [p, state] = apart(slots + i);
        const auto [stays, sure] = apart(of_times + i);
        const Halves v = upper_products(p, sure) - (Halves(SignedHalves(p) < 0) & sure);  // the probability has a sign here, the other factor none
        std::memcpy(votes + i, &v, sizeof v);
        unseen -= Halves(state == 0);
    }
    std::size_t known = kCount;
    for (int k = 0; k < 8; ++k)
        known -= unseen[k];
    return known;
}
// moved_slot() for kCount slots.
template <std::size_t kCount> FLZ_ALWAYS_INLINE void move_slots(std::uint32_t* slots, const std::uint32_t* of_times, int bit)
{
    const auto turned = static_cast<std::uint16_t>(bit != 0 ? 0x7fff : 0x8000);  // GCC takes the choice itself for an int, which it does not add to a vector
    const Halves none{}, flip = none + turned, newest = none + static_cast<std::uint16_t>(bit << 8);
    for (std::size_t i = 0; i < kCount; i += 8) {
        const auto [p, state] = apart(slots + i);
        const auto [stays, sure] = apart(of_times + i);
        const Halves n = state & 0xff, first = Halves(state == 0) & 0x200;
        const Halves seen = ((state & 0xff00) << 1) | (state & 0x8000) | first | newest;
        together(slots + i, upper_products(p ^ flip, stays) ^ flip, seen | (n + 1 + Halves(n >= static_cast<std::uint16_t>(kLimit))));
    }
}
template <std::size_t kCount> FLZ_ALWAYS_INLINE void move_histories(std::uint32_t* histories, int bit)
{
    const auto turned = static_cast<std::uint16_t>(bit != 0 ? 0x7fff : 0x8000);  // GCC takes the choice itself for an int, which it does not add to a vector
    const Halves none{}, flip = none + turned, least = none + static_cast<std::uint16_t>(kSlowestHistory);
    for (std::size_t i = 0; i < kCount; i += 8) {
        const auto [p, rate] = apart(histories + i);
        const Halves next = rate - upper_products(rate, rate);
        together(histories + i, upper_products(p ^ flip, Halves(none - rate)) ^ flip, next < least ? least : next);
    }
}
#else
template <std::size_t kCount> FLZ_ALWAYS_INLINE std::size_t weigh_certainty(const std::uint32_t* slots, const std::uint32_t* of_times, std::int16_t* votes)
{
    std::size_t known = 0;
    for (std::size_t i = 0; i < kCount; ++i) {
        votes[i] = static_cast<std::int16_t>((static_cast<std::int32_t>(slots[i]) >> 16) * static_cast<std::int32_t>(of_times[i] & 0xffff) >> 16);
        known += (slots[i] & 0xffff) != 0;
    }
    return known;
}
template <std::size_t kCount> FLZ_ALWAYS_INLINE void move_slots(std::uint32_t* slots, const std::uint32_t*, int bit)
{
    for (std::size_t i = 0; i < kCount; ++i)
        slots[i] = moved_slot(slots[i], static_cast<std::uint32_t>(bit));
}
template <std::size_t kCount> FLZ_ALWAYS_INLINE void move_histories(std::uint32_t* histories, int bit)
{
    const std::uint32_t flip = bit != 0 ? 0x7fff : 0x8000;
    for (std::size_t i = 0; i < kCount; ++i) {
        const std::uint32_t p = histories[i] >> 16 ^ flip, rate = histories[i] & 0xffff;
        histories[i] = ((p * (65536 - rate) >> 16) ^ flip) << 16 | std::max(rate - (rate * rate >> 16), kSlowestHistory);
    }
}
#endif

// A FineRefiner of half as many steps, each context in 128 bytes, for tables
// that are asked in places all over them: what is asked is on its way early.
class SpreadRefiner {
public:
    static constexpr std::uint64_t bytes(std::uint64_t contexts) { return contexts * kRow * sizeof(std::uint32_t); }
    void set_up(std::size_t contexts)
    {
        table_.allocate(contexts * kRow);
        for (std::size_t i = 0; i < contexts * kRow; ++i)
            table_.data()[i] = static_cast<std::uint32_t>(word_detail::squash22((static_cast<int>(std::min(i % kRow, kSteps - 1)) - 12) * 256)) << 10 | 6;
    }
    FLZ_ALWAYS_INLINE void look_up(std::size_t context)
    {
        row_ = table_.data() + context * kRow;
        prefetch(row_);
        prefetch(row_ + kRow / 2);
    }
    FLZ_ALWAYS_INLINE int refine(int d)  // 22 bits
    {
        const int at = d + word_detail::kWidest;
        weight_ = at & 255;
        row_ += at >> 8;
        return static_cast<int>((std::int64_t{row_[0] >> 10} * (256 - weight_) + std::int64_t{row_[1] >> 10} * weight_) >> 8);
    }
    FLZ_ALWAYS_INLINE void learn(int bit)
    {
        std::uint32_t& t = row_[weight_ > 127 ? 1 : 0];
        const std::uint32_t n = t & 1023;
        std::int32_t p = static_cast<std::int32_t>(t >> 10);
        p += static_cast<std::int32_t>(std::int64_t{(bit != 0 ? (1 << 22) - 1 : 0) - p} * (327680 / (5 * static_cast<std::int32_t>(n) + 8)) >> 16);
        t = static_cast<std::uint32_t>(p) << 10 | std::min<std::uint32_t>(n + 1, 255);
    }

private:
    static constexpr std::size_t kSteps = 25, kRow = 32;
    word_detail::ZeroedWords table_;
    std::uint32_t* row_ = nullptr;
    int weight_ = 0;
};

// Codes fields, bit by bit. The slots of a context for up to four bits lie in
// one bucket of 16 words (word_detail::Buckets): each holds a probability in
// its high 16 bits, how often it was seen in its low 8, and between them the
// last bits it saw, from a leading 1. The decisions pass through a `Port`.
template <bool kDecode, FieldSettings kSettings, class Port = CodePort<kDecode>> class FieldModel {
public:
    static constexpr std::size_t kContexts = kSettings.contexts, kExpected = kSettings.expects;
    static constexpr std::size_t kMade = kSettings.made ? 8 : 0, kAll = kContexts + kMade;  // contexts that the model makes itself, and all of them
    static constexpr std::size_t kFields = 32, kMaxFieldBits = 32, kKinds = 64, kChoices = 256, kOtherChoices = 2048, kOtherSets = kOtherChoices * (kSettings.others_by_bit ? 8 : 1);
    static constexpr std::size_t kBestTwo = 8;  // where among the expected values the best candidates of the voters stand
    static constexpr bool kFine = kSettings.fine;

    std::array<std::uint64_t, kContexts> context{};
    std::array<Expected, kExpected> expected{};
    std::size_t kind = 0;    // of what is coded, below kKinds: chooses weights
    std::size_t choice = 0;  // the same, below kChoices, where the settings ask for it
    std::array<std::size_t, kSettings.others> others{};  // further choices, each below kOtherChoices
    bool whole_words = true;  // fields of 32 bits follow the values expected of them; if not, 0 only
    // Where not every value may stand, by the bits so far from a leading 1: 1
    // when a 0 may follow, plus 2 when a 1 may. What only one bit may follow
    // costs nothing.
    const std::uint8_t* may_follow = nullptr;
    // With the setting `counted`: how many of the numbers that each come once
    // are left under every node of the tree of their bits, and the node of it
    // that this field starts at. A bit is the more likely the more are left
    // where it leads. None when null.
    const std::uint32_t* left_over = nullptr;
    std::size_t left_from = 1;
    // With the setting `ranked`: the candidates for the next field, each with its share. None when null.
    const Votes* votes = nullptr;
    // The same, but they are weighed only where the bits of the field are
    // coded, and learn from that. With 14 expected values, the two best of
    // them are two of those, from kBestTwo on. None when null.
    Voters* voters = nullptr;
    // Packing: what the coder of the fields tells its progress by.
    struct NotCounted {
        void add(std::size_t) {}
    };
    [[no_unique_address]] std::conditional_t<kDecode, NotCounted, CodedBytes> coded;

    // Buckets: 2^bits per context.
    FieldModel(int bits, std::vector<std::uint8_t>* out, std::span<const std::uint8_t> in)
        requires std::is_same_v<Port, CodePort<kDecode>>
        : FieldModel(bits, std::in_place, out, in)
    {
    }
    explicit FieldModel(int bits, const Port& port)
        requires(!std::is_same_v<Port, CodePort<kDecode>>)
        : FieldModel(bits, std::in_place, port)
    {
    }
    template <class... Parts> FieldModel(int bits, std::in_place_t, Parts&&... parts) : shift_(64 - bits), port_(std::forward<Parts>(parts)...)
    {
        words_.allocate((kAll * 16) << bits);
        for (std::size_t i = 0; i < kAll; ++i)
            buckets_[i] = words_.data() + ((i * 16) << bits);
        if constexpr (kSettings.runs) {
            shift_ = 64 - (bits - 1);
            fill_runs();
            set_up_last(last_by_kind_, kFields * kKinds);
            third_refiner_.set_up(std::size_t{1} << kThirdRefinerBits);
        }
        if constexpr (kSettings.made) {
            value_bits_ = value_bits(bits);
            values_.assign(kAsked.size() << value_bits_, 0);
        }
        const auto set_up = [](auto& weights, std::size_t sets) { weights.set_up(kInputs, sets, kSettings.first_weight); };
        set_up(by_place_, kFields * kMaxFieldBits);
        set_up(by_expected_, kFields << kExpectedBits);
        set_up(by_known_, kFields * (kContexts + 1));
        set_up(by_kind_, kFields * kKinds);
        if constexpr (kSettings.node_fields != 0)
            set_up(by_node_, kSettings.node_fields * 256);
        if constexpr (kSettings.by_choice)
            set_up(by_choice_, kChoices * 8);
        for (Weights& w : by_other_)
            set_up(w, kOtherSets);
        set_up_last(last_, kFields * kMaxFieldBits * kAgreeing);
        first_refiner_.set_up(kFields * kMaxFieldBits * 2);
        second_refiner_.set_up(std::size_t{1} << kRefinerBits);
        trust_.assign(kExpected * kFields * kClasses * 4, (std::uint32_t{56000} ^ 0x8000) << 16 | 2);
        history_.assign((kFields * 3 * kAll) << 8, kSettings.runs ? kFreshHistory : 0u);
        if constexpr (kSettings.at_once)
            favourite_.set_up(kFields, std::min(bits, kMostFavouriteBits));
    }
    // `sets` sets of weights of a last mixing: alike for all that the sets of the first one say, and none for the shares of a ranking.
    static void set_up_last(PageVector<std::int32_t>& last, std::size_t sets)
    {
        last.assign(sets * kLasts, 65536 / static_cast<std::int32_t>(kSets));
        if constexpr (kSettings.ranked)
            for (std::size_t i = kSets; i < last.size(); i += kLasts)
                last[i] = 0;
    }
    // The bytes that a model of 2^bits buckets per context takes, with 1 MiB
    // for all that is not a table.
    static constexpr std::uint64_t bytes(int bits)
    {
        constexpr std::uint64_t kSetsInAll = kFields * kMaxFieldBits + (kFields << kExpectedBits) + kFields * (kContexts + 1) + kFields * kKinds + kSettings.node_fields * 256 +
                                             (kSettings.by_choice ? kChoices * 8 : 0) + kSettings.others * kOtherSets;
        const std::uint64_t numbers = kFields * kMaxFieldBits * kAgreeing * kLasts + kExpected * kFields * kClasses * 4 + ((kFields * 3 * kAll) << 8) +
                                      (kSettings.runs ? kFields * kKinds * kLasts : 0) + (kSettings.made ? kAsked.size() << value_bits(bits) : 0);
        return (std::uint64_t{1} << 20) + (std::uint64_t{kAll * 64} << bits) + Weights::bytes(kInputs, kSetsInAll) + numbers * sizeof(std::uint32_t) +
               Refiner::bytes(kFields * kMaxFieldBits * 2) + SecondRefiner::bytes(std::uint64_t{1} << kRefinerBits) +
               (kSettings.runs ? SecondRefiner::bytes(std::uint64_t{1} << kThirdRefinerBits) : 0) +
               (kSettings.at_once ? Favourite<kExpected>::bytes(kFields, std::min(bits, kMostFavouriteBits)) : 0);
    }

    void finish() { port_.finish(); }

    // Starts from the weights that a model of the same settings had after
    // other inputs. `sets` says which sets of weights the rows of `weights`
    // are: the numbers run through those by place, by expected values, by kind
    // and by the number of contexts that know something, of which only every
    // fourth part of them all is there and serves its neighbours. The first
    // rows are sets by place, and `last` holds the weights of the last mixing
    // for the same places. Every other set starts from the one by place.
    //
    // A row has a weight for every input, in their order (kInputs). It may also
    // come from a model without `made` that was the same otherwise.
    template <std::size_t kRows, std::size_t kRow, std::size_t kPlaces, std::size_t kLastRow>
    void teach(const std::uint16_t (&sets)[kRows], const char (&weights)[kRows][kRow], const char (&last)[kPlaces][kLastRow])
        requires(kFine && kSettings.taught)
    {
        // An older lesson knows nothing of the contexts that the model makes itself, which count for nothing at first.
        constexpr bool kWhole = kRow == kInputs + 1;
        // Lessons of models without a ranking have no weights for its part in the last mixing.
        constexpr std::size_t kGiven = (kLastRow - 1) / kAgreeing;
        static_assert((kWhole || kRow == 3 * kContexts + kExpected + 3) && (kGiven == kLasts || kGiven == kSets) && kLastRow == kAgreeing * kGiven + 1 && kPlaces <= kRows);
        std::array<char, kInputs> row;
        const auto widened = [&row](const char(&from)[kRow]) {
            row.fill(static_cast<char>(kNoWeight));
            constexpr std::size_t kOfContexts = kWhole ? kAsWell : 3 * kContexts;
            for (std::size_t i = 0; i < kOfContexts; ++i)
                row[kWhole ? i : i / kContexts * kAll + i % kContexts] = from[i];
            std::copy_n(from + kOfContexts, kExpected + 2, row.begin() + kAsWell);
            return row.data();
        };
        for (std::size_t r = 0; r < kRows; ++r) {
            std::size_t set = sets[r];
            if (set < kFields * kMaxFieldBits)
                by_place_.teach(kInputs, set, widened(weights[r]));
            else if ((set -= kFields * kMaxFieldBits) < kFields << kExpectedBits)
                by_expected_.teach(kInputs, set, widened(weights[r]));
            else if ((set -= kFields << kExpectedBits) < kFields * kKinds)
                by_kind_.teach(kInputs, set, widened(weights[r]));
            else if ((set -= kFields * kKinds) < kFields * kKnownParts)
                by_known_.teach(kInputs, set / kKnownParts * (kContexts + 1) + set % kKnownParts * kKnownStep, widened(weights[r]));
        }
        for (std::size_t f = 0; f < kFields; ++f)
            for (std::size_t k = 0; k <= kContexts; ++k)
                if (const std::size_t from = (k + kKnownStep / 2) / kKnownStep * kKnownStep; from != k)
                    by_known_.copy(kInputs, f * (kContexts + 1) + k, f * (kContexts + 1) + from);
        for (std::size_t r = 0; r < kPlaces; ++r)
            for (std::size_t i = 0; i < kAgreeing * kGiven; ++i)
                last_[(sets[r] * kAgreeing + i / kGiven) * kLasts + i % kGiven] = (last[r][i] - kNoWeight) * kLastStep;
    }

    // Has the votes of a ranking count for something after `teach` with the weights of a model that had none.
    void start_votes()
        requires(kFine && kSettings.ranked)
    {
        for (Weights* const w : {&by_place_, &by_expected_, &by_kind_, &by_known_})
            w->start_input(kInputs, kInputs - 1, 2000);
    }

    // A decision of the caller's own, with its chance to be 1, of 65536.
    std::uint32_t code_by(int chance, std::uint32_t value) { return static_cast<std::uint32_t>(port_.code(static_cast<int>(value & 1), chance)); }

    // Codes the lowest `bits` bits of `value` as `field`, and returns them.
    // With `kMayEnd`, a leading 1 is all of the value: nothing follows it.
    template <bool kMayEnd = false> std::uint32_t code(std::size_t field, int bits, std::uint32_t value)
    {
        if constexpr (kSettings.runs) {
            return code_ahead<kMayEnd>(field, bits, value);
        } else {
            return code_value<kMayEnd>(field, bits, value);
        }
    }

private:
    // The value for the settings with `runs`: what is looked up in memory is on its way before any of it is waited for.
    template <bool kMayEnd> std::uint32_t code_ahead(std::size_t field, int bits, std::uint32_t value)
    {
        std::array<bool, kExpected> alive{};
        for (std::size_t e = 0; e < kExpected; ++e)
            alive[e] = expected[e].trust >= 0 && (bits < 32 ? expected[e].value >> bits == 0 : whole_words || expected[e].value == 0);
        if constexpr (kSettings.made)
            make_contexts(field);
        const std::uint32_t most = bits > 1 ? favourite_.pick(field, expected, alive, context, kPromising) : 0;
        groups_[0].node = 0;
        if (most < kNearlySure) {  // the bits are likely to be coded one by one
            look_up(field, 1, groups_[0]);
            if constexpr (kSettings.ranked)
                if (voters != nullptr) {
                    voters->prepare();
                    prepared_ = true;
                }
        }
        std::uint32_t was = 0;
        if (most == 0) {
            was = by_groups<kMayEnd>(field, bits, value, alive);
            if (bits > 1)
                favourite_.learn_trust(was, expected);
        } else {
            favourite_.weigh(field, expected, alive);
            const std::uint32_t likely = favourite_.value();
            was = likely;
            if (favourite_.chance() < 65536 - kSettings.uncertain) {
                was = by_groups<kMayEnd>(field, bits, value, alive);
            } else if (port_.code((value & mask_of(bits)) == likely ? 1 : 0, favourite_.chance()) == 0) {
                // What the others say of the same value counts no more, and that it is not this one is a class of its own.
                for (std::size_t e = 0; e < kExpected; ++e)
                    alive[e] = alive[e] && (e == favourite_.which() || expected[e].value != likely);
                const int trust = std::exchange(expected[favourite_.which()].trust, kRefuted);
                was = by_groups<kMayEnd>(field, bits, value, alive, likely);
                expected[favourite_.which()].trust = trust;
            }
            turn_ = static_cast<std::uint16_t>(turn_ + 0x9E37);
            favourite_.learn(was, expected, turn_);
        }
        prepared_ = false;
        if constexpr (kSettings.made)
            remember(was);
        return was;
    }
    // The value for all other settings.
    template <bool kMayEnd> std::uint32_t code_value(std::size_t field, int bits, std::uint32_t value)
    {
        std::array<bool, kExpected> alive{};
        for (std::size_t e = 0; e < kExpected; ++e)
            alive[e] = expected[e].trust >= 0 && (bits < 32 ? expected[e].value >> bits == 0 : whole_words || expected[e].value == 0);
        if constexpr (kSettings.at_once) {
            if (bits > 1 && favourite_.template choose<kSettings.promising>(field, expected, alive, context)) {
                const std::uint32_t likely = favourite_.value();
                const bool asks = favourite_.chance() >= 65536 - kSettings.uncertain;
                std::uint32_t was = likely;
                if (!asks) {
                    was = by_bits<kMayEnd>(field, bits, value, alive);
                } else if (port_.code((value & mask_of(bits)) == likely ? 1 : 0, favourite_.chance()) == 0) {
                    // What the others say of the same value counts no more, and that it is not this one is a class of its own.
                    for (std::size_t e = 0; e < kExpected; ++e)
                        alive[e] = alive[e] && (e == favourite_.which() || expected[e].value != likely);
                    const int trust = std::exchange(expected[favourite_.which()].trust, kRefuted);
                    was = by_bits<kMayEnd>(field, bits, value, alive, likely);
                    expected[favourite_.which()].trust = trust;
                }
                turn_ = static_cast<std::uint16_t>(turn_ + 0x9E37);
                favourite_.learn(was, expected, turn_);
                return was;
            }
            if (bits > 1 && kSettings.promising != 0) {
                const std::uint32_t was = by_bits<kMayEnd>(field, bits, value, alive);
                favourite_.learn_trust(was, expected);
                return was;
            }
        }
        return by_bits<kMayEnd>(field, bits, value, alive);
    }

    static constexpr std::uint32_t mask_of(int bits) { return static_cast<std::uint32_t>((std::uint64_t{1} << bits) - 1); }

    // Codes a field by `code`, with what the voters say of its value, and has
    // them learn it. The values expected that are `alive` may still come true.
    // The field does not have the value `refused`, where that is one.
    template <class Code> std::uint32_t with_voters(std::array<bool, kExpected>& alive, std::uint32_t refused, const Code& code)
    {
        if constexpr (kSettings.ranked)
            if (voters != nullptr) {
                if (!prepared_)
                    voters->prepare();
                const Votes shares = voters->vote(refused);
                votes = &shares;
                if constexpr (kExpected > kBestTwo) {
                    const std::array<Expected, 2> best = voters->best_two();
                    for (std::size_t k = 0; k < best.size(); ++k) {
                        expected[kBestTwo + k] = best[k];
                        alive[kBestTwo + k] = best[k].trust >= 0;
                    }
                }
                const std::uint32_t was = code();
                voters->learn(was);
                votes = nullptr;
                if constexpr (kExpected > kBestTwo)
                    expected[kBestTwo].trust = expected[kBestTwo + 1].trust = -1;
                return was;
            }
        return code();
    }

    // The same, a bit at a time.
    template <bool kMayEnd> std::uint32_t by_bits(std::size_t field, int bits, std::uint32_t value, std::array<bool, kExpected> alive, std::uint32_t refused = Voters::kNone)
    {
        return with_voters(alive, refused, [&] { return bit_by_bit<kMayEnd>(field, bits, value, alive); });
    }
    template <bool kMayEnd> std::uint32_t bit_by_bit(std::size_t field, int bits, std::uint32_t value, std::array<bool, kExpected> alive)
    {
        std::uint32_t node = 1;  // the bits before, from a leading 1
        int left = bits;
        Places places;
        while (left > 0) {
            const int group = left % 4 != 0 ? left % 4 : 4;
            if (places.node != node)
                look_up(field, node, places);
            const std::array<std::uint32_t*, kContexts> bucket = claim(places);
            // The next buckets are most likely those after an expected value, and on their way while these bits are coded.
            if (kSettings.at_once && left > group)
                if (const auto e = static_cast<std::size_t>(std::find(alive.begin(), alive.end(), true) - alive.begin()); e < kExpected)
                    look_up(field, node << group | (expected[e].value >> (left - group) & mask_of(group)), places);
            std::uint32_t slot = 1;
            for (int k = 0; k < group; ++k) {
                --left;
                int bit = 0;
                if (may_follow != nullptr && may_follow[node] != 3) {
                    bit = may_follow[node] == 2 ? 1 : 0;
                    for (std::size_t e = 0; e < kExpected; ++e)
                        alive[e] = alive[e] && (expected[e].value >> left & 1) == static_cast<std::uint32_t>(bit);
                } else {
                    bit = code_bit(field, bits, left, node, value >> left & 1, bucket, slot, alive);
                }
                if (kMayEnd && bit != 0 && left == bits - 1)
                    return std::uint32_t{1} << left;
                node = node << 1 | static_cast<std::uint32_t>(bit);
                slot = slot << 1 | static_cast<std::uint32_t>(bit);
            }
        }
        return node & mask_of(bits);
    }

    using Weights = PacedWeights<kSettings.last_pace, kSettings.first_pace>;
    using Refiner = std::conditional_t<kFine, word_detail::FineRefiner, word_detail::Refiner>;
    using SecondRefiner = std::conditional_t<kSettings.runs, SpreadRefiner, Refiner>;  // that asks by a context
    // The inputs: what the slots of all contexts say, what followed the last bits they saw, how sure those of the coder's own contexts are;
    // then one per expected value, a constant, and one for votes from elsewhere.
    static constexpr std::size_t kAsWell = 2 * kAll + kContexts, kInputs = kAsWell + kExpected + 2;
    static constexpr std::size_t kExpectedBits = kExpected == 6 ? 6 : 7;     // weights are chosen by which of the first ones agree, and whether one of the others does
    static constexpr std::size_t kSets = kSettings.sets(), kLasts = kSets + (kSettings.ranked ? 1 : 0), kAgreeing = kSettings.by_agreeing ? 4 : 1;
    static constexpr std::array<std::size_t, 8> kAsked{3, 5, 6, 8, 9, 10, 11, 14};  // the contexts that others are made of (`made`)
    static constexpr int value_bits(int bits) { return bits - 3; }  // 2 to the power of it: the values kept for each of them
    static constexpr int kThirdRefinerBits = 16;
    static constexpr int kRefinerBits = kSettings.refiner_bits, kMostFavouriteBits = 18;
    static constexpr std::size_t kKnownParts = 5, kKnownStep = kContexts / (kKnownParts - 1);  // of the sets by known contexts that are taught
    static constexpr int kRefuted = 32, kClasses = kRefuted + 1;  // of trust; the last one is that of a value which the field does not have
    static constexpr int kNoError = kSettings.at_once ? 8 : -1;
    static constexpr std::uint32_t kPromising = std::max<std::uint32_t>(kSettings.promising, 1);
    static constexpr std::uint32_t kNearlySure = 56000;  // of 65536: a favourite right this often is waited for before the contexts are looked up
    static constexpr int kNoStep = 200;  // errors up to this, of 32768, leave the weights of a model with `runs` as they are
    static_assert((kExpected == 6 || kExpected == 14) && kContexts % 8 == 0);
    static_assert(kSettings.node_fields == 0 || kFields % kSettings.node_fields == 0);
    static_assert(kSettings.others <= 6 && (kFine || (kSettings.others == 0 && !kSettings.at_once)));
    static_assert(!kSettings.runs || (kFine && kSettings.at_once && !kSettings.advised && !kSettings.counted && kAll <= 64));
    static_assert(!kSettings.made || (kSettings.runs && kContexts >= 16));
    static_assert((kSettings.advised ? 1 : 0) + (kSettings.counted ? 1 : 0) + (kSettings.ranked ? 1 : 0) <= 1 && !(kSettings.advised && kExpected != 6));

    // With the setting `made`: the last two values that a field had under each
    // of eight contexts (kAsked), 12 bits of a hash of each, and 8 bits that
    // tell the context. Contexts are made of them that say what the values
    // under several contexts have in common, whatever the contexts are.
    FLZ_ALWAYS_INLINE void make_contexts(std::size_t field)
    {
        std::array<std::uint64_t, 16> last{}, both{};  // of the values, by the context
        for (std::size_t k = 0; k < kAsked.size(); ++k) {
            const std::size_t i = kAsked[k];
            const std::uint64_t z = (context[i] + (std::uint64_t{field} << 8 | i)) * 0x9E3779B97F4A7C15ULL, y = (z ^ z >> 29) * 0xD6E8FEB86659FD93ULL;
            kept_at_[k] = &values_[k << value_bits_ | static_cast<std::size_t>(y >> (64 - value_bits_))];
            whose_[k] = static_cast<std::uint32_t>(y & 0xff);
            const std::uint32_t v = *kept_at_[k];
            saw_[k] = v >> 24 == whose_[k] ? v & 0xffffff : 0;
            last[i] = saw_[k] & 0xfff;
            both[i] = saw_[k];
        }
        const auto h = [](std::uint64_t a, std::uint64_t b, std::uint64_t c = 0, std::uint64_t d = 0) {
            return (((a * 0x9E3779B97F4A7C15ULL ^ b) * 0xD6E8FEB86659FD93ULL ^ c) * 0x9E3779B97F4A7C15ULL ^ d) * 0xC4CEB9FE1A85EC53ULL;
        };
        made_ = {h(1, last[14], last[3]), h(2, last[5], last[8]), h(3, last[6], last[9]), h(4, last[10], last[11]),
                 h(5, both[14]), h(6, both[5]), h(7, last[3], last[9], last[10]), h(8, last[8], last[14], last[11])};
    }
    // The field had this value.
    FLZ_ALWAYS_INLINE void remember(std::uint32_t value)
    {
        const std::uint32_t mark = (value * 0x9E3779B1u >> 20) | 1u;
        for (std::size_t k = 0; k < kAsked.size(); ++k) {
            const std::uint32_t v = saw_[k];
            *kept_at_[k] = whose_[k] << 24 | ((v & 0xfff) == mark ? v : (v << 12 & 0xfff000) | mark);
        }
    }

    // Where the buckets of all contexts may be for the bits that follow `node`,
    // 0 for none: each in one of two neighbours, the first of which is given.
    struct Places {
        std::uint32_t node = 0;
        std::array<std::uint32_t, kContexts> check;
        std::array<std::uint32_t*, kContexts> bucket;
    };
    FLZ_ALWAYS_INLINE void look_up(std::size_t field, std::uint32_t node, Places& places)
    {
        places.node = node;
        for (std::size_t i = 0; i < kContexts; ++i) {
            std::uint64_t z = (context[i] + (std::uint64_t{node} << 32 | (kSettings.field_in_contexts ? field : 0) << 8 | i)) * 0x9E3779B97F4A7C15ULL;
            z = (z ^ z >> 32) * 0xD6E8FEB86659FD93ULL;
            places.check[i] = static_cast<std::uint32_t>(z & 0xffff) | 0x10000u;
            places.bucket[i] = buckets_[i] + ((static_cast<std::size_t>(z >> shift_) & ~std::size_t{1}) << 4);
            prefetch(places.bucket[i]);
        }
    }
    // The bucket of every context there. Where neither of the two is its own,
    // the one whose first slot was seen less is cleared for it.
    FLZ_ALWAYS_INLINE std::array<std::uint32_t*, kContexts> claim(const Places& places)
    {
        const std::array<std::uint32_t, kContexts>& check = places.check;
        std::array<std::uint32_t*, kContexts> bucket;
        for (std::size_t i = 0; i < kContexts; ++i) {
            std::uint32_t* const a = places.bucket[i];
            std::uint32_t* const b = a + 16;
            std::uint32_t* const own = b[0] == check[i] ? b : a;
            if (own[0] == check[i]) {
                bucket[i] = own;
                continue;
            }
            const std::uint32_t in_a = a[0] == 0 ? 0 : (a[1] & 255) + 1, in_b = b[0] == 0 ? 0 : (b[1] & 255) + 1;
            std::uint32_t* const victim = in_a <= in_b ? a : b;
            std::memset(victim, 0, 64);
            victim[0] = check[i];
            bucket[i] = victim;
        }
        return bucket;
    }

    // What follows is for the settings with `runs`.
    //
    // Most contexts were always followed by the same bits, and then a bucket
    // says no more than those bits and how often they came: a run, one word.
    // A station of the table, 128 bytes, has a line of 16 runs and a bucket for
    // a context that different bits followed. A second such context may have the
    // bucket of the station next door (kGuest). While the bits of a group are
    // coded, a run stands for the bucket that the same bits would have left
    // (`runs_`); it becomes one when others come.
    //
    // A run is 16 bits of the hash, in the first half of the line, and 16 in
    // the second: how often it came, and up to four bits, the first one highest
    // whatever their number.
    static constexpr std::uint32_t kPathBits = 4, kTimesBits = 6, kMostTimes = (1 << kTimesBits) - 1, kRunBits = kPathBits + kTimesBits;
    // The first word of a bucket: 16 bits of the hash of its context, that it is taken, and 15 bits of the
    // hash of the context of the same station whose bucket is next door.
    static constexpr std::uint32_t kCheck = 0xffff, kTaken = 0x10000, kGuest = 0x7fff, kGuestShift = 17;
    static constexpr std::uint32_t kExactTimes = 32, kTimesStep = 7;  // so many times are counted one by one; from there on, one in seven
    void fill_runs()
    {
        runs_.allocate(std::size_t{16} << kRunBits);
        std::array<std::uint32_t, 2> after{};  // slots that this bit alone followed n times
        for (std::uint32_t times = 0, n = 0; times <= kMostTimes; ++times) {
            for (const std::uint32_t until = times <= kExactTimes ? times : kExactTimes + (times - kExactTimes) * kTimesStep; n < until; ++n)
                after = {moved_slot(after[0], 0), moved_slot(after[1], 1)};
            for (std::uint32_t path = 0; path < 1 << kPathBits; ++path)
                for (std::uint32_t k = 0, slot = 1; k < kPathBits; ++k) {
                    const std::uint32_t bit = path >> (kPathBits - 1 - k) & 1;
                    runs_.data()[(times << kPathBits | path) * 16 + slot] = after[bit];
                    slot = slot << 1 | bit;
                }
        }
    }

    // What is held of the contexts while the bits of a group are coded.
    struct Group {
        std::uint32_t node = 0;  // the bits before the group; 0: none
        std::array<std::uint32_t, kAll> check;            // of a bucket
        std::array<std::uint16_t, kAll> mark;             // of a run
        std::array<std::uint32_t*, kAll> station;         // where the context may be
        std::array<const std::uint32_t*, kAll> slots;     // 16 words: its bucket, or what its run stands for
        std::array<std::uint32_t*, kAll> learned;         // where they are written to; those of a run go nowhere
        std::array<std::uint32_t, kAll> run;              // the place of its run in the line, where it has one
        std::uint64_t runs = 0, unseen = 0;               // which contexts have a run, and which nothing at all, a bit for each
    };
    FLZ_ALWAYS_INLINE void look_up(std::size_t field, std::uint32_t node, Group& g)
    {
        g.node = node;
        const auto one = [&](std::size_t i, std::uint64_t what) {
            std::uint64_t z = (what + (std::uint64_t{node} << 32 | (kSettings.field_in_contexts ? field : 0) << 8 | i)) * 0x9E3779B97F4A7C15ULL;
            z = (z ^ z >> 32) * 0xD6E8FEB86659FD93ULL;
            std::uint32_t* const station = buckets_[i] + (static_cast<std::size_t>(z >> shift_) << 5);
            g.check[i] = (static_cast<std::uint32_t>(z) & kCheck) | kTaken;
            g.mark[i] = static_cast<std::uint16_t>(z >> 20);
            g.station[i] = station;
            prefetch(station);
            prefetch(station + 16);
        };
        for (std::size_t i = 0; i < kContexts; ++i)
            one(i, context[i]);
        for (std::size_t i = 0; i < kMade; ++i)
            one(kContexts + i, made_[i]);
    }
    static constexpr std::size_t kStates = 16;  // where the second halves of the runs begin
    // The place of the run with `mark` in a line; 16: none.
    static FLZ_ALWAYS_INLINE std::uint32_t find_run(const std::uint16_t* line, std::uint16_t mark)
    {
#if defined(__aarch64__) && defined(__ARM_NEON)
        const uint16x8_t m = vdupq_n_u16(mark);
        const uint8x16_t same = vuzp1q_u8(vreinterpretq_u8_u16(vceqq_u16(vld1q_u16(line), m)), vreinterpretq_u8_u16(vceqq_u16(vld1q_u16(line + 8), m)));
        return static_cast<std::uint32_t>(std::countr_zero(vget_lane_u64(vreinterpret_u64_u8(vshrn_n_u16(vreinterpretq_u16_u8(same), 4)), 0))) / 4;
#elif defined(__SSE2__)
        const __m128i m = _mm_set1_epi16(static_cast<std::int16_t>(mark));
        const __m128i a = _mm_cmpeq_epi16(_mm_loadu_si128(reinterpret_cast<const __m128i*>(line)), m), b = _mm_cmpeq_epi16(_mm_loadu_si128(reinterpret_cast<const __m128i*>(line + 8)), m);
        return static_cast<std::uint32_t>(std::countr_zero(static_cast<std::uint32_t>(_mm_movemask_epi8(_mm_packs_epi16(a, b))) | 1u << 16));
#else
        std::uint32_t hits = 1u << 16;
        for (std::uint32_t k = 0; k < 16; ++k)
            hits |= static_cast<std::uint32_t>(line[k] == mark) << k;
        return static_cast<std::uint32_t>(std::countr_zero(hits));
#endif
    }
    // The bucket of the station beside this one, of the context i.
    FLZ_ALWAYS_INLINE std::uint32_t* next_door(std::size_t i, std::uint32_t* station) const { return buckets_[i] + ((static_cast<std::size_t>(station - buckets_[i]) ^ 32) + 16); }
    // What each context there has.
    FLZ_ALWAYS_INLINE void claim(Group& g)
    {
        std::uint64_t with_run = 0, without_bucket = 0;
        const std::uint32_t* const stand_for = runs_.data();
        std::uint32_t* const nowhere = nowhere_.data();
        for (std::size_t i = 0; i < kAll; ++i) {
            std::uint32_t* const station = g.station[i];
            std::uint32_t* bucket = station + 16;
            std::uint32_t head = bucket[0];
            if (head >> kGuestShift == (g.check[i] & kGuest) && (head & (kCheck | kTaken)) != g.check[i]) {
                bucket = next_door(i, station);
                head = bucket[0];
            }
            const bool own = (head & (kCheck | kTaken)) == g.check[i];
            const std::uint16_t* const line = reinterpret_cast<const std::uint16_t*>(station);
            const std::uint32_t k = find_run(line, g.mark[i]);
            const std::uint32_t run = line[kStates + (k & 15)] & (0u - static_cast<std::uint32_t>(k < 16));  // half of the contexts have none, in no order: no branch
            g.run[i] = k;
            g.learned[i] = own ? bucket : nowhere;
            g.slots[i] = own ? bucket : stand_for + (std::size_t{run} << 4);
            without_bucket |= std::uint64_t{!own} << i;
            with_run |= std::uint64_t{k < 16} << i;
        }
        g.runs = with_run & without_bucket;
        g.unseen = without_bucket & ~with_run;
    }
    // After the group: `path` are its bits, as in a run; `size`: how many.
    FLZ_ALWAYS_INLINE void settle(const Group& g, std::uint32_t path, int size)
    {
        for (std::uint64_t which = g.unseen; which != 0; which &= which - 1) {
            const auto i = static_cast<std::size_t>(std::countr_zero(which));
            std::uint16_t* const line = reinterpret_cast<std::uint16_t*>(g.station[i]);
            const std::uint32_t k = seen_least(line + kStates);
            line[k] = g.mark[i];
            line[kStates + k] = static_cast<std::uint16_t>(1u << kPathBits | path);
        }
        for (std::uint64_t which = g.runs; which != 0; which &= which - 1) {
            const auto i = static_cast<std::size_t>(std::countr_zero(which));
            std::uint16_t* const run = reinterpret_cast<std::uint16_t*>(g.station[i]) + kStates + g.run[i];
            if ((*run & ((1 << kPathBits) - 1)) == path) {
                const std::uint32_t times = *run >> kPathBits;
                if (times < kExactTimes || (times < kMostTimes && turn_ % kTimesStep == 0))
                    *run = static_cast<std::uint16_t>(*run + (1u << kPathBits));
            } else {
                *run = 0;
                // The one of the two buckets whose first slot was seen less.
                std::uint32_t* const a = g.station[i] + 16;
                std::uint32_t* bucket = a;
                if ((a[0] & kTaken) != 0)
                    if (std::uint32_t* const b = next_door(i, g.station[i]); (b[0] & kTaken) == 0 || (b[1] & 255) < (a[1] & 255)) {
                        a[0] = (a[0] & (kCheck | kTaken)) | (g.check[i] & kGuest) << kGuestShift;
                        bucket = b;
                    }
                const std::uint32_t still = bucket[0] & kGuest << kGuestShift;
                std::memcpy(bucket, g.slots[i], 64);
                bucket[0] = g.check[i] | still;
                for (std::uint32_t k = 0, slot = 1; k < static_cast<std::uint32_t>(size); ++k) {
                    const std::uint32_t bit = path >> (kPathBits - 1 - k) & 1;
                    bucket[slot] = moved_slot(bucket[slot], bit);
                    slot = slot << 1 | bit;
                }
            }
        }
    }
    // The place of the run that came the fewest times, by the second halves of a line; of several, another one each time.
    FLZ_ALWAYS_INLINE std::uint32_t seen_least(const std::uint16_t* states) const
    {
        const std::uint32_t from = turn_ >> 7 & 15;
#if defined(__aarch64__) && defined(__ARM_NEON)
        static constexpr std::array<std::uint16_t, 16> kPlaces{0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15};
        const uint16x8_t low = vdupq_n_u16((1 << kPathBits) - 1), by = vdupq_n_u16(static_cast<std::uint16_t>(from));
        const uint16x8_t a = vbslq_u16(low, vaddq_u16(vld1q_u16(&kPlaces[0]), by), vld1q_u16(states)), b = vbslq_u16(low, vaddq_u16(vld1q_u16(&kPlaces[8]), by), vld1q_u16(states + 8));
        const std::uint32_t least = vminvq_u16(vminq_u16(a, b));
#elif defined(__SSE2__)
        const __m128i low = _mm_set1_epi16((1 << kPathBits) - 1), by = _mm_set1_epi16(static_cast<std::int16_t>(from));
        const auto with_place = [&](std::size_t k, __m128i places) {
            return _mm_or_si128(_mm_andnot_si128(low, _mm_loadu_si128(reinterpret_cast<const __m128i*>(states + k))), _mm_and_si128(_mm_add_epi16(places, by), low));
        };
        __m128i v = _mm_min_epi16(with_place(0, _mm_setr_epi16(0, 1, 2, 3, 4, 5, 6, 7)), with_place(8, _mm_setr_epi16(8, 9, 10, 11, 12, 13, 14, 15)));
        v = _mm_min_epi16(v, _mm_shuffle_epi32(v, 0x4e));
        v = _mm_min_epi16(v, _mm_shuffle_epi32(v, 0xb1));
        v = _mm_min_epi16(v, _mm_srli_epi32(v, 16));
        const auto least = static_cast<std::uint32_t>(_mm_cvtsi128_si32(v));
#else
        std::uint16_t least = 0xffff;
        for (std::uint32_t k = 0; k < 16; ++k)
            least = std::min(least, static_cast<std::uint16_t>((states[k] & ~((1 << kPathBits) - 1)) | ((k + from) & 15)));
#endif
        return (least - from) & 15;
    }

    // The expected values that may still come true.
    struct Alive {
        std::size_t count = 0;
        std::array<std::uint32_t, kExpected + 1> which, value;  // one more than there can be, which is written and does not count
        std::array<std::uint32_t*, kExpected + 1> trust;          // four slots, by the place of the bit
    };
    template <bool kMayEnd> std::uint32_t by_groups(std::size_t field, int bits, std::uint32_t value, std::array<bool, kExpected> alive, std::uint32_t refused = Voters::kNone)
    {
        return with_voters(alive, refused, [&] { return group_by_group<kMayEnd>(field, bits, value, alive); });
    }
    template <bool kMayEnd> std::uint32_t group_by_group(std::size_t field, int bits, std::uint32_t value, const std::array<bool, kExpected>& may)
    {
        Alive alive;
        for (std::uint32_t e = 0; e < kExpected; ++e) {
            alive.which[alive.count] = e;
            alive.value[alive.count] = expected[e].value;
            alive.trust[alive.count] = &trust_[((e * kFields + field) * kClasses + (may[e] ? static_cast<std::size_t>(expected[e].trust) : 0)) * 4];
            alive.count += may[e];
        }
        std::uint32_t node = 1;  // the bits before, from a leading 1
        int left = bits;
        std::size_t turn = 0;
        while (left > 0) {
            const int size = left % 4 != 0 ? left % 4 : 4;
            Group& g = groups_[turn];
            if (g.node != node)
                look_up(field, node, g);
            claim(g);
            // The next buckets are most likely those after an expected value, and on their way while these bits are coded.
            turn ^= 1;
            groups_[turn].node = 0;
            if (left > size && alive.count != 0)
                look_up(field, node << size | (alive.value[0] >> (left - size) & mask_of(size)), groups_[turn]);
            std::uint32_t slot = 1;
            for (int k = 0; k < size; ++k) {
                --left;
                int bit = 0;
                if (may_follow != nullptr && may_follow[node] != 3) {
                    bit = may_follow[node] == 2 ? 1 : 0;
                    keep(alive, left, static_cast<std::uint32_t>(bit));
                } else {
                    bit = decide(field, bits, left, node, value >> left & 1, g, slot, alive);
                }
                node = node << 1 | static_cast<std::uint32_t>(bit);
                slot = slot << 1 | static_cast<std::uint32_t>(bit);
                if (kMayEnd && bit != 0 && left == bits - 1) {
                    settle(g, 1u << (kPathBits - 1), 1);
                    return std::uint32_t{1} << left;
                }
            }
            settle(g, (slot & mask_of(size)) << (4 - size), size);
        }
        return node & mask_of(bits);
    }
    // Leaves the expected values whose bit is `bit`.
    static FLZ_ALWAYS_INLINE void keep(Alive& alive, int left, std::uint32_t bit)
    {
        std::size_t kept = 0;
        for (std::size_t k = 0; k < alive.count; ++k) {
            alive.which[kept] = alive.which[k];
            alive.value[kept] = alive.value[k];
            alive.trust[kept] = alive.trust[k];
            kept += (alive.value[k] >> left & 1) == bit;
        }
        alive.count = kept;
    }

    // The last mixing: of what the sets of weights said, by weights of their own.
    static FLZ_ALWAYS_INLINE int mix_last(const std::int32_t* weights, const std::array<std::int32_t, kLasts>& said)
    {
        std::int32_t sum = 0;
        for (std::size_t i = 0; i < kLasts; ++i)
            sum += (weights[i] >> 4) * said[i];
        return std::clamp(sum >> 12, -word_detail::kFineMost, word_detail::kFineMost);
    }
    static FLZ_ALWAYS_INLINE void learn_last(std::int32_t* weights, const std::array<std::int32_t, kLasts>& said, int error)
    {
        for (std::size_t i = 0; i < kLasts; ++i)
            weights[i] = std::clamp(weights[i] + ((said[i] * error + (1 << 16)) >> 17), -(1 << 19), (1 << 19) - 1);
    }
    // One decision: the bit of `field` that `left` more follow; `now` is the bit when encoding.
    FLZ_ALWAYS_INLINE int decide(std::size_t field, int bits, int left, std::uint32_t node, std::uint32_t now, const Group& g, std::uint32_t slot, Alive& alive)
    {
        const std::size_t place = field * kMaxFieldBits + static_cast<std::size_t>(left);
        const std::size_t part = left == bits - 1 ? 0u : left > 0 ? 1u : 2u;
        alignas(64) std::array<std::int16_t, kInputs> x;
        // The sets of weights; those that are known already are on their way while the inputs are gathered.
        std::array<Weights*, kSets> sets;
        std::array<std::int16_t*, kSets> weights;
        const auto choose = [&](std::size_t i, Weights& w, std::size_t set) {
            sets[i] = &w;
            weights[i] = w.template choose<kInputs>(set, by_place_);
            for (std::size_t k = 0; k < kInputs; k += 32)
                prefetch(weights[i] + k);
        };
        choose(0, by_place_, place);
        choose(3, by_kind_, field * kKinds + kind);
        if constexpr (kSettings.node_fields != 0)
            choose(4, by_node_, field % kSettings.node_fields * 256 + (node < 256 ? node : 0));
        if constexpr (kSettings.by_choice)
            choose(kSets - kSettings.others - 1, by_choice_, choice * 8 + (static_cast<std::size_t>(left) & 7));
        for (std::size_t o = 0; o < kSettings.others; ++o)
            choose(kSets - kSettings.others + o, by_other_[o], kSettings.others_by_bit ? others[o] * 8 + (static_cast<std::size_t>(left) & 7) : others[o]);
        // The expected values, and what is known besides.
        const auto exact = [&](std::size_t i, int size) { return static_cast<std::size_t>((context[i] + node * 0x9E3779B97F4A7C15ULL + field) * 0xD6E8FEB86659FD93ULL >> (64 - size)); };
        second_refiner_.look_up(exact(0, kRefinerBits));
        third_refiner_.look_up(exact(1, kThirdRefinerBits));
        alignas(16) std::array<std::int32_t, kExpected + 2> xe{};
        xe[kExpected] = 200;
        std::size_t agreeing = 0;
        const std::size_t trust_place = left == bits - 1 ? 0u : left >= bits / 2 ? 1u : left > 0 ? 2u : 3u;
        for (std::size_t k = 0; k < alive.count; ++k) {
            const int vote = slot_vote(alive.trust[k][trust_place]);
            xe[alive.which[k]] = (alive.value[k] >> left & 1) != 0 ? vote : -vote;
            agreeing |= std::size_t{1} << std::min<std::size_t>(alive.which[k], kExpectedBits - 1);
        }
        if constexpr (kSettings.ranked)
            if (votes != nullptr)
                xe[kExpected + 1] = votes->at(node, left);
        for (std::size_t e = 0; e < xe.size(); e += 8)
            store(&x[kAsWell + e], {xe[e], xe[e + 1], xe[e + 2], xe[e + 3]}, {xe[e + 4], xe[e + 5], xe[e + 6], xe[e + 7]});
        // The contexts.
        std::uint32_t* const histories = &history_[((field * 3 + part) * kAll) << 8];
        alignas(64) std::array<std::uint32_t, kAll> slots, outcomes, of_times;
        std::array<std::uint32_t*, kAll> history;
        for (std::size_t j = 0; j < kAll; j += 8) {
            std::array<std::array<std::int32_t, 4>, 2> ss, hs, ts, votes_1, votes_2;
            const auto one = [&](std::size_t half, std::size_t k) {
                const std::size_t i = j + half * 4 + k;
                auto &s4 = ss[half], &h4 = hs[half], &t4 = ts[half], &x1 = votes_1[half], &x2 = votes_2[half];
                const std::uint32_t s = g.slots[i][slot];
                std::uint32_t* const at = histories + (i << 8) + (s >> 8 & 255);
                const std::uint32_t h = *at;
                history[i] = at;
                s4[k] = static_cast<std::int32_t>(s);
                h4[k] = static_cast<std::int32_t>(h);
                t4[k] = static_cast<std::int32_t>(kOfTimes[s & 255]);
                x1[k] = kStretchOfSlot[s >> 20];
                x2[k] = kStretchOfSlot[h >> 20];
            };
            one(0, 0);
            one(0, 1);
            one(0, 2);
            one(0, 3);
            one(1, 0);
            one(1, 1);
            one(1, 2);
            one(1, 3);
            for (std::size_t half = 0; half < 2; ++half) {
                store(reinterpret_cast<std::int32_t*>(&slots[j + half * 4]), ss[half]);
                store(reinterpret_cast<std::int32_t*>(&outcomes[j + half * 4]), hs[half]);
                store(reinterpret_cast<std::int32_t*>(&of_times[j + half * 4]), ts[half]);
            }
            store(&x[j], votes_1[0], votes_1[1]);
            store(&x[kAll + j], votes_2[0], votes_2[1]);
        }
        const std::size_t alike = kAgreeing == 1 || agreeing == 0 ? 0u : (agreeing & 1) != 0 ? 1u : (agreeing & 2) != 0 ? 2u : 3u;
        const std::size_t known = weigh_certainty<kContexts>(slots.data(), of_times.data(), &x[2 * kAll]);

        std::int32_t* const last = &last_[(place * kAgreeing + alike) * kLasts];
        std::int32_t* const last_by_kind = &last_by_kind_[(field * kKinds + kind) * kLasts];
        std::array<std::int32_t, kLasts> said;  // the last one of a ranking: what its shares say
        if constexpr (kSettings.ranked)
            said[kSets] = xe[kExpected + 1];
        choose(1, by_expected_, (field << kExpectedBits) + agreeing);
        choose(2, by_known_, field * (kContexts + 1) + known);
        const std::array<std::int32_t, kSets> sums = sums_of_products<kInputs>(x.data(), weights);
        for (std::size_t i = 0; i < kSets; ++i)
            said[i] = sets[i]->take(sums[i]);
        const int one = mix_last(last, said), other = mix_last(last_by_kind, said), d = (one + other) >> 1, mixed = word_detail::squash22(d);
        const int first = first_refiner_.refine(d, place * 2 + (agreeing != 0));
        const int second = second_refiner_.refine(d), third = third_refiner_.refine(d);
        const int chance = std::clamp((mixed + first + second + third) >> 8, word_detail::kFineLeast, 65535 - word_detail::kFineLeast);
        const int bit = port_.code(static_cast<int>(now), chance);

        const int target = bit << 12;
        turn_ = static_cast<std::uint16_t>(turn_ + 0x9E37);
        // Errors up to kNoStep leave the weights as they are. Which sets learn is hard to guess: they are listed first, without a branch.
        std::array<std::int32_t, kSets> errors;
        std::array<std::size_t, kSets> who;
        std::size_t learners = 0;
        for (std::size_t i = 0; i < kSets; ++i) {
            errors[i] = sets[i]->error(target);
            who[learners] = i;
            learners += std::abs(errors[i]) > kNoStep;
        }
        for (std::size_t k = 0; k < learners; ++k)
            move_weights<kInputs>(weights[who[k]], x.data(), static_cast<std::int16_t>(errors[who[k]]));
        learn_last(last, said, target * 16 - (word_detail::squash22(one) >> 6));
        learn_last(last_by_kind, said, target * 16 - (word_detail::squash22(other) >> 6));
        first_refiner_.learn(bit);
        second_refiner_.learn(bit);
        third_refiner_.learn(bit);
        move_slots<kAll>(slots.data(), of_times.data(), bit);
        move_histories<kAll>(outcomes.data(), bit);
        for (std::size_t i = 0; i < kAll; ++i) {
            g.learned[i][slot] = slots[i];
            *history[i] = outcomes[i];
        }
        for (std::size_t k = 0; k < alive.count; ++k)
            slot_update(alive.trust[k][trust_place], (alive.value[k] >> left & 1) == static_cast<std::uint32_t>(bit), 255);
        keep(alive, left, static_cast<std::uint32_t>(bit));
        return bit;
    }

    // One decision: the bit of `field` that `left` more follow; `now` is the bit when encoding.
    FLZ_ALWAYS_INLINE int code_bit(std::size_t field, int bits, int left, std::uint32_t node, std::uint32_t now,
                                   const std::array<std::uint32_t*, kContexts>& bucket, std::uint32_t slot, std::array<bool, kExpected>& alive)
    {
        const std::size_t place = field * kMaxFieldBits + static_cast<std::size_t>(left);
        const std::size_t part = left == bits - 1 ? 0u : left > 0 ? 1u : 2u;
        std::uint32_t* const histories = &history_[((field * 3 + part) * kContexts) << 8];
        alignas(64) std::array<std::int16_t, kInputs> x;
        alignas(64) std::array<std::int32_t, kContexts> slots, slot_rate, outcomes, outcome_rate;
        std::array<std::uint32_t*, kContexts> history;
        std::size_t known = 0;
        for (std::size_t j = 0; j < kContexts; j += 4) {
            std::array<std::int32_t, 4> s4, h4, sr, hr, x1, x2, x3;
            const auto one = [&](std::size_t k) {
                const std::size_t i = j + k;
                const std::uint32_t s = bucket[i][slot];
                std::uint32_t* const at = histories + (i << 8 | (s >> 8 & 255));
                const std::uint32_t h = *at, n = s & 255;
                history[i] = at;
                known += n != 0;
                s4[k] = static_cast<std::int32_t>(s);
                h4[k] = static_cast<std::int32_t>(h);
                sr[k] = kRate[n];
                hr[k] = kRate[h & 255];
                x1[k] = kStretch12[(s ^ 0x80000000u) >> 20];
                x2[k] = kStretch12[(h ^ 0x80000000u) >> 20];
                x3[k] = ((static_cast<std::int32_t>(s) >> 16) * kSure[n]) >> 9;
            };
            one(0);
            one(1);
            one(2);
            one(3);
            store(&slots[j], s4);
            store(&outcomes[j], h4);
            store(&slot_rate[j], sr);
            store(&outcome_rate[j], hr);
            store(&x[j], x1);
            store(&x[kContexts + j], x2);
            store(&x[2 * kContexts + j], x3);
        }
        std::array<std::uint32_t*, kExpected> trust{};
        std::array<std::int32_t, kExpected + 2> xe{};
        xe[kExpected] = 200;
        std::size_t agreeing = 0;
        for (std::size_t e = 0; e < kExpected; ++e)
            if (alive[e]) {
                trust[e] = &trust_[((e * kFields + field) * kClasses + static_cast<std::size_t>(expected[e].trust)) * 4 +
                                   (left == bits - 1 ? 0u : left >= bits / 2 ? 1u : left > 0 ? 2u : 3u)];
                const int vote = slot_vote(*trust[e]);
                xe[e] = (expected[e].value >> left & 1) != 0 ? vote : -vote;
                agreeing |= std::size_t{1} << std::min(e, kExpectedBits - 1);
            }
        std::size_t advised = 0;  // a further choice among the weights by the expected values
        if constexpr (kSettings.advised) {
            const auto advice = port_.advice(node, left);
            xe[5] = advice.learned;
            xe[kExpected + 1] = advice.counted;
            advised = (advice.level + 1) / 2 << 3;
        }
        if constexpr (kSettings.counted)
            if (left_over != nullptr) {
                const int above = static_cast<int>(std::bit_width(node)) - 1;
                const std::size_t at = left_from << above | (node - (std::size_t{1} << above));
                const std::uint64_t zeros = left_over[2 * at], ones = left_over[2 * at + 1];
                if (zeros + ones != 0)
                    xe[kExpected + 1] = kStretch12[static_cast<std::size_t>(std::clamp<std::uint64_t>((ones * 4096 + (zeros + ones) / 2) / (zeros + ones), 1, 4095))];
            }
        if constexpr (kSettings.ranked)
            if (votes != nullptr)
                xe[kExpected + 1] = votes->at(node, left);
        for (std::size_t e = 0; e < xe.size(); e += 4)
            store(&x[3 * kContexts + e], {xe[e], xe[e + 1], xe[e + 2], xe[e + 3]});

        const std::size_t alike = kAgreeing == 1 || agreeing == 0 ? 0u : (agreeing & 1) != 0 ? 1u : (agreeing & 2) != 0 ? 2u : 3u;
        std::int32_t* const last = &last_[(place * kAgreeing + alike) * kLasts];
        std::array<std::int32_t, kLasts> said;  // the last one of a ranking: what its shares say
        if constexpr (kSettings.ranked)
            said[kSets] = xe[kExpected + 1];
        const auto mix = [&](Weights& w, std::size_t set) { return w.template mix<kInputs, kFine>(x.data(), set, &by_place_); };
        said[0] = by_place_.template mix<kInputs, kFine>(x.data(), place);
        said[1] = mix(by_expected_, (field << kExpectedBits) + agreeing + advised);
        said[2] = mix(by_known_, field * (kContexts + 1) + known);
        said[3] = mix(by_kind_, field * kKinds + kind);
        std::size_t set = 4;
        if constexpr (kSettings.node_fields != 0)
            said[set++] = mix(by_node_, field % kSettings.node_fields * 256 + (node < 256 ? node : 0));
        if constexpr (kSettings.by_choice)
            said[set++] = mix(by_choice_, choice * 8 + (static_cast<std::size_t>(left) & 7));
        for (std::size_t o = 0; o < kSettings.others; ++o)
            said[set++] = mix(by_other_[o], kSettings.others_by_bit ? others[o] * 8 + (static_cast<std::size_t>(left) & 7) : others[o]);
        std::int32_t sum = 0;
        for (std::size_t i = 0; i < kLasts; ++i)
            sum += (last[i] >> 4) * said[i];
        constexpr int kMost = kFine ? word_detail::kFineMost : 2047;
        const int d = std::clamp(sum >> 12, -kMost, kMost), mixed = kFine ? word_detail::squash22(d) : squash16(d);
        const std::uint64_t exact = (context[0] + node * 0x9E3779B97F4A7C15ULL + field) * 0xD6E8FEB86659FD93ULL;
        const int first = first_refiner_.refine(d, place * 2 + (agreeing != 0));
        const int second = second_refiner_.refine(d, static_cast<std::size_t>(exact >> (64 - kRefinerBits)));
        constexpr int kLeast = kFine ? word_detail::kFineLeast : 24;
        const int chance = std::clamp((mixed * 2 + first + second) >> (kFine ? 8 : 2), kLeast, 65535 - kLeast);
        const int bit = port_.code(static_cast<int>(now), chance);

        const int target = bit << 12;
        turn_ = static_cast<std::uint16_t>(turn_ + 0x9E37);
        const auto learn = [&](Weights& w) { w.template learn<kInputs, kFine, kNoError>(x.data(), target, turn_); };
        learn(by_place_);
        learn(by_expected_);
        learn(by_known_);
        learn(by_kind_);
        if constexpr (kSettings.node_fields != 0)
            learn(by_node_);
        if constexpr (kSettings.by_choice)
            learn(by_choice_);
        for (Weights& w : by_other_)
            learn(w);
        // The error of the last mixing, of 4096, or of 65536 when fine.
        constexpr int kErrorBits = kFine ? 17 : 13;
        const int error = kFine ? target * 16 - (mixed >> 6) : target - (mixed >> 4);
        for (std::size_t i = 0; i < kLasts; ++i)
            last[i] = std::clamp(last[i] + ((said[i] * error + (1 << (kErrorBits - 1))) >> kErrorBits), -(1 << 19), (1 << 19) - 1);
        first_refiner_.learn(bit);
        second_refiner_.learn(bit);
        const std::int32_t goal = bit != 0 ? 65535 : 0;
        alignas(64) std::array<std::int32_t, kContexts> next, next_outcome;
        for (std::size_t i = 0; i < kContexts; ++i) {
            const std::int32_t p = (slots[i] >> 16) + 0x8000, q = p + (((goal - p) * slot_rate[i]) >> 15);
            std::int32_t seen = slots[i] >> 8 & 255;
            seen = (seen | (seen == 0 ? 1 : 0)) << 1 | bit;
            seen = seen > 255 ? (seen & 127) | 128 : seen;
            next[i] = static_cast<std::int32_t>(static_cast<std::uint32_t>(q - 0x8000) << 16) | seen << 8 | std::min((slots[i] & 255) + 1, kLimit);
            const std::int32_t r = (outcomes[i] >> 16) + 0x8000, t = r + (((goal - r) * outcome_rate[i]) >> 15);
            next_outcome[i] = static_cast<std::int32_t>(static_cast<std::uint32_t>(t - 0x8000) << 16) | std::min((outcomes[i] & 255) + 1, 255);
        }
        for (std::size_t i = 0; i < kContexts; ++i) {
            bucket[i][slot] = static_cast<std::uint32_t>(next[i]);
            *history[i] = static_cast<std::uint32_t>(next_outcome[i]);
        }
        for (std::size_t e = 0; e < kExpected; ++e)
            if (alive[e]) {
                alive[e] = (expected[e].value >> left & 1) == static_cast<std::uint32_t>(bit);
                slot_update(*trust[e], alive[e], 255);
            }
        return bit;
    }

    int shift_;
    word_detail::ZeroedWords words_;
    std::array<std::uint32_t*, kAll> buckets_{};
    word_detail::ZeroedWords runs_;  // the slots that every kind of run stands for
    std::array<std::uint32_t, 16> nowhere_{};
    std::array<Group, 2> groups_;
    int value_bits_ = 0;
    PageVector<std::uint32_t> values_;
    std::array<std::uint32_t*, 8> kept_at_{};
    std::array<std::uint32_t, 8> saw_{}, whose_{};
    std::array<std::uint64_t, 8> made_{};
    SecondRefiner third_refiner_;
    Weights by_place_, by_expected_, by_known_, by_kind_, by_node_, by_choice_;
    std::array<Weights, kSettings.others> by_other_;
    PageVector<std::int32_t> last_, last_by_kind_;
    Refiner first_refiner_;
    SecondRefiner second_refiner_;
    PageVector<std::uint32_t> trust_, history_;
    std::conditional_t<kSettings.at_once, Favourite<kExpected>, std::array<int, 0>> favourite_;
    std::uint16_t turn_ = 0;
    bool prepared_ = false;  // whether the voters are ready for the field that is coded
    Port port_;
};

}  // namespace field_detail
}  // namespace flz::detail
