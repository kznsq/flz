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
#pragma once

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <span>
#include <type_traits>
#include <utility>
#include <vector>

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
    int first_weight = 2560;            // that every weight starts at, with 13 fractional bits
    bool advised = false;               // the port has votes of its own on some decisions (`advice`), in place of the last two expected values
    bool taught = false;                // starts from what the coding of other inputs taught (`teach`); fine only
    bool at_once = false;               // a value that is as good as certain is one decision (Favourite), and weights that were as good as right stay; fine only
    int uncertain = 1300;               // with it: a favourite this likely to be wrong, of 65536, is not worth a decision on it alone
    std::uint32_t promising = 0;        // with it: the favourite is worked out only where a value was right this often, of 65536, by the trust in it

    constexpr bool operator==(const FieldSettings&) const = default;
    constexpr std::size_t sets() const { return 4 + (node_fields != 0 ? 1 : 0) + (by_choice ? 1 : 0) + others; }
};

// Four 32-bit numbers written at once. The mixer reads its inputs back as
// vectors, which waits long for numbers written one by one.
#if defined(__GNUC__)
using Four = std::int32_t __attribute__((vector_size(16)));
using FourShort = std::int16_t __attribute__((vector_size(8)));
using Eight = std::int32_t __attribute__((vector_size(32)));
using EightPlain = std::uint32_t __attribute__((vector_size(32)));
using EightShort = std::int16_t __attribute__((vector_size(16)));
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
        const std::int16_t* const w = now_;
#if defined(__GNUC__)
        EightPlain total{};
        for (std::size_t i = 0; i < kInputs; i += 8) {
            EightShort a, b;
            std::memcpy(&a, w + i, sizeof a);
            std::memcpy(&b, x + i, sizeof b);
            total += __builtin_convertvector(__builtin_convertvector(a, Eight) * __builtin_convertvector(b, Eight), EightPlain);
        }
        std::uint32_t wrapped = 0;
        for (int k = 0; k < 8; ++k)
            wrapped += total[k];
#else
        std::uint32_t wrapped = 0;
        for (std::size_t i = 0; i < kInputs; ++i)
            wrapped += static_cast<std::uint32_t>(std::int32_t{w[i]} * x[i]);
#endif
        const auto sum = static_cast<std::int32_t>(wrapped);
        if constexpr (kFine) {
            said_ = std::clamp(sum >> 13, -word_detail::kFineMost, word_detail::kFineMost);
            chance_ = word_detail::squash22(said_) >> 6;
        } else {
            said_ = std::clamp(sum >> 13, -2047, 2047);
            chance_ = squash16(said_) >> 4;
        }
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
    int said() const { return said_; }
    // Sets the weights of `set` to those that `weights` holds, one character
    // each (FieldModel::teach), as if they had learned from kTaught decisions.
    void teach(std::size_t inputs, std::size_t set, const char* weights)
    {
        for (std::size_t i = 0; i < inputs; ++i)
            weights_[set * inputs + i] = static_cast<std::int16_t>((weights[i] - kNoWeight) * kWeightStep);
        seen_[set] = kTaught;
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

// A value a field may have, and the class of trust in it (below 32; -1: none).
struct Expected {
    std::uint32_t value = 0;
    int trust = -1;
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

private:
    std::vector<std::uint8_t> unused_;
    word_detail::BitEncoder encoder_;
    word_detail::BitDecoder decoder_;
};

// How likely a field has the value that is expected of it with the most trust.
// That is mixed from how often the classes of trust came true, those of the
// expected values that agree and of those that do not, and from what eight
// contexts of the field saw of the value.
class Favourite {
public:
    static constexpr std::size_t kExpected = 6;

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
        if (best_ == kExpected || most < kPromising)
            return false;
        value_ = expected[best_].value;
        for (std::size_t c = 0; c < kContexts.size(); ++c) {
            const std::uint64_t z = (context[kContexts[c]] + (std::uint64_t{value_} << 8 | field)) * 0x9E3779B97F4A7C15ULL;
            seen_[c] = &by_context_[c << (64 - shift_) | static_cast<std::size_t>((z ^ z >> 29) * 0xD6E8FEB86659FD93ULL >> shift_)];
            prefetch(seen_[c]);
        }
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
        return true;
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
    alignas(16) std::array<std::int16_t, kInputs> x_{0, 0, 0, 0, 0, 0, 0, 256};
    std::array<std::uint32_t*, kExpected> votes_{};
    std::array<std::uint32_t*, kContexts.size()> seen_{};
    std::uint32_t* all_ = nullptr;
    std::size_t best_ = 0;
    std::uint32_t value_ = 0;
    int chance_ = 0;
};

// Codes fields, bit by bit. The slots of a context for up to four bits lie in
// one bucket of 16 words (word_detail::Buckets): each holds a probability in
// its high 16 bits, how often it was seen in its low 8, and between them the
// last bits it saw, from a leading 1. The decisions pass through a `Port`.
template <bool kDecode, FieldSettings kSettings, class Port = CodePort<kDecode>> class FieldModel {
public:
    static constexpr std::size_t kContexts = kSettings.contexts, kExpected = 6;
    static constexpr std::size_t kFields = 32, kMaxFieldBits = 32, kKinds = 64, kChoices = 256, kOtherChoices = 2048;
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
        words_.allocate((kContexts * 16) << bits);
        for (std::size_t i = 0; i < kContexts; ++i)
            buckets_[i] = words_.data() + ((i * 16) << bits);
        const auto set_up = [](auto& weights, std::size_t sets) { weights.set_up(kInputs, sets, kSettings.first_weight); };
        set_up(by_place_, kFields * kMaxFieldBits);
        set_up(by_expected_, kFields << kExpected);
        set_up(by_known_, kFields * (kContexts + 1));
        set_up(by_kind_, kFields * kKinds);
        if constexpr (kSettings.node_fields != 0)
            set_up(by_node_, kSettings.node_fields * 256);
        if constexpr (kSettings.by_choice)
            set_up(by_choice_, kChoices * 8);
        for (Weights& w : by_other_)
            set_up(w, kOtherChoices);
        last_.assign(kFields * kMaxFieldBits * kAgreeing * kSets, 65536 / static_cast<std::int32_t>(kSets));
        first_refiner_.set_up(kFields * kMaxFieldBits * 2);
        second_refiner_.set_up(std::size_t{1} << kRefinerBits);
        trust_.assign(kExpected * kFields * kClasses * 4, (std::uint32_t{56000} ^ 0x8000) << 16 | 2);
        history_.assign((kFields * 3 * kContexts) << 8, 0);
        if constexpr (kSettings.at_once)
            favourite_.set_up(kFields, std::min(bits, kMostFavouriteBits));
    }
    // The bytes that a model of 2^bits buckets per context takes, with 1 MiB
    // for all that is not a table.
    static constexpr std::uint64_t bytes(int bits)
    {
        constexpr std::uint64_t kSetsInAll = kFields * kMaxFieldBits + (kFields << kExpected) + kFields * (kContexts + 1) + kFields * kKinds + kSettings.node_fields * 256 +
                                             (kSettings.by_choice ? kChoices * 8 : 0) + kSettings.others * kOtherChoices;
        constexpr std::uint64_t kNumbers = kFields * kMaxFieldBits * kAgreeing * kSets + kExpected * kFields * kClasses * 4 + ((kFields * 3 * kContexts) << 8);
        return (std::uint64_t{1} << 20) + (std::uint64_t{kContexts * 64} << bits) + Weights::bytes(kInputs, kSetsInAll) + kNumbers * sizeof(std::uint32_t) +
               Refiner::bytes(kFields * kMaxFieldBits * 2) + Refiner::bytes(std::uint64_t{1} << kRefinerBits) +
               (kSettings.at_once ? Favourite::bytes(kFields, std::min(bits, kMostFavouriteBits)) : 0);
    }

    void finish() { port_.finish(); }

    // Starts from the weights that a model of the same settings had after
    // other inputs. `sets` says which sets of weights the rows of `weights`
    // are: the numbers run through those by place, by expected values, by kind
    // and by the number of contexts that know something, of which only every
    // fourth part of them all is there and serves its neighbours. The first
    // rows are sets by place, and `last` holds the weights of the last mixing
    // for the same places. Every other set starts from the one by place.
    template <std::size_t kRows, std::size_t kRow, std::size_t kPlaces, std::size_t kLastRow>
    void teach(const std::uint16_t (&sets)[kRows], const char (&weights)[kRows][kRow], const char (&last)[kPlaces][kLastRow])
        requires(kFine && kSettings.taught)
    {
        static_assert(kRow == kInputs + 1 && kLastRow == kAgreeing * kSets + 1 && kPlaces <= kRows);
        for (std::size_t r = 0; r < kRows; ++r) {
            std::size_t set = sets[r];
            if (set < kFields * kMaxFieldBits)
                by_place_.teach(kInputs, set, weights[r]);
            else if ((set -= kFields * kMaxFieldBits) < kFields << kExpected)
                by_expected_.teach(kInputs, set, weights[r]);
            else if ((set -= kFields << kExpected) < kFields * kKinds)
                by_kind_.teach(kInputs, set, weights[r]);
            else if ((set -= kFields * kKinds) < kFields * kKnownParts)
                by_known_.teach(kInputs, set / kKnownParts * (kContexts + 1) + set % kKnownParts * kKnownStep, weights[r]);
        }
        for (std::size_t f = 0; f < kFields; ++f)
            for (std::size_t k = 0; k <= kContexts; ++k)
                if (const std::size_t from = (k + kKnownStep / 2) / kKnownStep * kKnownStep; from != k)
                    by_known_.copy(kInputs, f * (kContexts + 1) + k, f * (kContexts + 1) + from);
        for (std::size_t r = 0; r < kPlaces; ++r)
            for (std::size_t i = 0; i < kAgreeing * kSets; ++i)
                last_[sets[r] * kAgreeing * kSets + i] = (last[r][i] - kNoWeight) * kLastStep;
    }

    // A decision of the caller's own, with its chance to be 1, of 65536.
    std::uint32_t code_by(int chance, std::uint32_t value) { return static_cast<std::uint32_t>(port_.code(static_cast<int>(value & 1), chance)); }

    // Codes the lowest `bits` bits of `value` as `field`, and returns them.
    // With `kMayEnd`, a leading 1 is all of the value: nothing follows it.
    template <bool kMayEnd = false> std::uint32_t code(std::size_t field, int bits, std::uint32_t value)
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
                    was = by_bits<kMayEnd>(field, bits, value, alive);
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

private:
    static constexpr std::uint32_t mask_of(int bits) { return static_cast<std::uint32_t>((std::uint64_t{1} << bits) - 1); }

    // The same, a bit at a time; the values expected that are `alive` may still come true.
    template <bool kMayEnd> std::uint32_t by_bits(std::size_t field, int bits, std::uint32_t value, std::array<bool, kExpected> alive)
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
    static constexpr std::size_t kInputs = 3 * kContexts + 8;  // three per context, one per expected value, a constant, one spare
    static constexpr std::size_t kSets = kSettings.sets(), kAgreeing = kSettings.by_agreeing ? 4 : 1;
    static constexpr int kRefinerBits = kSettings.refiner_bits, kMostFavouriteBits = 18;
    static constexpr std::size_t kKnownParts = 5, kKnownStep = kContexts / (kKnownParts - 1);  // of the sets by known contexts that are taught
    static constexpr int kRefuted = 32, kClasses = kRefuted + 1;  // of trust; the last one is that of a value which the field does not have
    static constexpr int kNoError = kSettings.at_once ? 8 : -1;
    static constexpr std::int32_t kLimit = 250;  // a slot seen this often adapts no slower
    static_assert(kExpected + 2 == 8 && kContexts % 8 == 0);
    static_assert(kSettings.node_fields == 0 || kFields % kSettings.node_fields == 0);
    static_assert(kSettings.others <= 6 && (kFine || (kSettings.others == 0 && !kSettings.at_once)));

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
        std::array<std::int32_t, 8> xe{0, 0, 0, 0, 0, 0, 200, 0};
        std::size_t agreeing = 0;
        for (std::size_t e = 0; e < kExpected; ++e)
            if (alive[e]) {
                trust[e] = &trust_[((e * kFields + field) * kClasses + static_cast<std::size_t>(expected[e].trust)) * 4 +
                                   (left == bits - 1 ? 0u : left >= bits / 2 ? 1u : left > 0 ? 2u : 3u)];
                const int vote = slot_vote(*trust[e]);
                xe[e] = (expected[e].value >> left & 1) != 0 ? vote : -vote;
                agreeing |= std::size_t{1} << e;
            }
        std::size_t advised = 0;  // a further choice among the weights by the expected values
        if constexpr (kSettings.advised) {
            const auto advice = port_.advice(node, left);
            xe[5] = advice.learned;
            xe[7] = advice.counted;
            advised = (advice.level + 1) / 2 << 3;
        }
        store(&x[3 * kContexts], {xe[0], xe[1], xe[2], xe[3]});
        store(&x[3 * kContexts + 4], {xe[4], xe[5], xe[6], xe[7]});

        const std::size_t alike = kAgreeing == 1 || agreeing == 0 ? 0u : (agreeing & 1) != 0 ? 1u : (agreeing & 2) != 0 ? 2u : 3u;
        std::int32_t* const last = &last_[(place * kAgreeing + alike) * kSets];
        std::array<std::int32_t, kSets> said;
        const auto mix = [&](Weights& w, std::size_t set) { return w.template mix<kInputs, kFine>(x.data(), set, &by_place_); };
        said[0] = by_place_.template mix<kInputs, kFine>(x.data(), place);
        said[1] = mix(by_expected_, (field << kExpected) + agreeing + advised);
        said[2] = mix(by_known_, field * (kContexts + 1) + known);
        said[3] = mix(by_kind_, field * kKinds + kind);
        std::size_t set = 4;
        if constexpr (kSettings.node_fields != 0)
            said[set++] = mix(by_node_, field % kSettings.node_fields * 256 + (node < 256 ? node : 0));
        if constexpr (kSettings.by_choice)
            said[set++] = mix(by_choice_, choice * 8 + (static_cast<std::size_t>(left) & 7));
        for (std::size_t o = 0; o < kSettings.others; ++o)
            said[set++] = mix(by_other_[o], others[o]);
        std::int32_t sum = 0;
        for (std::size_t i = 0; i < kSets; ++i)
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
        for (std::size_t i = 0; i < kSets; ++i)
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
    std::array<std::uint32_t*, kContexts> buckets_{};
    Weights by_place_, by_expected_, by_known_, by_kind_, by_node_, by_choice_;
    std::array<Weights, kSettings.others> by_other_;
    PageVector<std::int32_t> last_;
    Refiner first_refiner_, second_refiner_;
    PageVector<std::uint32_t> trust_, history_;
    std::conditional_t<kSettings.at_once, Favourite, std::array<int, 0>> favourite_;
    std::uint16_t turn_ = 0;
    Port port_;
};

}  // namespace field_detail
}  // namespace flz::detail
