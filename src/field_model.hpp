// Codes the fields of anything that is taken apart into fields (machine
// code, records, pictures) bit by bit, from what contexts of the field say:
// the engine of instruction_coding.hpp, x86_coding.hpp, record_coding.hpp and
// palette_coding.hpp.
//
// A coder sets the contexts of a field (`context`), the values it may have
// with a class of trust for each (`expected`), and what else chooses among
// the weights (`kind`, `choice`), then has it coded. Per bit, every context
// gives the probability its slot learned, what usually follows the last bits
// that slot saw, and how sure it is; four to six sets of weights mix all of
// that and the expected values, a last one mixes them, and two tables refine
// the result. The model computes in whole numbers only.
#pragma once

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <span>
#include <vector>

#include "model.hpp"
#include "word_coding.hpp"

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

    constexpr std::size_t sets() const { return 4 + (node_fields != 0 ? 1 : 0) + (by_choice ? 1 : 0); }
};

// Four 32-bit numbers written at once. The mixer reads its inputs back as
// vectors, which waits long for numbers written one by one.
#if defined(__GNUC__)
using Four = std::int32_t __attribute__((vector_size(16)));
using FourShort = std::int16_t __attribute__((vector_size(8)));
using Eight = std::int32_t __attribute__((vector_size(32)));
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

// Sets of 16-bit weights, with 13 fractional bits, for the same inputs.
template <int kLast, int kFirst> class PacedWeights {
public:
    void set_up(std::size_t inputs, std::size_t sets)
    {
        inputs_ = inputs;
        weights_.assign(inputs * sets, 65536 * 5 / 16 / 8);
        seen_.assign(sets, 0);
    }
    // The weighted sum of `x` under the weights of `set`, within +-2047.
    template <std::size_t kInputs> FLZ_ALWAYS_INLINE int mix(const std::int16_t* x, std::size_t set)
    {
        now_ = weights_.data() + set * kInputs;
        times_ = &seen_[set];
        const std::int16_t* const w = now_;
#if defined(__GNUC__)
        Eight total{};
        for (std::size_t i = 0; i < kInputs; i += 8) {
            EightShort a, b;
            std::memcpy(&a, w + i, sizeof a);
            std::memcpy(&b, x + i, sizeof b);
            total += __builtin_convertvector(a, Eight) * __builtin_convertvector(b, Eight);
        }
        const std::int32_t sum = total[0] + total[1] + total[2] + total[3] + total[4] + total[5] + total[6] + total[7];
#else
        std::int32_t sum = 0;
        for (std::size_t i = 0; i < kInputs; ++i)
            sum += std::int32_t{w[i]} * x[i];
#endif
        said_ = std::clamp(sum >> 13, -2047, 2047);
        chance_ = squash16(said_) >> 4;
        return said_;
    }
    // Moves the weights mixed last towards `target`, 0 or 4096. `dither`, a
    // different number below 65536 each time, rounds steps smaller than a
    // unit up as often as they are large.
    template <std::size_t kInputs> FLZ_ALWAYS_INLINE void learn(const std::int16_t* x, int target, std::int32_t dither)
    {
        const auto error = static_cast<std::int16_t>((target - chance_) * kPace<kLast, kFirst>[*times_] >> 5);
        *times_ = static_cast<std::uint16_t>(*times_ + (*times_ < kPace<kLast, kFirst>.size() - 1));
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

private:
    std::size_t inputs_ = 0;
    std::vector<std::int16_t> weights_;
    std::vector<std::uint16_t> seen_;
    std::int16_t* now_ = nullptr;
    std::uint16_t* times_ = nullptr;
    int said_ = 0, chance_ = 0;
};

// A value a field may have, and the class of trust in it (below 32; -1: none).
struct Expected {
    std::uint32_t value = 0;
    int trust = -1;
};

// Codes fields, bit by bit. The slots of a context for up to four bits lie in
// one bucket of 16 words (word_detail::Buckets): each holds a probability in
// its high 16 bits, how often it was seen in its low 8, and between them the
// last bits it saw, from a leading 1.
template <bool kDecode, FieldSettings kSettings> class FieldModel {
public:
    static constexpr std::size_t kContexts = kSettings.contexts, kExpected = 6;
    static constexpr std::size_t kFields = 32, kMaxFieldBits = 32, kKinds = 64, kChoices = 256;

    std::array<std::uint64_t, kContexts> context{};
    std::array<Expected, kExpected> expected{};
    std::size_t kind = 0;    // of what is coded, below kKinds: chooses weights
    std::size_t choice = 0;  // the same, below kChoices, where the settings ask for it

    // Buckets: 2^bits per context.
    FieldModel(int bits, std::vector<std::uint8_t>* out, std::span<const std::uint8_t> in) : shift_(64 - bits), encoder_(out), decoder_(in)
    {
        words_.allocate((kContexts * 16) << bits);
        for (std::size_t i = 0; i < kContexts; ++i)
            buckets_[i] = words_.data() + ((i * 16) << bits);
        by_place_.set_up(kInputs, kFields * kMaxFieldBits);
        by_expected_.set_up(kInputs, kFields << kExpected);
        by_known_.set_up(kInputs, kFields * (kContexts + 1));
        by_kind_.set_up(kInputs, kFields * kKinds);
        if constexpr (kSettings.node_fields != 0)
            by_node_.set_up(kInputs, kSettings.node_fields * 256);
        if constexpr (kSettings.by_choice)
            by_choice_.set_up(kInputs, kChoices * 8);
        last_.assign(kFields * kMaxFieldBits * kAgreeing * kSets, 65536 / static_cast<std::int32_t>(kSets));
        first_refiner_.set_up(kFields * kMaxFieldBits * 2);
        second_refiner_.set_up(std::size_t{1} << kRefinerBits);
        trust_.assign(kExpected * kFields * 32 * 4, (std::uint32_t{56000} ^ 0x8000) << 16 | 2);
        history_.assign((kFields * 3 * kContexts) << 8, 0);
    }
    // The bytes a model of 2^bits buckets per context takes.
    static constexpr std::uint64_t bytes(int bits) { return (std::uint64_t{kContexts * 64} << bits) + (std::uint64_t{8} << 20); }

    void finish() { encoder_.finish(); }

    // Codes the lowest `bits` bits of `value` as `field`, and returns them.
    std::uint32_t code(std::size_t field, int bits, std::uint32_t value)
    {
        std::uint32_t node = 1;  // the bits before, from a leading 1
        int left = bits;
        std::array<bool, kExpected> alive{};
        for (std::size_t e = 0; e < kExpected; ++e)
            alive[e] = expected[e].trust >= 0 && (expected[e].value >> bits) == 0;
        while (left > 0) {
            const int group = left % 4 != 0 ? left % 4 : 4;
            std::array<std::uint32_t*, kContexts> bucket;
            claim(field, node, bucket);
            std::uint32_t slot = 1;
            for (int k = 0; k < group; ++k) {
                --left;
                const int bit = code_bit(field, bits, left, node, value >> left & 1, bucket, slot, alive);
                node = node << 1 | static_cast<std::uint32_t>(bit);
                slot = slot << 1 | static_cast<std::uint32_t>(bit);
            }
        }
        return node & static_cast<std::uint32_t>((std::uint64_t{1} << bits) - 1);
    }

private:
    static constexpr std::size_t kInputs = 3 * kContexts + 8;  // three per context, one per expected value, a constant, one spare
    static constexpr std::size_t kSets = kSettings.sets(), kAgreeing = kSettings.by_agreeing ? 4 : 1;
    static constexpr int kRefinerBits = kSettings.refiner_bits;
    static constexpr std::int32_t kLimit = 250;  // a slot seen this often adapts no slower
    // How much a slot seen n times counts by itself.
    static constexpr std::array<std::int32_t, 256> kSure = [] {
        constexpr std::int32_t first[16]{0, 4, 7, 10, 12, 14, 15, 16, 17, 18, 19, 20, 21, 22, 23, 24};
        std::array<std::int32_t, 256> a{};
        for (std::size_t i = 0; i < a.size(); ++i)
            a[i] = first[std::min<std::size_t>(i, 15)];
        return a;
    }();
    static_assert(kExpected + 2 == 8 && kContexts % 8 == 0);
    static_assert(kSettings.node_fields == 0 || kFields % kSettings.node_fields == 0);

    // The bucket of every context for the bits that follow `node`. A context
    // has two neighbouring buckets to look in; when neither is its own, the
    // one whose first slot was seen less is cleared for it.
    FLZ_ALWAYS_INLINE void claim(std::size_t field, std::uint32_t node, std::array<std::uint32_t*, kContexts>& bucket)
    {
        std::array<std::uint32_t, kContexts> check;
        for (std::size_t i = 0; i < kContexts; ++i) {
            std::uint64_t z = (context[i] + (std::uint64_t{node} << 32 | (kSettings.field_in_contexts ? field : 0) << 8 | i)) * 0x9E3779B97F4A7C15ULL;
            z = (z ^ z >> 32) * 0xD6E8FEB86659FD93ULL;
            check[i] = static_cast<std::uint32_t>(z & 0xffff) | 0x10000u;
            bucket[i] = buckets_[i] + ((static_cast<std::size_t>(z >> shift_) & ~std::size_t{1}) << 4);
            prefetch(bucket[i]);
        }
        for (std::size_t i = 0; i < kContexts; ++i) {
            std::uint32_t* const a = bucket[i];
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
                trust[e] = &trust_[((e * kFields + field) * 32 + static_cast<std::size_t>(expected[e].trust)) * 4 +
                                   (left == bits - 1 ? 0u : left >= bits / 2 ? 1u : left > 0 ? 2u : 3u)];
                const int vote = slot_vote(*trust[e]);
                xe[e] = (expected[e].value >> left & 1) != 0 ? vote : -vote;
                agreeing |= std::size_t{1} << e;
            }
        store(&x[3 * kContexts], {xe[0], xe[1], xe[2], xe[3]});
        store(&x[3 * kContexts + 4], {xe[4], xe[5], xe[6], xe[7]});

        const std::size_t alike = kAgreeing == 1 || agreeing == 0 ? 0u : (agreeing & 1) != 0 ? 1u : (agreeing & 2) != 0 ? 2u : 3u;
        std::int32_t* const last = &last_[(place * kAgreeing + alike) * kSets];
        std::array<std::int32_t, kSets> said;
        said[0] = by_place_.template mix<kInputs>(x.data(), place);
        said[1] = by_expected_.template mix<kInputs>(x.data(), (field << kExpected) + agreeing);
        said[2] = by_known_.template mix<kInputs>(x.data(), field * (kContexts + 1) + known);
        said[3] = by_kind_.template mix<kInputs>(x.data(), field * kKinds + kind);
        if constexpr (kSettings.node_fields != 0)
            said[4] = by_node_.template mix<kInputs>(x.data(), field % kSettings.node_fields * 256 + (node < 256 ? node : 0));
        if constexpr (kSettings.by_choice)
            said[kSets - 1] = by_choice_.template mix<kInputs>(x.data(), choice * 8 + (static_cast<std::size_t>(left) & 7));
        std::int32_t sum = 0;
        for (std::size_t i = 0; i < kSets; ++i)
            sum += (last[i] >> 4) * said[i];
        const int d = std::clamp(sum >> 12, -2047, 2047), mixed = squash16(d);
        const std::uint64_t exact = (context[0] + node * 0x9E3779B97F4A7C15ULL + field) * 0xD6E8FEB86659FD93ULL;
        const int first = first_refiner_.refine(d, place * 2 + (agreeing != 0));
        const int second = second_refiner_.refine(d, static_cast<std::size_t>(exact >> (64 - kRefinerBits)));
        const int chance = std::clamp((mixed * 2 + first + second) >> 2, 24, 65535 - 24);
        int bit = 0;
        if constexpr (kDecode) {
            bit = decoder_.decode(chance);
        } else {
            bit = static_cast<int>(now);
            encoder_.encode(bit, chance);
        }

        const int target = bit << 12, error = target - (mixed >> 4);
        turn_ = static_cast<std::uint16_t>(turn_ + 0x9E37);
        by_place_.template learn<kInputs>(x.data(), target, turn_);
        by_expected_.template learn<kInputs>(x.data(), target, turn_);
        by_known_.template learn<kInputs>(x.data(), target, turn_);
        by_kind_.template learn<kInputs>(x.data(), target, turn_);
        if constexpr (kSettings.node_fields != 0)
            by_node_.template learn<kInputs>(x.data(), target, turn_);
        if constexpr (kSettings.by_choice)
            by_choice_.template learn<kInputs>(x.data(), target, turn_);
        for (std::size_t i = 0; i < kSets; ++i)
            last[i] = std::clamp(last[i] + ((said[i] * error + 4096) >> 13), -(1 << 19), (1 << 19) - 1);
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

    struct Encoder {
        explicit Encoder(std::vector<std::uint8_t>* out) : coder(out != nullptr ? *out : unused) {}
        std::vector<std::uint8_t> unused;
        word_detail::BitEncoder coder;
        void encode(int bit, int chance) { coder.encode(bit, chance); }
        void finish() { coder.finish(); }
    };

    int shift_;
    word_detail::ZeroedWords words_;
    std::array<std::uint32_t*, kContexts> buckets_{};
    PacedWeights<kSettings.last_pace, kSettings.first_pace> by_place_, by_expected_, by_known_, by_kind_, by_node_, by_choice_;
    std::vector<std::int32_t> last_;
    word_detail::Refiner first_refiner_, second_refiner_;
    std::vector<std::uint32_t> trust_, history_;
    std::uint16_t turn_ = 0;
    Encoder encoder_;
    word_detail::BitDecoder decoder_;
};

}  // namespace field_detail
}  // namespace flz::detail
