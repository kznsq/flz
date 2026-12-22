// Machine code of fixed 32-bit instructions coded as instructions: the
// 64-bit Arm code of today's programs, and the Alpha code of older ones.
//
// An instruction is taken apart into its fields: the operation, the registers
// it reads and writes, a displacement, an immediate, the target of a branch.
// Each field is coded by itself, a bit at a time, the highest first, by a
// model that mixes what sixteen contexts of the field say (FieldModel). What
// the contexts are made of follows the program rather than its bytes:
//
//   - For every register, how the value in it came to be: a hash of the
//     instruction that wrote it and of how the values it read came to be, as
//     far back as the last call or the start of the function (`deep`), and a
//     hash of that instruction alone (`flat`). A displacement from a register
//     is foreseen from where the pointer in it came from.
//   - The heads of the instructions before (the operation without registers
//     and numbers), and those instructions whole, but for what depends on the
//     place they stand at.
//   - The registers written and not read yet, the argument registers set
//     since the last call, the instructions since that call and since the
//     start of the function, and whether a branch leads here.
//
// Beside the contexts, up to six values are handed to the model for a field,
// each with a class of trust, and the model learns how often each class comes
// true: what followed the last places like this one (after the same 20, 8 or
// 3 instructions; the two longer ones stay with their place over single
// differences), the nearest target of the branches before, the low half of
// an address whose page is in the register, and the like.
//
// Targets are coded as places in the program: a call by the number of the
// instruction it leads to, an ADRP by the page, so that all the calls of one
// function are the same number.
//
// Alpha code reaches its data and the functions of other libraries through a
// table of addresses next to a global pointer (GOT). The tables around the
// code say which name each entry belongs to and where the functions start;
// both are known when the code is unpacked (AlphaSection), so a load through
// the table is known by its name, which is the same in every library, and the
// two instructions that set the global pointer again after each call are
// foreseen exactly.
//
// The code of one input is one range-coded stream; all that the model learns
// in one section serves the next. The model computes in whole numbers only.
#pragma once

#include <algorithm>
#include <array>
#include <bit>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <memory>
#include <span>
#include <unordered_map>
#include <utility>
#include <vector>

#include "model.hpp"
#include "word_coding.hpp"

namespace flz::detail {
namespace instruction_detail {

using word_detail::hash;
using word_detail::kRate;
using word_detail::kStretch12;
using word_detail::slot_update;
using word_detail::slot_vote;
using word_detail::squash16;

inline constexpr int kMinTableBits = 10, kMaxTableBits = 20;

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

// How far a set of weights moves: 256 / (256 + n) of the way down from four
// times the last pace after n decisions, with 5 fractional bits.
inline constexpr std::array<std::int32_t, 4096> kPace = [] {
    std::array<std::int32_t, 4096> a{};
    for (int n = 0; n < 4096; ++n)
        a[static_cast<std::size_t>(n)] = 24 + 104 * 512 / (512 + n);
    return a;
}();

// Sets of 16-bit weights, with 13 fractional bits, for the same inputs.
class PacedWeights {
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
        const auto error = static_cast<std::int16_t>((target - chance_) * kPace[*times_] >> 5);
        *times_ = static_cast<std::uint16_t>(*times_ + (*times_ < kPace.size() - 1));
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
template <bool kDecode> class FieldModel {
public:
    static constexpr std::size_t kContexts = 16, kExpected = 6;
    static constexpr std::size_t kFields = 32, kMaxFieldBits = 32, kKinds = 64;

    std::array<std::uint64_t, kContexts> context{};
    std::array<Expected, kExpected> expected{};
    std::size_t kind = 0;  // of the instruction, below kKinds: chooses weights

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
        last_.assign(kFields * kMaxFieldBits * 4, 65536 / 4);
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
    static constexpr std::size_t kInputs = 56;  // three per context, one per expected value, a constant, one spare
    static constexpr int kRefinerBits = 12;
    static constexpr std::int32_t kLimit = 250;  // a slot seen this often adapts no slower
    // How much a slot seen n times counts by itself.
    static constexpr std::array<std::int32_t, 256> kSure = [] {
        constexpr std::int32_t first[16]{0, 4, 7, 10, 12, 14, 15, 16, 17, 18, 19, 20, 21, 22, 23, 24};
        std::array<std::int32_t, 256> a{};
        for (std::size_t i = 0; i < a.size(); ++i)
            a[i] = first[std::min<std::size_t>(i, 15)];
        return a;
    }();
    static_assert(3 * kContexts + kExpected + 2 == kInputs && kInputs % 8 == 0 && kContexts % 4 == 0);

    // The bucket of every context for the bits that follow `node`. A context
    // has two neighbouring buckets to look in; when neither is its own, the
    // one whose first slot was seen less is cleared for it.
    FLZ_ALWAYS_INLINE void claim(std::size_t field, std::uint32_t node, std::array<std::uint32_t*, kContexts>& bucket)
    {
        std::array<std::uint32_t, kContexts> check;
        for (std::size_t i = 0; i < kContexts; ++i) {
            std::uint64_t z = (context[i] + (std::uint64_t{node} << 32 | field << 8 | i)) * 0x9E3779B97F4A7C15ULL;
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

        std::int32_t* const last = &last_[place * 4];
        const std::array<std::int32_t, 4> said{by_place_.template mix<kInputs>(x.data(), place),
                                               by_expected_.template mix<kInputs>(x.data(), (field << kExpected) + agreeing),
                                               by_known_.template mix<kInputs>(x.data(), field * (kContexts + 1) + known),
                                               by_kind_.template mix<kInputs>(x.data(), field * kKinds + kind)};
        std::int32_t sum = 0;
        for (std::size_t i = 0; i < 4; ++i)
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
        for (std::size_t i = 0; i < 4; ++i)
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
    PacedWeights by_place_, by_expected_, by_known_, by_kind_;
    std::vector<std::int32_t> last_;
    word_detail::Refiner first_refiner_, second_refiner_;
    std::vector<std::uint32_t> trust_, history_;
    std::uint16_t turn_ = 0;
    Encoder encoder_;
    word_detail::BitDecoder decoder_;
};

// A list of the last few registers written and not read yet, the oldest first.
class Unread {
public:
    void read(std::uint32_t r)
    {
        std::size_t kept = 0;
        for (std::size_t k = 0; k < count_; ++k)
            if (list_[k] != r)
                list_[kept++] = list_[k];
        count_ = kept;
    }
    void wrote(std::uint32_t r)
    {
        read(r);
        if (count_ == list_.size()) {
            std::copy(list_.begin() + 1, list_.end(), list_.begin());
            --count_;
        }
        list_[count_++] = r;
    }
    void clear() { count_ = 0; }
    // A hash of the last three.
    std::uint64_t last() const
    {
        std::uint64_t h = 0;
        for (std::size_t k = 0; k < std::min<std::size_t>(3, count_); ++k)
            h = hash(h, std::uint64_t{list_[count_ - 1 - k]} + 1);
        return h;
    }

private:
    std::array<std::uint32_t, 8> list_{};
    std::size_t count_ = 0;
};

// The places ahead that branches lead to. A full list takes no more.
class Ahead {
public:
    static constexpr std::uint32_t kNone = ~std::uint32_t{0};

    // Drops the places up to `here`; whether one of them was `here`.
    bool reach(std::uint32_t here)
    {
        bool led = false;
        std::size_t kept = 0;
        for (std::size_t k = 0; k < count_; ++k) {
            led = led || list_[k] == here;
            if (list_[k] > here)
                list_[kept++] = list_[k];
        }
        count_ = kept;
        return led;
    }
    void add(std::uint32_t place)
    {
        if (count_ < list_.size() && std::find(list_.begin(), list_.begin() + static_cast<std::ptrdiff_t>(count_), place) == list_.begin() + static_cast<std::ptrdiff_t>(count_))
            list_[count_++] = place;
    }
    std::uint32_t nearest() const
    {
        std::uint32_t n = kNone;
        for (std::size_t k = 0; k < count_; ++k)
            n = std::min(n, list_[k]);
        return n;
    }
    std::size_t count() const { return count_; }
    void clear() { count_ = 0; }

private:
    std::array<std::uint32_t, 64> list_{};
    std::size_t count_ = 0;
};

// What followed the last places like this one: after the same 20, 3 and 8
// instructions. The first and the last stay with a place that was followed
// for 16 instructions or more when one differs.
class Repeats {
public:
    static constexpr std::size_t kSearches = 3;
    static constexpr std::array<std::size_t, kSearches> kNeed{20, 3, 8};

    explicit Repeats(std::size_t instructions) : shift_(64 - std::clamp(static_cast<int>(std::bit_width(instructions)), 10, 22))
    {
        plain_.reserve(instructions);
        for (auto& h : heads_)
            h.assign(std::size_t{1} << (64 - shift_), 0);
    }

    // Where the search `q` stands: an instruction coded before, or none.
    bool found(std::size_t q) const { return length_[q] > 0; }
    std::size_t place(std::size_t q) const { return place_[q]; }
    int trust(std::size_t q) const
    {
        const std::uint32_t l = length_[q];
        const std::uint32_t c = l < 4 ? 0 : l < 8 ? 1 : l < 12 ? 2 : l < 16 ? 3 : l < 24 ? 4 : l < 32 ? 5 : l < 64 ? 6 : 7;
        return static_cast<int>(c * 4 + std::min<std::uint32_t>(missed_[q], 3));
    }
    // Before an instruction: looks for a place where none is followed.
    void search()
    {
        const std::size_t here = plain_.size();
        for (std::size_t q = 0; q < kSearches; ++q) {
            const std::size_t c = candidate_[q];
            if (length_[q] != 0 || c == 0)
                continue;
            std::uint32_t l = 0;
            while (l < 48 && c > l && plain_[c - 1 - l] == plain_[here - 1 - l])
                ++l;
            if (l >= kNeed[q]) {
                place_[q] = c;
                length_[q] = l;
                missed_[q] = 0;
            }
        }
    }
    // After it: `plain` is the instruction without what depends on its place.
    void add(std::uint32_t plain)
    {
        plain_.push_back(plain);
        const std::size_t end = plain_.size();
        for (std::size_t q = 0; q < kSearches; ++q) {
            if (length_[q] > 0) {
                if (plain_[place_[q]] == plain) {
                    ++length_[q];
                    ++place_[q];
                    if (missed_[q] != 0 && length_[q] % 16 == 0)
                        --missed_[q];
                } else if (q != 1 && missed_[q] < 8 && length_[q] >= 16) {
                    ++missed_[q];
                    ++place_[q];
                    length_[q] = 4 + length_[q] / 4;
                } else {
                    length_[q] = 0;
                }
            }
            if (end < kNeed[q])
                continue;
            std::uint64_t h = q;
            for (std::size_t k = 1; k <= kNeed[q]; ++k)
                h = (h + plain_[end - k] + 1) * 0x9E3779B97F4A7C15ULL;
            std::uint32_t& head = heads_[q][static_cast<std::size_t>(word_detail::mix(h) >> shift_)];
            candidate_[q] = head;
            head = static_cast<std::uint32_t>(end);
        }
    }

private:
    int shift_;
    std::vector<std::uint32_t> plain_;
    std::array<std::vector<std::uint32_t>, kSearches> heads_;
    std::array<std::size_t, kSearches> place_{}, candidate_{};
    std::array<std::uint32_t, kSearches> length_{}, missed_{};
};

// What came last after a context, and how often in a row (up to 7).
class Followers {
public:
    explicit Followers(std::size_t instructions) : shift_(64 - std::clamp(static_cast<int>(std::bit_width(instructions)) - 1, 10, 20))
    {
        value_.assign(std::size_t{1} << (64 - shift_), 0);
        times_.assign(value_.size(), 0);
    }
    std::uint32_t value(std::uint64_t h) const { return value_[static_cast<std::size_t>(h >> shift_)]; }
    int times(std::uint64_t h) const { return times_[static_cast<std::size_t>(h >> shift_)]; }
    void learn(std::uint64_t h, std::uint32_t v)
    {
        std::uint32_t& value = value_[static_cast<std::size_t>(h >> shift_)];
        std::uint8_t& times = times_[static_cast<std::size_t>(h >> shift_)];
        times = value == v ? static_cast<std::uint8_t>(std::min(times + 1, 7)) : std::uint8_t{0};
        value = v;
    }

private:
    int shift_;
    std::vector<std::uint32_t> value_;
    std::vector<std::uint8_t> times_;
};

// Small numbers under 32-bit keys; a newer key takes the place of an older one.
class Notes {
public:
    void put(std::uint32_t key, std::uint32_t value) { notes_[place(key)] = {key, value, true}; }
    // Null when there is none.
    const std::uint32_t* find(std::uint32_t key) const
    {
        const Note& n = notes_[place(key)];
        return n.used && n.key == key ? &n.value : nullptr;
    }
    void clear() { std::fill(notes_.begin(), notes_.end(), Note{}); }

private:
    struct Note {
        std::uint32_t key = 0, value = 0;
        bool used = false;
    };
    static std::size_t place(std::uint32_t key) { return (key * 0x9E3779B1u) >> 18; }
    std::vector<Note> notes_ = std::vector<Note>(std::size_t{1} << 14);
};

// What the coders of both kinds of code share.
template <bool kDecode> class InstructionCoder {
protected:
    static constexpr std::size_t kContexts = FieldModel<kDecode>::kContexts;
    static constexpr std::uint32_t kFloating = 32;  // the first floating-point (or vector) register

    InstructionCoder(FieldModel<kDecode>& model, std::size_t instructions) : model_(model), repeats_(instructions), short_way_(instructions), long_way_(instructions)
    {
        words_.reserve(instructions);
    }

    static std::uint64_t H(std::uint64_t a, std::uint64_t b) { return hash(a, b); }

    // Before the instruction number `here` of a section.
    void begin(std::uint32_t here)
    {
        led_here_ = ahead_.reach(here);
        repeats_.search();
        for (std::size_t q = 0; q < Repeats::kSearches; ++q) {
            trust_[q] = repeats_.found(q) ? repeats_.trust(q) : -1;
            guess_[q] = repeats_.found(q) ? words_[repeats_.place(q)] : 0;
        }
        unread_hash_ = unread_.last();
        origin_ = deep_[written_[0]];
    }
    // After it: the whole word, its head, and what of it does not depend on the place.
    void end(std::uint32_t word, std::uint32_t head, std::uint32_t plain)
    {
        std::copy_backward(heads_.begin(), heads_.end() - 1, heads_.end());
        std::copy_backward(plains_.begin(), plains_.end() - 1, plains_.end());
        heads_[0] = head;
        plains_[0] = plain;
        words_.push_back(word);
        repeats_.add(plain);
    }

    // Codes a field under the contexts in `base_`, each with `current`. The
    // field lies at bit `shift` of the word; -1: what the word holds is not
    // the value coded, and the repeats say nothing about it.
    std::uint32_t field(std::size_t f, int bits, std::uint32_t value, int shift)
    {
        const std::uint32_t mask = static_cast<std::uint32_t>((std::uint64_t{1} << bits) - 1);
        for (std::size_t k = 0; k < kContexts; ++k)
            model_.context[k] = H(base_[k], current_ + k);
        for (std::size_t q = 0; q < Repeats::kSearches; ++q)
            model_.expected[q] = {shift >= 0 ? guess_[q] >> shift & mask : 0, shift >= 0 ? trust_[q] : -1};
        const std::uint32_t r = model_.code(f, bits, value);
        model_.expected[3].trust = model_.expected[4].trust = model_.expected[5].trust = -1;
        if (shift >= 0)
            for (std::size_t q = 0; q < Repeats::kSearches; ++q)
                if (trust_[q] >= 0 && (guess_[q] >> shift & mask) != r)
                    trust_[q] = -1;
        return r;
    }

    void fresh_registers()
    {
        for (std::size_t r = 0; r < deep_.size(); ++r)
            deep_[r] = flat_[r] = r + 1;
    }
    void write_register(std::uint32_t r, std::uint64_t deep, std::uint64_t flat)
    {
        deep_[r] = deep;
        flat_[r] = flat;
        written_ = {r, written_[0]};
        unread_.wrote(r);
    }

    FieldModel<kDecode>& model_;
    std::vector<std::uint32_t> words_;
    Repeats repeats_;
    Followers short_way_, long_way_;  // the place that followed, by the places before and by the instructions before
    std::array<std::uint32_t, Repeats::kSearches> guess_{};
    std::array<int, Repeats::kSearches> trust_{-1, -1, -1};

    std::array<std::uint64_t, 64> deep_{}, flat_{};       // how the value in each register came to be
    std::array<std::uint32_t, 64> based_{}, based2_{};    // the last two displacements from each register
    std::array<std::uint32_t, 8> heads_{}, plains_{};     // of the instructions before
    std::array<std::uint32_t, 2> written_{};              // the registers written last
    Unread unread_;
    Ahead ahead_;
    std::uint32_t arguments_ = 0;                         // the argument registers set since the last call
    std::uint32_t since_call_ = 0, in_function_ = 0;      // instructions
    std::uint32_t call_ = 0;                              // what was called last
    std::uint32_t last_target_ = 0;                       // of a branch

    bool led_here_ = false;            // a branch leads to this instruction
    std::uint64_t unread_hash_ = 0, origin_ = 0;
    std::array<std::uint64_t, kContexts> base_{};
    std::uint64_t current_ = 0;        // what is known of this instruction
};

// 64-bit Arm code.
template <bool kDecode> class ArmCoder : InstructionCoder<kDecode> {
    using Base = InstructionCoder<kDecode>;
    using Base::H, Base::base_, Base::current_, Base::deep_, Base::flat_, Base::heads_, Base::plains_, Base::written_, Base::unread_, Base::ahead_, Base::based_,
        Base::based2_, Base::arguments_, Base::since_call_, Base::in_function_, Base::call_, Base::last_target_, Base::led_here_, Base::unread_hash_, Base::origin_,
        Base::model_, Base::guess_, Base::trust_, Base::repeats_, Base::field, Base::write_register, Base::kFloating;

public:
    ArmCoder(FieldModel<kDecode>& model, std::size_t instructions) : Base(model, instructions) {}

    // The section `words`, whose first instruction runs at `address`.
    void section(std::span<std::uint32_t> words, std::uint64_t address)
    {
        this->fresh_registers();
        unread_.clear();
        ahead_.clear();
        arguments_ = since_call_ = in_function_ = call_ = last_target_ = 0;
        for (std::size_t i = 0; i < words.size(); ++i) {
            const std::uint32_t w = instruction(kDecode ? 0 : words[i], static_cast<std::uint32_t>(i), static_cast<std::uint32_t>((address >> 2) + i));
            if constexpr (kDecode)
                words[i] = w;
        }
    }

private:
    enum Field : std::size_t {
        kTop, kMore, kFunction, kTarget, kFirst, kSecond, kPair, kSix, kImmediate12, kBitmask, kImmediate16, kImmediate9, kImmediate7, kPage, kLow, kCall, kJump,
        kBranch19, kBranch14, kBit, kRest
    };

    // The contexts of a register field: `more` tells the fields of one instruction apart.
    std::size_t register_contexts(std::uint32_t more)
    {
        const std::size_t row = (head_ * 0x9E3779B1u + more * 77) >> 20;
        const std::uint64_t written = written_[0];
        base_ = {0,
                 heads_[0],
                 H(1, plains_[0]),
                 H(H(2, plains_[0]), plains_[1]),
                 H(H(written, written_[1]), 3),
                 H(H(written, 9), heads_[0]),
                 H(4, last_register_[row]),
                 H(H(5, last_register_[row]), last_register2_[row]),
                 H(unread_hash_, 6),
                 H(H(H(3, plains_[0]), plains_[1]), plains_[2]),
                 H(H(7, led_here_), std::min<std::uint32_t>(in_function_, 40)),
                 H(origin_, 8),
                 H(H(H(9, heads_[0]), heads_[1]), heads_[2]),
                 H(H(call_, std::min<std::uint32_t>(since_call_, 20)), 10),
                 H(arguments_, 11),
                 H(H(arguments_, unread_hash_), 12)};
        return row;
    }
    std::uint32_t register_field(Field f, std::uint32_t x, int shift)
    {
        const std::size_t row = register_contexts(static_cast<std::uint32_t>(shift));
        const std::uint32_t r = part(f, 5, x, shift);
        last_register2_[row] = last_register_[row];
        last_register_[row] = r;
        current_ = H(current_, r);
        return r;
    }
    // A field that lies in the word as it is.
    std::uint32_t part(Field f, int bits, std::uint32_t x, int shift)
    {
        const std::uint32_t v = field(f, bits, x >> shift & ((1u << bits) - 1), shift);
        word_ |= v << shift;
        return v;
    }

    // The contexts of a number that goes with the register `from`, for the register `to`.
    void number_contexts(std::uint32_t to, std::uint32_t from)
    {
        const std::uint32_t last = pair_number_[pair_row(to, from)];
        base_ = {from,
                 H(to, from),
                 H(1, deep_[from]),
                 H(2, flat_[from]),
                 H(H(3, from), based_[from]),
                 H(H(H(4, from), based_[from]), based2_[from]),
                 H(H(5, from), last),
                 H(6, plains_[0]),
                 H(H(7, plains_[0]), plains_[1]),
                 H(H(8, deep_[from]), to),
                 H(10, deep_[to]),
                 H(H(12, deep_[from]), based_[from]),
                 H(H(13, std::min<std::uint32_t>(in_function_, 60)), from),
                 H(H(H(14, plains_[0]), plains_[1]), plains_[2]),
                 H(H(15, arguments_), from),
                 H(H(H(16, call_), std::min<std::uint32_t>(since_call_, 20)), from)};
        current_ = head_;
    }
    void number_was(std::uint32_t to, std::uint32_t from, std::uint32_t v)
    {
        pair_number_[pair_row(to, from)] = v;
        based2_[from] = based_[from];
        based_[from] = v;
    }
    std::size_t pair_row(std::uint32_t to, std::uint32_t from) const { return (head_ * 0x9E3779B1u + to * 32 + from) >> 20; }

    // The displacement of a branch inside the function.
    void branch(Field f, int bits, std::uint32_t x, int shift, std::uint32_t here)
    {
        const std::uint32_t mask = (1u << bits) - 1, nearest = ahead_.nearest();
        const std::uint32_t to_near = nearest == Ahead::kNone ? 0 : nearest - here, to_last = last_target_ - here;
        const std::uint32_t near = std::min<std::uint32_t>(to_near, 300), last = to_last + 5000 < 10000 ? to_last : 99999;
        base_ = {0,
                 H(1, 1),
                 H(2, plains_[0]),
                 H(H(3, plains_[0]), plains_[1]),
                 H(4, near),
                 H(5, last),
                 H(6, heads_[0]),
                 H(H(7, heads_[0]), heads_[1]),
                 H(8, origin_),
                 H(H(9, near), last),
                 H(H(H(8, plains_[0]), plains_[1]), plains_[2]),
                 H(11, arguments_),
                 H(H(12, call_), since_call_),
                 H(unread_hash_, 13),
                 H(14, std::min<std::uint32_t>(in_function_, 60)),
                 15};
        model_.expected[5] = {to_last & mask, static_cast<std::int32_t>(to_last) > 0 ? 3 : 4};
        if (nearest != Ahead::kNone)
            model_.expected[3] = {to_near & mask, static_cast<int>(std::min<std::size_t>(ahead_.count(), 8))};
        const std::uint32_t d = part(f, bits, x, shift);
        const std::int32_t distance = static_cast<std::int32_t>(d << (32 - bits)) >> (32 - bits);
        last_target_ = here + static_cast<std::uint32_t>(distance);
        if (distance > 0)
            ahead_.add(last_target_);
    }

    // A place anywhere in the program, by its number: a function called
    // (kCall) or a page addressed (kPage).
    std::uint32_t place(Field f, std::uint32_t value, int bits, std::uint32_t number)
    {
        const std::uint64_t kind = f == kCall ? 1 : 2;
        const std::uint64_t by_calls = H(H(H(calls_[0], calls_[1]), plains_[0]), kind), by_code = H(H(plains_[0], plains_[1]), kind + 777);
        const std::uint32_t mask = (1u << bits) - 1;
        base_ = {0,
                 H(1, calls_[0]),
                 H(H(2, calls_[0]), calls_[1]),
                 H(3, plains_[0]),
                 H(H(4, plains_[0]), plains_[1]),
                 H(H(H(5, plains_[0]), plains_[1]), plains_[2]),
                 H(6, deep_[0]),
                 H(H(7, deep_[0]), deep_[1]),
                 H(8, pages_[0]),
                 H(H(9, pages_[0]), pages_[1]),
                 H(10, arguments_),
                 H(11, number >> 12),
                 H(12, origin_),
                 H(H(13, heads_[0]), heads_[1]),
                 H(14, flat_[0]),
                 H(H(15, arguments_), deep_[1])};
        if (const std::uint32_t v = this->short_way_.value(by_calls))
            model_.expected[3] = {v & mask, 8 + this->short_way_.times(by_calls)};
        if (const std::uint32_t v = this->long_way_.value(by_code))
            model_.expected[4] = {v & mask, 8 + this->long_way_.times(by_code)};
        if (f == kCall && trust_[0] >= 0)
            model_.expected[5] = {(guess_[0] + numbers_[repeats_.place(0)]) & mask, trust_[0]};
        const std::uint32_t r = field(f, bits, value & mask, -1);
        this->short_way_.learn(by_calls, r);
        this->long_way_.learn(by_code, r);
        return r;
    }

    void write_register(std::uint32_t r, std::uint64_t deep, std::uint64_t flat)
    {
        Base::write_register(r, deep, flat);
        if (r < 8)
            arguments_ |= 1u << r;
    }
    static std::uint64_t page_origin(std::uint32_t page) { return H(99, page); }
    // Whether the value in `r` is one of the last two pages addressed.
    bool holds_page(std::uint32_t r) const { return flat_[r] == page_origin(pages_[0]) || flat_[r] == page_origin(pages_[1]); }
    // The low half of an address used last with the page in `r`, in units of 2^unit bytes.
    void expect_low(std::uint32_t r, std::uint32_t unit)
    {
        if (holds_page(r))
            if (const std::uint32_t* low = lows_.find(static_cast<std::uint32_t>(flat_[r])))
                model_.expected[3] = {(*low >> unit) & 0xfff, 12};
    }

    // Codes the instruction `x`, number `here` of its section, which runs at
    // the address 4 * number, and returns it.
    std::uint32_t instruction(std::uint32_t x, std::uint32_t here, std::uint32_t number)
    {
        this->begin(here);
        base_ = {0,
                 heads_[0],
                 H(heads_[0], heads_[1]),
                 H(H(heads_[0], heads_[1]), heads_[2]),
                 H(H(H(heads_[0], heads_[1]), heads_[2]), heads_[3]),
                 H(H(H(H(H(heads_[0], heads_[1]), heads_[2]), heads_[3]), heads_[4]), heads_[5]),
                 H(1, plains_[0]),
                 H(H(2, plains_[0]), plains_[1]),
                 H(H(H(3, plains_[0]), plains_[1]), plains_[2]),
                 H(H(heads_[0], written_[0]), written_[1]),
                 H(H(std::min<std::uint32_t>(since_call_, 12), arguments_), heads_[0]),
                 H(H(led_here_, 9), heads_[0]),
                 origin_,
                 H(std::min<std::uint32_t>(in_function_, 40), heads_[0]),
                 H(unread_hash_, heads_[0]),
                 H(H(call_, std::min<std::uint32_t>(since_call_, 20)), 5)};
        word_ = 0;
        current_ = 0;
        // ADR and ADRP hold bits of their distance here: those are coded with the rest of it.
        const std::uint32_t shape = (x & 0x1f000000) == 0x10000000 ? x & ~(3u << 29 | 3u << 22) : x;
        const std::uint32_t top = part(kTop, 6, shape, 26);
        head_ = top << 16;
        plain_ = 0;
        current_ = top + 1;
        model_.kind = top;
        const std::uint32_t group = top & 7;  // bits 26 to 28
        bool called = false;
        if (top == 5 || top == 37) {
            called = top == 37;
            if (called) {
                const std::uint32_t to = place(kCall, x + number, 26, number);
                word_ |= (to - number) & 0x3ffffff;
                plain_ = top << 26 | to;
                calls_ = {to, calls_[0]};
                call_ = to;
            } else {
                branch(kJump, 26, x, 0, here);
                plain_ = top << 26;
            }
        } else if (group == 4) {
            immediate(x, shape, top, number);
        } else if (group == 5) {
            called = system_or_branch(x, top, here);
        } else if (group == 2 || group == 3) {
            memory(x, top);
        } else {
            registers(x, top);
        }
        ++since_call_;
        ++in_function_;
        if (called) {
            since_call_ = arguments_ = 0;
            for (std::size_t r = 0; r < 18; ++r)
                deep_[r] = flat_[r] = H(r, r == 0 ? call_ : 0);
        }
        // After a return or a jump that no branch leads past, a function ends.
        if (((word_ & 0xfffffc1f) == 0xd65f0000 || (word_ & 0xfffff000) == 0xd65f0000 || top == 5) && ahead_.count() == 0) {
            in_function_ = 0;
            this->fresh_registers();
        }
        this->end(word_, head_, plain_);
        numbers_.push_back(number);
        return word_;
    }

    // Instructions with an immediate.
    void immediate(std::uint32_t x, std::uint32_t shape, std::uint32_t top, std::uint32_t number)
    {
        const std::uint32_t k = field(kMore, 4, shape >> 22 & 15, 22);
        if (k < 4) {  // ADR, ADRP
            current_ = H(current_, 1);
            const std::uint32_t to = register_field(kTarget, x, 0);
            const std::uint32_t distance = (x >> 5 & 0x7ffff) << 2 | (x >> 29 & 3), here = number >> 10;
            current_ = to;
            std::uint32_t d = 0;
            if (top >> 5 != 0) {
                const std::uint32_t page = place(kPage, distance + here, 21, number);
                d = (page - here) & 0x1fffff;
                pages_ = {page, pages_[0]};
                plain_ = 0x90000000u | page << 5 | to;
                write_register(to, page_origin(page), page_origin(page));
            } else {
                register_contexts(9);
                d = field(kRest, 21, distance, -1);
                plain_ = 0x10000000u | to;
                write_register(to, 98, 98);
            }
            word_ |= (d >> 2) << 5 | (d & 3) << 29;
            return;
        }
        word_ |= k << 22;
        head_ |= k;
        current_ = head_;
        const std::uint32_t to = register_field(kTarget, x, 0);
        if (k == 10 || k == 11) {  // a wide move
            const std::uint32_t s = part(kBit, 1, x, 21);
            current_ = H(head_, H(to, s));
            base_[4] = deep_[to];
            const std::uint32_t v = part(kImmediate16, 16, x, 5);
            plain_ = word_;
            write_register(to, H(97, word_ & 0xffffffe0u), H(97, v));
            return;
        }
        const std::uint32_t from = register_field(kFirst, x, 5);
        unread_.read(from);
        number_contexts(to, from);
        const std::uint64_t origin = flat_[from];
        const bool page = holds_page(from);
        if (k < 8)
            expect_low(from, 0);
        const std::uint32_t v = part(k >= 8 ? kBitmask : page ? kLow : kImmediate12, 12, x, 10);
        plain_ = word_;
        number_was(to, from, v);
        if (k < 8 && page)
            lows_.put(static_cast<std::uint32_t>(origin), v);
        write_register(to, H(H(head_, v), deep_[from]), H(head_, v));
    }

    // Branches on a condition, a register or a bit, and system instructions; whether it is a call.
    bool system_or_branch(std::uint32_t x, std::uint32_t top, std::uint32_t here)
    {
        const std::uint32_t k = part(kMore, 2, x, 24);
        head_ |= k;
        current_ = head_;
        if (top == 21 && k == 0) {
            const std::uint32_t c = part(kTarget, 5, x, 0);
            current_ = H(head_, c);
            branch(kBranch19, 19, x, 5, here);
            plain_ = top << 26 | k << 24 | c;
            return false;
        }
        if ((top >> 3 & 3) == 1) {
            const std::uint32_t r = register_field(kTarget, x, 0);
            unread_.read(r);
            if (k < 2) {
                branch(kBranch19, 19, x, 5, here);
                plain_ = word_ & 0xff00001f;
            } else {
                const std::uint32_t b = part(kBit, 5, x, 19);
                current_ = H(head_, b);
                branch(kBranch14, 14, x, 5, here);
                plain_ = word_ & 0xfff8001f;
            }
            return false;
        }
        register_contexts(1);
        const std::uint32_t a = part(kRest, 12, x, 12);
        current_ = H(head_, a);
        const std::uint32_t b = part(kRest, 7, x, 5), r = b & 31;
        current_ = H(current_, b);
        base_[2] = deep_[r];
        part(kTarget, 5, x, 0);
        plain_ = word_;
        head_ |= a << 2;
        if (k != 2)
            return false;
        unread_.read(r);
        if ((a >> 9 & 3) != 1) {
            in_function_ = 0;
            return false;
        }
        call_ = static_cast<std::uint32_t>(H(deep_[r], 3));
        calls_ = {call_, calls_[0]};
        return true;
    }

    // Loads and stores.
    void memory(std::uint32_t x, std::uint32_t top)
    {
        const std::uint32_t bank = (top & 1) != 0 ? kFloating : 0;
        if ((top >> 3 & 3) == 3) {  // one register
            const std::uint32_t k = part(kMore, 4, x, 22), operation = k & 3;
            head_ |= k;
            current_ = head_;
            const bool load = operation != 0 && !(bank != 0 && operation == 2);
            if (k >= 4 && k < 8) {  // a scaled displacement
                const std::uint32_t to = register_field(kTarget, x, 0), from = register_field(kFirst, x, 5);
                const bool page = holds_page(from);
                number_contexts(to + bank, from);
                expect_low(from, top >> 4);
                const std::uint32_t v = part(page ? kLow : kImmediate12, 12, x, 10);
                number_was(to + bank, from, v);
                if (page)
                    lows_.put(static_cast<std::uint32_t>(flat_[from]), v << (top >> 4));
                unread_.read(from);
                access(load, to + bank, from, v);
            } else {
                const std::uint32_t b = part(kBit, 1, x, 21);
                register_contexts(3);
                const std::uint32_t mode = part(kFunction, 2, x, 10);
                head_ |= (b << 2 | mode) << 8;
                current_ = head_;
                const std::uint32_t to = register_field(kTarget, x, 0), from = register_field(kFirst, x, 5);
                unread_.read(from);
                if (b != 0) {
                    const std::uint32_t index = register_field(kSecond, x, 16);
                    unread_.read(index);
                    register_contexts(4);
                    part(kSix, 4, x, 12);
                    if (load)
                        write_register(to + bank, H(H(head_, deep_[index]), deep_[from]), H(head_, from));
                    else
                        unread_.read(to + bank);
                } else {
                    number_contexts(to + bank, from);
                    const std::uint32_t v = part(kImmediate9, 9, x, 12);
                    number_was(to + bank, from, v);
                    access(load, to + bank, from, v);
                }
            }
        } else if ((top >> 3 & 3) == 1) {  // two registers
            const std::uint32_t k = part(kMore, 4, x, 22);
            head_ |= k;
            current_ = head_;
            const std::uint32_t to = register_field(kTarget, x, 0), second = register_field(kPair, x, 10), from = register_field(kFirst, x, 5);
            unread_.read(from);
            number_contexts(to + bank, from);
            base_[9] = H(H(8, second), to * 32 + from);
            const std::uint32_t v = part(kImmediate7, 7, x, 15);
            number_was(to + bank, from, v);
            if ((k & 1) != 0) {
                const std::uint64_t pointer = deep_[from];
                write_register(second + bank, H(H(head_, v + 1), pointer), H(H(head_, v + 1), 99));
                write_register(to + bank, H(H(head_, v), pointer), H(H(head_, v), 99));
            } else {
                unread_.read(to + bank);
                unread_.read(second + bank);
            }
        } else {
            register_contexts(1);
            const std::uint32_t a = part(kRest, 16, x, 10);
            head_ |= a >> 11;
            current_ = H(head_, a);
            const std::uint32_t to = register_field(kTarget, x, 0), from = register_field(kFirst, x, 5);
            unread_.read(from);
            write_register(to + bank, H(head_, deep_[from]), head_);
        }
        plain_ = word_;
    }
    // A load into `to` or a store of it, at the displacement `v` from `from`.
    void access(bool load, std::uint32_t to, std::uint32_t from, std::uint32_t v)
    {
        if (load)
            write_register(to, H(H(head_, v), deep_[from]), H(H(head_, v), from == 31 ? 31 : 99));
        else
            unread_.read(to);
    }

    // Instructions on registers; vectors and floating point.
    void registers(std::uint32_t x, std::uint32_t top)
    {
        const bool vector = (top & 7) == 7;
        const std::uint32_t bank = vector ? kFloating : 0, k = part(kMore, 5, x, 21);
        head_ |= k;
        current_ = head_;
        const bool operation_first = vector || (k >> 3) == 2 || (k >> 3) == 3;  // else a shift follows the registers
        if (operation_first) {
            register_contexts(1);
            const std::uint32_t s = part(kSix, 6, x, 10);
            if (vector)
                head_ |= s << 8;
            current_ = H(head_, s);
        }
        const std::uint32_t to = register_field(kTarget, x, 0), first = register_field(kFirst, x, 5), second = register_field(kSecond, x, 16);
        unread_.read(first + bank);
        unread_.read(second + bank);
        if (!operation_first) {
            number_contexts(to, first);
            current_ = H(head_, second);
            part(kSix, 6, x, 10);
        }
        plain_ = word_;
        write_register(to + bank, H(H(head_, deep_[first + bank]), deep_[second + bank]), H(H(head_, first), second));
    }

    std::vector<std::uint32_t> numbers_;                                   // of the instructions before
    std::array<std::uint32_t, 4096> pair_number_{};                        // the last number by operation and registers
    std::array<std::uint32_t, 4096> last_register_{}, last_register2_{};   // by operation and field
    std::array<std::uint32_t, 2> pages_{}, calls_{};
    Notes lows_;
    std::uint32_t word_ = 0, head_ = 0, plain_ = 0;
};

// A section of Alpha code and what the tables around it say.
struct AlphaSection {
    std::span<std::uint32_t> words;
    std::uint64_t address = 0;         // of the first instruction
    std::uint64_t global_pointer = 0;
    // The named entries of the table of addresses: the displacement from the
    // global pointer, 16 bits, and a number for the name, never 0.
    std::vector<std::pair<std::uint32_t, std::uint32_t>> names;
    std::vector<std::uint32_t> starts;  // the instructions at which functions start, in order, each once
};

template <bool kDecode> class AlphaCoder : InstructionCoder<kDecode> {
    using Base = InstructionCoder<kDecode>;
    using Base::H, Base::base_, Base::current_, Base::deep_, Base::flat_, Base::heads_, Base::plains_, Base::written_, Base::unread_, Base::ahead_, Base::based_,
        Base::based2_, Base::arguments_, Base::since_call_, Base::in_function_, Base::call_, Base::last_target_, Base::led_here_, Base::unread_hash_, Base::origin_,
        Base::model_, Base::guess_, Base::trust_, Base::repeats_, Base::field, Base::kFloating;

public:
    AlphaCoder(FieldModel<kDecode>& model, std::size_t instructions) : Base(model, instructions) { named_.reserve(instructions); }

    void section(const AlphaSection& s)
    {
        section_ = &s;
        names_.assign(std::size_t{1} << 16, 0);
        entries_.clear();
        for (const auto& [displacement, name] : s.names) {
            names_[displacement & 0xffff] = name;
            entries_.emplace(name, displacement & 0xffff);
        }
        jumps_.clear();
        hints_.clear();
        based_ = {};
        based2_ = {};
        pair_displacement_ = {};
        last_register_ = {};
        last_register2_ = {};
        loaded_ = {};
        named_loads_ = {};
        call_ = last_target_ = last_call_ = 0;
        code_pointer_ = s.address;
        function(false);
        std::size_t next = 0;
        for (std::size_t i = 0; i < s.words.size(); ++i) {
            const auto here = static_cast<std::uint32_t>(i);
            while (next < s.starts.size() && s.starts[next] < here)
                ++next;
            to_start_ = next < s.starts.size() ? std::min<std::uint32_t>(s.starts[next] - here, 12) : 12;
            const bool starts = next < s.starts.size() && s.starts[next] == here;
            const std::uint32_t w = instruction(kDecode ? 0 : s.words[i], here, starts);
            if constexpr (kDecode)
                s.words[i] = w;
        }
    }

private:
    enum Field : std::size_t {
        kOperation, kFunction, kFloatingFunction, kJump, kFirst, kSecond, kTarget, kLiteral, kDisplacement, kFromPointer, kBranch, kCall, kHint, kRest, kUnused
    };
    static constexpr std::uint32_t kGlobalPointer = 29, kCodePointer = 27, kReturn = 26, kStack = 30, kZero = 31;
    // Where the two instructions that set the global pointer stand.
    enum Setting : std::uint32_t { kSet, kCalled, kHalfSet, kCalledNear };

    std::uint32_t part(Field f, int bits, std::uint32_t x, int shift)
    {
        const std::uint32_t v = field(f, bits, x >> shift & ((1u << bits) - 1), shift);
        word_ |= v << shift;
        return v;
    }

    // At the start of a function the code pointer (register 27) holds its address.
    void function(bool known)
    {
        this->fresh_registers();
        in_function_ = arguments_ = since_call_ = 0;
        written_ = {};
        unread_.clear();
        ahead_.clear();
        heads_ = {};
        plains_ = {};
        call_ = known ? 1 : 0;
        setting_ = kSet;
    }

    void register_contexts(std::uint32_t head, std::uint32_t more)
    {
        const std::size_t row = (head * 31 + more) & 2047;
        const std::uint64_t written = written_[0];
        base_ = {0,
                 heads_[0],
                 H(1, plains_[0]),
                 H(H(2, plains_[0]), plains_[1]),
                 H(H(written, written_[1]), 3),
                 H(H(written, 9), heads_[0]),
                 H(4, last_register_[row]),
                 H(H(5, last_register_[row]), last_register2_[row]),
                 H(unread_hash_, 6),
                 H(H(H(3, plains_[0]), plains_[1]), plains_[2]),
                 H(H(7, led_here_), std::min<std::uint32_t>(in_function_, 40)),
                 H(origin_, 8),
                 H(H(H(9, heads_[0]), heads_[1]), heads_[2]),
                 H(H(call_, std::min<std::uint32_t>(since_call_, 20)), 10),
                 H(arguments_, 11),
                 H(H(arguments_, unread_hash_), 12)};
    }

    void displacement_contexts(std::uint32_t to, std::uint32_t from, std::uint32_t operation)
    {
        const std::uint32_t last = pair_displacement_[to * 32 + from];
        const bool pointer = from == kGlobalPointer;
        const std::uint32_t bank = operation >= 0x20 && operation < 0x28 ? kFloating : 0;
        base_ = {from,
                 H(to, from),
                 H(1, deep_[from]),
                 H(2, flat_[from]),
                 H(H(3, from), based_[from]),
                 H(H(H(4, from), based_[from]), based2_[from]),
                 H(H(5, from), last),
                 H(6, plains_[0]),
                 H(H(7, plains_[0]), plains_[1]),
                 H(H(8, deep_[from]), to),
                 pointer ? H(H(9, loaded_[0]), 0) : H(10, deep_[to + bank]),
                 pointer ? H(H(11, loaded_[0]), loaded_[1]) : H(H(12, deep_[from]), based_[from]),
                 H(H(13, std::min<std::uint32_t>(in_function_, 60)), from),
                 H(H(H(14, plains_[0]), plains_[1]), plains_[2]),
                 H(H(15, arguments_), from),
                 H(H(H(16, call_), std::min<std::uint32_t>(since_call_, 20)), from)};
    }

    void write_register(std::uint32_t r, std::uint64_t deep, std::uint64_t flat)
    {
        if (r % 32 == kZero)
            return;
        Base::write_register(r, deep, flat);
        if (r == kCodePointer)
            code_pointer_ = 0;
        else if (r == kReturn)
            return_address_ = 0;
        if (r >= 16 && r < 22)
            arguments_ |= 1u << (r - 16);
    }

    std::uint32_t instruction(std::uint32_t x, std::uint32_t here, bool starts)
    {
        const std::uint64_t address = section_->address + std::uint64_t{4} * here;
        if (starts) {
            function(true);
            code_pointer_ = address;
        }
        this->begin(here);
        // A load through the table of addresses in a place like this one is
        // of the same name, whatever its entry was there.
        for (std::size_t q = 0; q < Repeats::kSearches; ++q)
            if (repeats_.found(q))
                if (const std::uint32_t name = named_[repeats_.place(q)])
                    if (const auto entry = entries_.find(name); entry != entries_.end())
                        guess_[q] = (guess_[q] & ~0xffffu) | entry->second;
        base_ = {0,
                 heads_[0],
                 H(heads_[0], heads_[1]),
                 H(H(heads_[0], heads_[1]), heads_[2]),
                 H(H(H(heads_[0], heads_[1]), heads_[2]), heads_[3]),
                 H(H(H(H(H(heads_[0], heads_[1]), heads_[2]), heads_[3]), heads_[4]), heads_[5]),
                 H(1, plains_[0]),
                 H(H(2, plains_[0]), plains_[1]),
                 H(H(H(3, plains_[0]), plains_[1]), plains_[2]),
                 H(H(heads_[0], written_[0]), written_[1]),
                 H(H(setting_, std::min<std::uint32_t>(since_call_, 12)), heads_[0]),
                 H(H(H(led_here_, here & 3), to_start_), heads_[0]),
                 origin_,
                 H(H(std::min<std::uint32_t>(in_function_, 40), to_start_), heads_[0]),
                 H(unread_hash_, heads_[0]),
                 H(H(call_, std::min<std::uint32_t>(since_call_, 20)), 5)};
        word_ = plain_ = name_ = 0;
        current_ = 0;
        model_.kind = heads_[0] >> 11;
        const std::uint32_t operation = part(kOperation, 6, x, 26);
        head_ = operation << 11;
        model_.kind = operation;
        current_ = operation + 1;
        if (operation >= 0x10 && operation <= 0x13) {
            integers(x);
        } else if (operation >= 0x14 && operation <= 0x17) {
            floating(x);
        } else if (operation == 0x1a) {
            jump(x, here);
        } else if (operation >= 0x30) {
            branch(x, operation, here, address);
        } else if ((operation >= 8 && operation <= 0xf) || (operation >= 0x20 && operation <= 0x2f)) {
            memory(x, operation);
        } else {
            current_ = operation;
            register_contexts(head_, 0);
            const std::uint32_t r = part(kRest, 13, x, 13);
            current_ = H(current_, r);
            part(kRest, 13, x, 0);
            plain_ = word_;
            if (operation == 0x18)
                head_ |= r;
        }
        for (std::uint32_t k = 0; k < 3; ++k) {
            const std::size_t row = (head_ * 31 + k) & 2047;
            last_register2_[row] = last_register_[row];
            last_register_[row] = word_ >> (k == 0 ? 21 : k == 1 ? 16 : 0) & 31;
        }
        ++since_call_;
        ++in_function_;
        if ((operation == 0x1a && (word_ >> 14 & 3) == 1) || operation == 0x34) {
            since_call_ = arguments_ = 0;
            return_address_ = address + 4;
            setting_ = operation == 0x34 ? kCalledNear : kCalled;
            // The registers that a call does not keep.
            constexpr std::uint32_t kKept = 1u << 9 | 1u << 10 | 1u << 11 | 1u << 12 | 1u << 13 | 1u << 14 | 1u << 15 | 1u << 26 | 1u << 28 | 1u << 29 | 1u << 30 | 1u << 31;
            for (std::uint32_t r = 0; r < 32; ++r)
                if ((kKept >> r & 1) == 0)
                    deep_[r] = flat_[r] = H(r, r == 0 ? call_ : 0);
        }
        // After a return or a jump that no branch leads past, a function starts.
        if (word_ >> 16 == 0x6bfa || (operation == 0x30 && ahead_.count() == 0)) {
            code_pointer_ = address + 4;
            in_function_ = 0;
        }
        this->end(word_, head_, plain_);
        named_.push_back(name_);
        return word_;
    }

    // Operations on two integers, the second a register or a literal.
    void integers(std::uint32_t x)
    {
        const std::uint32_t f = part(kFunction, 8, x, 5);
        head_ |= f;
        current_ = head_;
        register_contexts(head_, 0);
        const std::uint32_t a = part(kFirst, 5, x, 21);
        current_ = H(head_, a);
        unread_.read(a);
        std::uint64_t second = 0;
        register_contexts(head_, 1);
        if ((f & 0x80) != 0) {
            const std::uint32_t l = part(kLiteral, 8, x, 13);
            current_ = H(current_, l);
            second = 1000 + l;
        } else {
            const std::uint32_t b = part(kSecond, 5, x, 16);
            current_ = H(current_, b);
            second = deep_[b];
            unread_.read(b);
            part(kUnused, 3, x, 13);
        }
        register_contexts(head_, 2);
        const std::uint32_t c = part(kTarget, 5, x, 0);
        plain_ = word_;
        write_register(c, H(H(head_, deep_[a]), second), H(head_, second));
    }

    void floating(std::uint32_t x)
    {
        head_ |= part(kFloatingFunction, 11, x, 5);
        current_ = head_;
        register_contexts(head_, 0);
        const std::uint32_t a = part(kFirst, 5, x, 21);
        current_ = H(head_, a);
        unread_.read(a + kFloating);
        register_contexts(head_, 1);
        const std::uint32_t b = part(kSecond, 5, x, 16);
        current_ = H(current_, b);
        unread_.read(b + kFloating);
        register_contexts(head_, 2);
        const std::uint32_t c = part(kTarget, 5, x, 0);
        plain_ = word_;
        write_register(c + kFloating, H(H(head_, deep_[a + kFloating]), deep_[b + kFloating]), head_);
    }

    // Jumps through a register, with a hint at the place they lead to.
    void jump(std::uint32_t x, std::uint32_t here)
    {
        const std::uint32_t type = part(kJump, 2, x, 14);
        head_ |= type;
        current_ = head_;
        register_contexts(head_, 0);
        const std::uint32_t a = part(kFirst, 5, x, 21);
        current_ = H(head_, a);
        register_contexts(head_, 1);
        const std::uint32_t b = part(kSecond, 5, x, 16);
        current_ = H(current_, b);
        unread_.read(b);
        const auto through = static_cast<std::uint32_t>(flat_[b]);
        const std::uint32_t* const last = hints_.find(through);
        base_ = {b, H(1, flat_[b]), H(2, deep_[b]), H(3, plains_[0]), H(4, 0), 5, H(H(6, flat_[b]), last != nullptr ? *last : 0), 7, 8, 9, 10, 11, 12, 13, 14, 15};
        if (const std::uint32_t* const to = jumps_.find(through))
            model_.expected[5] = {(*to - here - 1) & 0x3fff, last == nullptr || *last == 0 ? 1 : 2};
        const std::uint32_t hint = field(kHint, 14, x & 0x3fff, -1);
        word_ |= hint;
        hints_.put(through, hint);
        jumps_.put(through, (here + 1 + hint) & 0x3fff);
        plain_ = word_ & ~0x3fffu;
        write_register(a, 77, 77);
        if (type == 1)
            call_ = static_cast<std::uint32_t>(deep_[b]);
    }

    void branch(std::uint32_t x, std::uint32_t operation, std::uint32_t here, std::uint64_t address)
    {
        const std::uint32_t bank = operation < 0x38 && operation != 0x30 && operation != 0x34 ? kFloating : 0;
        register_contexts(head_, 0);
        const std::uint32_t a = part(kFirst, 5, x, 21);
        current_ = H(head_, a);
        unread_.read(a + bank);
        if (operation == 0x34) {  // a call inside the section
            const auto next = static_cast<std::uint32_t>(address >> 2) + 1;
            base_ = {0, H(1, last_call_), H(2, plains_[0]), H(H(3, plains_[0]), plains_[1]), H(4, arguments_), H(5, deep_[16]), H(6, flat_[16]), H(7, call_), 8, 9, 10, 11, 12, 13, 14, 15};
            const std::uint32_t to = field(kCall, 21, (x + next) & 0x1fffff, -1);
            last_call_ = to;
            word_ |= (to - next) & 0x1fffff;
            plain_ = operation << 26 | a << 21 | to;
            call_ = to + 7;
            write_register(kReturn, 77, 77);
            return;
        }
        const std::uint32_t nearest = ahead_.nearest(), to_near = nearest == Ahead::kNone ? 0 : nearest - here, to_last = last_target_ - here;
        const std::uint32_t near = std::min<std::uint32_t>(to_near, 300), last = to_last + 5000 < 10000 ? to_last : 99999;
        base_ = {0,
                 H(1, a),
                 H(2, plains_[0]),
                 H(H(3, plains_[0]), plains_[1]),
                 H(4, near),
                 H(5, last),
                 H(6, heads_[0]),
                 H(H(7, heads_[0]), heads_[1]),
                 H(8, deep_[a + bank]),
                 H(H(9, near), last),
                 H(H(H(8, plains_[0]), plains_[1]), plains_[2]),
                 11,
                 12,
                 13,
                 14,
                 15};
        model_.expected[5] = {(to_last - 1) & 0x1fffff, static_cast<std::int32_t>(to_last) > 0 ? 3 : 4};
        if (nearest != Ahead::kNone)
            model_.expected[3] = {(to_near - 1) & 0x1fffff, static_cast<int>(std::min<std::size_t>(ahead_.count(), 8))};
        const std::uint32_t d = part(kBranch, 21, x, 0);
        plain_ = operation << 26 | a << 21;
        const std::int32_t distance = static_cast<std::int32_t>(d << 11) >> 11;
        last_target_ = here + 1 + static_cast<std::uint32_t>(distance);
        if (distance > 0)
            ahead_.add(last_target_);
        if (operation == 0x30)
            write_register(a, 78, 78);
    }

    // Loads, stores and the sums that make addresses.
    void memory(std::uint32_t x, std::uint32_t operation)
    {
        constexpr std::uint32_t kAdd = 8, kAddHigh = 9, kLoadAddress = 0x29;
        const std::uint32_t bank = operation >= 0x20 && operation < 0x28 ? kFloating : 0;
        const bool load = (operation >= 8 && operation <= 0xc) || (operation >= 0x20 && (operation & 4) == 0);
        register_contexts(head_, 0);
        const std::uint32_t a = part(kFirst, 5, x, 21);
        current_ = H(head_, a);
        register_contexts(head_, 1);
        const std::uint32_t b = part(kSecond, 5, x, 16);
        current_ = operation;
        unread_.read(b);
        if (!load)
            unread_.read(a + bank);
        displacement_contexts(a, b, operation);
        // The global pointer is set from an address known: that of the
        // function, or that a call returned to.
        const std::uint64_t from = b == kCodePointer ? code_pointer_ : b == kReturn ? return_address_ : 0;
        bool known = false;
        if (operation == kAddHigh && a == kGlobalPointer && from != 0) {
            const std::uint64_t distance = section_->global_pointer - from;
            const auto low = static_cast<std::uint64_t>(static_cast<std::int64_t>(static_cast<std::int16_t>(distance & 0xffff)));
            model_.expected[5] = {static_cast<std::uint32_t>((distance - low) >> 16) & 0xffff, 5};
            low_half_ = static_cast<std::uint32_t>(distance & 0xffff);
            known = true;
        } else if (operation == kAdd && a == kGlobalPointer && b == kGlobalPointer && setting_ == kHalfSet) {
            model_.expected[5] = {low_half_, 6};
            known = true;
        }
        const bool table = b == kGlobalPointer && operation != kAdd && operation != kAddHigh;
        const std::uint64_t by_names = H(H(H(named_loads_[0], named_loads_[1]), plains_[0]), operation * 32 + a);
        const std::uint64_t by_code = H(H(plains_[0], plains_[1]), operation * 32 + a + 7777);
        if (table) {
            expect_name(3, this->short_way_, by_names);
            expect_name(4, this->long_way_, by_code);
        }
        const std::uint32_t d = field(b == kGlobalPointer || known ? kFromPointer : kDisplacement, 16, x & 0xffff, known ? -1 : 0);
        word_ |= d;
        plain_ = known ? word_ & ~0xffffu : word_;
        name_ = table ? names_[d] : 0;
        const std::uint32_t told = name_ != 0 ? name_ : table ? d | 0x10000u : d;
        if (table) {
            plain_ = static_cast<std::uint32_t>(H(word_ & ~0xffffu, told) >> 32) | 1;
            this->short_way_.learn(by_names, name_);
            this->long_way_.learn(by_code, name_);
            named_loads_ = {told, named_loads_[0]};
        }
        based2_[b] = based_[b];
        based_[b] = d;
        pair_displacement_[a * 32 + b] = d;
        if (operation == kAddHigh && a == kGlobalPointer) {
            setting_ = kHalfSet;
            if (b == kCodePointer) {
                in_function_ = 0;
                this->fresh_registers();
            }
        }
        if (operation == kAdd && a == kGlobalPointer && b == kGlobalPointer)
            setting_ = kSet;
        if (b == kGlobalPointer && operation == kLoadAddress)
            loaded_ = {told, loaded_[0]};
        if (a != kGlobalPointer && load)
            write_register(a + bank, H(H(operation, told), deep_[b]), H(H(operation, told), b == kStack || b == kGlobalPointer ? b : 99));
    }
    // The entry of the name that followed a place like this one.
    void expect_name(std::size_t e, const Followers& followers, std::uint64_t place)
    {
        const std::uint32_t name = followers.value(place);
        if (name == 0)
            return;
        if (const auto entry = entries_.find(name); entry != entries_.end())
            model_.expected[e] = {entry->second, 8 + followers.times(place)};
    }

    const AlphaSection* section_ = nullptr;
    std::vector<std::uint32_t> names_;                          // by displacement from the global pointer
    std::unordered_map<std::uint32_t, std::uint32_t> entries_;  // the displacement by name
    std::vector<std::uint32_t> named_;                          // the names the instructions before loaded through the table; 0: none
    Notes hints_, jumps_;                                       // by what the register jumped through holds
    std::array<std::uint32_t, 1024> pair_displacement_{};       // the last displacement by pair of registers
    std::array<std::uint32_t, 2048> last_register_{}, last_register2_{};
    std::array<std::uint32_t, 2> loaded_{}, named_loads_{};     // the entries of the table loaded last: addresses, all
    std::uint64_t code_pointer_ = 0, return_address_ = 0;       // where known, else 0
    std::uint32_t last_call_ = 0, low_half_ = 0, setting_ = kSet, to_start_ = 0;
    std::uint32_t word_ = 0, head_ = 0, plain_ = 0, name_ = 0;
};

}  // namespace instruction_detail
}  // namespace flz::detail
