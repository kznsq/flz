// Codes decisions one by one into a stream, each foreseen by contexts that
// the caller names: the engine of alpha_words.hpp and alpha_relocations.hpp,
// for tables where few, very different decisions say all. It is lighter than
// the model of field_model.hpp: a slot for each context, and two mixings.
// Whole numbers only.
#pragma once

#include <algorithm>
#include <array>
#include <bit>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <utility>
#include <vector>

#include "decision_coding.hpp"
#include "page_memory.hpp"

namespace flz::detail {
namespace decision_detail {

// A hash of any number of values, for contexts.
template <class... T> std::uint64_t key(T... v)
{
    std::uint64_t r = 0;
    ((r = word_detail::hash(r, static_cast<std::uint64_t>(v))), ...);
    return r;
}

// Decisions of up to `kSets` kinds, each with up to `kMost` contexts. Written
// when made with a vector, read when made with a span.
template <std::size_t kMost, std::size_t kSets> class DecisionStream {
public:
    explicit DecisionStream(std::vector<std::uint8_t>& out) : encoder_(std::in_place, out) { set_up(); }
    explicit DecisionStream(std::span<const std::uint8_t> in) : decoder_(std::in_place, in) { set_up(); }
    bool reads() const { return decoder_.has_value(); }
    void finish()
    {
        if (encoder_)
            encoder_->finish();
    }

    // The bytes that it takes.
    static constexpr std::uint64_t memory()
    {
        return (std::uint64_t{sizeof(std::uint32_t)} << kSlotBits) + ((kSets * kMost * sizeof(std::uint32_t)) << 7) + kSets * (kMost + 2) * kVotes * sizeof(std::int32_t);
    }

    // The bit, given (writing) or read; `set` is the kind of decision.
    int code(int bit, std::size_t set, std::span<const std::uint64_t> contexts)
    {
        const std::size_t n = std::min(contexts.size(), kMost);
        std::array<std::int32_t, kVotes> vote;
        std::array<std::uint32_t*, kMost> slot, past;
        std::size_t known = 0;
        for (std::size_t i = 0; i < n; ++i) {
            slot[i] = &slots_[static_cast<std::size_t>(word_detail::hash(contexts[i], set * kMost + i) >> (64 - kSlotBits))];
            past[i] = &pasts_[(set * kMost + i) << 7 | (*slot[i] >> 8 & 127)];
            const bool seen = (*slot[i] & 255) != 0;
            known += seen ? 1 : 0;
            vote[2 * i] = word_detail::slot_vote(*slot[i]);
            vote[2 * i + 1] = seen ? word_detail::slot_vote(*past[i]) : 0;
        }
        vote[2 * n] = 256;
        // Two mixings: with weights by the kind of decision, and by how many of
        // its contexts were seen before, too.
        std::int32_t* const first = &weights_[set * (kMost + 2) * kVotes];
        const std::array<std::int32_t*, 2> weights{first, first + (1 + known) * kVotes};
        std::array<int, 2> says;
        for (std::size_t k = 0; k < 2; ++k) {
            std::int64_t sum = 0;
            for (std::size_t i = 0; i <= 2 * n; ++i)
                sum += std::int64_t{vote[i]} * weights[k][i];
            says[k] = static_cast<int>(std::clamp<std::int64_t>(sum >> 16, -2047, 2047));
        }
        const int p = word_detail::squash16((says[0] + says[1]) / 2);
        if (encoder_)
            encoder_->encode(bit, p);
        else
            bit = decoder_->decode(p);
        for (std::size_t k = 0; k < 2; ++k) {
            const std::int64_t miss = (bit ? 65535 : 0) - word_detail::squash16(says[k]);
            for (std::size_t i = 0; i <= 2 * n; ++i)
                weights[k][i] = static_cast<std::int32_t>(std::clamp<std::int64_t>(weights[k][i] + ((vote[i] * miss) >> 16), -kMostWeight, kMostWeight));
        }
        for (std::size_t i = 0; i < n; ++i)
            learn(*slot[i], *past[i], bit);
        return bit;
    }
    template <std::size_t N> int code(int bit, std::size_t set, const std::uint64_t (&contexts)[N])
    {
        static_assert(N <= kMost);
        return code(bit, set, std::span<const std::uint64_t>(contexts));
    }

    // A number of `bits` bits, the highest first, each under the contexts and
    // the higher ones.
    template <std::size_t N> std::uint32_t code_number(std::uint32_t x, int bits, std::size_t set, const std::uint64_t (&contexts)[N])
    {
        static_assert(N <= kMost);
        std::array<std::uint64_t, N> c{};
        std::uint32_t so_far = 1;
        for (int i = bits - 1; i >= 0; --i) {
            for (std::size_t k = 0; k < N; ++k)
                c[k] = word_detail::hash(contexts[k], so_far);
            so_far = so_far << 1 | static_cast<std::uint32_t>(code(static_cast<int>(x >> i & 1), set, std::span<const std::uint64_t>(c)));
        }
        return so_far - (1u << bits);
    }

private:
    static constexpr int kSlotBits = 22;
    static constexpr std::size_t kVotes = 2 * kMost + 1;
    static constexpr std::uint32_t kSlotLimit = 30, kPastLimit = 250;
    static constexpr std::int64_t kMostWeight = std::int64_t{1} << 24;

    // Beside its probability a slot holds, in bits 8 to 14, how often it lately
    // saw a 0 (3 bits) and a 1 (3 bits) and which came last; `past` learns what
    // comes after such a past.
    static void learn(std::uint32_t& slot, std::uint32_t& past, int bit)
    {
        const int same_at = bit ? 3 : 0, other_at = 3 - same_at;
        const std::uint32_t was = slot >> 8 & 127, same = was >> same_at & 7, other = was >> other_at & 7;
        word_detail::slot_update(slot, bit, kSlotLimit);
        slot |= (static_cast<std::uint32_t>(bit) << 6 | std::min(same + 1, 7u) << same_at | (other > 2 ? other / 2 + 1 : other) << other_at) << 8;
        word_detail::slot_update(past, bit, kPastLimit);
    }
    void set_up()
    {
        slots_.assign(std::size_t{1} << kSlotBits, 0);
        pasts_.assign((kSets * kMost) << 7, 0);
        weights_.assign(kSets * (kMost + 2) * kVotes, 65536 / 8);
    }

    std::optional<word_detail::BitEncoder> encoder_;
    std::optional<word_detail::BitDecoder> decoder_;
    PageVector<std::uint32_t> slots_;
    std::vector<std::uint32_t> pasts_;
    std::vector<std::int32_t> weights_;
};

}  // namespace decision_detail
}  // namespace flz::detail
