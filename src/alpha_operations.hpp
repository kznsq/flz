// What an instruction of Alpha's code does: rankings of all 64 operations
// (OperationRanking), and of the values that a field of 8 bits had before
// (ByteRanking), which is the function of an operation on integers or the
// number that it counts with.
//
// A FieldModel learns the bits of such a field after what came before; a
// ranking learns the same of the values as wholes, which is another opinion.
// Beside that the ranking of operations knows of each whether it is what the
// values that wait in registers are for: what read a value that was made in
// the same way the last time. That of bytes knows after which contexts each
// value was one of the last ones.
#pragma once

#include <algorithm>
#include <array>
#include <bit>
#include <cstddef>
#include <cstdint>
#include <span>

#include "candidate_ranking.hpp"
#include "memory_ranking.hpp"
#include "page_memory.hpp"
#include "word_coding.hpp"

namespace flz::detail {
namespace instruction_detail {

class OperationRanking final : public field_detail::Voters {
public:
    static constexpr std::size_t kOperations = 64, kContexts = 15;
    using Operations = field_detail::Ranking<kContexts + 1, kOperations>;
    // `halvings`: how often the usual size of the table of its ranking is halved.
    static constexpr std::uint64_t bytes(int halvings) { return Operations::bytes(Operations::halved(halvings)) + (std::uint64_t{1} << kReaderBits) * sizeof(std::uint8_t); }
    explicit OperationRanking(int halvings) : operations_(Operations::halved(halvings)) {}

    // Before the bits of an operation are coded: `set` chooses the weights,
    // `contexts` are what is known. The values that wait follow with waits(),
    // the one written last first.
    void ask(std::size_t set, const std::array<std::uint64_t, kContexts>& contexts)
    {
        set_ = set;
        asked_ = contexts;
        wanted_ = wanted_twice_ = 0;
        newest_ = oldest_ = kNone;
    }
    void waits(std::uint64_t value)
    {
        const std::uint8_t reader = readers_[slot_of(value)];
        oldest_ = reader;
        if (newest_ == kNone)
            newest_ = reader;
        if (reader == 0)
            return;
        const std::uint64_t bit = std::uint64_t{1} << (reader - 1);
        wanted_twice_ |= wanted_ & bit;
        wanted_ |= bit;
    }
    // An instruction with this operation reads `value`.
    void read(std::uint64_t value, std::uint32_t operation) { readers_[slot_of(value)] = static_cast<std::uint8_t>(operation % kOperations + 1); }

    // Without a prefetch: a thousand slots are read, and to ask for each of them ahead takes longer than waiting does.
    void prepare() override
    {
        operations_.start_all(set_, 6);
        for (std::size_t j = 0; j < kContexts; ++j)
            operations_.add_all(j, static_cast<std::uint32_t>(word_detail::hash(asked_[j], j) >> 32), [](std::size_t k) { return static_cast<std::uint32_t>(k + 1) * kSpread; });
        operations_.add_all(kContexts, 0, [&](std::size_t k) {
            const std::uint32_t wanted = static_cast<std::uint32_t>(wanted_ >> k & 1) + static_cast<std::uint32_t>(wanted_twice_ >> k & 1);
            return static_cast<std::uint32_t>((k * 4 + wanted) * 4 + (newest_ == k + 1 ? 1 : 0) + (oldest_ == k + 1 ? 2 : 0) + 1) * kSpread;
        });
    }
    field_detail::Votes vote(std::uint32_t refused) override { return operations_.vote(refused); }
    std::array<field_detail::Expected, 2> best_two() const override { return operations_.best_two(); }
    void learn(std::uint32_t operation) override { operations_.learn(operation); }

private:
    static constexpr std::uint32_t kSpread = 0x9E3779B1u, kNone = 255;
    static constexpr int kReaderBits = 16;
    static std::size_t slot_of(std::uint64_t value) { return static_cast<std::size_t>(value * 0x9E3779B97F4A7C15ULL >> (64 - kReaderBits)); }

    Operations operations_;
    PageVector<std::uint8_t> readers_ = PageVector<std::uint8_t>(std::size_t{1} << kReaderBits);  // by how a value was made: one more than the operation that read such a one last; 0: none
    std::size_t set_ = 0;
    std::array<std::uint64_t, kContexts> asked_{};
    std::uint64_t wanted_ = 0, wanted_twice_ = 0;      // a bit for each operation that reads one, or more, of the values that wait
    std::uint32_t newest_ = kNone, oldest_ = kNone;  // the readers of the first and the last of them, as in readers_
};

class ByteRanking final : public field_detail::Voters {
public:
    // The candidates are the last values that came after each of the first kNoted contexts.
    static constexpr std::size_t kContexts = 13, kNoted = 8, kWays = 8, kMost = kNoted * kWays;
    using Contexts = std::array<std::uint64_t, kContexts>;
    static constexpr std::uint64_t bytes(std::uint64_t instructions, int halvings) { return Bytes::bytes(Bytes::halved(halvings)) + After::bytes(table_bits(instructions)); }
    ByteRanking(std::size_t instructions, int halvings) : bytes_(Bytes::halved(halvings)), after_(table_bits(instructions)) {}

    // Before a field is coded: `contexts` are what is known, each with
    // `what` the field is of. `set` chooses the weights.
    void ask(std::size_t set, std::uint64_t what, const Contexts& contexts)
    {
        set_ = set;
        what_ = what;
        for (std::size_t j = 0; j < kContexts; ++j)
            asked_[j] = word_detail::hash(word_detail::hash(contexts[j], what), j);
    }
    // After it, whether or not its bits were coded: it had the value `v`.
    void note(std::uint32_t v)
    {
        for (std::size_t c = 0; c < kNoted; ++c)
            after_.learn(asked_[c], static_cast<std::uint8_t>(v));
    }

    void prepare() override
    {
        std::array<std::uint8_t, 256> place{};  // of each value among the candidates, from 1 on; 0: it is none
        std::array<std::uint8_t, kMost> list;
        std::array<std::uint32_t, kMost> met;
        std::size_t n = 0;
        for (std::size_t c = 0; c < kNoted; ++c) {
            const std::span<const std::uint8_t> came = after_.find(asked_[c]);
            for (std::size_t k = 0; k < came.size(); ++k) {
                std::uint8_t& at = place[came[k]];
                if (at == 0) {
                    list[n] = came[k];
                    met[n] = 0;
                    at = static_cast<std::uint8_t>(++n);
                }
                met[at - 1u] |= field_detail::met_at(c, k);
            }
        }
        typename Bytes::Facts facts;
        for (std::size_t j = 0; j < kContexts; ++j)
            facts[j] = static_cast<std::uint32_t>(asked_[j] >> 32);
        for (std::size_t j = kContexts; j < facts.size(); ++j)
            facts[j] = field_detail::short_hash(what_, j);
        bytes_.start(set_, facts, 8);
        for (std::size_t i = 0; i < n; ++i) {
            facts.fill((list[i] + 1u) * kSpread);
            facts[kContexts] = ((met[i] & 0xff) + 1) * kSpread;
            facts[kContexts + 1] = ((met[i] >> 8) + 1) * kSpread;
            facts[kContexts + 2] = ((met[i] & 0x0f0f) + 1) * kSpread;
            bytes_.add(list[i], facts);
        }
        bytes_.prepare();
    }
    field_detail::Votes vote(std::uint32_t refused) override { return bytes_.vote(refused); }
    std::array<field_detail::Expected, 2> best_two() const override { return bytes_.best_two(); }
    void learn(std::uint32_t v) override { bytes_.learn(v); }

private:
    static constexpr std::uint32_t kSpread = 0x9E3779B1u;
    using Bytes = field_detail::Ranking<kContexts + 3, kMost, 16>;
    using After = field_detail::LastValues<std::uint8_t, kWays>;
    static constexpr int table_bits(std::uint64_t instructions) { return std::clamp(static_cast<int>(std::bit_width(instructions)) - 1, 10, 20); }

    Bytes bytes_;
    After after_;
    std::size_t set_ = 0;
    std::uint64_t what_ = 0;
    Contexts asked_{};
};

}  // namespace instruction_detail
}  // namespace flz::detail
