// What the models that decide bit by bit have in common (word_coding.hpp,
// field_model.hpp and the coders built on it): hashes of contexts, the
// logistic scale that votes are mixed on, slots that learn a probability,
// tables that refine what a mixing says, and the binary arithmetic coder.
// Whole numbers only.
#pragma once

#include <algorithm>
#include <array>
#include <bit>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <new>
#include <span>
#include <vector>

#include "page_memory.hpp"

namespace flz::detail {
namespace word_detail {

constexpr std::uint64_t mix(std::uint64_t x)
{
    x ^= x >> 33;
    x *= 0xff51afd7ed558ccdULL;
    x ^= x >> 33;
    x *= 0xc4ceb9fe1a85ec53ULL;
    x ^= x >> 33;
    return x;
}
constexpr std::uint64_t hash(std::uint64_t a, std::uint64_t b) { return mix(a * 0x9E3779B97F4A7C15ULL + b + 0x632BE59BD9B4E019ULL); }
constexpr std::uint64_t hash(std::uint64_t a, std::uint64_t b, std::uint64_t c) { return hash(hash(a, b), c); }
constexpr std::uint64_t hash(std::uint64_t a, std::uint64_t b, std::uint64_t c, std::uint64_t d) { return hash(hash(a, b, c), d); }
constexpr int width(std::uint32_t x) { return static_cast<int>(std::bit_width(x)); }

// 1 / (1 + e^(-d / 256)) as a 16-bit probability, at index d + 2048, for d
// from -2048 to 2048: e^(-1/256) is multiplied up in 32 fractional bits.
inline constexpr std::array<std::uint16_t, 4097> kSquash16 = [] {
    std::array<std::uint16_t, 4097> t{};
    constexpr std::uint64_t step = 4278222805u;
    std::uint64_t e = std::uint64_t{1} << 32;
    for (std::size_t d = 0; d <= 2047; ++d) {
        const std::uint64_t den = (std::uint64_t{1} << 32) + e;
        const std::uint64_t v = std::min<std::uint64_t>(((std::uint64_t{65536} << 32) + den / 2) / den, 65535);
        t[2048 + d] = static_cast<std::uint16_t>(v);
        t[2048 - d] = static_cast<std::uint16_t>(std::max<std::uint64_t>(1, 65536 - v));
        e = (e * step) >> 32;
    }
    t[0] = t[1];
    t[4096] = t[4095];
    return t;
}();
constexpr int squash16(int d) { return kSquash16[static_cast<std::size_t>(std::clamp(d, -2047, 2047) + 2048)]; }

// The inverse for 12-bit probabilities: the smallest d that reaches p.
inline constexpr std::array<std::int16_t, 4096> kStretch12 = [] {
    std::array<std::int16_t, 4096> s{};
    int next = 0;
    for (int d = -2047; d <= 2047; ++d)
        for (const int p = kSquash16[static_cast<std::size_t>(d + 2048)] >> 4; next <= p; ++next)
            s[static_cast<std::size_t>(next)] = static_cast<std::int16_t>(d);
    for (; next < 4096; ++next)
        s[static_cast<std::size_t>(next)] = 2047;
    return s;
}();

inline constexpr std::uint32_t kCountLimit = 60;  // a slot seen this often adapts no slower

// A slot: the probability of a 1 in the high 16 bits, with its top bit
// flipped, and the number of times the slot was seen in the low 8. A fresh
// slot is zero: one half, never seen. The slot moves towards each bit by
// 1 / (count + 1.5) of the way.
inline constexpr std::array<std::int32_t, 256> kRate = [] {
    std::array<std::int32_t, 256> r{};
    for (std::size_t n = 0; n < r.size(); ++n)
        r[n] = static_cast<std::int32_t>(65536 / (2 * n + 3));
    return r;
}();
inline int slot_vote(std::uint32_t s) { return (s & 255) != 0 ? kStretch12[(s ^ 0x80000000u) >> 20] : 0; }
inline void slot_update(std::uint32_t& s, int bit, std::uint32_t limit = kCountLimit)
{
    const std::uint32_t n = s & 255;
    std::int32_t p = static_cast<std::int32_t>((s >> 16) ^ 0x8000);
    p += (((bit ? 65535 : 0) - p) * kRate[n]) >> 15;
    s = (static_cast<std::uint32_t>(p) ^ 0x8000) << 16 | std::min(n + 1, limit);
}

// 32-bit words that start as zero and cost no memory until they are
// written, the first at a multiple of 64 bytes. Where the system maps memory,
// they come from it and go straight back (page_memory.hpp).
class ZeroedWords {
public:
    ZeroedWords() = default;
    ZeroedWords(const ZeroedWords&) = delete;
    ZeroedWords& operator=(const ZeroedWords&) = delete;
    ~ZeroedWords() { release(); }

    void allocate(std::size_t words)
    {
        release();
#if FLZ_MAPS_MEMORY
        const std::size_t size = std::max<std::size_t>(words * sizeof(std::uint32_t), 1);
        block_ = map_pages(size);
        size_ = size;
        data_ = static_cast<std::uint32_t*>(block_);
#else
        block_ = std::calloc(words * sizeof(std::uint32_t) + 64, 1);
        if (block_ == nullptr)
            throw std::bad_alloc();
        const auto misalignment = reinterpret_cast<std::uintptr_t>(block_) % 64;
        data_ = reinterpret_cast<std::uint32_t*>(static_cast<unsigned char*>(block_) + (64 - misalignment) % 64);
#endif
    }
    std::uint32_t* data() const { return data_; }

private:
    void release()
    {
        if (block_ == nullptr)
            return;
#if FLZ_MAPS_MEMORY
        unmap_pages(block_, size_);
#else
        std::free(block_);
#endif
        block_ = nullptr;
        data_ = nullptr;
    }

    void* block_ = nullptr;
    [[maybe_unused]] std::size_t size_ = 0;  // of a mapped block
    std::uint32_t* data_ = nullptr;
};

// A table that maps what the mixing says, in 33 steps with the values
// between them, to what came true under a context.
class Refiner {
public:
    static constexpr std::uint64_t bytes(std::uint64_t contexts) { return contexts * 33 * sizeof(std::uint16_t); }
    void set_up(std::size_t contexts)
    {
        table_.resize(contexts * 33);
        for (std::size_t i = 0; i < contexts; ++i)
            for (int j = 0; j < 33; ++j)
                table_[i * 33 + static_cast<std::size_t>(j)] = static_cast<std::uint16_t>(std::min(65535, squash16((j - 16) * 128)));
    }
    int refine(int d, std::size_t context)
    {
        const int at = d + 2048;
        weight_ = at & 127;
        index_ = context * 33 + static_cast<std::size_t>(at >> 7);
        return (table_[index_] * (128 - weight_) + table_[index_ + 1] * weight_) >> 7;
    }
    void learn(int bit)
    {
        const int target = bit ? 65535 : 0;
        table_[index_] = static_cast<std::uint16_t>(table_[index_] + ((target - table_[index_]) >> 6));
        table_[index_ + 1] = static_cast<std::uint16_t>(table_[index_ + 1] + ((target - table_[index_ + 1]) >> 6));
    }

private:
    PageVector<std::uint16_t> table_;
    std::size_t index_ = 0;
    int weight_ = 0;
};

// The same scale, finer and wider: 1 / (1 + e^(-d / 256)) as a 22-bit
// probability, at index d + kWidest, for d within +-kWidest.
inline constexpr int kWidest = 3072;
inline constexpr std::array<std::int32_t, 2 * kWidest + 1> kSquash22 = [] {
    std::array<std::int32_t, 2 * kWidest + 1> t{};
    constexpr std::uint64_t step = 4278222805u;
    std::uint64_t e = std::uint64_t{1} << 32;
    for (std::size_t d = 0; d <= kWidest; ++d) {
        const std::uint64_t den = (std::uint64_t{1} << 32) + e;
        const auto v = static_cast<std::int32_t>(((std::uint64_t{1} << 54) + den / 2) / den);
        t[kWidest + d] = std::min(v, (1 << 22) - 1);
        t[kWidest - d] = std::max((1 << 22) - v, 1);
        e = (e * step) >> 32;
    }
    return t;
}();
constexpr int squash22(int d) { return kSquash22[static_cast<std::size_t>(std::clamp(d, -kWidest, kWidest) + kWidest)]; }

// What a mixing says goes up to this in the finer models, short of the ends
// of the scale, and what they pass on is no surer than this, of 65536.
inline constexpr int kFineMost = 2815, kFineLeast = 2;

// A Refiner on that scale, in 49 steps: 22-bit probabilities, each with the
// number of times it was seen, by which it moves less and less. Only the step
// nearest to what the mixing says learns.
class FineRefiner {
public:
    static constexpr std::size_t kSteps = 49;
    static constexpr std::uint64_t bytes(std::uint64_t contexts) { return contexts * kSteps * sizeof(std::uint32_t); }
    void set_up(std::size_t contexts)
    {
        table_.resize(contexts * kSteps);
        for (std::size_t i = 0; i < table_.size(); ++i)
            table_[i] = static_cast<std::uint32_t>(squash22((static_cast<int>(i % kSteps) - 24) * 128)) << 10 | 6;
    }
    int refine(int d, std::size_t context)  // 22 bits
    {
        const int at = d + kWidest;
        weight_ = at & 127;
        index_ = context * kSteps + static_cast<std::size_t>(at >> 7);
        return static_cast<int>((std::int64_t{table_[index_] >> 10} * (128 - weight_) + std::int64_t{table_[index_ + 1] >> 10} * weight_) >> 7);
    }
    void learn(int bit)
    {
        std::uint32_t& t = table_[index_ + (weight_ > 63 ? 1 : 0)];
        const std::uint32_t n = t & 1023;
        std::int64_t p = t >> 10;
        p += (((bit != 0 ? (1 << 22) - 1 : 0) - p) * kPace[n]) >> 16;
        t = static_cast<std::uint32_t>(p) << 10 | std::min(n + 1, kMostSeen);
    }

private:
    static constexpr std::uint32_t kMostSeen = 255;
    static constexpr std::array<std::int64_t, kMostSeen + 1> kPace = [] {  // 1 / (n + 1.6)
        std::array<std::int64_t, kMostSeen + 1> a{};
        for (std::size_t n = 0; n < a.size(); ++n)
            a[n] = static_cast<std::int64_t>(327680 / (5 * n + 8));
        return a;
    }();
    PageVector<std::uint32_t> table_;
    std::size_t index_ = 0;
    int weight_ = 0;
};

// Binary arithmetic coder: the interval between two 32-bit numbers is cut at
// the 16-bit probability of a 1; bytes the two ends share are written out.
class BitEncoder {
public:
    explicit BitEncoder(std::vector<std::uint8_t>& out) : out_(out) {}
    void encode(int bit, int p)
    {
        const std::uint32_t middle = low_ + static_cast<std::uint32_t>((std::uint64_t{high_ - low_} * static_cast<std::uint32_t>(p)) >> 16);
        if (bit)
            high_ = middle;
        else
            low_ = middle + 1;
        while (((low_ ^ high_) & 0xff000000u) == 0) {
            out_.push_back(static_cast<std::uint8_t>(high_ >> 24));
            low_ <<= 8;
            high_ = high_ << 8 | 255;
        }
    }
    void finish()
    {
        for (int i = 0; i < 4; ++i) {
            out_.push_back(static_cast<std::uint8_t>(low_ >> 24));
            low_ <<= 8;
        }
    }

private:
    std::vector<std::uint8_t>& out_;
    std::uint32_t low_ = 0, high_ = 0xffffffffu;
};

// Reads zeros past the end of its input: the decoder notices a code that is
// cut short when the text it makes does not fit.
class BitDecoder {
public:
    explicit BitDecoder(std::span<const std::uint8_t> in) : in_(in)
    {
        for (int i = 0; i < 4; ++i)
            value_ = value_ << 8 | next();
    }
    int decode(int p)
    {
        const std::uint32_t middle = low_ + static_cast<std::uint32_t>((std::uint64_t{high_ - low_} * static_cast<std::uint32_t>(p)) >> 16);
        const int bit = value_ <= middle;
        if (bit)
            high_ = middle;
        else
            low_ = middle + 1;
        while (((low_ ^ high_) & 0xff000000u) == 0) {
            low_ <<= 8;
            high_ = high_ << 8 | 255;
            value_ = value_ << 8 | next();
        }
        return bit;
    }
    // Whether it asked for more than there was; it never does for a whole code of BitEncoder.
    bool past_end() const { return past_end_; }

private:
    bool past_end_ = false;
    std::uint32_t next()
    {
        if (at_ < in_.size())
            return in_[at_++];
        past_end_ = true;
        return 0;
    }

    std::span<const std::uint8_t> in_;
    std::size_t at_ = 0;
    std::uint32_t low_ = 0, high_ = 0xffffffffu, value_ = 0;
};

}  // namespace word_detail
}  // namespace flz::detail
