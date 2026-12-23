// Double-precision numbers computed in whole numbers: sums, products and
// quotients rounded to the nearest number, ties to the even one, as IEEE 754
// asks and processors do. A decoder that must give the very bits a program
// once computed cannot leave that to the machine it runs on, where a compiler
// may join two steps into one.
//
// Zeros, and numbers whose exponent lies where every bit counts, are all that
// is needed here: numbers too large or too small turn to bits only as "none".
#pragma once

#include <algorithm>
#include <bit>
#include <cstdint>
#include <optional>
#include <utility>

namespace flz::detail {

class SoftDouble {
public:
    constexpr SoftDouble() = default;
    // A whole number of up to 53 bits.
    constexpr explicit SoftDouble(std::int64_t v) : SoftDouble(rounded(v < 0, v < 0 ? 0 - static_cast<std::uint64_t>(v) : static_cast<std::uint64_t>(v), 0, false)) {}

    // The number of 64 or 32 bits; none for infinite numbers, for what is no
    // number and for those near 0 that keep fewer bits.
    static constexpr std::optional<SoftDouble> from_bits(std::uint64_t bits, int size)
    {
        const int kept = size == 64 ? 52 : 23, high = size == 64 ? 2047 : 255, middle = size == 64 ? 1023 : 127;
        const std::uint64_t part = bits & ((std::uint64_t{1} << kept) - 1);
        const int exponent = static_cast<int>(bits >> kept) & high;
        SoftDouble r;
        r.minus_ = (bits >> (size - 1) & 1) != 0;
        if (exponent == 0 && part == 0)
            return r;
        if (exponent == 0 || exponent == high)
            return std::nullopt;
        r.m_ = (part | std::uint64_t{1} << kept) << (52 - kept);
        r.e_ = exponent - middle - 52;
        return r;
    }
    // The bits of the nearest number of 64 or 32 bits.
    constexpr std::optional<std::uint64_t> bits(int size) const
    {
        const std::uint64_t sign = std::uint64_t{minus_} << (size - 1);
        if (m_ == 0)
            return sign;
        const int kept = size == 64 ? 52 : 23, high = size == 64 ? 2047 : 255, middle = size == 64 ? 1023 : 127;
        std::uint64_t m = m_;
        int e = e_ + 52 + middle;
        if (size == 32) {
            const std::uint64_t rest = m & 0x1FFFFFFF;
            m >>= 29;
            m += rest > 0x10000000 || (rest == 0x10000000 && (m & 1) != 0);
            if (m >> 24 != 0) {
                m >>= 1;
                ++e;
            }
        }
        if (e <= 0 || e >= high)
            return std::nullopt;
        return sign | static_cast<std::uint64_t>(e) << kept | (m & ((std::uint64_t{1} << kept) - 1));
    }

    constexpr bool zero() const { return m_ == 0; }
    constexpr bool minus() const { return minus_; }
    constexpr SoftDouble operator-() const
    {
        SoftDouble r = *this;
        r.minus_ = !minus_;
        return r;
    }
    constexpr SoftDouble size() const
    {
        SoftDouble r = *this;
        r.minus_ = false;
        return r;
    }
    // This number times 2^by.
    constexpr SoftDouble scaled(int by) const
    {
        SoftDouble r = *this;
        r.e_ += m_ != 0 ? by : 0;
        return r;
    }

    friend constexpr SoftDouble operator+(SoftDouble a, SoftDouble b)
    {
        if (b.m_ == 0)
            return a.m_ == 0 ? SoftDouble() : a;
        if (a.m_ == 0)
            return b;
        if (a.e_ < b.e_ || (a.e_ == b.e_ && a.m_ < b.m_))
            std::swap(a, b);
        // Ten bits more than are kept, and whether any lie below them.
        const int by = a.e_ - b.e_;
        const std::uint64_t x = a.m_ << 10, whole = b.m_ << 10, y = by < 64 ? whole >> by : 0;
        const bool below = by >= 64 || (y << by) != whole;
        if (a.minus_ == b.minus_)
            return rounded(a.minus_, x + y, a.e_ - 10, below);
        return rounded(a.minus_, x - y - (below ? 1 : 0), a.e_ - 10, below);
    }
    friend constexpr SoftDouble operator-(SoftDouble a, SoftDouble b) { return a + -b; }
    friend constexpr SoftDouble operator*(SoftDouble a, SoftDouble b)
    {
        if (a.m_ == 0 || b.m_ == 0)
            return {};
        const std::uint64_t a0 = a.m_ & 0xFFFFFFFF, a1 = a.m_ >> 32, b0 = b.m_ & 0xFFFFFFFF, b1 = b.m_ >> 32;
        const std::uint64_t low = a0 * b0, middle = a1 * b0 + (low >> 32), other = a0 * b1 + (middle & 0xFFFFFFFF);
        const std::uint64_t high = a1 * b1 + (middle >> 32) + (other >> 32), rest = other << 32 | (low & 0xFFFFFFFF);
        // The product has 105 or 106 bits: the highest 62 or so and the others.
        return rounded(a.minus_ != b.minus_, high << 20 | rest >> 44, a.e_ + b.e_ + 44, (rest << 20) != 0);
    }
    // `b` is not 0.
    friend constexpr SoftDouble operator/(SoftDouble a, SoftDouble b)
    {
        if (a.m_ == 0)
            return {};
        // Eleven bits of the quotient at a time: 56 or 55 in all.
        std::uint64_t q = a.m_ / b.m_, rest = a.m_ % b.m_;
        for (int k = 0; k < 5; ++k) {
            q = q << 11 | (rest << 11) / b.m_;
            rest = (rest << 11) % b.m_;
        }
        return rounded(a.minus_ != b.minus_, q, a.e_ - b.e_ - 55, rest != 0);
    }
    // By size, without the sign.
    friend constexpr bool smaller(const SoftDouble& a, const SoftDouble& b)
    {
        if (a.m_ == 0 || b.m_ == 0)
            return a.m_ < b.m_;
        return a.e_ != b.e_ ? a.e_ < b.e_ : a.m_ < b.m_;
    }
    // The nearest whole number, halves away from 0; none above 2^52.
    constexpr std::optional<std::int64_t> nearest() const
    {
        if (e_ >= 0 && m_ != 0)
            return std::nullopt;
        const int by = -e_;
        const std::uint64_t v = m_ == 0 || by > 53 ? 0 : (m_ + (std::uint64_t{1} << (by - 1))) >> by;
        return minus_ ? -static_cast<std::int64_t>(v) : static_cast<std::int64_t>(v);
    }

private:
    // m * 2^e, and with `below` a little more, less than one unit of m.
    static constexpr SoftDouble rounded(bool minus, std::uint64_t m, int e, bool below)
    {
        SoftDouble r;
        if (m == 0)
            return r;
        r.minus_ = minus;
        const int by = static_cast<int>(std::bit_width(m)) - 53;
        if (by <= 0) {
            r.m_ = m << -by;
        } else {
            const std::uint64_t half = std::uint64_t{1} << (by - 1), rest = m & (2 * half - 1);
            r.m_ = m >> by;
            r.m_ += rest > half || (rest == half && (below || (r.m_ & 1) != 0));
        }
        r.e_ = e + by;
        if (r.m_ >> 53 != 0) {
            r.m_ >>= 1;
            ++r.e_;
        }
        return r;
    }

    // m_ * 2^e_, m_ of 53 bits, or 0.
    std::uint64_t m_ = 0;
    int e_ = 0;
    bool minus_ = false;
};

}  // namespace flz::detail
