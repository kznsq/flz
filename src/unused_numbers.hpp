// Columns of hexadecimal numbers in which each value stands once, as in
// tables of characters: what comes is likely the next value that has not come
// yet, and once digits differ from it, the first such value that starts with
// the digits as they are.
#pragma once

#include <algorithm>
#include <array>
#include <bit>
#include <cstddef>
#include <cstdint>

namespace flz::detail {
namespace mixing_detail {

class UnusedNumbers {
public:
    struct Says {
        int byte = -1, trust = -1;  // a digit, with a class of trust below 32
    };
    Says says() const { return says_; }
    // Of the number that is being written: which digit, how near the value before is, and the digits that both would have.
    std::uint64_t context() const { return context_; }

    void follow(std::uint8_t c)
    {
        says_ = {};
        context_ = 0;
        const int d = digit(c);
        if (c == '\n') {
            end_number();
            at_ = 0;
            return;
        }
        if (inside_ && d >= 0 && digits_ < 4) {
            if (d >= 10)
                capitals_ = c < 'a';
            value_ = value_ * 16 + static_cast<std::uint32_t>(d);
            ++digits_;
            foretell();
        } else if ((c == 'x' || c == 'X') && last_ == '0' && at_ < columns_.size()) {
            inside_ = true;
            value_ = 0;
            digits_ = 0;
            foretell();
        } else {
            end_number();
        }
        last_ = c;
    }

private:
    static constexpr std::uint32_t kValues = 65536;
    struct Column {
        std::array<std::uint64_t, kValues / 64> used{};
        std::uint32_t before = 0, digits = 0, numbers = 0, again = 0, right = 0;
    };
    static int digit(std::uint8_t c) { return c >= '0' && c <= '9' ? c - '0' : c >= 'a' && c <= 'f' ? c - 'a' + 10 : c >= 'A' && c <= 'F' ? c - 'A' + 10 : -1; }

    // The first value from `least` to below `end` that did not come; `end` where all did.
    static std::uint32_t first_unused(const Column& k, std::uint32_t least, std::uint32_t end)
    {
        while (least < end) {
            const std::uint64_t free = ~k.used[least / 64] >> (least % 64);
            if (free != 0)
                return std::min(end, least + static_cast<std::uint32_t>(std::countr_zero(free)));
            least = (least / 64 + 1) * 64;
        }
        return end;
    }
    void end_number()
    {
        if (!inside_)
            return;
        inside_ = false;
        Column& k = columns_[at_++];
        if (digits_ == 0)
            return;
        std::uint64_t& word = k.used[value_ / 64];
        const std::uint64_t mine = std::uint64_t{1} << (value_ % 64);
        k.again = (word & mine) != 0 ? k.again + 16 : k.again - std::min(k.again, 1u);
        if (k.again > 128 || (k.digits != digits_ && k.numbers > 0 && digits_ < k.digits)) {  // another table starts
            k = Column{};
        }
        k.used[value_ / 64] |= mine;
        k.right = ((k.right << 1) | (value_ == expected_ ? 1u : 0u)) & 0xff;
        k.before = value_;
        k.digits = digits_;
        ++k.numbers;
    }
    void foretell()
    {
        const Column& k = columns_[at_];
        if (k.numbers == 0 || digits_ >= k.digits)
            return;
        const std::uint32_t left = 4 * (k.digits - digits_), from = value_ << left, end = from + (std::uint32_t{1} << left);
        if (end > kValues)
            return;
        const bool same_start = k.before >= from && k.before < end;
        std::uint32_t v = first_unused(k, same_start ? k.before + 1 : from, end);
        if (v == end && same_start && digits_ == 0)
            v = first_unused(k, 0, end);
        if (digits_ == 0)
            expected_ = v;
        if (v == end)
            return;
        const std::uint32_t d = v >> (left - 4) & 15;
        const bool on_track = v == expected_;
        says_ = {d < 10 ? static_cast<int>('0' + d) : static_cast<int>((capitals_ ? 'A' : 'a') + d - 10),
                 static_cast<int>(std::min(digits_, 3u) * 8 + (on_track ? 4u : 0u) + std::min(3u, static_cast<unsigned>(std::popcount(k.right & 15))))};
        const std::uint32_t was = k.before >> (left - 4) & 15;
        context_ = (std::uint64_t{1} << 40) | std::uint64_t{digits_} << 32 | (on_track ? 1u : 0u) << 20 | (same_start ? 1u : 0u) << 21 | std::uint64_t{d} << 8 | was << 12 | std::uint64_t{static_cast<unsigned>(std::popcount(k.right))};
    }

    std::array<Column, 3> columns_{};
    std::size_t at_ = 0;
    std::uint8_t last_ = 0;
    bool inside_ = false, capitals_ = true;
    std::uint32_t value_ = 0, digits_ = 0, expected_ = 0;
    std::uint64_t context_ = 0;
    Says says_;
};

}  // namespace mixing_detail
}  // namespace flz::detail
