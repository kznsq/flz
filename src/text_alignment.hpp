// The same text under other markup: a manual as SGML, HTML and troff, a
// question as a web page and as plain text. A repeat of bytes or of tokens
// ends at every tag; here the letters and digits outside markup are a text
// of their own, in which the later copy follows the earlier one, and what
// stands between two letters is foretold by how the same markup of the
// earlier copy was written the last time.
//
// Markup is told by its syntax alone: <tags>, &entities;, the escapes of a
// backslash and the requests at the start of a line that troff has. What is
// taken for markup by mistake is only left out of the letters.
#pragma once

#include <algorithm>
#include <array>
#include <bit>
#include <cstddef>
#include <cstdint>
#include <span>
#include <string>
#include <vector>

#include "model.hpp"

namespace flz::detail {
namespace mixing_detail {

class AlignedText {
public:
    explicit AlignedText(std::size_t size) : bits_(std::clamp(static_cast<int>(std::bit_width(size)) - 2, 10, 21)), far_(std::size_t{1} << bits_), near_(std::size_t{1} << bits_), gaps_(std::size_t{1} << 16)
    {
        text_.reserve(size);
        letters_.reserve(size + 1);
        upto_.reserve(size + 1);
        letters_.push_back(0);
        upto_.push_back(0);
    }

    // Of memory, for a text of `size` bytes.
    static std::uint64_t bytes(std::size_t size)
    {
        return std::uint64_t{6} * size + (std::uint64_t{8} << std::clamp(static_cast<int>(std::bit_width(size)) - 2, 10, 21)) + (std::uint64_t{sizeof(Written)} << 16);
    }

    // What comes next: a byte, with a class of trust below 32; none below 0.
    struct Says {
        int byte = -1, trust = -1;
    };
    Says says() const { return says_; }
    // The gap of the earlier copy, hashed, 0 without one; and the own one so far.
    std::uint64_t gap() const { return place_ != 0 ? gap_ : 0; }
    std::uint64_t own_gap() const { return own_; }
    bool found() const { return place_ != 0; }
    bool sure() const { return place_ != 0 && on_track_; }  // where a token can be foreseen
    std::size_t trust_band() const { return says_.trust < 0 ? 0 : static_cast<std::size_t>(says_.trust) + 1; }

    void follow(std::uint8_t c)
    {
        text_.push_back(c);
        const std::size_t i = text_.size() - 1;
        const bool letter = is_letter(c);
        if (!letter) {
            own_ = (own_ + c + 1) * 0x9E3779B97F4A7C15ULL;
            own_ ^= own_ >> 29;
            if (on_track_ && then_ < then_end_ && text_[then_] == c)
                ++then_;
            else
                on_track_ = false;
        } else {
            took_letter(c, i);
        }
        foretell();
    }

    // The bytes that are likely to come, for one token: of a word if `word`,
    // else of a separator; empty where the other kind is expected.
    // `goes_on(c, before)`: whether `c` belongs to it.
    template <class GoesOn> void foresee(std::string& token, std::size_t most, const GoesOn& goes_on) const
    {
        token.clear();
        if (place_ == 0 || !on_track_)
            return;
        std::size_t place = place_, then = then_, then_end = then_end_;
        std::uint8_t before = text_.empty() ? std::uint8_t{0} : text_.back();
        while (token.size() < most) {
            std::uint8_t c = 0;
            bool letter = false;
            if (then < then_end) {
                c = text_[then];
            } else {
                if (place >= letters_.size())
                    return;
                c = as_written(place);
                letter = true;
            }
            if (!goes_on(c, before))
                return;
            token.push_back(static_cast<char>(c));
            before = c;
            if (letter) {
                ++place;
                const Written w = written_for(place);
                then = w.from;
                then_end = w.to;
            } else {
                ++then;
            }
        }
    }

private:
    static constexpr std::size_t kFar = 20, kNear = 6, kAround = 400;
    struct Written {
        std::uint32_t from = 0, to = 0, times = 0;
        std::uint32_t check = 0;
    };

    // A letter as it is compared: small, and the letters of Latin 1 without their accents, as some markup writes these apart.
    static std::uint8_t small(std::uint8_t c)
    {
        constexpr char kPlain[65] = "aaaaaaaceeeeiiiidnooooo*ouuuuytsaaaaaaaceeeeiiiidnooooo*ouuuuyty";
        if (c >= 0xC0)
            return static_cast<std::uint8_t>(kPlain[c - 0xC0]);
        return c >= 'A' && c <= 'Z' ? static_cast<std::uint8_t>(c + 32) : c;
    }
    static bool alphanumeric(std::uint8_t c) { return (c >= '0' && c <= '9') || (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || c >= 0x80; }
    std::uint8_t as_written(std::size_t place) const
    {
        const std::uint8_t c = text_[upto_[place] - 1];
        return capitals_ && c >= 'a' && c <= 'z' ? static_cast<std::uint8_t>(c - 32) : c;
    }
    // What stood between the letters before and at `place`, hashed.
    std::uint64_t gap_before(std::size_t place) const
    {
        if (place >= letters_.size())
            return 0;
        std::uint64_t h = 0;
        for (std::size_t k = upto_[place - 1]; k + 1 < upto_[place]; ++k) {
            h = (h + text_[k] + 1) * 0x9E3779B97F4A7C15ULL;
            h ^= h >> 29;
        }
        return h;
    }
    Written written_for(std::size_t place) const
    {
        const std::uint64_t h = gap_before(place);
        Written w;
        if (h != 0) {
            w = gaps_[static_cast<std::size_t>(h >> 48)];
            if (w.times == 0 || w.check != static_cast<std::uint32_t>(h))
                w = {upto_[place - 1], upto_[place] - 1, 0, 0};
        }
        return w;
    }

    // Whether `c` is a letter or digit of the text; keeps track of the markup.
    bool is_letter(std::uint8_t c)
    {
        const bool starts_line = line_start_;
        line_start_ = c == '\n';
        for (;;) {
            switch (mode_) {
            case Mode::kText:
                break;
            case Mode::kAngle:
                if (alphanumeric(c) || c == '/' || c == '!' || c == '?') {
                    mode_ = Mode::kTag;
                    long_ = 0;
                    return false;
                }
                mode_ = Mode::kText;
                break;
            case Mode::kTag:
                if (c == '>' || c == '{' || c == '}' || ++long_ > 400)
                    mode_ = Mode::kText;
                return false;
            case Mode::kEntity:
                if (alphanumeric(c) && ++long_ <= 8)
                    return false;
                if (c == '#' && long_ == 0)
                    return false;
                mode_ = Mode::kText;
                if (c == ';')
                    return false;
                break;
            case Mode::kEscape:
                mode_ = c == 'f' || c == '*' ? Mode::kFont : c == '(' ? Mode::kTwo : Mode::kText;
                return false;
            case Mode::kFont:
                mode_ = c == '(' ? Mode::kTwo : Mode::kText;
                return false;
            case Mode::kTwo:
                mode_ = Mode::kOne;
                return false;
            case Mode::kOne:
                mode_ = Mode::kText;
                return false;
            case Mode::kRequest:
                if (alphanumeric(c))
                    return false;
                mode_ = Mode::kText;
                break;
            }
            break;
        }
        if (c == '<')
            mode_ = Mode::kAngle;
        else if (c == '&') {
            mode_ = Mode::kEntity;
            long_ = 0;
        } else if (c == '\\')
            mode_ = Mode::kEscape;
        else if (starts_line && (c == '.' || c == '\''))
            mode_ = Mode::kRequest;
        return alphanumeric(c);
    }

    void took_letter(std::uint8_t c, std::size_t i)
    {
        const std::uint8_t s = small(c);
        if (place_ != 0 && letters_[place_] == s) {
            if (gap_ != 0 && gap_ != kInWord) {
                Written& w = gaps_[static_cast<std::size_t>(gap_ >> 48)];
                const auto check = static_cast<std::uint32_t>(gap_);
                const bool same = w.check == check && on_track_ && then_ == then_end_;
                w = {static_cast<std::uint32_t>(own_from_), static_cast<std::uint32_t>(i), same ? std::min(w.times + 1, 9u) : 1u, check};
            }
            const std::uint8_t was = text_[upto_[place_] - 1];
            if (was >= 'a' && was <= 'z')
                capitals_ = c != was;
            ++place_;
            held_ = std::min(held_ + 1, 100000u);
        } else if (place_ != 0) {
            lost_at_ = place_;
            place_ = 0;
            held_ = 0;
            since_ = 0;
            capitals_ = false;
        }
        letters_.push_back(s);
        upto_.push_back(static_cast<std::uint32_t>(i + 1));
        ++since_;
        look();
        own_ = 0;
        own_from_ = i + 1;
        if (place_ != 0 && place_ >= letters_.size())
            place_ = 0;
        if (place_ != 0) {
            gap_ = gap_before(place_);
            const Written w = written_for(place_);
            then_ = w.from;
            then_end_ = w.to;
            times_ = w.times;
            on_track_ = true;
        }
    }
    // Remembers where the last letters stood, and without a place in an earlier copy looks for one.
    void look()
    {
        const std::size_t n = letters_.size();
        if (n <= kFar)
            return;
        const auto hashed = [&](std::size_t count) {
            std::uint64_t h = 0;
            for (std::size_t k = 1; k <= count; ++k)
                h = (h + letters_[n - k] + 1) * 0x9E3779B97F4A7C15ULL;
            return static_cast<std::size_t>(((h ^ h >> 29) * 0xD6E8FEB86659FD93ULL) >> (64 - bits_));
        };
        const auto same = [&](std::size_t place, std::size_t count) {
            for (std::size_t k = 1; k <= count; ++k)
                if (place < k || letters_[place - k] != letters_[n - k])
                    return false;
            return true;
        };
        std::uint32_t& far = far_[hashed(kFar)];
        std::uint32_t& near = near_[hashed(12)];
        if (place_ == 0) {
            if (far != 0 && same(far, kFar)) {
                place_ = far;
            } else if (lost_at_ != 0 && since_ >= kNear && since_ < 300) {
                const std::size_t least = lost_at_ > kAround / 4 ? lost_at_ - kAround / 4 : 1;
                for (std::size_t q = lost_at_; place_ == 0 && q < std::min(lost_at_ + kAround, n); ++q)
                    if (same(q, kNear))
                        place_ = q;
                for (std::size_t q = lost_at_; place_ == 0 && q > least; --q)
                    if (same(q, kNear))
                        place_ = q;
            }
            if (place_ == 0 && since_ >= 12 && near != 0 && same(near, 12))
                place_ = near;
            if (place_ != 0) {
                lost_at_ = 0;
                held_ = 0;
            }
        }
        far = near = static_cast<std::uint32_t>(n);
    }
    void foretell()
    {
        says_ = {};
        if (place_ == 0)
            return;
        const int band = held_ < 8 ? 0 : held_ < 32 ? 1 : held_ < 200 ? 2 : 3;
        const bool in_gap = gap_ != 0;
        if (!on_track_)
            says_ = {as_written(place_), band * 8 + 4};
        else if (then_ < then_end_)
            says_ = {text_[then_], band * 8 + (times_ == 0 ? 3 : times_ == 1 ? 1 : 2)};
        else
            says_ = {as_written(place_), band * 8 + (!in_gap ? 0 : times_ == 0 ? 3 : times_ == 1 ? 6 : 7)};
    }

    static constexpr std::uint64_t kInWord = 0;
    enum class Mode : std::uint8_t { kText, kAngle, kTag, kEntity, kEscape, kFont, kTwo, kOne, kRequest };
    Mode mode_ = Mode::kText;
    int long_ = 0;
    bool line_start_ = true, on_track_ = false, capitals_ = false;
    int bits_;
    std::vector<std::uint8_t> text_, letters_;  // all bytes; the letters of the text, small
    std::vector<std::uint32_t> upto_;           // where each letter ends in all bytes
    PageVector<std::uint32_t> far_, near_;
    PageVector<Written> gaps_;  // by the gap of the earlier copy: where it was last written, and as what
    std::size_t place_ = 0, lost_at_ = 0, since_ = 0, then_ = 0, then_end_ = 0, own_from_ = 0;
    std::uint32_t held_ = 0, times_ = 0;
    std::uint64_t gap_ = 0, own_ = 0;
    Says says_;
};

}  // namespace mixing_detail

// Whether much of what `text` says stands in `other` as well, whatever is
// between the letters of either: of the strings of 14 letters and digits that
// start every eighth of them in `text`, a tenth or more.
inline bool shares_letters(std::span<const std::uint8_t> text, std::span<const std::uint8_t> other)
{
    constexpr std::size_t kLength = 14, kBits = 24;
    constexpr std::uint64_t kFactor = 0x9E3779B97F4A7C15ULL;
    std::uint64_t last = 1;  // what the letter that leaves the string is multiplied by
    for (std::size_t k = 0; k < kLength; ++k)
        last *= kFactor;
    const auto strings = [&](std::span<const std::uint8_t> data, const auto& each) {
        std::array<std::uint8_t, kLength> ring{};
        std::uint64_t h = 0;
        std::size_t n = 0;
        for (std::uint8_t c : data) {
            c = c >= 'A' && c <= 'Z' ? static_cast<std::uint8_t>(c + 32) : c;
            if (!((c >= 'a' && c <= 'z') || (c >= '0' && c <= '9')))
                continue;
            h = (h + c - ring[n % kLength] * last) * kFactor;
            ring[n % kLength] = c;
            if (++n >= kLength)
                each((h ^ h >> 31) * kFactor, n);
        }
    };
    std::vector<std::uint64_t> wanted;
    strings(text, [&](std::uint64_t h, std::size_t n) {
        if (n % 8 == 0)
            wanted.push_back(h);
    });
    std::sort(wanted.begin(), wanted.end());
    wanted.erase(std::unique(wanted.begin(), wanted.end()), wanted.end());
    std::vector<bool> may(std::size_t{1} << kBits), found(wanted.size());
    for (const std::uint64_t h : wanted)
        may[static_cast<std::size_t>(h >> (64 - kBits))] = true;
    std::size_t count = 0;
    strings(other, [&](std::uint64_t h, std::size_t) {
        if (!may[static_cast<std::size_t>(h >> (64 - kBits))])
            return;
        const auto at = std::lower_bound(wanted.begin(), wanted.end(), h);
        if (at != wanted.end() && *at == h && !found[static_cast<std::size_t>(at - wanted.begin())]) {
            found[static_cast<std::size_t>(at - wanted.begin())] = true;
            ++count;
        }
    });
    return wanted.size() >= 64 && count * 10 >= wanted.size();
}
}  // namespace flz::detail
