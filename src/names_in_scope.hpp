// The names that a piece of a program works with, and which of them comes
// next. Each is weighed by what last happened to it (it was declared, given a
// value, passed to a call, asked for a field), by how long ago that was, by
// whether its type fits the place, and by how often it stood in such places:
// after the same names, at the same argument of the same function, in a
// statement that starts alike, at the same place of a statement of the same
// shape; there also by how many names ago it came the last time, so that
// `for (i = 0; i < n; i++)` tells what comes in the next loop, whatever its
// names are. The weights are learned as the text goes. The
// fields of an object are weighed in the same way among the fields that
// objects of its type were asked for.
#pragma once

#include <algorithm>
#include <array>
#include <bit>
#include <cstddef>
#include <cstdint>
#include <vector>

#include "code_shape.hpp"
#include "code_state.hpp"
#include "decision_coding.hpp"

namespace flz::detail {
namespace mixing_detail {

class NamesInScope {
public:
    // What the names say of a decision: a vote learned from how often they
    // were right, their own, and how much they count for against all else.
    struct Votes {
        int learned = 0, counted = 0;
        std::size_t level = 0;
    };

    NamesInScope() : seen_(std::size_t{1} << kSeenBits), learned_(kPlaces * 4 * 4 * 12 * 32, 2) {}

    // Before a byte of a word or of what stands between words: weighs the
    // names that may come, or go on, from here. `goes_on(b)`: whether the
    // byte `b` can follow in the same word; `end` is the value that ends it.
    template <class GoesOn> void ask(bool word, std::size_t part, std::uint32_t end, const GoesOn& goes_on, const CodeState& state, const CodeShape& shape, const std::vector<std::uint8_t>& text)
    {
        if (asked_)  // the token before ended here
            others_ = others_now_;
        asked_ = false;
        if (length_ == 0) {
            if (!word || part != 0 || state.mode() != CodeState::Mode::kCode || in_number_)
                return;
            gather(state, shape);
        }
        if (!gathered_ || alive_.empty())
            return;
        sums_.fill(0);
        std::uint64_t ended = 0;
        for (const std::uint32_t i : alive_) {
            const Name& n = (*all_)[i];
            const std::uint8_t b = n.length > length_ ? text[n.start + length_] : std::uint8_t{0};
            if (word)
                sums_[b != 0 && goes_on(b) ? b & 127u : end] += scores_[i];
            else if (b == '_')
                sums_[b] += scores_[i];
            else if (b != 0 && part != 0)
                sums_[end] += scores_[i];
            else
                ended += scores_[i];
        }
        std::uint64_t total = ended;
        for (const std::uint64_t sum : sums_)
            total += sum;
        const int shift = std::max(0, static_cast<int>(std::bit_width(total)) - 30);
        count_ = 0;
        for (std::uint32_t v = 0; v < sums_.size(); ++v)
            if (sums_[v] != 0) {
                value_[count_] = v;
                below_[count_ + 1] = below_[count_] + (sums_[v] >> shift) + 1;
                ++count_;
            }
        if (count_ == 0)
            return;
        if (length_ == 0) {
            others_ = std::uint64_t{65536u - listed_[place_]} << 30;
            of_names_ = std::uint64_t{listed_[place_]} << 30;
        }
        // The names that end where no other byte of a word can come count with all else.
        const std::uint64_t of_ended = of_names_ / 65536 * ((ended >> shift << 16) / ((total >> shift) + 1));
        of_values_ = of_names_ - of_ended;
        others_now_ = std::max<std::uint64_t>(others_ + of_ended, 1);
        low_ = 0;
        high_ = count_;
        asked_ = true;
        std::size_t best = 0;
        for (std::size_t i = 1; i < count_; ++i)
            if (below_[i + 1] - below_[i] > below_[best + 1] - below_[best])
                best = i;
        const std::uint64_t share = of_values_ / ((of_values_ + others_now_) >> 12) * ((below_[best + 1] - below_[best]) >> 6) / (below_[count_] >> 6);
        sure_ = share >= 4000 ? 7 : share >= 3700 ? 6 : share >= 3200 ? 5 : share >= 2400 ? 4 : share >= 1600 ? 3 : share >= 900 ? 2 : share >= 400 ? 1 : 0;
        likely_ = value_[best] + 1 + 256 * sure_;
    }
    bool asked() const { return asked_; }
    // What they say, for a choice among weights: the place, and how sure they are of one byte; below 64.
    std::size_t sureness() const { return asked_ ? place_ * 8 + sure_ : 63; }
    std::uint64_t likely() const { return asked_ ? likely_ : 0; }
    void pass() { asked_ = false; }

    Votes votes(std::uint32_t node, int left)
    {
        const std::uint32_t ones = ((node << 1 | 1) << left) & 255;  // the least value with a 1 here
        middle_ = low_;
        while (middle_ < high_ && value_[middle_] < ones)
            ++middle_;
        const std::uint64_t m0 = below_[middle_] - below_[low_], m1 = below_[high_] - below_[middle_], all = below_[count_];
        slot_ = nullptr;
        if (m0 + m1 == 0)
            return {};
        const std::uint64_t listed = of_values_ * (((m0 + m1) << 16) / all) >> 16, p1 = (m1 << 12) / (m0 + m1), others = others_now_;
        const auto of12 = [](std::uint64_t p) { return word_detail::kStretch12[static_cast<std::size_t>(std::clamp<std::uint64_t>(p, 1, 4095))]; };
        const std::uint64_t odds = (listed << 10) / others;
        const std::size_t level = static_cast<std::size_t>(std::clamp(static_cast<int>(std::bit_width(odds)) - 5, 0, 11));
        const auto said = static_cast<std::size_t>((of12(p1) + 2048) >> 7);
        const std::size_t place = (place_ * 4 + std::min<std::size_t>(length_, 3)) * 4 + (left == 7 ? 0u : left > 3 ? 1u : left > 0 ? 2u : 3u);
        slot_ = &learned_[(place * 12 + level) * 32 + said];
        return {word_detail::slot_vote(*slot_), of12((listed * p1 + others * 2048) / (listed + others)), level + 1};
    }
    // After the decision of the last votes(): it went `bit`, and the coder had given a 1 the `chance`, of 65536.
    void learn(int bit, int chance)
    {
        if (slot_ != nullptr)
            word_detail::slot_update(*slot_, bit);
        const auto p = static_cast<std::uint64_t>(bit != 0 ? chance : 65536 - chance);
        others_now_ = std::max<std::uint64_t>(others_now_ * p >> 16, 1);
        (bit != 0 ? low_ : high_) = middle_;
    }

    // Of the name that stands right before the place, where it is among those known: what last happened to it, from 1; 0: nothing known.
    std::uint64_t held() const
    {
        if (gathered_ && length_ != 0)
            for (const std::uint32_t i : alive_)
                if (const Name& n = (*all_)[i]; n.length == length_)
                    return static_cast<std::uint64_t>(n.event) + 1 + (n.function == function_ ? 8u : 0u);
        return 0;
    }

    // After `state` followed the byte `c`, the last of `text`.
    void follow(std::uint8_t c, const CodeState& state, const std::vector<std::uint8_t>& text)
    {
        const bool code = state.mode() == CodeState::Mode::kCode, digit = c >= '0' && c <= '9';
        if (asked_ || length_ != 0) {  // what is left of the names that went on, and of all others
            others_ = asked_ ? others_now_ : others_;
            asked_ = false;
        }
        if ((c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || c == '_' || digit) {
            if (!code || in_number_)
                return;
            if (length_ == 0) {
                if (digit) {
                    in_number_ = true;
                    if (gathered_)
                        listed_[place_] -= listed_[place_] >> 6;
                    gathered_ = false;
                    return;
                }
                start_ = text.size() - 1;
                happened(Event::kIsType);
            }
            hash_ = hashed(hash_, c);
            narrow(c, text);
            ++length_;
            return;
        }
        in_number_ = false;
        if (length_ != 0)
            end_name(state);
        gathered_ = false;
        if (!code) {
            pending_ = kNone;
            return;
        }
        if (c <= ' ')
            return;
        separator_ = hashed(separator_, c);
        happened(event_of(c));
        if (c == ';' || c == '{' || c == '}') {
            if (first_ != 0)
                first_before_ = first_;
            first_ = 0;
        }
        if (c == '{')
            ++braces_;
        if (c == '}' && braces_ > 0 && --braces_ == 0)
            ++function_;
    }

    // Of memory, at the most.
    static constexpr std::uint64_t kBytes = (std::uint64_t{1} << 20) + (std::uint64_t{4} << 16) + std::uint64_t{1024} * 33 * 40 + (std::uint64_t{1} << 18);

private:
    enum class Event : std::uint8_t { kOther, kAssigned, kCalled, kAsked, kIndexed, kPassed, kDeclared, kIsType };
    static constexpr std::size_t kMost = 192, kOwners = 1024, kFields = 32, kPlaces = 8, kInputs = 19, kRow = 256, kNone = ~std::size_t{0}, kFarthest = 48;  // of the names ago that a name of a shape is told by
    static constexpr int kSeenBits = 20, kCameBits = 16, kNameBits = 12;
    struct Name {
        std::uint64_t hash = 0, type = 0;
        std::size_t start = 0;
        std::uint32_t length = 0, function = 0;
        Event event = Event::kOther;
    };
    struct Owner {
        std::uint64_t key = 0;
        std::vector<Name> fields;
    };

    static std::uint64_t hashed(std::uint64_t h, std::uint64_t v)
    {
        h = (h ^ (v + 1)) * 0x9E3779B97F4A7C15ULL;
        return h ^ h >> 29;
    }
    static Event event_of(std::uint8_t c)
    {
        switch (c) {
        case '=': return Event::kAssigned;
        case '(': return Event::kCalled;
        case '-':
        case '.': return Event::kAsked;
        case '[': return Event::kIndexed;
        case ',':
        case ')': return Event::kPassed;
        case '*': return Event::kIsType;
        default: return Event::kOther;
        }
    }
    // What follows a name tells what happened to it.
    void happened(Event e)
    {
        if (pending_ != kNone && pending_ < all_->size() && (*all_)[pending_].event != Event::kDeclared)
            (*all_)[pending_].event = e;
        pending_ = kNone;
    }
    // 2^(z / 65536), with 20 fractional bits, for z from -20 to 20 times 65536.
    static std::uint64_t power(std::int64_t z)
    {
        static constexpr std::array<std::uint32_t, 256> kPowers = [] {
            constexpr std::array<std::uint64_t, 8> roots{1518500250, 1276901417, 1170923762, 1121280436, 1097253708, 1085434106, 1079572136, 1076653033};
            std::array<std::uint32_t, 256> t{};
            for (std::size_t i = 0; i < t.size(); ++i) {
                std::uint64_t p = std::uint64_t{1} << 30;
                for (std::size_t k = 0; k < roots.size(); ++k)
                    if ((i >> (7 - k) & 1) != 0)
                        p = p * roots[k] >> 30;
                t[i] = static_cast<std::uint32_t>(p >> 10);
            }
            return t;
        }();
        const std::int64_t whole = z >> 16;
        const std::uint64_t part = kPowers[static_cast<std::size_t>(z >> 8 & 255)];
        return whole >= 0 ? part << whole : part >> -whole;
    }
    std::size_t place_of(std::uint64_t h) const { return static_cast<std::size_t>(h >> (64 - kSeenBits)); }

    // Gathers and weighs the names for a place where one starts.
    void gather(const CodeState& state, const CodeShape& shape)
    {
        field_ = state.in_field();
        place_ = field_ ? 6 : state.before();
        const std::uint64_t wanted = field_ ? 0 : state.wanted(), call = hashed(state.call(), place_);
        if (field_) {
            Owner& o = owners_[static_cast<std::size_t>(state.object() >> 54) % kOwners];
            if (o.key != state.object()) {
                o.key = state.object();
                o.fields.clear();
            }
            all_ = &o.fields;
        } else {
            all_ = &names_;
        }
        keys_ = {hashed(hashed(last_[0], separator_), 1),
                 hashed(call, 2),
                 hashed(hashed(last_[0], last_[1]), 3),
                 hashed(hashed(place_ == 4 || place_ == 0 ? first_before_ : first_, place_), 4),
                 hashed(hashed(place_, separator_), 5),
                 hashed(hashed(hashed(last_[0], last_[1]), last_[2]), 6),
                 hashed(hashed(wanted != 0 ? wanted : last_type_, place_), 7),
                 hashed(hashed(hashed(last_type_, last_[0]), separator_), 8)};
        typed_ = {hashed(call, 21), hashed(hashed(last_[0], separator_), 22)};
        shaped_ = {hashed(hashed(shape.statement(), place_), 31), hashed(hashed(shape.last(2), place_), 32)};
        moved_ = {hashed(hashed(shape.statement(), place_), 41), hashed(hashed(shape.last(3), place_), 42), hashed(hashed(hashed(shape.statement(), shape.statement_before()), place_), 43)};
        const std::vector<Name>& all = *all_;
        alive_.resize(all.size());
        scores_.resize(all.size());
        inputs_.resize(all.size());
        for (std::size_t i = 0; i < all.size(); ++i) {
            const Name& n = all[i];
            const std::size_t here = n.function == function_ ? 1 : 0, ago = all.size() - i;  // from 1
            const std::size_t width = static_cast<std::size_t>(std::bit_width(ago)), rank = std::min<std::size_t>(15, 2 * width - 2 + (width > 1 ? ago >> (width - 2) & 1 : 0));
            auto& in = inputs_[i];
            std::size_t k = 0;
            const auto add = [&](std::size_t v) {
                in[k] = static_cast<std::uint16_t>(k * kRow + v);
                ++k;
            };
            add((place_ * 8 + static_cast<std::size_t>(n.event)) * 2 + here);
            add((place_ * 16 + rank) * 2 + here);
            for (const std::uint64_t key : keys_)
                add(place_ * 16 + seen_[place_of(hashed(key, n.hash))] + (came_[key >> (64 - kCameBits)] == static_cast<std::uint32_t>(n.hash) ? 8u : 0u));
            for (const std::uint64_t key : typed_)
                add(place_ * 8 + (n.type != 0 ? seen_[place_of(hashed(key, n.type))] : 0u));
            for (std::size_t q = 0; q < shaped_.size(); ++q)
                add(place_ * 16 + seen_[place_of(hashed(shaped_[q], n.hash))] + (came_[shaped_[q] >> (64 - kCameBits)] == static_cast<std::uint32_t>(n.hash) ? 8u : 0u));
            for (std::size_t q = 0; q < moved_.size(); ++q)
                add(ago > kFarthest ? 0 : 1 + std::min<std::size_t>(place_, 6) * 16 + seen_[place_of(hashed(moved_[q], ago))] + (came_[moved_[q] >> (64 - kCameBits)] == ago ? 8u : 0u));
            add(place_ * 3 + (wanted == 0 || n.type == 0 ? 0u : wanted == n.type ? 1u : 2u));
            add(static_cast<std::size_t>(hashed(n.hash, place_) >> (64 - kNameBits)));
            std::int64_t z = 0;
            for (const std::uint16_t w : in)
                z += weights_[w];
            scores_[i] = power(std::clamp<std::int64_t>(z, -20 * 65536, 20 * 65536 - 1)) + 1;
            alive_[i] = static_cast<std::uint32_t>(i);
        }
        gathered_ = true;
    }
    // Keeps those that go on with `c`.
    void narrow(std::uint8_t c, const std::vector<std::uint8_t>& text)
    {
        if (!gathered_)
            return;
        std::uint64_t all = 0, left = 0;
        std::size_t n = 0;
        for (const std::uint32_t i : alive_) {
            const Name& name = (*all_)[i];
            all += scores_[i];
            if (name.length > length_ && text[name.start + length_] == c) {
                left += scores_[i];
                alive_[n++] = i;
            }
        }
        alive_.resize(n);
        of_names_ = all == 0 ? 0 : of_names_ / 65536 * ((left << 14) / (all >> 2));
    }
    void end_name(const CodeState& state)
    {
        const std::uint64_t name = hash_, type = state.type_of_last();
        if (!gathered_) {  // nothing was asked at its start
            field_ = false;
            all_ = &names_;
        }
        std::vector<Name>& all = *all_;
        const std::size_t old = static_cast<std::size_t>(std::find_if(all.begin(), all.end(), [&](const Name& n) { return n.hash == name; }) - all.begin());
        if (gathered_) {
            const auto count = [&](std::uint64_t h) {
                std::uint8_t& n = seen_[place_of(h)];
                n = static_cast<std::uint8_t>(std::min(n + 1, 7));
            };
            if (old < all.size()) {
                std::uint64_t sum = 0;
                for (const std::uint64_t s : scores_)
                    sum += s;
                for (std::size_t i = 0; i < all.size(); ++i) {
                    const std::int64_t miss = (i == old ? 65536 : 0) - static_cast<std::int64_t>((scores_[i] << 14) / (sum >> 2)), step = (miss * kPace + 32768) >> 16;
                    if (step != 0)
                        for (const std::uint16_t w : inputs_[i])
                            weights_[w] += static_cast<std::int32_t>(step);
                }
                listed_[place_] += (65536u - listed_[place_]) >> 6;
            } else {
                listed_[place_] -= listed_[place_] >> 6;
            }
            for (const std::uint64_t key : keys_) {
                count(hashed(key, name));
                came_[key >> (64 - kCameBits)] = static_cast<std::uint32_t>(name);
            }
            for (const std::uint64_t key : shaped_) {
                count(hashed(key, name));
                came_[key >> (64 - kCameBits)] = static_cast<std::uint32_t>(name);
            }
            const std::size_t ago = all.size() - old;  // 0 for a name that is not among them
            for (const std::uint64_t key : moved_) {
                count(hashed(key, ago));
                came_[key >> (64 - kCameBits)] = static_cast<std::uint32_t>(ago);
            }
            if (type != 0 && !field_)
                for (const std::uint64_t key : typed_)
                    count(hashed(key, type));
        }
        Name n;
        if (old < all.size()) {
            n = all[old];
            all.erase(all.begin() + static_cast<std::ptrdiff_t>(old));
        } else if (all.size() >= (field_ ? kFields : kMost)) {
            all.erase(all.begin());
        }
        n.hash = name;
        n.start = start_;
        n.length = length_;
        n.function = function_;
        n.event = state.just_declared() ? Event::kDeclared : Event::kOther;
        if (!field_)
            n.type = type;
        last_type_ = n.type;
        all.push_back(n);
        pending_ = all.size() - 1;
        if (first_ == 0)
            first_ = name;
        last_ = {name, last_[0], last_[1]};
        separator_ = 0;
        length_ = 0;
        hash_ = 0;
        gathered_ = false;
    }

    static constexpr std::int64_t kPace = 3277 * 94548 / 65536;  // 0.05 for scores that are powers of e

    std::vector<Name> names_;  // the last one that came is the last
    std::vector<Owner> owners_ = std::vector<Owner>(kOwners);
    std::vector<Name>* all_ = &names_;  // those of the name that is written
    std::vector<std::uint64_t> scores_;
    std::vector<std::array<std::uint16_t, kInputs>> inputs_;
    std::vector<std::uint32_t> alive_;
    std::vector<std::int32_t> weights_ = std::vector<std::int32_t>((kInputs - 1) * kRow + (std::size_t{1} << kNameBits));
    std::vector<std::uint8_t> seen_;                                                            // how often a name came in a place like that
    std::vector<std::uint32_t> came_ = std::vector<std::uint32_t>(std::size_t{1} << kCameBits);  // the last one that did
    std::vector<std::uint32_t> learned_;
    std::array<std::uint32_t, kPlaces> listed_{49152, 49152, 49152, 49152, 49152, 49152, 49152, 49152};  // the chance that a name is among them, by place
    std::array<std::uint64_t, 8> keys_{};
    std::array<std::uint64_t, 2> typed_{}, shaped_{};  // places by the type that fits there, and by the shape of the statement
    std::array<std::uint64_t, 3> moved_{};  // the same, for how many names ago one came
    std::array<std::uint64_t, 129> sums_{}, below_{};
    std::array<std::uint32_t, 129> value_{};
    std::array<std::uint64_t, 3> last_{};  // names
    std::uint64_t last_type_ = 0, first_ = 0, first_before_ = 0, separator_ = 0, hash_ = 0;
    std::uint64_t others_ = 1, others_now_ = 1, of_names_ = 0, of_values_ = 0;
    std::size_t place_ = 0, pending_ = kNone, start_ = 0, count_ = 0, low_ = 0, high_ = 0, middle_ = 0;
    std::size_t sure_ = 0;
    std::uint64_t likely_ = 0;
    std::uint32_t length_ = 0, function_ = 1, braces_ = 0;
    std::uint32_t* slot_ = nullptr;
    bool field_ = false, gathered_ = false, asked_ = false, in_number_ = false;
};

}  // namespace mixing_detail
}  // namespace flz::detail
