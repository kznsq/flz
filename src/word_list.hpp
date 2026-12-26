// A list of 71,950 English words that packer and unpacker hold
// (word_list_data.hpp): what the coders of a short text ask when a word
// comes that the text has not had yet. A second list, the first that word
// codes were made with (word_list_first.hpp), is held to read those codes.
//
// A word costs a text most the first time, when it is spelled: 20 to 30 bits
// in prose. The letters so far leave few words of the list, and a word that
// has come is struck off it, as the coders know it from then on; so what is
// left says well which letter comes next, or that the word ends. How much
// that is worth against all other words, the coder learns: the list's votes
// are two more inputs of its mixers.
//
// The list is a tree of letters, each node a letter after those above it: in
// the order in which a walk that takes the first child first meets the
// nodes, their letters, the nodes at and below each, and for a node that ends
// a word how common the word is, in four levels. It is packed as the
// decisions of that walk (whether one more letter follows here, which, and
// whether a word ends there, how common), each coded by a mix of six
// contexts of the letters before it. Unpacking it takes about 45
// milliseconds, once, and only for a code that asks the list.
#pragma once

#include <algorithm>
#include <array>
#include <bit>
#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

#include "decision_coding.hpp"
#include "word_list_data.hpp"
#include "word_list_first.hpp"

namespace flz::detail {
namespace word_list {

inline constexpr std::size_t kLongest = 24;  // letters of a word of the list
inline constexpr std::uint32_t kLevels = 4;
// How much a word of each level counts for, more for the common ones.
inline constexpr std::array<std::uint32_t, kLevels + 1> kWeights{0, 4, 9, 21, 48};

// The tree, in the order of the walk; node 0 is the root.
struct Tree {
    std::vector<std::uint8_t> letter;  // 1 to 26
    std::vector<std::uint8_t> level;   // of the word that ends here, 1 to kLevels; 0: none
    std::vector<std::uint32_t> nodes;  // at and below this one: past them the next child of the same parent starts
};

// What gives the decisions of the walk their probabilities.
class WalkModel {
public:
    static constexpr std::size_t kContexts = 6;

    WalkModel() : slots_(std::size_t{1} << kSlotBits, 2u)
    {
        for (std::array<std::int32_t, kContexts>& w : weights_)
            w.fill(21845);
    }
    std::array<std::uint64_t, kContexts> context{};

    // Codes one decision of `kind`, below 16, after the decisions `node` of the same letter.
    template <class Code> int code(const Code& code_bit, int bit, std::uint32_t kind, std::uint32_t node)
    {
        std::array<std::uint32_t*, kContexts> slot;
        std::array<std::int32_t, kContexts> x;
        std::size_t known = 0;
        for (std::size_t i = 0; i < kContexts; ++i) {
            const std::uint64_t h = (context[i] ^ (std::uint64_t{kind} << 8 | node) * 0x9E3779B97F4A7C15ULL) * 0xD6E8FEB86659FD93ULL;
            slot[i] = &slots_[static_cast<std::size_t>(h >> (64 - kSlotBits))];
            x[i] = word_detail::slot_vote(*slot[i]);
            known += (*slot[i] & 255) > 2 ? 1 : 0;
        }
        std::array<std::int32_t, kContexts>& w = weights_[kind * (kContexts + 1) + known];
        std::int64_t sum = 0;
        for (std::size_t i = 0; i < kContexts; ++i)
            sum += std::int64_t{w[i]} * x[i];
        const int p = std::clamp(word_detail::squash16(static_cast<int>(std::clamp<std::int64_t>(sum >> 16, -2047, 2047))), 64, 65536 - 64);
        bit = code_bit(bit, p);
        const int miss = (bit << 12) - (p >> 4);
        for (std::size_t i = 0; i < kContexts; ++i) {
            w[i] += (x[i] * miss + 2048) >> 12;
            word_detail::slot_update(*slot[i], bit, 60);
        }
        return bit;
    }

private:
    static constexpr int kSlotBits = 18;
    std::vector<std::uint32_t> slots_;
    std::array<std::array<std::int32_t, kContexts>, 16 * (kContexts + 1)> weights_;
};

// Walks through the tree `t` of `count` nodes, whose decisions go through
// `code_bit(bit, chance)`: with kDecode it fills `t` from what that returns.
template <bool kDecode, class Code> void walk(Tree& t, std::size_t count, const Code& code_bit)
{
    enum : std::uint32_t { kFirstChild, kNextChild, kFirstLetter, kNextLetter, kEnds, kCommon };
    WalkModel m;
    if (kDecode)
        t = {std::vector<std::uint8_t>(count), std::vector<std::uint8_t>(count), std::vector<std::uint32_t>(count)};
    std::array<std::uint8_t, kLongest + 2> path{}, last{};  // the letters from the root on; the child coded last at each depth
    std::array<std::size_t, kLongest + 2> start{};          // the node at each depth
    std::size_t depth = 0, next = 1;
    std::uint32_t shape = 0, level_before = 0;  // the last decisions on children and ends; the level of the word before
    const auto contexts = [&](std::uint32_t after) {
        std::uint64_t h = after + 1;
        m.context[0] = h * 7 + 3;
        for (std::size_t k = 1; k <= 4; ++k) {
            h = h * 0x2545F4914F6CDD1DULL + (depth >= k ? path[depth - k] + 1u : 0u);
            m.context[k] = (h + k) * 0x2545F4914F6CDD1DULL;
        }
        m.context[5] = (std::uint64_t{shape & 63} << 16 | std::min<std::size_t>(depth, 12) << 8 | after) * 0x2545F4914F6CDD1DULL + 5;
    };
    for (;;) {
        const std::size_t here = start[depth];
        const std::uint32_t before = last[depth];
        contexts(before);
        const int more = depth >= kLongest || next >= count ? 0 : m.code(code_bit, !kDecode && next < here + t.nodes[here], before == 0 ? kFirstChild : kNextChild, 0);
        shape = shape << 1 | static_cast<std::uint32_t>(more);
        if (more == 0) {
            if (kDecode)
                t.nodes[here] = static_cast<std::uint32_t>(next - here);
            if (depth == 0)
                return;
            --depth;
            continue;
        }
        // The letter, five bits from the highest down: after that of the child before, and at most 26.
        const std::uint32_t given = kDecode ? 0 : t.letter[next];
        std::uint32_t node = 1;
        for (int k = 4; k >= 0; --k) {
            const std::uint32_t ones = ((node << 1 | 1) << k) & 31;  // the least letter with a 1 here
            int bit = static_cast<int>(given >> k & 1);
            if (ones <= before + 1)
                bit = 1;
            else if (ones > 26)
                bit = 0;
            else
                bit = m.code(code_bit, bit, before == 0 ? kFirstLetter : kNextLetter, node);
            node = node << 1 | static_cast<std::uint32_t>(bit);
        }
        const auto letter = static_cast<std::uint8_t>(node & 31);
        last[depth] = path[depth] = letter;
        ++depth;
        last[depth] = 0;
        start[depth] = next;
        // Whether a word ends here, and how common it is.
        contexts(0);
        std::uint32_t level = kDecode ? 0u : t.level[next];
        const int ends = m.code(code_bit, level != 0, kEnds, 0);
        shape = shape << 1 | static_cast<std::uint32_t>(ends);
        if (ends != 0) {
            m.context[0] = level_before + 77;
            m.context[5] = level_before * 16 + std::min<std::size_t>(depth, 12) + 5000;
            std::uint32_t n = 1;
            while (n < kLevels && m.code(code_bit, level > n, kCommon + n, 0) != 0)
                ++n;
            level = level_before = n;
        }
        if (kDecode) {
            t.letter[next] = letter;
            t.level[next] = static_cast<std::uint8_t>(level);
        }
        ++next;
    }
}

// The list, and per node how much the words at and below it count for.
struct List {
    Tree tree;
    std::vector<std::uint32_t> sums;
};
inline List read_list(std::span<const std::uint64_t> packed, std::size_t nodes)
{
    std::vector<std::uint8_t> code;
    code.reserve(packed.size() * 8);
    for (const std::uint64_t w : packed)
        for (int k = 0; k < 8; ++k)
            code.push_back(static_cast<std::uint8_t>(w >> (8 * k)));
    List l;
    word_detail::BitDecoder decoder(code);
    walk<true>(l.tree, nodes, [&](int, int p) { return decoder.decode(p); });
    l.sums.resize(nodes);
    for (std::size_t i = nodes; i-- > 0;) {
        l.sums[i] += kWeights[l.tree.level[i]];
        for (std::size_t c = i + 1; c < i + l.tree.nodes[i]; c += l.tree.nodes[c])
            l.sums[i] += l.sums[c];
    }
    return l;
}
inline const List& list()
{
    static const List l = read_list(kPacked, kNodes);
    return l;
}
inline const List& first_list()
{
    static const List l = read_list(first::kPacked, first::kNodes);
    return l;
}

// The bytes an unpacker takes for the list and the two coders that ask it.
inline constexpr std::size_t kMemory = kNodes * (1 + 1 + 4 + 4 + 2 * 4) + (std::size_t{2} << 20);

// The words of the list that a text has not had yet, as one coder asks them:
// begin() at the start of a word; before every byte next(), votes() before
// and learn() after each of its decisions, and follow() with the byte; and
// strike() once the word is known.
class Unseen {
public:
    // The vote on a decision, from what the coder learned of cases like it
    // (`learned`) and from the chances themselves (`counted`), 0 where the
    // list says nothing; `level`, 0 then and else up to 12: how much the words
    // of the list count for against all others.
    struct Votes {
        int learned = 0, counted = 0;
        std::size_t level = 0;
    };

    // Before the first word: `words` is what the coder asks.
    void set_up(const List& words)
    {
        list_ = &words;
        sums_ = list_->sums;
        learned_.assign(kPlaces * 12 * 32, 2);
    }
    bool is_set_up() const { return list_ != nullptr; }
    // A word starts that is, with `chance` of 65536, one of the list that has
    // not come; one starts with a capital letter with `capital` of 256.
    void begin(std::uint32_t chance, std::uint32_t capital)
    {
        depth_ = 0;
        path_[0] = 0;
        inside_ = sums_[0] != 0;
        all_capitals_ = false;
        capital_ = capital;
        others_ = std::uint64_t{65536 - chance} << 30;
        unit_ = inside_ ? (std::uint64_t{chance} << 30) / sums_[0] : 0;
    }
    // Before a byte: finds what may come. `end` is the value that ends a word, 0 or above every letter.
    void next(std::uint32_t end)
    {
        count_ = 0;
        asked_ = false;
        if (!inside_)
            return;
        const Tree& t = list_->tree;
        const std::size_t here = path_[depth_], past = here + t.nodes[here];
        std::uint32_t below = 0;
        std::array<std::uint32_t, 26> letters, counts;
        std::size_t n = 0;
        for (std::size_t c = here + 1; c < past; c += t.nodes[c])
            if (sums_[c] != 0) {
                letters[n] = t.letter[c];
                counts[n++] = sums_[c];
                below += sums_[c];
            }
        const std::uint32_t word = sums_[here] - below;  // the word that ends here
        const auto add = [&](std::uint32_t value, std::uint32_t weight) {
            value_[count_] = value;
            below_[count_ + 1] = below_[count_] + weight;
            ++count_;
        };
        scale_ = 0;
        if (end == 0 && word != 0)
            add(end, word);
        if (depth_ == 0 && capital_ != 0) {
            scale_ = 8;
            for (std::size_t i = 0; i < n; ++i)
                add('A' - 1 + letters[i], counts[i] * capital_);
            for (std::size_t i = 0; i < n; ++i)
                add('a' - 1 + letters[i], counts[i] * (256 - capital_));
        } else {
            for (std::size_t i = 0; i < n; ++i)
                add((all_capitals_ ? 'A' : 'a') - 1 + letters[i], counts[i]);
        }
        if (end != 0 && word != 0)
            add(end, word);
        low_ = 0;
        high_ = count_;
        asked_ = count_ != 0;
        inside_ = asked_;
    }
    // Whether the list has a say in the byte that comes.
    bool asked() const { return asked_; }
    // The vote on the decision whose bits before it are `node`, from a
    // leading 1, with `left` more to follow.
    Votes votes(std::uint32_t node, int left)
    {
        const std::uint32_t ones = ((node << 1 | 1) << left) & 255;  // the least value with a 1 here
        middle_ = low_;
        while (middle_ < high_ && value_[middle_] < ones)
            ++middle_;
        const std::uint64_t m0 = below_[middle_] - below_[low_], m1 = below_[high_] - below_[middle_];
        slot_ = nullptr;
        if (m0 + m1 == 0)
            return {};
        const std::uint64_t listed = (unit_ * (m0 + m1)) >> scale_, with_one = (unit_ * m1) >> scale_;
        const auto of12 = [](std::uint64_t p) { return word_detail::kStretch12[static_cast<std::size_t>(std::clamp<std::uint64_t>(p, 1, 4095))]; };
        const std::uint64_t odds = (listed << 10) / others_;  // of the list's words against all others, with 10 fractional bits
        const std::size_t level = static_cast<std::size_t>(std::clamp(static_cast<int>(std::bit_width(odds)) - 5, 0, 11));
        const auto said = static_cast<std::size_t>((of12((m1 << 12) / (m0 + m1)) + 2048) >> 7);
        const std::size_t place = std::min<std::size_t>(depth_, 3) * 4 + (left == 7 ? 0u : left > 3 ? 1u : left > 0 ? 2u : 3u);
        slot_ = &learned_[(place * 12 + level) * 32 + said];
        return {word_detail::slot_vote(*slot_), of12(((with_one + others_ / 2) << 12) / (listed + others_)), level + 1};
    }
    // After the decision of the last votes(): it went `bit`, and the coder had given a 1 the `chance`, of 65536.
    void learn(int bit, int chance)
    {
        if (slot_ != nullptr)
            word_detail::slot_update(*slot_, bit);
        const auto p = static_cast<std::uint64_t>(bit != 0 ? chance : 65536 - chance);
        others_ = std::max<std::uint64_t>(others_ * p >> 16, 1);
        (bit != 0 ? low_ : high_) = middle_;
    }
    // The byte that comes is coded without the list.
    void pass() { asked_ = false; }
    // The byte was `value`, which did not end the word.
    void follow(std::uint32_t value)
    {
        asked_ = false;
        if (!inside_)
            return;
        const bool capital = value >= 'A' && value <= 'Z';
        const std::uint32_t letter = capital ? value - 'A' + 1 : value >= 'a' && value <= 'z' ? value - 'a' + 1 : 0;
        all_capitals_ = capital && depth_ > 0;
        const Tree& t = list_->tree;
        const std::size_t here = path_[depth_], past = here + t.nodes[here];
        std::size_t c = here + 1;
        while (c < past && t.letter[c] != letter)
            c += t.nodes[c];
        inside_ = letter != 0 && c < past;
        if (inside_)
            path_[++depth_] = c;
    }
    // The word ended after the bytes that were followed: strikes it off, and
    // says whether it was one of the list that had not come.
    bool strike()
    {
        asked_ = false;
        if (!inside_)
            return false;
        const Tree& t = list_->tree;
        const std::size_t here = path_[depth_];
        std::uint32_t word = sums_[here];
        for (std::size_t c = here + 1; c < here + t.nodes[here]; c += t.nodes[c])
            word -= sums_[c];
        for (std::size_t d = 0; d <= depth_; ++d)
            sums_[path_[d]] -= word;
        inside_ = false;
        return word != 0;
    }

private:
    static constexpr std::size_t kPlaces = 16;

    const List* list_ = nullptr;
    std::vector<std::uint32_t> sums_;     // as the list's, without the words that came
    std::vector<std::uint32_t> learned_;  // by place in the word and the byte, level, and what the list says: what came
    std::array<std::size_t, kLongest + 1> path_{};  // the nodes from the root to the letters so far
    std::size_t depth_ = 0;
    bool inside_ = false, asked_ = false, all_capitals_ = false;  // whether any word of the list goes on from here
    std::uint32_t capital_ = 0;
    // The chance of all other words, and that of one part of a sum, with 46
    // fractional bits; `scale_` fewer for sums that are 256 times too large.
    std::uint64_t others_ = 0, unit_ = 0;
    int scale_ = 0;
    // The values that may come, rising, and the sums of the words before each.
    std::array<std::uint32_t, 54> value_{};
    std::array<std::uint32_t, 55> below_{};
    std::size_t count_ = 0, low_ = 0, high_ = 0, middle_ = 0;  // the values that agree with the decisions so far
    std::uint32_t* slot_ = nullptr;
};

}  // namespace word_list
}  // namespace flz::detail
