// Two coders of a text at once: the word coder (word_coding.hpp) and a coder
// of the bytes of its tokens, together smaller than either.
//
// Both learn from every token. For each token one of the two, chosen at
// random, codes it, and the randomness costs nothing, as it is taken from the
// code itself and given back (bits back coding): the code is a stack, on
// which the encoder pushes the decisions of the last token first.
//   * The encoder pops the choice from the stack, with the chance that each
//     coder has once the token is known; pushes the token's decisions as the
//     chosen coder takes them; and pushes the choice with the chance that it
//     had before the token was known.
//   * The decoder pops the choice, then the token as that coder codes it, has
//     the other coder learn the token as well, and so knows what both would
//     have paid; it pushes the choice back, which gives back the bits that the
//     encoder took.
// What a token costs is then that of the sum of the two chances that the
// coders give it, each times the chance of its coder: never more than a bit
// or so above the better one, and less than either where both are good.
//
// The stack is a range variant of asymmetric numeral systems (J. Duda, 2009)
// with 32-bit words; one of its own for each block of kBlockBytes of text,
// so that the encoder holds the decisions of one block at a time.
//
// The coder of the bytes (TokenBytes) knows where the word coder's tokens
// start, of which kind they are, and the classes of the tokens before. It
// codes a token byte by byte, before each byte that it does not end there,
// and mixes contexts of bytes, of words and of classes with what followed
// the same bytes before (field_model.hpp). A type that comes for the first
// time has a class the decoder cannot know: it is coded after the token.
// After the primer it asks the list of words (word_list.hpp) before every
// byte of a word. In a text of many numbers it follows the rules between them
// (number_rules.hpp): a number has the digits that the rules of its place give
// as expected values, and four contexts of the place and of an estimate.
#pragma once

#include <algorithm>
#include <array>
#include <bit>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <span>
#include <string>
#include <vector>

#include "decision_coding.hpp"
#include "field_model.hpp"
#include "number_rules.hpp"
#include "word_list.hpp"

namespace flz::detail {
namespace mixing_detail {

// Costs of decisions and what they make of a chance.
class Costs {
public:
    // -log2(chance / 65536) with 16 fractional bits, for a chance of 1 to 65536.
    std::int64_t of(std::uint32_t chance) const { return cost_[chance]; }
    // 2^30 times 2^-(cost / 65536).
    std::uint64_t chance(std::int64_t cost) const
    {
        return cost >= (std::int64_t{30} << 16) ? 0 : std::uint64_t{power_[static_cast<std::size_t>(cost & 65535)]} >> (cost >> 16);
    }

    static const Costs& get()
    {
        static const Costs costs;
        return costs;
    }

private:
    Costs() : cost_(65537), power_(65536)
    {
        // The logarithm by squaring, one bit at a time.
        for (std::uint32_t p = 1; p <= 65536; ++p) {
            const int whole = 17 - static_cast<int>(std::bit_width(p));  // p * 2^whole is in [65536, 131072)
            std::uint64_t m = std::uint64_t{p} << (whole + 15);          // 31 fractional bits
            std::uint32_t fraction = 0;
            for (int k = 0; k < 16; ++k) {
                m = m * m >> 31;
                fraction <<= 1;
                if (m >> 32 != 0) {
                    m >>= 1;
                    fraction |= 1;
                }
            }
            cost_[p] = (static_cast<std::uint32_t>(whole) << 16) - fraction;
        }
        cost_[0] = cost_[1];
        // The powers from the roots of one half: 2^-(2^k / 65536) with 32 fractional bits.
        std::array<std::uint64_t, 16> root{};
        std::uint64_t r = std::uint64_t{1} << 31;
        for (std::size_t k = 16; k-- > 0;) {
            std::uint64_t v = 0;
            for (std::uint64_t b = std::uint64_t{1} << 31; b != 0; b >>= 1)
                if ((v + b) * (v + b) <= r << 32)
                    v += b;
            root[k] = r = v;
        }
        for (std::size_t x = 0; x < power_.size(); ++x) {
            std::uint64_t v = std::uint64_t{1} << 32;
            for (std::size_t k = 0; k < 16; ++k)
                if ((x >> k & 1) != 0)
                    v = v * root[k] >> 32;
            power_[x] = static_cast<std::uint32_t>(v >> 2);
        }
    }

    std::vector<std::uint32_t> cost_, power_;
};

// The stack of decisions. A chance is that of a 1, of 65536, from 1 to 65535.
class Stack {
public:
    Stack() = default;
    // As written: the state in 8 bytes and the words.
    explicit Stack(std::span<const std::uint8_t> in) : words_((in.size() - 8) / 4)
    {
        state_ = 0;
        for (std::size_t k = 0; k < 8; ++k)
            state_ |= std::uint64_t{in[k]} << (8 * k);
        for (std::size_t i = 0; i < words_.size(); ++i)
            for (std::size_t k = 0; k < 4; ++k)
                words_[i] |= std::uint32_t{in[8 + 4 * i + k]} << (8 * k);
    }
    void write(std::vector<std::uint8_t>& out) const
    {
        for (int k = 0; k < 8; ++k)
            out.push_back(static_cast<std::uint8_t>(state_ >> (8 * k)));
        for (const std::uint32_t w : words_)
            for (int k = 0; k < 4; ++k)
                out.push_back(static_cast<std::uint8_t>(w >> (8 * k)));
    }
    std::size_t bytes() const { return 8 + 4 * words_.size(); }

    void push(int bit, std::uint32_t chance)
    {
        const std::uint64_t share = bit != 0 ? chance : 65536 - chance, from = bit != 0 ? 0 : chance;
        if (state_ >= share << 48) {
            words_.push_back(static_cast<std::uint32_t>(state_));
            state_ >>= 32;
        }
        state_ = (state_ / share << 16) + state_ % share + from;
    }
    // An empty stack goes on with zeros, which stand for the choices that the
    // encoder made at the end of a block.
    int pop(std::uint32_t chance)
    {
        const auto at = static_cast<std::uint32_t>(state_ & 65535);
        const int bit = at < chance;
        state_ = bit != 0 ? chance * (state_ >> 16) + at : (65536 - chance) * (state_ >> 16) + at - chance;
        if (state_ < kLeast) {
            std::uint32_t w = 0;
            if (!words_.empty()) {
                w = words_.back();
                words_.pop_back();
            }
            state_ = state_ << 32 | w;
        }
        return bit;
    }

private:
    static constexpr std::uint64_t kLeast = std::uint64_t{1} << 32;
    std::uint64_t state_ = kLeast;
    std::vector<std::uint32_t> words_;
};

// A decision as the encoder keeps it: its chance, times two, plus the bit.
using Decision = std::uint32_t;

// Where the decisions of one of the coders go or come from: read off a stack,
// or given, and then kept where there is a place for them. What they cost is
// counted either way.
class Port {
public:
    void read(Stack& from) { from_ = &from; }
    void given() { from_ = nullptr; }
    void keep(std::vector<Decision>* in) { kept_ = in; }
    int code(int bit, int chance)
    {
        const auto p = static_cast<std::uint32_t>(chance);
        if (from_ != nullptr)
            bit = from_->pop(p);
        else if (kept_ != nullptr)
            kept_->push_back(p << 1 | static_cast<std::uint32_t>(bit));
        cost_ += costs_.of(bit != 0 ? p : 65536 - p);
        return bit;
    }
    // The cost of the decisions since the last call, in bits with 16 fractional bits.
    std::int64_t cost()
    {
        const std::int64_t c = cost_;
        cost_ = 0;
        return c;
    }

private:
    const Costs& costs_ = Costs::get();
    Stack* from_ = nullptr;
    std::vector<Decision>* kept_ = nullptr;
    std::int64_t cost_ = 0;
};

// The chance that a token is the word coder's: from what each coder paid
// for the tokens just before, for those after the same class of token, and
// how long the bytes before the token are known from an earlier place. Five
// tables hold the logarithm of the odds, 256 to a factor of e, with 12 more
// bits; weights by the kind of token mix them.
class Choice {
public:
    Choice()
    {
        for (std::vector<std::int32_t>& o : odds_)
            o.assign(8192, 0);
        for (std::array<std::int64_t, 5>& w : weights_)
            w = {26000, 18000, 18000, 18000, 10000};
    }
    // Before a token of `kind` (0 separator, 1 word) that follows one of the
    // class `before`; `matched`, below 32, is how long the bytes before match.
    std::uint32_t before(std::size_t class_before, std::size_t kind, std::size_t matched)
    {
        const auto band = [](std::int64_t v, int by) { return static_cast<std::size_t>(std::clamp<std::int64_t>((v * by >> 16) + 16, 0, 31)); };
        at_ = {band(slow_, 8) * 32 + band(quick_, 3), (class_before & 1023) * 2 + kind, (class_before & 127) * 32 + band(quick_, 3), band(slow_, 8) * 2 + kind,
               matched * 64 + band(slow_, 4) * 2 + kind};
        kind_ = kind;
        std::int64_t z = bias_[kind];
        for (std::size_t j = 0; j < 5; ++j) {
            said_[j] = odds_[j][at_[j]];
            z += weights_[kind][j] * (said_[j] >> 4) >> 12;
        }
        chance_ = chance(z >> 12);
        return chance_;
    }
    // Once the token is known, from what it costs each coder: the chance
    // that it was the word coder's.
    std::uint32_t after(std::int64_t words, std::int64_t bytes)
    {
        const std::int64_t low = std::min(words, bytes);
        const std::uint64_t a = costs_.chance(words - low), b = costs_.chance(bytes - low);
        const std::uint32_t q = known(chance_, a, b);
        const std::int64_t miss = std::int64_t{q} - chance_;
        for (std::size_t j = 0; j < 5; ++j) {
            const std::uint32_t own = chance(said_[j] >> 12);
            std::int64_t& w = weights_[kind_][j];
            w = std::clamp<std::int64_t>(w + ((said_[j] >> 8) * miss >> 17), -65536, 131072);
            odds_[j][at_[j]] =
                static_cast<std::int32_t>(std::clamp<std::int64_t>(said_[j] + (std::int64_t{known(own, a, b)} - own) * 5, -kMostOdds, kMostOdds));
        }
        bias_[kind_] += miss;
        const std::int64_t d = std::clamp<std::int64_t>(bytes - words, -6 * 65536, 6 * 65536);
        slow_ += (d - slow_) / 20;
        quick_ += (d - quick_) * 2 / 5;
        return q;
    }

private:
    static constexpr std::int64_t kMostOdds = std::int64_t{1600} << 12;

    static std::uint32_t chance(std::int64_t odds)
    {
        return static_cast<std::uint32_t>(std::clamp(word_detail::squash16(static_cast<int>(std::clamp<std::int64_t>(odds, -2047, 2047))), 48, 65536 - 48));
    }
    // The chance `p` of the word coder once the token has the chances `a` and `b`, one of them 2^30.
    static std::uint32_t known(std::uint32_t p, std::uint64_t a, std::uint64_t b)
    {
        const std::uint64_t u = p * a, v = (65536 - p) * b;
        return static_cast<std::uint32_t>(std::clamp<std::uint64_t>((u >> 4 << 16) / std::max<std::uint64_t>((u + v) >> 4, 1), 1, 65535));
    }

    const Costs& costs_ = Costs::get();
    std::array<std::vector<std::int32_t>, 5> odds_;
    std::array<std::array<std::int64_t, 5>, 2> weights_{};
    std::array<std::int64_t, 2> bias_{};
    std::array<std::size_t, 5> at_{};
    std::array<std::int64_t, 5> said_{};
    std::size_t kind_ = 0;
    std::uint32_t chance_ = 32768;
    std::int64_t slow_ = 0, quick_ = 0;  // what the bytes cost more than the words lately, in bits with 16 fractional bits
};

template <class... T> constexpr std::uint64_t mixed(T... values)
{
    std::uint64_t h = 0x2545F4914F6CDD1DULL;
    ((h = (h ^ (static_cast<std::uint64_t>(values) + 1)) * 0x9E3779B97F4A7C15ULL, h ^= h >> 29), ...);
    return h;
}

inline constexpr std::size_t kMaxTokenBytes = 32;  // of a word or a separator
inline constexpr int kClassBits = 9;               // of the class of a type that comes first
inline constexpr field_detail::FieldSettings kTokenSettings{
    .contexts = 32, .last_pace = 6, .first_pace = 200, .node_fields = 32, .by_choice = true, .field_in_contexts = false, .refiner_bits = 16, .fine = true, .others = 6, .first_weight = 800, .advised = true};

// The fields of a text and what stood in each the last time: in markup what
// follows a tag, by the tag's name; elsewhere, a line's cells, by how many of
// the separators , ; : = | and tab stand before them in the line.
class Fields {
public:
    static constexpr std::size_t kNames = 65536;

    // After every byte `c`, the last of `text`.
    void follow(const std::vector<std::uint8_t>& text, std::uint8_t c)
    {
        const std::size_t here = text.size();
        if (same_ != 0) {
            held_ = text[same_] == c ? held_ + 1 : 0;
            missed_ += held_ == 0 ? 1 : 0;
            ++same_;
        }
        content_ = mixed(content_, c);
        if (c == '<') {
            name_ = 1;
            in_tag_ = true;
            named_ = false;
        } else if (in_tag_) {
            if (c == '>') {
                in_tag_ = false;
                last_tag_ = here;
                start(name_, here);
            } else if (c == ' ' || c == '\n') {
                named_ = true;
            } else if (!named_) {
                name_ = mixed(name_, c);
            }
        } else if (last_tag_ == 0 || here > last_tag_ + kFarFromTags) {
            if (c == '\n')
                start(kCells + (cell_ = 0), here);
            else if (c == ',' || c == ';' || c == '\t' || c == '|' || c == '=' || c == ':')
                start(kCells + ++cell_, here);
        }
    }
    // Hands to `add` the hashes of eight contexts for the byte that comes, after `c1` and the `two` last bytes.
    template <class Add> void contexts(const std::vector<std::uint8_t>& text, std::uint64_t c1, std::uint64_t two, const Add& add) const
    {
        const std::size_t here = text.size(), length = here - start_;
        const std::uint64_t then = same_ != 0 && same_ < here ? text[same_] + 1u : 0u, after = same_ != 0 && same_ + 1 < here ? text[same_ + 1] : 0u;
        const std::uint64_t trust = std::min(held_, 3u) * 4 + std::min(missed_, 3u);
        add(mixed(field_, content_));
        add(mixed(field_, content_, before_[0]));
        add(mixed(field_, then, trust));
        add(mixed(then, after, c1, trust));
        add(mixed(field_, content_, before_[1]));
        add(mixed(field_, std::min<std::size_t>(length, 30), c1));
        add(mixed(field_, before_[0], length));
        add(mixed(field_, two));
    }

private:
    static constexpr std::uint64_t kCells = 1000;       // the field of the first cell of a line
    static constexpr std::size_t kFarFromTags = 1000;  // bytes after the last tag, from which on lines have cells

    void start(std::uint64_t field, std::size_t here)
    {
        field_ = field;
        before_ = {content_, before_[0]};
        content_ = 0;
        start_ = here;
        std::uint32_t& last = last_[static_cast<std::size_t>(mixed(field) >> 48)];
        same_ = last;
        last = static_cast<std::uint32_t>(here);
        held_ = missed_ = 0;
    }

    std::vector<std::uint32_t> last_ = std::vector<std::uint32_t>(kNames);  // where the content of each field started last
    std::uint64_t field_ = 0, content_ = 0, name_ = 0, cell_ = 0;           // content_: that so far, hashed
    std::array<std::uint64_t, 2> before_{};                                 // the contents of the two fields before
    std::size_t start_ = 0, last_tag_ = 0;
    std::size_t same_ = 0;                  // the same place in this field's last content; 0: none
    std::uint32_t held_ = 0, missed_ = 0;  // how many of the bytes there were these, one after another; how many were not
    bool in_tag_ = false, named_ = false;
};

// The coder of the bytes of tokens. Its text is that of the tokens as they
// are coded: where a space may stand for a line break, the space.
class TokenBytes {
public:
    // `is_word`: whether a byte may stand in a word, else in a separator.
    // `split`: a capital after a small letter starts a word.
    // Tables of 2^bits buckets per context, for a text of `size` bytes. With
    // `numbers`, the rules between the numbers are followed.
    TokenBytes(std::size_t size, int bits, const std::array<bool, 256>& is_word, bool split, Port& port, bool numbers = false)
        : is_word_(is_word), split_(split), model_(bits, Handle{&port, &unseen_}), far_(20, place_bits(size)), middle_(9, place_bits(size)), near_(5, place_bits(size)),
          rules_(numbers ? number_rules::Rules::table_bits(size) : 0)
    {
        text_.reserve(size);
    }

    // Four times the tables make 40 MB of a dictionary 0.6% smaller, but do little for less text.
    static int table_bits(std::size_t size, int scale)
    {
        const int width = static_cast<int>(std::bit_width(size));
        return std::clamp(width - 1, 10, 18 + std::clamp((width - 22) / 2, 0, 2) + std::min(scale, 0));
    }
    static std::uint64_t bytes(std::size_t size, int bits, bool numbers = false)
    {
        return field_detail::FieldModel<false, kTokenSettings, Handle>::bytes(bits) + (std::uint64_t{12} << place_bits(size)) + size +
               number_rules::Rules::bytes(numbers ? number_rules::Rules::table_bits(size) : 0);
    }

    // From here on, before the first token: asks the list `words` (word_list.hpp) what comes next in a word.
    void ask_word_list(const word_list::List& words) { unseen_.set_up(words); }

    // How long the bytes before the token that comes, a word or a separator,
    // are known from an earlier place, below 32; near the most where the
    // rules of numbers are sure of the token.
    std::size_t matched(bool word)
    {
        if (const int sure = rules_.sure(word); sure > 0)
            return sure > 1 ? 31 : 29;
        const std::uint32_t n = std::max({far_.length(), middle_.length(), near_.length()});
        return std::min<std::size_t>(31, static_cast<std::size_t>(std::bit_width(n)) * 3);
    }
    // Codes `token`, a word or a separator; with `reading`, it is what is read.
    void code(bool word, std::string& token, bool reading)
    {
        if (reading)
            token.clear();
        start_ = text_.size();
        const bool asks = word && unseen_.is_set_up();
        const std::size_t place = asks && starts_sentence() ? 1 : 0;
        if (asks)
            unseen_.begin(new_word_, capital_[place] >> 8);
        for (std::size_t part = 0; part < kMaxTokenBytes; ++part) {
            const bool ends = !reading && part == token.size();
            if (asks)
                unseen_.next(kEndValue);
            const int c = step(word, part, ends ? kEnd : reading ? 0 : static_cast<std::uint8_t>(token[part]));
            if (c == kEnd) {
                if (asks)
                    strike(place);
                return;
            }
            if (asks)
                unseen_.follow(static_cast<std::uint32_t>(c));
            if (reading)
                token.push_back(static_cast<char>(static_cast<std::uint8_t>(c)));
        }
    }
    // Codes the class of the token coded last, whose type came for the first time.
    std::uint32_t code_class(bool word, std::uint32_t cls)
    {
        const std::size_t n = text_.size() - start_;
        const auto at = [&](std::size_t back) -> std::uint64_t { return back <= n ? text_[text_.size() - back] | 32u : 0u; };
        std::uint64_t kinds = 0, all = 7;
        for (std::size_t j = start_; j < text_.size(); ++j) {
            kinds |= std::uint64_t{1} << field_detail::class_of(text_[j]);
            all = mixed(all, text_[j]);
        }
        const std::uint64_t first = n > 0 ? text_[start_] : 0, second = n > 1 ? text_[start_ + 1] : 0, before = start_ > 0 ? text_[start_ - 1] : 0;
        const std::uint64_t first_class = n > 0 ? field_detail::class_of(first) : 0;
        const std::uint32_t last = last_told_[word ? 1 : 0];
        std::size_t k = 0;
        const auto add = [&](std::uint64_t h) {
            model_.context[k] = mixed(k + 1, h, word ? 5 : 4);
            ++k;
        };
        add(all);
        add(classes_[1]);
        add(mixed(classes_[0], classes_[1]));
        add(mixed(classes_[1], classes_[3]));
        add(mixed(classes_[1], kinds));
        add(at(1));
        add(mixed(at(1), at(2)));
        add(mixed(at(1), at(2), at(3)));
        add(mixed(kinds, first_class, std::min<std::size_t>(n, 12)));
        add(mixed(classes_[1], at(1), at(2)));
        add(mixed(classes_[0], classes_[1], kinds));
        add(mixed(before, kinds, first_class));
        add(mixed(first, second));
        add(last);
        add(mixed(last, classes_[1]));
        add(mixed(n, first_class, kinds, classes_[1]));
        while (k < model_.context.size())
            add(k);
        model_.expected = {};
        model_.kind = 60;
        model_.choice = static_cast<std::size_t>(kinds & 255);
        cls = model_.code(word ? 15 : 14, kClassBits, cls);
        last_told_[word ? 1 : 0] = cls;
        return cls;
    }
    // After every token: its class.
    void follow(std::uint32_t cls) { classes_ = {cls, classes_[0], classes_[1], classes_[2]}; }

private:
    // The model holds a port of its own by value: this one stands for the shared one.
    struct Handle {
        Port* port;
        word_list::Unseen* unseen;
        int code(int bit, int chance)
        {
            bit = port->code(bit, chance);
            if (unseen->asked())
                unseen->learn(bit, chance);
            return bit;
        }
        word_list::Unseen::Votes advice(std::uint32_t node, int left) { return unseen->asked() ? unseen->votes(node, left) : word_list::Unseen::Votes{}; }
        void finish() {}
    };
    static constexpr int kEnd = 256;
    static constexpr std::size_t kNumberContexts = 28;  // the first of the four contexts that a number takes
    static constexpr std::uint32_t kEndValue = 128, kHighValue = 127;  // of a decision: the token ends; a byte of 127 and more in a word

    // Whether the word that comes starts a sentence or a line.
    bool starts_sentence() const
    {
        std::size_t i = text_.size();
        const std::size_t least = i > kMaxTokenBytes ? i - kMaxTokenBytes : 0;
        while (i > least && text_[i - 1] == ' ')
            --i;
        const std::uint8_t c = i > 0 ? text_[i - 1] : std::uint8_t{'\n'};
        return c == '.' || c == '!' || c == '?' || c == '\n' || c == '"';
    }
    // After a word: strikes it off the list, and learns how often the list has the next one, and how often with a capital.
    void strike(std::size_t place)
    {
        const auto learn = [](std::uint32_t& chance, bool came, int pace) {
            chance = static_cast<std::uint32_t>(static_cast<int>(chance) + (((came ? 65535 : 0) - static_cast<int>(chance)) >> pace));
        };
        const bool capital = start_ < text_.size() && text_[start_] >= 'A' && text_[start_] <= 'Z', fresh = unseen_.strike();
        learn(new_word_, fresh, 8);
        new_word_ = std::max(new_word_, 256u);
        if (fresh) {
            learn(capital_[place], capital, 6);
            capital_[place] = std::clamp(capital_[place], 256u, 65535u - 256u);
        }
    }

    static int place_bits(std::size_t size) { return std::clamp(static_cast<int>(std::bit_width(size)), 12, 22); }

    // One step: a byte of the token, or kEnd.
    int step(bool word, std::size_t part, int now)
    {
        const std::size_t i = text_.size();
        const auto at = [&](std::size_t back) -> std::uint64_t { return i >= back ? text_[i - back] : 0u; };
        const std::uint64_t c1 = at(1), c2 = at(2), two = c1 | c2 << 8, three = two | at(3) << 16, four = three | at(4) << 24;
        const std::size_t column = i - line_, above = line_before_ + column;
        const bool has_above = above < line_;
        const std::uint64_t up = has_above ? text_[above] : 10u, up_before = has_above && column > 0 ? text_[above - 1] : 0u;
        const std::uint64_t state = (word ? 2u : 0u) + (part == 0 ? 1u : 0u);
        std::size_t k = 0;
        const auto add = [&](std::uint64_t h) {
            model_.context[k] = mixed(k + 1, h, state);
            ++k;
        };
        add(0);
        add(c1);
        add(two);
        add(three);
        add(four);
        add(mixed(four, at(5), at(6)));
        add(mixed(word_, c1));
        add(mixed(word_, words_[0], words_[1]));
        add(mixed(word_, separator_, words_[0], words_[1], words_[2]));
        add(mixed(word_, separator_, separator_before_));
        add(mixed(word_, first_of_line_, column == 0));
        add(mixed(up, up_before, c1));
        add(mixed(std::min<std::size_t>(column, 200), c1, indent_before_));
        add(mixed(word_, c1, classes_[0], classes_[1]));
        add(mixed(word_, separator_, open_));
        add(mixed(letters_, words_[0], field_detail::class_of(c1)));
        add(kinds_ & 0x3FFFFFFF);
        add(mixed(kinds_ & 0x7FFF, c1, c2));
        add(mixed(kinds_ & 0x3FFFF, first_byte_));
        add(mixed(after_one_[c1], c1));
        add(mixed(after_two_[c1 | c2 << 8], c1));
        add(mixed(word_, separators_));
        add(mixed(first_byte_, up, c1, word_ == 0));
        add(mixed(separators_, separator_));
        fields_.contexts(text_, c1, two, add);
        model_.expected = {};
        std::uint32_t longest = 0, first = 0;  // the longest match, and what the first one expects, plus one
        std::size_t e = 0;
        for (const field_detail::Match* m : {&far_, &middle_, &near_}) {
            if (m->found()) {
                const std::uint8_t c = text_[m->place()];
                const bool goes_on = is_word_[c] == word && !(split_ && word && part > 0 && c >= 'A' && c <= 'Z' && c1 >= 'a' && c1 <= 'z');
                model_.expected[e] = {goes_on ? std::min<std::uint32_t>(c, kHighValue) : kEndValue, m->trust()};
                longest = std::max(longest, m->length());
                if (first == 0)
                    first = model_.expected[e].value + 1;
            }
            ++e;
        }
        {
            const std::array<number_rules::Rules::Says, 2> told = rules_.says(word && part == 0);
            if (rules_.active(word && part == 0)) {
                const std::array<std::uint64_t, 4> of_number = rules_.contexts();
                for (std::size_t q = 0; q < of_number.size(); ++q)
                    model_.context[kNumberContexts + q] = mixed(q + 100, of_number[q], state);
            }
            for (std::size_t q = 0; q < told.size(); ++q) {
                if (told[q].trust < 0 || (told[q].byte == 0 && !word))
                    continue;
                const auto expected = static_cast<std::uint8_t>(told[q].byte);
                model_.expected[3 + q] = {expected != 0 && is_word_[expected] == word ? expected : kEndValue, told[q].trust};
                if (q == 0 && told[q].trust >= 16)
                    first = model_.expected[3].value + 1;
            }
        }
        model_.kind = (longest == 0 ? 0u : std::min(15u, 1 + std::min(longest, 32u) / 3)) * 4 + std::min<std::size_t>(part, 3);
        model_.choice = static_cast<std::size_t>(c1);
        const std::size_t starts = part == 0 ? 1 : 0, of_word = word ? 1 : 0;
        model_.others = {static_cast<std::size_t>(c2) + 256 * starts + 512 * of_word,
                         first * std::size_t{4} + std::min(longest / 8, 3u) + 1024 * starts,
                         static_cast<std::size_t>(kinds_ & 0x7FF),
                         std::min<std::size_t>(column, 127) * 8 + std::min<std::size_t>(part, 7),
                         classes_[0] & 2047,
                         static_cast<std::size_t>(up) * 2 + of_word};
        const std::size_t field = (word ? 16u : 0u) + field_detail::class_of(c1) * 2 + (part > 1 ? 1u : 0u);
        std::uint32_t c = model_.template code<true>(field, 8, now == kEnd ? kEndValue : std::min(static_cast<std::uint32_t>(now), kHighValue));
        if (c == kEndValue)
            return kEnd;
        if (word && c == kHighValue) {
            for (std::uint64_t& h : model_.context)
                h = mixed(h, 77);
            model_.expected = {};
            unseen_.pass();
            c = 128 | model_.code(field, 7, static_cast<std::uint32_t>(now) & 127);
        }
        follow_byte(static_cast<std::uint8_t>(c));
        return static_cast<int>(c);
    }
    // Letters small and large, digits, spaces, line ends, brackets, marks of a sentence, all others.
    static std::uint64_t kind_of(std::uint8_t c)
    {
        switch (c) {
        case ' ': case '\t': return 3;
        case '\n': case '\r': return 4;
        case '(': case ')': case '<': case '>': case '{': case '}': case '[': case ']': return 5;
        case '.': case ',': case ';': case ':': case '"': case '\'': return 6;
        default: return c >= 'a' && c <= 'z' ? 0 : c >= 'A' && c <= 'Z' ? 1 : c >= '0' && c <= '9' ? 2 : 7;
        }
    }
    void follow_byte(std::uint8_t c)
    {
        kinds_ = kinds_ << 3 | kind_of(c);
        if (!text_.empty()) {
            const std::size_t c1 = text_.back(), c2 = text_.size() > 1 ? text_[text_.size() - 2] : 0;
            after_one_[c1] = after_one_[c1] << 8 | c;
            after_two_[c1 | c2 << 8] = static_cast<std::uint16_t>(after_two_[c1 | c2 << 8] << 8 | c);
            if (c1 == '\n' || (c1 == ' ' && first_byte_ == ' '))
                first_byte_ = c;
        }
        if (is_word_[c] || c == '_') {
            word_ = mixed(word_, c);
            letters_ = mixed(letters_, c | 32);
        } else {
            if (word_ != 0) {
                words_ = {word_, words_[0], words_[1]};
                if (leading_) {
                    first_of_line_ = word_;
                    leading_ = false;
                }
                word_ = letters_ = 0;
                separators_ = mixed(separator_, separator_before_);
                separator_before_ = separator_;
                separator_ = 0;
            }
            separator_ = separator_ * 0x2F0B4C47u + c + 1;
            if (c == '(' || c == '{' || c == '[' || c == '<' || c == '"')
                open_ = open_ * 16 + (c & 15) + 1;
            else if (c == ')' || c == '}' || c == ']' || c == '>')
                open_ /= 16;
        }
        text_.push_back(c);
        rules_.follow(c);
        fields_.follow(text_, c);
        const std::size_t here = text_.size();
        if (c == '\n') {
            line_before_ = line_;
            line_ = here;
            indent_before_ = indent_;
            indent_ = 0;
            leading_ = true;
        } else if (leading_ && (c == ' ' || c == '\t')) {
            ++indent_;
        }
        far_.next(text_.data(), here);
        middle_.next(text_.data(), here);
        near_.next(text_.data(), here);
    }

    std::array<bool, 256> is_word_;
    bool split_;
    word_list::Unseen unseen_;
    std::uint32_t new_word_ = 3277;                        // the chance, of 65536, that a word is one of the list that has not come
    std::array<std::uint32_t, 2> capital_{13107, 52429};  // that such a word starts with a capital letter: inside a sentence, at its start
    field_detail::FieldModel<false, kTokenSettings, Handle> model_;
    std::vector<std::uint8_t> text_;
    field_detail::Match far_, middle_, near_;
    std::uint64_t word_ = 0, letters_ = 0;      // of the word so far, and with its letters all small
    std::array<std::uint64_t, 3> words_{};      // before it
    std::uint64_t first_of_line_ = 0, open_ = 0;  // the first word of the line; the open brackets
    std::uint32_t separator_ = 0, separator_before_ = 0, indent_ = 0, indent_before_ = 0;
    Fields fields_;
    number_rules::Rules rules_;
    std::uint64_t separators_ = 0;                // the last two, hashed
    std::uint64_t kinds_ = 0;                     // kind_of the last bytes, the latest lowest
    std::uint64_t first_byte_ = 0;                // of the line, or the first that is no space
    std::vector<std::uint32_t> after_one_ = std::vector<std::uint32_t>(256);     // the last four bytes that followed a byte
    std::vector<std::uint16_t> after_two_ = std::vector<std::uint16_t>(65536);  // and the last two that followed two
    std::size_t line_ = 0, line_before_ = 0, start_ = 0;  // where the line, the one before and the token start
    bool leading_ = true;
    std::array<std::uint32_t, 4> classes_{0xffff, 0xffff, 0xffff, 0xffff};  // of the tokens before
    std::array<std::uint32_t, 2> last_told_{};
};

// A new block starts at the first token after this many bytes of text.
inline constexpr std::size_t kBlockBytes = std::size_t{1} << 18;

}  // namespace mixing_detail
}  // namespace flz::detail
