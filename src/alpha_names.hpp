// The names of the symbols (.dynstr) of ECOFF programs for Alpha processors,
// byte by byte, by a model that knows the parts of C++ names as the compilers
// of these systems write them:
// method__13ClassOfNamesXArguments. A name's class is expected to be that of
// the name before, its arguments those of the last name with the same method,
// and a method the one that followed the method before the last time. Any bytes
// may stand in the section: a name ends at a zero.
#pragma once

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <span>
#include <type_traits>
#include <vector>

#include "field_model.hpp"
#include "page_memory.hpp"

namespace flz::detail {
namespace alpha_name_detail {

using field_detail::FieldModel;
using field_detail::FieldSettings;
using field_detail::Match;
using word_detail::hash;

inline constexpr FieldSettings kSettings{.contexts = 40,
                                         .last_pace = 6,
                                         .node_fields = 1,
                                         .by_choice = true,
                                         .field_in_contexts = false,
                                         .refiner_bits = 16,
                                         .fine = true,
                                         .others = 3,
                                         .first_weight = 800,
                                         .at_once = true,
                                         .uncertain = 300,
                                         .promising = 32768};

template <bool kDecode> class NameCoder {
public:
    using Byte = std::conditional_t<kDecode, std::uint8_t, const std::uint8_t>;
    // `size`: the bytes of all sections together.
    NameCoder(std::uint64_t size, std::vector<std::uint8_t>* out, std::span<const std::uint8_t> in)
        : model_(table_bits(size), out, in), far_(20, kPlaceBits), middle_(9, kPlaceBits), near_(5, kPlaceBits), by_method_(std::size_t{1} << kMethodBits),
          by_class_(std::size_t{1} << kMethodBits)
    {
        text_.assign(1, 0);
    }
    // The bytes that it takes for them.
    static constexpr std::uint64_t memory(std::uint64_t size)
    {
        return FieldModel<kDecode, kSettings>::bytes(table_bits(size)) + (std::uint64_t{3 * sizeof(std::uint32_t)} << kPlaceBits) +
               (std::uint64_t{2 * sizeof(Known)} << kMethodBits) + 2 * size;
    }
    static constexpr int table_bits(std::uint64_t size) { return std::clamp(static_cast<int>(std::bit_width(size)) - 4, 10, 17); }
    void code(std::span<Byte> section)
    {
        for (Byte& b : section) {
            set_contexts();
            const std::uint32_t v = model_.code(field_, 8, kDecode ? 0u : b);
            if constexpr (kDecode)
                b = static_cast<std::uint8_t>(v);
            pass(static_cast<std::uint8_t>(v));
        }
    }
    void finish() { model_.finish(); }

private:
    static constexpr int kMethodBits = 18, kPlaceBits = 20;
    enum Part : std::uint8_t { kMethod, kClass, kArguments };
    // What is known of a method, by the hash of its name.
    struct Known {
        std::uint32_t check = 0, arguments = 0, next = 0;  // where its last arguments start, and the name after it
    };
    // A place whose bytes are expected next.
    struct Guess {
        std::uint32_t place = 0, length = 0;
        void start(std::uint32_t at) { place = at, length = 0; }
        void pass(const std::vector<std::uint8_t>& text, std::uint8_t v)
        {
            if (place != 0 && text[place] == v)
                ++place, ++length;
            else
                place = 0;
        }
        int trust() const { return static_cast<int>(std::min<std::uint32_t>(length, 24)); }
    };
    Known& known(std::uint64_t method) { return by_method_[static_cast<std::size_t>(method >> (64 - kMethodBits))]; }

    // After a class: where the class of the name after it starts.
    Known& next_class(std::uint64_t c) { return by_class_[static_cast<std::size_t>(c >> (64 - kMethodBits))]; }

    void set_contexts()
    {
        const std::size_t n = text_.size();
        const auto at = [&](std::size_t back) -> std::uint64_t { return n >= back ? text_[n - back] : 0; };
        const std::uint64_t c1 = at(1), c2 = at(2), c3 = at(3), four = c1 | c2 << 8 | c3 << 16 | at(4) << 24, six = four | at(5) << 32 | at(6) << 40;
        std::size_t k = 0;
        const auto add = [&](std::uint64_t h) {
            model_.context[k] = hash(k, h);
            ++k;
        };
        model_.expected = {};
        std::array<std::uint32_t, 6> value{256, 256, 256, 256, 256, 256};
        const auto expect = [&](std::size_t e, std::size_t place, int trust) {
            value[e] = text_[place];
            for (std::size_t i = 0; i < e; ++i)
                if (value[i] == value[e] && model_.expected[i].trust >= 0)
                    return;
            model_.expected[e] = {value[e], trust};
        };
        if (far_.found())
            expect(0, far_.place(), far_.trust());
        if (class_guess_.place != 0)
            expect(1, class_guess_.place, class_guess_.trust());
        if (part_ == kMethod && above_.place != 0)
            expect(2, above_.place, above_.trust());
        if (part_ != kMethod && arguments_guess_.place != 0)
            expect(2, arguments_guess_.place, arguments_guess_.trust());
        if (next_guess_.place != 0)
            expect(3, next_guess_.place, next_guess_.trust());
        if (middle_.found())
            expect(4, middle_.place(), middle_.trust());
        if (near_.found())
            expect(5, near_.place(), near_.trust());
        std::uint64_t first = 256, trust = 0, found = 0;
        for (std::size_t e = 0; e < 6; ++e)
            if (value[e] != 256) {
                ++found;
                if (first == 256)
                    first = value[e], trust = static_cast<std::uint64_t>(std::max(model_.expected[e].trust, 0)) / 4 + 1;
            }
        const std::uint64_t part = part_, left = std::min<std::uint32_t>(left_, 40);
        add(0);
        add(c1);
        add(c1 | c2 << 8);
        add(four & 0xffffff);
        add(four);
        add(four | at(5) << 32);
        add(six);
        add(hash(six, at(7), at(8)));
        add(name_);
        add(hash(part_text_, part));
        add(hash(part_text_, part, method_));
        add(hash(part_text_, part, last_method_));
        add(hash(part_text_, part, last_class_));
        add(hash(part_text_, part, last_arguments_));
        add(hash(part_text_, part, class_));
        add(hash(token_, part));
        add(hash(token_, token2_));
        add(hash(token_, token2_, token3_));
        add(hash(left, c1));
        add(hash(left, part, c1 | c2 << 8));
        add(hash(counted_, length_));
        add(hash(counted_, left, last_counted_));
        add(hash(token_, left));
        add(hash(first, trust));
        add(hash(first, c1));
        add(hash(first, c1 | c2 << 8));
        add(hash(value[1], value[2], value[3], part));
        add(hash(value[4], value[5], part));
        add(hash(shape_, part));
        add(hash(shape_, part, method_));
        add(hash(value[2], shape_));
        add(hash(value[3], last_method_, part));
        add(hash(part_text_, last_method_, method2_));
        add(hash(c1, c3));
        add(hash(c2, c3));
        add(hash(four & 0xe0e0e0e0, left));
        add(hash(token_, last_counted_));
        add(hash(last_counted_, c1, left));
        add(hash(part_text_, method_, last_arguments_));
        add(hash(token_, class_));
        field_ = part * 8 + (left_ != 0 ? 4 : 0) + (digits_ != 0 ? 2 : 0) + (found != 0 ? 1 : 0);
        model_.kind = static_cast<std::size_t>(found * 8 + trust % 8);
        model_.choice = static_cast<std::size_t>(c1);
        model_.others = {static_cast<std::size_t>(part * 256 + c1), static_cast<std::size_t>(first % 256 * 8 + std::min<std::uint64_t>(trust, 7)),
                         static_cast<std::size_t>(left * 32 + part * 8 + found % 8)};
    }

    void pass(std::uint8_t v)
    {
        for (Guess* const g : {&class_guess_, &arguments_guess_, &next_guess_})
            g->pass(text_, v);
        // The method before goes on beside this one, also after a difference.
        if (above_.place != 0) {
            above_.length = text_[above_.place] == v ? above_.length + 1 : 0;
            above_.place = above_.place + 1 < above_end_ ? above_.place + 1 : 0;
        }
        text_.push_back(v);
        const auto here = static_cast<std::uint32_t>(text_.size());
        far_.next(text_.data(), here);
        middle_.next(text_.data(), here);
        near_.next(text_.data(), here);
        if (v == 0) {
            end_name(here);
            return;
        }
        const bool digit = v >= '0' && v <= '9', capital = v >= 'A' && v <= 'Z';
        const std::uint8_t c1 = text_[here - 2];
        // Words within names: they start at a capital letter after a small one,
        // at a digit and after a line.
        if ((capital && !(c1 >= 'A' && c1 <= 'Z')) || (digit && !(c1 >= '0' && c1 <= '9')) || v == '_' || left_ == 1) {
            token3_ = token2_;
            token2_ = token_;
            token_ = 0;
            if (part_ == kMethod && words_ < kWords) {
                starts_[words_] = here - 1;
                if (above_.length < 2 && words_ < last_words_ && text_[last_starts_[words_]] == v)
                    above_ = {last_starts_[words_] + 1 < above_end_ ? last_starts_[words_] + 1 : 0, 1};
                ++words_;
            }
        }
        token_ = hash(token_, v);
        name_ = hash(name_, v);
        if (part_ == kMethod &&
            ((digit && here - start_ > 2 && text_[start_] == '_' && text_[start_ + 1] == '_') || (c1 == '_' && text_[here - 3] == '_' && here - start_ > 3))) {
            method_ = hash(part_text_, 1);
            enter(kClass, here - 1);
        }
        part_text_ = hash(part_text_, v);
        if (part_ == kMethod && ((v == '_' && c1 == '_' && here - start_ > 2) || hash(part_text_, 1) == last_method_)) {  // a class may follow
            class_guess_.start(last_class_at_);
            if (next_guess_.place == 0 && next_class(last_class_).check == static_cast<std::uint32_t>(last_class_))
                next_guess_.start(next_class(last_class_).next);
        }
        if (left_ != 0) {
            counted_ = hash(counted_, v);
            if (--left_ == 0) {
                last_counted_ = counted_;
                shape_ = hash(shape_, 1);
                if (part_ == kClass && nested_ != 0)
                    --nested_;
                counted_ = 0;
                if (part_ == kClass && nested_ == 0) {
                    class_ = part_text_;
                    enter(kArguments, here);
                }
            }
            return;
        }
        if (digit) {
            if (part_ == kClass && c1 == 'Q') {
                nested_ = static_cast<std::uint32_t>(v - '0');
                return;
            }
            digits_ = std::min<std::uint32_t>(digits_ * 10 + static_cast<std::uint32_t>(v - '0'), 4000);
            return;
        }
        if (digits_ != 0) {  // the first letter of a counted name
            length_ = digits_;
            left_ = part_ != kMethod ? digits_ - 1 : 0;
            digits_ = 0;
            counted_ = hash(0, v);
            if (left_ != 0)
                return;
        }
        shape_ = hash(shape_, v);
        if (part_ == kClass && v != 'C' && v != 'Q' && v != '_')
            enter(kArguments, here - 1);
    }
    void enter(Part part, std::uint32_t at)
    {
        part_ = part;
        part_text_ = 0;
        shape_ = 0;
        if (part == kClass) {
            method_end_ = at;
            nested_ = 1;
            class_at_ = at;
            const Known& m = known(method_);
            if (m.check == static_cast<std::uint32_t>(method_))
                arguments_at_known_ = m.arguments;
            else
                arguments_at_known_ = last_arguments_at_;
        } else {
            arguments_at_ = at;
            arguments_guess_.start(arguments_at_known_);
            if (at < text_.size())
                arguments_guess_.pass(text_, text_[at]);
        }
    }
    void end_name(std::uint32_t here)
    {
        if (part_ == kMethod)
            method_ = hash(part_text_, 1);
        Known& before = known(last_method_);
        if (before.check == static_cast<std::uint32_t>(last_method_))
            before.next = start_;
        Known& m = known(method_);
        if (m.check != static_cast<std::uint32_t>(method_))
            m = {static_cast<std::uint32_t>(method_), 0, 0};
        if (part_ == kArguments)
            m.arguments = last_arguments_at_ = arguments_at_;
        if (class_at_ != 0) {
            last_class_at_ = class_at_;
            if (class_ != last_class_)
                next_class(last_class_) = {static_cast<std::uint32_t>(last_class_), 0, class_at_};
        }
        next_guess_.start(m.next);
        method2_ = last_method_;
        last_method_ = method_;
        last_class_ = class_at_ != 0 ? class_ : last_class_;
        last_arguments_ = part_ == kArguments ? part_text_ : 0;
        above_end_ = method_end_ != 0 ? method_end_ : here - 1;
        above_.start(start_ < above_end_ ? start_ : 0);
        last_starts_ = starts_;
        last_words_ = words_;
        words_ = method_end_ = 0;
        start_ = here;
        part_ = kMethod;
        class_at_ = arguments_at_ = arguments_at_known_ = 0;
        name_ = part_text_ = method_ = class_ = token_ = token2_ = token3_ = counted_ = shape_ = 0;
        left_ = digits_ = nested_ = length_ = 0;
        class_guess_.start(0);
        arguments_guess_.start(0);
    }

    FieldModel<kDecode, kSettings> model_;
    std::vector<std::uint8_t> text_;  // of all sections, after a zero
    Match far_, middle_, near_;
    PageVector<Known> by_method_, by_class_;
    std::size_t field_ = 0;
    // The name at hand.
    std::uint32_t start_ = 1, class_at_ = 0, arguments_at_ = 0, arguments_at_known_ = 0;
    Part part_ = kMethod;
    std::uint64_t name_ = 0, part_text_ = 0, method_ = 0, class_ = 0, token_ = 0, token2_ = 0, token3_ = 0;
    std::uint64_t counted_ = 0, last_counted_ = 0, shape_ = 0;  // letters of the counted name; of the last one; the arguments with a mark for each such name
    std::uint32_t left_ = 0, digits_ = 0, nested_ = 0, length_ = 0;
    Guess class_guess_, arguments_guess_, next_guess_, above_;
    // Where the words of the method start, and of the one before, and where
    // these methods end.
    static constexpr std::size_t kWords = 16;
    std::array<std::uint32_t, kWords> starts_{}, last_starts_{};
    std::size_t words_ = 0, last_words_ = 0;
    std::uint32_t method_end_ = 0, above_end_ = 0;
    // The names before.
    std::uint64_t last_method_ = 0, method2_ = 0, last_class_ = 0, last_arguments_ = 0;
    std::uint32_t last_class_at_ = 0, last_arguments_at_ = 0;
};

}  // namespace alpha_name_detail
}  // namespace flz::detail
