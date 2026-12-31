// What the name of a C++ function says of it, as the compilers for Alpha
// processors write such names: its class, and the types of its arguments,
// which are passed in the registers 16 to 21 or, as floating-point numbers,
// in the floating-point registers of these numbers.
//
//   method__13ClassOfNamesXArguments      of a class
//   method__C13ClassOfNamesXArguments     of a constant object of it
//   method__Q15Outer5InnerXArguments      of a class inside of 1 to 9 others
//   name__XArguments                      of none
//
// An argument is any of P (pointer), R (reference), C, U, S and V (constant,
// unsigned, signed, volatile) and then the length and the name of a class, a
// letter for a type of the language, or X, the arguments of a function, _ and
// what it returns. All of it is read once from the front, and of longer names
// the first kLongest characters only.
#pragma once

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <string_view>

#include "decision_coding.hpp"

namespace flz::detail {
namespace instruction_detail {

inline constexpr std::uint32_t kArguments = 6;  // that are passed in registers

struct AlphaSignature {
    std::uint32_t method = 0;                       // a number for the name without that of the class; 0: nothing is known
    std::uint32_t owner = 0;                        // one for the class, 0: none
    std::array<std::uint32_t, kArguments> types{};  // of the arguments, the first of which is the object of a method; a pointer or a reference to a class is as the class
    std::uint8_t count = 0;                         // of the arguments in registers
    std::uint8_t floating = 0;                      // a bit for each that is a floating-point number
    bool complete = false;                          // the name tells all arguments
};

class SignatureReader {
public:
    static constexpr std::size_t kLongest = 512;

    explicit SignatureReader(std::string_view name) : name_(name.substr(0, kLongest)) {}

    AlphaSignature read()
    {
        AlphaSignature s;
        s.method = number_of(name_);
        const std::size_t cut = find_class(s);
        if (cut == name_.size())
            return s;
        s.method = number_of(name_.substr(0, cut)) * 31 + number_of(name_.substr(at_));
        if (s.owner != 0)
            add(s, s.owner, false);
        if (letter() == 'X') {
            s.complete = true;
            ++at_;
            while (at_ < name_.size() && argument(s)) {
            }
        }
        return s;
    }

private:
    // A number for `text`, never 0.
    static std::uint32_t number_of(std::string_view text)
    {
        std::uint64_t h = text.size() + 1;
        for (const char c : text)
            h = (h ^ static_cast<std::uint8_t>(c)) * 0x100000001B3u;
        return static_cast<std::uint32_t>(word_detail::mix(h)) | 1;
    }
    static void add(AlphaSignature& s, std::uint32_t type, bool floating)
    {
        if (s.count == kArguments)
            return;
        s.types[s.count] = type;
        s.floating = static_cast<std::uint8_t>(s.floating | (floating ? 1u << s.count : 0u));
        ++s.count;
    }
    char letter() const { return at_ < name_.size() ? name_[at_] : '\0'; }
    bool digit() const { return letter() >= '0' && letter() <= '9'; }

    // Where the name of the function itself ends: at the first __ that a class
    // or X follows, which at_ is behind then; the end where there is none.
    std::size_t find_class(AlphaSignature& s)
    {
        for (std::size_t cut = name_.find("__", 1); cut != std::string_view::npos; cut = name_.find("__", cut + 1)) {
            at_ = cut + 2;
            if (letter() == 'X')
                return cut;
            at_ += letter() == 'C' ? 1 : 0;
            const std::size_t from = at_;
            if (class_name()) {
                s.owner = number_of(name_.substr(from, at_ - from));
                return cut;
            }
        }
        return name_.size();
    }
    // Reads a length and a name of so many characters. False, and nothing is
    // read, where there is none.
    bool plain_name()
    {
        const std::size_t from = at_;
        std::size_t length = 0;
        for (; digit() && length < kLongest; ++at_)
            length = length * 10 + static_cast<std::size_t>(letter() - '0');
        if (length != 0 && length <= name_.size() - at_) {
            at_ += length;
            return true;
        }
        at_ = from;
        return false;
    }
    // The same, or Q, how many classes the class lies in, their names and its own.
    bool class_name()
    {
        if (letter() != 'Q')
            return plain_name();
        const std::size_t from = at_++;
        if (digit() && letter() != '0') {
            int left = letter() - '0' + 1;
            ++at_;
            while (left > 0 && plain_name())
                --left;
            if (left == 0)
                return true;
        }
        at_ = from;
        return false;
    }
    // Reads what stands before a type; whether it makes a pointer or a reference of it.
    bool pointer()
    {
        bool found = false;
        for (; at_ < name_.size() && std::string_view("PRCUSV").find(name_[at_]) != std::string_view::npos; ++at_)
            found = found || name_[at_] == 'P' || name_[at_] == 'R';
        return found;
    }
    // Reads one more argument; false when there is none.
    bool argument(AlphaSignature& s)
    {
        const std::size_t from = at_;
        const bool points = pointer();
        const std::size_t type = at_;
        if (type == name_.size())
            return false;
        if (class_name()) {
            add(s, number_of(name_.substr(type, at_ - type)), false);
        } else if (letter() == 'X') {
            function();
            add(s, number_of("function"), false);
        } else {
            const char c = name_[at_++];
            if (c == 'v' && !points)
                return false;
            add(s, number_of(name_.substr(from, at_ - from)), !points && (c == 'f' || c == 'd'));
        }
        return true;
    }
    // Reads the arguments of a function, which may be functions themselves, and what it returns.
    void function()
    {
        std::size_t open = 0;
        while (at_ < name_.size()) {
            if (class_name())
                continue;
            const char c = name_[at_++];
            if (c == 'X')
                ++open;
            else if (c == '_' && --open == 0)
                break;
        }
        pointer();
        if (!class_name() && at_ < name_.size())
            ++at_;
    }

    std::string_view name_;
    std::size_t at_ = 0;
};

}  // namespace instruction_detail
}  // namespace flz::detail
