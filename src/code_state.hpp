// What a reader of source code knows at a place in it: whether it is code, a
// comment or a string; the function whose arguments are being written, and
// which of them; the type of the object whose field comes, from the last
// declaration of its name. For languages with braces like C; in other text
// the state says little and does no harm.
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace flz::detail {
namespace mixing_detail {

class CodeState {
public:
    static constexpr std::uint64_t kBytes = 2 * 65536 * sizeof(std::uint64_t);  // of memory

    enum class Mode : std::uint8_t { kCode, kBlockComment, kLineComment, kString, kCharacter, kDirective };

    Mode mode() const { return mode_; }
    // How deep in brackets of this statement, at most 3.
    std::size_t depth() const { return depth_ < 3 ? depth_ : 3; }
    // What stands right before: 0 nothing told, 1 a name, 2 a field access, 3 an opening bracket or a comma, 4 the end of a statement, 5 an operator.
    std::size_t before() const { return before_; }
    bool in_field() const { return before_ == 2 || (name_ != 0 && field_of_ != 0); }
    // The type of the object whose field comes or is being written, or its name where no declaration was seen.
    std::uint64_t object() const { return field_of_; }
    // The call that the place is in, with the number of its argument.
    std::uint64_t call() const { return depth_ == 0 ? 0 : hashed(calls_[(depth_ - 1) & 31].name, calls_[(depth_ - 1) & 31].argument); }
    // The type a declaration gave the last whole name.
    std::uint64_t type_before() const { return last_type_; }
    std::uint64_t statement() const { return first_name_; }
    // The type of a name that fits here: that of the last name given at this place of the same call, or of the name on the other side of an operator; 0 where nothing tells.
    std::uint64_t wanted() const
    {
        if (before_ == 3 && depth_ > 0)
            return wanted_[place(call())];
        return before_ == 5 ? side_type_ : 0;
    }
    // Of the last whole name: whether it was declared there, and its type.
    bool just_declared() const { return just_declared_; }
    std::uint64_t type_of_last() const { return last_type_; }
    // Of the name that stands right before, or is being written: its type.
    std::uint64_t type_of_current() const { return name_ != 0 ? types_[place(name_)] : last_type_; }

    void follow(std::uint8_t c)
    {
        const std::uint8_t p = last_;
        last_ = c;
        switch (mode_) {
        case Mode::kBlockComment:
            if (c == '/' && p == '*')
                mode_ = Mode::kCode;
            return;
        case Mode::kLineComment:
            if (c == '\n' && p != '\\')
                mode_ = Mode::kCode;
            return;
        case Mode::kString:
        case Mode::kCharacter:
            if (escaped_)
                escaped_ = false;
            else if (c == '\\')
                escaped_ = true;
            else if (c == (mode_ == Mode::kString ? '"' : '\'') || c == '\n')
                mode_ = Mode::kCode;
            return;
        case Mode::kDirective:
            if (c == '\n' && p != '\\') {
                mode_ = Mode::kCode;
                end_statement();
            }
            if (c == '*' && p == '/')
                mode_ = Mode::kBlockComment;
            return;
        case Mode::kCode:
            break;
        }
        const bool letter = (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || c == '_' || (c >= '0' && c <= '9');
        if (letter) {
            if (name_ == 0 && before_ != 2)
                field_of_ = 0;
            name_ = hashed(name_, c);
            before_ = 1;
            line_ = false;
            return;
        }
        if (name_ != 0)
            end_name(c);
        switch (c) {
        case ' ':
        case '\t':
            return;
        case '\n':
            line_ = true;
            return;
        case '*':
            if (p == '/') {
                mode_ = Mode::kBlockComment;
                return;
            }
            ++stars_;
            before_ = 5;
            return;
        case '/':
            if (p == '/')
                mode_ = Mode::kLineComment;
            return;
        case '"':
            mode_ = Mode::kString;
            before_ = 5;
            break;
        case '\'':
            mode_ = Mode::kCharacter;
            before_ = 5;
            break;
        case '#':
            if (line_)
                mode_ = Mode::kDirective;
            break;
        case '(':
        case '[':
            calls_[depth_ & 31] = {c == '(' ? last_name_ : 1, 0};
            argument_starts_ = true;
            ++depth_;
            before_ = 3;
            break;
        case ')':
        case ']':
            if (depth_ > 0)
                --depth_;
            before_ = 1;
            last_name_ = 0;
            earlier_name_ = 0;
            return;
        case ',':
            if (depth_ > 0)
                ++calls_[(depth_ - 1) & 31].argument;
            before_ = 3;
            argument_starts_ = true;
            if (depth_ == 0 && declares_ != 0) {  // int a, b
                earlier_name_ = declares_;
                last_name_ = 0;
                stars_ = 0;
                return;
            }
            break;
        case '.':
            field_of_ = object_of_last();
            before_ = 2;
            return;
        case '>':
            if (p == '-') {
                field_of_ = object_of_last();
                before_ = 2;
                return;
            }
            before_ = 5;
            break;
        case '-':
            return;
        case ';':
        case '{':
        case '}':
            end_statement();
            return;
        default:
            before_ = 5;
            break;
        }
        earlier_name_ = last_name_ = 0;
        stars_ = 0;
    }

private:
    struct Call {
        std::uint64_t name = 0;
        std::uint32_t argument = 0;
    };
    static std::uint64_t hashed(std::uint64_t h, std::uint64_t v)
    {
        h = (h ^ (v + 1)) * 0x9E3779B97F4A7C15ULL;
        return h ^ h >> 29;
    }
    static std::size_t place(std::uint64_t name) { return static_cast<std::size_t>(name >> 48); }
    std::uint64_t object_of_last() const { return last_type_ != 0 ? last_type_ : last_name_ != 0 ? hashed(last_name_, 77) : 5; }

    // A name ended before `c`: after another name with only spaces and stars between, it is declared of that type.
    void end_name(std::uint8_t c)
    {
        const std::uint64_t name = name_;
        name_ = 0;
        if (first_name_ == 0)
            first_name_ = name;
        just_declared_ = (last_name_ != 0 && !is_word(last_name_) && c != '(') || earlier_name_ != 0;
        const bool starts_argument = argument_starts_;
        argument_starts_ = false;
        if (last_name_ != 0 && !is_word(last_name_) && c != '(') {
            types_[place(name)] = last_name_;
            if (depth_ == 0)
                declares_ = last_name_;
        } else if (earlier_name_ != 0) {
            types_[place(name)] = earlier_name_;
        }
        earlier_name_ = 0;
        last_name_ = name;
        last_type_ = types_[place(name)];
        if (starts_argument && depth_ > 0 && last_type_ != 0)
            wanted_[place(call())] = last_type_;
        side_type_ = last_type_;
        stars_ = 0;
    }
    static bool is_word(std::uint64_t name)
    {
        static const std::array<std::uint64_t, 10> words = [] {
            const std::array<const char*, 10> names{"return", "else", "goto", "case", "struct", "union", "enum", "const", "static", "extern"};
            std::array<std::uint64_t, 10> h{};
            for (std::size_t i = 0; i < names.size(); ++i)
                for (const char* s = names[i]; *s != 0; ++s)
                    h[i] = hashed(h[i], static_cast<std::uint8_t>(*s));
            return h;
        }();
        for (const std::uint64_t w : words)
            if (w == name)
                return true;
        return false;
    }
    void end_statement()
    {
        depth_ = 0;
        before_ = 4;
        first_name_ = last_name_ = earlier_name_ = last_type_ = declares_ = field_of_ = side_type_ = 0;
        argument_starts_ = false;
        stars_ = 0;
        line_ = true;
    }

    Mode mode_ = Mode::kCode;
    bool escaped_ = false, line_ = true;
    std::uint8_t last_ = 0;
    std::size_t depth_ = 0, before_ = 0, stars_ = 0;
    std::uint64_t name_ = 0, last_name_ = 0, earlier_name_ = 0, last_type_ = 0, field_of_ = 0, first_name_ = 0, declares_ = 0, side_type_ = 0;
    bool just_declared_ = false, argument_starts_ = false;
    std::vector<std::uint64_t> wanted_ = std::vector<std::uint64_t>(65536);  // the type at an argument of a call
    std::array<Call, 32> calls_{};
    std::vector<std::uint64_t> types_ = std::vector<std::uint64_t>(65536);  // of the name last declared, by its hash
};

}  // namespace mixing_detail
}  // namespace flz::detail
