// The shape of source code: what kind of thing follows what, whatever the
// names. As the codes of machine instructions follow from the codes before
// them rather than from the registers, the brackets, operators, line ends and
// keywords of a program follow from the pattern of the statement so far, with
// every name that is no keyword, every number and every string as one sign
// each. For languages written like C; in other text the shape says little.
#pragma once

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>

namespace flz::detail {
namespace mixing_detail {

class CodeShape {
public:
    // The last two, three, five and eight signs.
    std::uint64_t last(std::size_t which) const { return lasts_[which]; }
    // The statement so far, the one before, and the word that opened the block around it.
    std::uint64_t statement() const { return statement_; }
    std::uint64_t statement_before() const { return before_; }
    std::uint64_t block() const { return blocks_[depth_ & 63].opened; }
    // How far in the lines at this depth of blocks start, and whether the statement is one that a line without braces goes with.
    std::uint64_t indent() const { return static_cast<std::uint64_t>(blocks_[depth_ & 63].indent) * 4 + (after_condition_ ? 2 : 0) + (statement_ == 0 ? 1 : 0); }
    std::uint64_t brackets() const { return brackets_; }
    // The blanks since the last sign.
    std::uint64_t blanks() const { return blanks_; }

    // Where the next byte stands: in code, in a comment, or in a string or a character.
    enum class Where : std::uint8_t { kCode, kComment, kString };

    // Whether the text of late is a program: one sign of 16 or more is one that programs are full of.
    bool in_program() const { return of_code_ >= 4096; }
    // The word that may have ended before the byte that comes, as a sign; 0: none.
    std::uint64_t word_as_sign() const { return word_ == 0 ? 0 : sign_of_word(); }

    // Reads the next byte.
    void follow(std::uint8_t c, Where where)
    {
        if (slash_) {  // of a division, or the start of a comment, which is no sign
            slash_ = false;
            if (where != Where::kComment)
                sign('/');
        }
        if (where != Where::kCode) {
            if (word_ != 0)
                end_word();
            if (where == Where::kString && last_ != Where::kString)
                sign('"');
            last_ = where;
            return;
        }
        last_ = where;
        if (c == '/') {
            if (word_ != 0)
                end_word();
            slash_ = true;
            return;
        }
        if ((c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || c == '_' || (c >= '0' && c <= '9')) {
            if (word_ == 0) {
                number_ = c >= '0' && c <= '9';
                start_line();
            }
            word_ = hashed(word_, c);
            return;
        }
        if (word_ != 0)
            end_word();
        if (c == '\n') {
            column_ = 0;
            line_ = true;
            blanks_ = hashed(blanks_, c);
            return;
        }
        if (c == ' ' || c == '\t') {
            if (line_)
                ++column_;
            blanks_ = hashed(blanks_, c);
            return;
        }
        start_line();
        sign(c);
        if (c == '(' || c == '[') {
            brackets_ = brackets_ * 4 + (c == '(' ? 1 : 2);
        } else if (c == ')' || c == ']') {
            brackets_ /= 4;
            if (brackets_ == 0 && conditional_)
                after_condition_ = true;
        } else if (c == '{' || c == '}' || (c == ';' && brackets_ == 0)) {
            if (c == '{') {
                ++depth_;
                blocks_[depth_ & 63] = {hashed(opened_by_, 3), static_cast<std::uint32_t>(column_of_line_ + 1)};
            } else if (c == '}' && depth_ > 0) {
                --depth_;
            }
            end_statement();
        }
    }

    // A directive ended with its line.
    void end_directive() { end_statement(); }

private:
    void end_statement()
    {
        before_ = statement_;
        statement_ = 0;
        brackets_ = 0;
        opened_by_ = 0;
        conditional_ = after_condition_ = false;
    }
    struct Block {
        std::uint64_t opened = 0;
        std::uint32_t indent = 0;
    };
    static constexpr std::uint64_t hashed(std::uint64_t h, std::uint64_t v)
    {
        h = (h ^ (v + 1)) * 0x9E3779B97F4A7C15ULL;
        return h ^ h >> 29;
    }
    static constexpr std::uint64_t of_word(const char* s)
    {
        std::uint64_t h = 0;
        for (; *s != 0; ++s)
            h = hashed(h, static_cast<std::uint8_t>(*s));
        return h;
    }
    // The number of a keyword, from 1; 0 for any other word.
    static std::uint64_t keyword(std::uint64_t word)
    {
        static constexpr std::array<const char*, 48> names{"if", "for", "while", "switch", "else", "do", "case", "default", "return", "break", "continue", "goto", "sizeof", "struct", "union", "enum",
            "static", "extern", "const", "unsigned", "signed", "int", "char", "long", "short", "void", "float", "double", "typedef", "class", "public", "private", "new", "delete", "this", "try",
            "catch", "throw", "import", "def", "elif", "function", "var", "let", "in", "not", "and", "or"};
        static constexpr std::array<std::uint64_t, 48> hashes = [] {
            std::array<std::uint64_t, 48> h{};
            for (std::size_t i = 0; i < h.size(); ++i)
                h[i] = of_word(names[i]);
            return h;
        }();
        const auto at = std::find(hashes.begin(), hashes.end(), word);
        return at == hashes.end() ? 0 : static_cast<std::uint64_t>(at - hashes.begin()) + 1;
    }
    void start_line()
    {
        if (!line_)
            return;
        line_ = false;
        column_of_line_ = column_;
        if (statement_ == 0)
            blocks_[depth_ & 63].indent = static_cast<std::uint32_t>(column_);
    }
    void end_word()
    {
        const std::uint64_t of = sign_of_word(), k = of < 257 + 64 ? of - 256 : 0;
        word_ = 0;
        if (k != 0 && opened_by_ == 0)
            opened_by_ = k;
        if (k >= 1 && k <= 4)
            conditional_ = true;
        if (k == 5 || k == 6)
            after_condition_ = true;
        sign(of);
    }
    std::uint64_t sign_of_word() const
    {
        const std::uint64_t k = number_ ? 0 : keyword(word_);
        return k != 0 ? 256 + k : number_ ? 257 + 64 : 258 + 64;
    }
    void sign(std::uint64_t s)
    {
        const bool of_code = s == ';' || s == '{' || s == '}' || s == '(' || s == ')' || s == '=' || s == '[' || s == ']' || s == '*' || s == '&' || s == '#';
        of_code_ = static_cast<std::uint32_t>(static_cast<int>(of_code_) + (((of_code ? 65535 : 0) - static_cast<int>(of_code_)) >> 6));
        blanks_ = 0;
        statement_ = hashed(statement_, s);
        for (std::size_t i = signs_.size() - 1; i > 0; --i)
            signs_[i] = signs_[i - 1];
        signs_[0] = s;
        std::uint64_t h = 0;
        for (std::size_t i = 0; i < signs_.size(); ++i) {
            h = hashed(h, signs_[i]);
            if (i == 1)
                lasts_[0] = h;
            else if (i == 2)
                lasts_[1] = h;
            else if (i == 4)
                lasts_[2] = h;
        }
        lasts_[3] = h;
    }

    Where last_ = Where::kCode;
    bool slash_ = false, number_ = false, line_ = true, conditional_ = false, after_condition_ = false;
    std::size_t depth_ = 0, column_ = 0, column_of_line_ = 0;
    std::uint64_t word_ = 0, blanks_ = 0, statement_ = 0, before_ = 0, brackets_ = 0, opened_by_ = 0;
    std::uint32_t of_code_ = 0;  // how many of the signs of late are those of programs, of 65536
    std::array<std::uint64_t, 8> signs_{};
    std::array<std::uint64_t, 4> lasts_{};
    std::array<Block, 64> blocks_{};
};

}  // namespace mixing_detail
}  // namespace flz::detail
