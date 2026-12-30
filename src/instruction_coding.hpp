// Machine code of fixed 32-bit instructions coded as instructions: the
// 64-bit Arm code of today's programs, and the Alpha code of older ones.
//
// An instruction is taken apart into its fields: the operation, the registers
// it reads and writes, a displacement, an immediate, the target of a branch.
// Each field is coded by itself, a bit at a time, the highest first, by a
// model that mixes what sixteen contexts of the field say (FieldModel). What
// the contexts are made of follows the program rather than its bytes:
//
//   - For every register, how the value in it came to be: a hash of the
//     instruction that wrote it alone (`flat`), and one of that and of how the
//     values it read came to be (`deep`), which goes back one more step for
//     Arm, and as far as the last call or the start of the function for Alpha
//     and in the light version for Arm. A displacement from a register is
//     foreseen from where the pointer in it came from. In Arm code a copy
//     keeps the origin of its value, and so does what a function puts on the
//     stack and loads again.
//     After a jump or a return, the registers hold what they did at the
//     branch that leads there.
//   - The heads of the instructions before (the operation without registers
//     and numbers), and those instructions whole, but for what depends on the
//     place they stand at.
//   - The registers written and not read yet, the argument registers set
//     since the last call, the instructions since that call and since the
//     start of the function, and whether a branch leads here.
//
// Beside the contexts, up to six values are handed to the model for a field,
// each with a class of trust, and the model learns how often each class comes
// true: what followed the last places like this one (after the same 20, 8 or
// 3 instructions; the two longer ones stay with their place over single
// differences), the nearest target of the branches before, the low half of
// an address whose page is in the register, and the like. For Arm's code also:
//
//   - What followed the last places where the same was done with other
//     registers, after 5 and 2 instructions (RenamedRepeats). Which register
//     here stands for which there is learned while the place is followed, so
//     that the registers foreseen are those of this place.
//   - The register that plays the part it did when the same was done last: the
//     one used last, the one used before that, and so on (Order).
//   - The next string of the program that no code has named yet (LiteralOrder).
//   - The calls that may throw, from the program's tables for exceptions
//     (CallSites): where they end, and what the registers hold at the landing
//     pads where the code goes on then.
//   - The branches that lead forward inside their function. Such a branch says
//     only that it does; it is then open until the instruction that it leads
//     to. Before each instruction, while branches are open, one decision says
//     whether one of them ends there, and a few more which one. The code there
//     says more of that than the code at the branch does of the distance.
//   - The start of a function by its length, which the next start tells.
//   - The end of the function: what its start put on the stack is taken away
//     again in reverse order, and then the function returns (Ending).
//
// Other targets are coded as places in the program: a call by the number of the
// instruction it leads to, an ADRP by the page, so that all the calls of one
// function are the same number. Where the program's own tables say where its
// functions start (CodeHints), a call in Arm's code is coded by the number of
// the function, and a function begins and ends where they say.
//
// Alpha code reaches its data and the functions of other libraries through a
// table of addresses next to a global pointer (GOT). The tables around the
// code say which name each entry belongs to and where the functions start;
// both are known when the code is unpacked (AlphaSection), so a load through
// the table is known by its name, which is the same in every library, and the
// two instructions that set the global pointer again after each call are
// foreseen exactly.
//
// The code of one input is one range-coded stream; all that the model learns
// in one section serves the next. The models of Arm's code do not start from
// nothing: which contexts to trust they know from other programs
// (instruction_lesson.hpp). The model computes in whole numbers only.
#pragma once

#include <algorithm>
#include <array>
#include <bit>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <memory>
#include <span>
#include <unordered_map>
#include <utility>
#include <vector>

#include "code_hints.hpp"
#include "field_model.hpp"
#include "word_coding.hpp"

namespace flz::detail {
namespace instruction_detail {

using word_detail::hash;

inline constexpr int kMinTableBits = 10, kMaxTableBits = 20;

using field_detail::Expected;
using field_detail::FieldModel;
using field_detail::FieldSettings;

// The model of the instructions: a wide one, and one that takes two thirds of
// its time; and the one of the regions of kind kPrograms, which are read and
// not written (program_coding.hpp).
inline constexpr FieldSettings kWideSettings{.contexts = 32, .by_choice = true, .fine = true, .first_weight = 800};
inline constexpr FieldSettings kInstructionSettings{};
// The same two for Arm's code, which start from what other programs taught.
inline constexpr FieldSettings kWideArmSettings{.contexts = 32, .by_choice = true, .fine = true, .first_weight = 800, .taught = true, .at_once = true};
inline constexpr FieldSettings kArmSettings{.by_choice = true, .fine = true, .first_weight = 1700, .taught = true, .at_once = true};
inline constexpr FieldSettings kFirstSettings{.first_pace = 104, .node_fields = 0, .by_agreeing = false};

// A list of the last few registers written and not read yet, the oldest first.
class Unread {
public:
    void read(std::uint32_t r)
    {
        std::size_t kept = 0;
        for (std::size_t k = 0; k < count_; ++k)
            if (list_[k] != r)
                list_[kept++] = list_[k];
        count_ = kept;
    }
    void wrote(std::uint32_t r)
    {
        read(r);
        if (count_ == list_.size()) {
            std::copy(list_.begin() + 1, list_.end(), list_.begin());
            --count_;
        }
        list_[count_++] = r;
    }
    void clear() { count_ = 0; }
    // A hash of the last three.
    std::uint64_t last() const
    {
        std::uint64_t h = 0;
        for (std::size_t k = 0; k < std::min<std::size_t>(3, count_); ++k)
            h = hash(h, std::uint64_t{list_[count_ - 1 - k]} + 1);
        return h;
    }

private:
    std::array<std::uint32_t, 8> list_{};
    std::size_t count_ = 0;
};

// The places ahead that branches lead to. A full list takes no more.
class Ahead {
public:
    static constexpr std::uint32_t kNone = ~std::uint32_t{0};

    // Drops the places up to `here`; whether one of them was `here`.
    bool reach(std::uint32_t here)
    {
        bool led = false;
        std::size_t kept = 0;
        for (std::size_t k = 0; k < count_; ++k) {
            led = led || list_[k] == here;
            if (list_[k] > here)
                list_[kept++] = list_[k];
        }
        count_ = kept;
        return led;
    }
    void add(std::uint32_t place)
    {
        if (count_ < list_.size() && std::find(list_.begin(), list_.begin() + static_cast<std::ptrdiff_t>(count_), place) == list_.begin() + static_cast<std::ptrdiff_t>(count_))
            list_[count_++] = place;
    }
    std::uint32_t nearest() const
    {
        std::uint32_t n = kNone;
        for (std::size_t k = 0; k < count_; ++k)
            n = std::min(n, list_[k]);
        return n;
    }
    std::size_t count() const { return count_; }
    void clear() { count_ = 0; }

private:
    std::array<std::uint32_t, 64> list_{};
    std::size_t count_ = 0;
};

// What followed the last places like this one: after the same 20, 3 and 8
// instructions. The first and the last stay with a place that was followed
// for 16 instructions or more when one differs.
class Repeats {
public:
    static constexpr std::size_t kSearches = 3;
    static constexpr std::array<std::size_t, kSearches> kNeed{20, 3, 8};

    // With tables for about `instructions` instructions, and room for `most`.
    static constexpr std::uint64_t bytes(std::uint64_t instructions, std::uint64_t most) { return (most + (kSearches << table_bits(instructions))) * sizeof(std::uint32_t); }
    Repeats(std::size_t instructions, std::size_t most) : shift_(64 - table_bits(instructions))
    {
        plain_.reserve(most);
        for (auto& h : heads_)
            h.assign(std::size_t{1} << (64 - shift_), 0);
    }

    // Where the search `q` stands: an instruction coded before, or none.
    bool found(std::size_t q) const { return length_[q] > 0; }
    std::size_t place(std::size_t q) const { return place_[q]; }
    int trust(std::size_t q) const
    {
        const std::uint32_t l = length_[q];
        const std::uint32_t c = l < 4 ? 0 : l < 8 ? 1 : l < 12 ? 2 : l < 16 ? 3 : l < 24 ? 4 : l < 32 ? 5 : l < 64 ? 6 : 7;
        return static_cast<int>(c * 4 + std::min<std::uint32_t>(missed_[q], 3));
    }
    // Before an instruction: looks for a place where none is followed.
    void search()
    {
        const std::size_t here = plain_.size();
        for (std::size_t q = 0; q < kSearches; ++q) {
            const std::size_t c = candidate_[q];
            if (length_[q] != 0 || c == 0)
                continue;
            std::uint32_t l = 0;
            while (l < 48 && c > l && plain_[c - 1 - l] == plain_[here - 1 - l])
                ++l;
            if (l >= kNeed[q]) {
                place_[q] = c;
                length_[q] = l;
                missed_[q] = 0;
            }
        }
    }
    // After it: `plain` is the instruction without what depends on its place.
    void add(std::uint32_t plain)
    {
        plain_.push_back(plain);
        const std::size_t end = plain_.size();
        for (std::size_t q = 0; q < kSearches; ++q) {
            if (length_[q] > 0) {
                if (plain_[place_[q]] == plain) {
                    ++length_[q];
                    ++place_[q];
                    if (missed_[q] != 0 && length_[q] % 16 == 0)
                        --missed_[q];
                } else if (q != 1 && missed_[q] < 8 && length_[q] >= 16) {
                    ++missed_[q];
                    ++place_[q];
                    length_[q] = 4 + length_[q] / 4;
                } else {
                    length_[q] = 0;
                }
            }
            if (end < kNeed[q])
                continue;
            std::uint64_t h = q;
            for (std::size_t k = 1; k <= kNeed[q]; ++k)
                h = (h + plain_[end - k] + 1) * 0x9E3779B97F4A7C15ULL;
            std::uint32_t& head = heads_[q][static_cast<std::size_t>(word_detail::mix(h) >> shift_)];
            candidate_[q] = head;
            head = static_cast<std::uint32_t>(end);
        }
    }

private:
    int shift_;
    static constexpr int table_bits(std::uint64_t instructions) { return std::clamp(static_cast<int>(std::bit_width(instructions)), 10, 22); }

    PageVector<std::uint32_t> plain_;
    std::array<PageVector<std::uint32_t>, kSearches> heads_;
    std::array<std::size_t, kSearches> place_{}, candidate_{};
    std::array<std::uint32_t, kSearches> length_{}, missed_{};
};

// What came last after a context, and how often in a row (up to 7).
class Followers {
public:
    static constexpr std::uint64_t bytes(std::uint64_t instructions) { return std::uint64_t{sizeof(std::uint32_t) + 1} << table_bits(instructions); }
    explicit Followers(std::size_t instructions) : shift_(64 - table_bits(instructions))
    {
        value_.assign(std::size_t{1} << (64 - shift_), 0);
        times_.assign(value_.size(), 0);
    }
    std::uint32_t value(std::uint64_t h) const { return value_[static_cast<std::size_t>(h >> shift_)]; }
    int times(std::uint64_t h) const { return times_[static_cast<std::size_t>(h >> shift_)]; }
    void learn(std::uint64_t h, std::uint32_t v)
    {
        std::uint32_t& value = value_[static_cast<std::size_t>(h >> shift_)];
        std::uint8_t& times = times_[static_cast<std::size_t>(h >> shift_)];
        times = value == v ? static_cast<std::uint8_t>(std::min(times + 1, 7)) : std::uint8_t{0};
        value = v;
    }

private:
    static constexpr int table_bits(std::uint64_t instructions) { return std::clamp(static_cast<int>(std::bit_width(instructions)) - 1, 10, 20); }

    int shift_;
    PageVector<std::uint32_t> value_;
    PageVector<std::uint8_t> times_;
};

// The places in the word of an Arm instruction where registers stand.
inline constexpr std::array<int, 4> kRegisterShifts{0, 5, 10, 16};

// What an instruction does, whatever its registers are. A bit for each of
// kRegisterShifts tells whether a register stands there, and whether it is a
// floating-point (or vector) one.
struct Shape {
    std::uint32_t word = 0;      // the whole instruction; of x86, its registers where Arm has them
    std::uint32_t shape = 0;     // a hash of it without the numbers of its registers and of its place of the stack
    std::uint32_t rough = 0;     // a hash of it without any numbers
    std::uint8_t registers = 0, floating = 0;
    bool on_stack = false;       // it names a place of the stack,
    std::int32_t place = 0;      // so many bytes from the register that it is addressed with
};

// The last place where the same was done as in the last `need` instructions,
// but for the numbers that the hashes `of` them leave out; which register here
// stands for each one there, and how far the places of the stack moved
// between the two. A place followed for long is kept over single differences.
class RenamedRepeats {
public:
    static constexpr std::uint64_t bytes(std::uint64_t instructions) { return std::uint64_t{sizeof(std::uint32_t)} << table_bits(instructions); }
    RenamedRepeats(std::size_t instructions, std::size_t need, std::uint32_t Shape::* of) : of_(of), need_(need), shift_(64 - table_bits(instructions)), heads_(std::size_t{1} << (64 - shift_)) {}

    bool found() const { return length_ > 0; }
    std::size_t place() const { return place_; }
    int trust() const
    {
        const std::uint32_t l = length_;
        const std::uint32_t c = l < 4 ? 0 : l < 6 ? 1 : l < 8 ? 2 : l < 12 ? 3 : l < 16 ? 4 : l < 24 ? 5 : l < 40 ? 6 : 7;
        return static_cast<int>(c * 4 + std::min<std::uint32_t>(missed_, 3));
    }
    // What stands here for the register `r` there.
    std::uint32_t here(std::size_t bank, std::uint32_t r) const { return standing_[bank][r]; }
    // How many bytes further the places of the stack lie here than there.
    std::int32_t moved() const { return moved_; }

    // After an instruction, which is the last of `all`.
    void next(const PageVector<Shape>& all)
    {
        const std::size_t end = all.size();
        if (length_ > 0) {
            if (all[place_].*of_ == all[end - 1].*of_) {
                translate(all[place_], all[end - 1]);
                measure(all[place_], all[end - 1]);
                ++length_;
                ++place_;
                if (missed_ != 0 && length_ % 16 == 0)
                    --missed_;
            } else if (missed_ < 8 && length_ >= 12) {
                measure(all[place_], all[end - 1]);
                ++missed_;
                ++place_;
                length_ = 4 + length_ / 4;
            } else {
                length_ = missed_ = 0;
            }
        }
        if (end < need_)
            return;
        std::uint64_t h = need_;
        for (std::size_t k = 1; k <= need_; ++k)
            h = (h + (all[end - k].*of_) + 1) * 0x9E3779B97F4A7C15ULL;
        std::uint32_t& head = heads_[static_cast<std::size_t>(word_detail::mix(h) >> shift_)];
        if (length_ == 0 && head != 0) {
            const std::size_t place = head;
            std::size_t n = 0;
            while (n < kLongest && n < place && all[place - 1 - n].*of_ == all[end - 1 - n].*of_)
                ++n;
            if (n >= need_) {
                place_ = place;
                length_ = static_cast<std::uint32_t>(n);
                missed_ = 0;
                for (auto& bank : standing_)
                    for (std::uint32_t r = 0; r < bank.size(); ++r)
                        bank[r] = static_cast<std::uint8_t>(r);
                moved_ = 0;
                for (std::size_t k = n; k > 0; --k) {
                    translate(all[place - k], all[end - k]);
                    measure(all[place - k], all[end - k]);
                }
            }
        }
        head = static_cast<std::uint32_t>(end);
    }

private:
    static constexpr std::size_t kLongest = 48;
    static constexpr int table_bits(std::uint64_t instructions) { return std::clamp(static_cast<int>(std::bit_width(instructions)), 10, 22); }

    // Learns from two instructions of one shape which registers stand for
    // which: first of those read, then of the one that may be written.
    void translate(const Shape& there, const Shape& here)
    {
        for (const std::size_t i : {std::size_t{1}, std::size_t{3}, std::size_t{2}, std::size_t{0}})
            if ((there.registers & here.registers) >> i & 1)
                standing_[there.floating >> i & 1][there.word >> kRegisterShifts[i] & 31] = static_cast<std::uint8_t>(here.word >> kRegisterShifts[i] & 31);
    }

    void measure(const Shape& there, const Shape& here)
    {
        if (there.on_stack && here.on_stack)
            moved_ = static_cast<std::int32_t>(static_cast<std::uint32_t>(here.place) - static_cast<std::uint32_t>(there.place));
    }

    std::uint32_t Shape::* of_;
    std::size_t need_;
    int shift_;
    PageVector<std::uint32_t> heads_;
    std::size_t place_ = 0;
    std::uint32_t length_ = 0, missed_ = 0;
    std::int32_t moved_ = 0;
    std::array<std::array<std::uint8_t, 32>, 2> standing_{};
};

// The 32 registers of a bank in the order they were used last, the latest first.
class Order {
public:
    Order()
    {
        for (std::size_t r = 0; r < list_.size(); ++r)
            list_[r] = static_cast<std::uint8_t>(r);
    }
    std::uint32_t at(std::uint32_t rank) const { return list_[rank & 31]; }
    std::uint32_t rank(std::uint32_t r) const
    {
        std::uint32_t k = 0;
        while (k < 31 && list_[k] != r)
            ++k;
        return k;
    }
    void use(std::uint32_t r)
    {
        const auto k = static_cast<std::ptrdiff_t>(rank(r));
        std::copy_backward(list_.begin(), list_.begin() + k, list_.begin() + k + 1);
        list_[0] = static_cast<std::uint8_t>(r);
    }

private:
    std::array<std::uint8_t, 32> list_{};
};

// What a function does at its start, before it calls another, to save
// registers and make room on the stack, is undone at its end, the last thing
// first, and then it returns. A `Step` is an instruction that undoes one of
// these. A function may have several ends, each of which undoes them all.
template <class Step> class Ending {
public:
    // A function starts.
    void clear()
    {
        count_ = left_ = 0;
        starts_ = true;
        ends_ = false;
    }
    // The first call: what comes after it is no start.
    void called() { starts_ = false; }
    // Something was done that `step` undoes.
    void add(const Step& step)
    {
        const auto end = steps_.begin() + static_cast<std::ptrdiff_t>(count_);
        if (!starts_ || count_ == steps_.size() || std::find(steps_.begin(), end, step) != end)
            return;
        steps_[count_++] = step;
        left_ = count_;
    }
    bool empty() const { return count_ == 0; }
    // The step that would come now; null when only the return is left.
    const Step* next() const { return left_ == 0 ? nullptr : &steps_[left_ - 1]; }
    // Whether the instruction before was such a step, so that the function ends here.
    bool ends() const { return ends_; }

    // After an instruction that is `step`: it may leave out steps before it.
    void did(const Step& step)
    {
        ends_ = false;
        for (std::size_t k = left_; k > 0 && !ends_; --k)
            if (steps_[k - 1] == step) {
                left_ = k - 1;
                ends_ = true;
            }
    }
    // After one that undoes all at once, and after a return.
    void did_all()
    {
        left_ = 0;
        ends_ = true;
    }
    // After any other.
    void did_none() { ends_ = false; }
    // Before code that this one does not lead to: another end may come.
    void again() { left_ = count_; }

private:
    std::array<Step, 24> steps_{};
    std::size_t count_ = 0, left_ = 0;
    bool starts_ = true, ends_ = false;
};

// A class for functions of about `n` bytes or instructions, two for each doubling.
inline std::uint32_t length_class(std::uint32_t n)
{
    const auto bits = static_cast<std::uint32_t>(std::bit_width(n));
    return bits < 2 ? bits : 2 * bits + (n >> (bits - 2) & 1);
}

// Small numbers under 32-bit keys; a newer key takes the place of an older one.
class Notes {
public:
    void put(std::uint32_t key, std::uint32_t value) { notes_[place(key)] = {key, value, true}; }
    // Null when there is none.
    const std::uint32_t* find(std::uint32_t key) const
    {
        const Note& n = notes_[place(key)];
        return n.used && n.key == key ? &n.value : nullptr;
    }
    void clear() { std::fill(notes_.begin(), notes_.end(), Note{}); }

private:
    struct Note {
        std::uint32_t key = 0, value = 0;
        bool used = false;
    };
    static std::size_t place(std::uint32_t key) { return (key * 0x9E3779B1u) >> 18; }
    std::vector<Note> notes_ = std::vector<Note>(std::size_t{1} << 14);
};

// What the coders of both kinds of code share.
template <bool kDecode, FieldSettings kSettings> class InstructionCoder {
protected:
    static constexpr std::size_t kContexts = FieldModel<kDecode, kSettings>::kContexts, kOwnContexts = 16;  // the latter: those of each field by itself
    static constexpr std::uint32_t kFloating = 32;  // the first floating-point (or vector) register

    // The bytes that the lists here take.
    static constexpr std::uint64_t lists(std::uint64_t instructions) { return instructions * sizeof(std::uint32_t) + Repeats::bytes(instructions, instructions) + 2 * Followers::bytes(instructions); }

    InstructionCoder(FieldModel<kDecode, kSettings>& model, std::size_t instructions) : model_(model), repeats_(instructions, instructions), short_way_(instructions), long_way_(instructions)
    {
        words_.reserve(instructions);
    }

    static std::uint64_t H(std::uint64_t a, std::uint64_t b) { return hash(a, b); }

    // Before the instruction number `here` of a section.
    void begin(std::uint32_t here)
    {
        led_here_ = ahead_.reach(here);
        repeats_.search();
        for (std::size_t q = 0; q < Repeats::kSearches; ++q) {
            trust_[q] = repeats_.found(q) ? repeats_.trust(q) : -1;
            guess_[q] = repeats_.found(q) ? words_[repeats_.place(q)] : 0;
        }
        unread_hash_ = unread_.last();
        origin_ = deep_[written_[0]];
    }
    // After it: the whole word, its head, and what of it does not depend on the place.
    void end(std::uint32_t word, std::uint32_t head, std::uint32_t plain)
    {
        std::copy_backward(heads_.begin(), heads_.end() - 1, heads_.end());
        std::copy_backward(plains_.begin(), plains_.end() - 1, plains_.end());
        heads_[0] = head;
        plains_[0] = plain;
        words_.push_back(word);
        repeats_.add(plain);
    }

    // Codes a field under the contexts in `base_`, each with `current_`, and
    // the values that are expected of it.
    std::uint32_t coded(std::size_t f, int bits, std::uint32_t value)
    {
        if constexpr (kContexts > kOwnContexts)
            widen();
        if constexpr (kSettings.taught)
            model_.choice = heads_[0] >> 15 & 127;  // Arm's operation: bits 26 to 31, and 25
        else if constexpr (kSettings.by_choice)
            model_.choice = heads_[0] >> 11 & 63;  // Alpha's operation
        for (std::size_t k = 0; k < kContexts; ++k)
            model_.context[k] = H(base_[k], current_ + k);
        return model_.code(f, bits, value);
    }
    // The same where the repeats may say what to expect. The field lies at bit `shift`
    // of the word; -1: what the word holds is not the value coded, and the
    // repeats say nothing about it.
    std::uint32_t field(std::size_t f, int bits, std::uint32_t value, int shift)
    {
        const std::uint32_t mask = static_cast<std::uint32_t>((std::uint64_t{1} << bits) - 1);
        for (std::size_t q = 0; q < Repeats::kSearches; ++q)
            model_.expected[q] = {shift >= 0 ? guess_[q] >> shift & mask : 0, shift >= 0 ? trust_[q] : -1};
        const std::uint32_t r = coded(f, bits, value);
        model_.expected[3].trust = model_.expected[4].trust = model_.expected[5].trust = -1;
        if (shift >= 0)
            for (std::size_t q = 0; q < Repeats::kSearches; ++q)
                if (trust_[q] >= 0 && (guess_[q] >> shift & mask) != r)
                    trust_[q] = -1;
        return r;
    }

    // The contexts of the wide model that are the same for every field: what
    // the repeats expect of it (model_.expected), and more of the instructions before.
    std::uint64_t foreseen(std::size_t e) const { return model_.expected[e].trust >= 0 ? std::uint64_t{model_.expected[e].value} + 1 : 0; }
    void widen()
    {
        const auto h = [](auto... parts) {
            std::uint64_t z = 77;
            ((z = H(z, static_cast<std::uint64_t>(parts))), ...);
            return z;
        };
        const auto guess = [&](std::size_t q) { return model_.expected[q].trust >= 0 ? std::uint64_t{model_.expected[q].value} + 1 : 0; };
        const std::uint64_t first = guess(0), second = guess(1);
        const std::array<std::uint64_t, 16> more{h(1, first),
                                                 h(2, first, second),
                                                 h(3, first, plains_[0]),
                                                 h(4, first, model_.expected[0].trust + 1),
                                                 h(5, plains_[0], plains_[1], plains_[2], plains_[3]),
                                                 h(6, plains_[0], plains_[1], plains_[2], plains_[3], plains_[4]),
                                                 h(7, heads_[0], heads_[1], heads_[2], heads_[3]),
                                                 h(8, heads_[1], heads_[2]),
                                                 h(9, plains_[1]),
                                                 h(10, plains_[1], plains_[2]),
                                                 kSettings.taught ? h(11, foreseen(4), foreseen(5), first) : h(11, plains_[2]),
                                                 h(12, deep_[written_[0]], deep_[written_[1]]),
                                                 h(13, arguments_, call_),
                                                 h(14, unread_hash_, heads_[0]),
                                                 h(15, heads_[0], heads_[1], written_[0]),
                                                 h(16, first, second, guess(2), heads_[0])};
        static_assert(kContexts == kOwnContexts || kContexts == kOwnContexts + more.size());
        std::copy(more.begin(), more.end(), base_.begin() + kOwnContexts);
    }

    void fresh_registers()
    {
        for (std::size_t r = 0; r < deep_.size(); ++r)
            deep_[r] = flat_[r] = r + 1;
    }
    void write_register(std::uint32_t r, std::uint64_t deep, std::uint64_t flat)
    {
        deep_[r] = deep;
        flat_[r] = flat;
        written_ = {r, written_[0]};
        unread_.wrote(r);
    }

    FieldModel<kDecode, kSettings>& model_;
    PageVector<std::uint32_t> words_;
    Repeats repeats_;
    Followers short_way_, long_way_;  // the place that followed, by the places before and by the instructions before
    std::array<std::uint32_t, Repeats::kSearches> guess_{};
    std::array<int, Repeats::kSearches> trust_{-1, -1, -1};

    std::array<std::uint64_t, 64> deep_{}, flat_{};       // how the value in each register came to be
    std::array<std::uint32_t, 64> based_{}, based2_{};    // the last two displacements from each register
    std::array<std::uint32_t, 8> heads_{}, plains_{};     // of the instructions before
    std::array<std::uint32_t, 2> written_{};              // the registers written last
    Unread unread_;
    Ahead ahead_;
    std::uint32_t arguments_ = 0;                         // the argument registers set since the last call
    std::uint32_t since_call_ = 0, in_function_ = 0;      // instructions
    std::uint32_t call_ = 0;                              // what was called last
    std::uint32_t last_target_ = 0;                       // of a branch

    bool led_here_ = false;            // a branch leads to this instruction
    std::uint64_t unread_hash_ = 0, origin_ = 0;
    std::array<std::uint64_t, kContexts> base_{};
    std::uint64_t current_ = 0;        // what is known of this instruction
};

// 64-bit Arm code. The light version, which follows less and so takes less
// memory, is the one of the settings that are not `taught`. It takes the
// loads and stores that name one register for operations on registers, and
// operations on registers for loads and stores of two: they are coded whole
// all the same, but few contexts say what they are meant to.
template <bool kDecode, FieldSettings kSettings> class ArmCoder : InstructionCoder<kDecode, kSettings> {
    static constexpr bool kLight = !kSettings.taught;
    using Base = InstructionCoder<kDecode, kSettings>;
    using Base::H, Base::base_, Base::current_, Base::deep_, Base::flat_, Base::heads_, Base::plains_, Base::written_, Base::unread_, Base::ahead_, Base::based_,
        Base::based2_, Base::arguments_, Base::since_call_, Base::in_function_, Base::call_, Base::last_target_, Base::led_here_, Base::unread_hash_, Base::origin_,
        Base::model_, Base::guess_, Base::trust_, Base::repeats_, Base::write_register, Base::kFloating;

public:
    ArmCoder(FieldModel<kDecode, kSettings>& model, std::size_t instructions)
        : Base(model, instructions), alike_{RenamedRepeats(followed(instructions), 2, &Shape::shape), RenamedRepeats(followed(instructions), 5, &Shape::rough)}, roles_(followed(instructions) * 4)
    {
        numbers_.reserve(instructions);
        shapes_.reserve(followed(instructions));
        ended_.reserve(followed(instructions));
    }
    // The bytes that one for `instructions` instructions takes.
    static constexpr std::uint64_t memory(std::uint64_t instructions)
    {
        const std::uint64_t n = followed(instructions);
        return sizeof(ArmCoder) + Base::lists(instructions) + instructions * sizeof(std::uint32_t) + n * (sizeof(Shape) + sizeof(Ended)) + 2 * RenamedRepeats::bytes(n) + Followers::bytes(n * 4);
    }

    // The section `words`, whose first instruction runs at `address`, of a
    // program with the constants `literals`, whose functions and stubs start
    // at `starts` (CodeHints).
    void section(std::span<std::uint32_t> words, std::uint64_t address, LiteralOrder& literals, std::span<const std::uint32_t> starts, CallSites& sites)
    {
        words_of_section_ = words;
        literals_ = &literals;
        starts_ = starts;
        sites_ = &sites;
        sites.start(static_cast<std::uint32_t>(address >> 2));
        next_start_ = static_cast<std::size_t>(std::lower_bound(starts.begin(), starts.end(), static_cast<std::uint32_t>(address >> 2)) - starts.begin());
        arrivals_.clear();
        open_.clear();
        fresh_function();
        unread_.clear();
        ahead_.clear();
        arguments_ = since_call_ = in_function_ = call_ = last_target_ = 0;
        for (std::size_t i = 0; i < words.size(); ++i) {
            const std::uint32_t w = instruction(kDecode ? 0 : words[i], static_cast<std::uint32_t>(i), static_cast<std::uint32_t>((address >> 2) + i));
            if constexpr (kDecode)
                words[i] = w;  // a branch that is open gets its distance later
            model_.coded.add(4);
        }
    }

private:
    // A place that a call or a jump leads to, in instructions.
    static constexpr int kPlaceBits = 26;
    static constexpr std::uint32_t kPlaceMask = (1u << kPlaceBits) - 1;

    // How many instructions what the light version does not follow is kept for.
    static constexpr std::size_t followed(std::size_t instructions) { return kLight ? 0 : instructions; }

    enum Field : std::size_t {
        kTop, kMore, kFunction, kTarget, kFirst, kSecond, kPair, kSix, kImmediate12, kBitmask, kImmediate16, kImmediate9, kImmediate7, kPage, kLow, kCall, kJump,
        kBranch19, kBranch14, kBit, kRest, kNumbered, kToFunction, kForward, kEnds, kWhich
    };

    // The contexts of a register field: `more` tells the fields of one instruction apart.
    std::size_t register_contexts(std::uint32_t more)
    {
        const std::size_t row = (head_ * 0x9E3779B1u + more * 77) >> 20;
        const std::uint64_t written = written_[0];
        base_ = {0,
                 heads_[0],
                 H(1, plains_[0]),
                 H(H(2, plains_[0]), plains_[1]),
                 H(H(written, written_[1]), 3),
                 H(H(written, 9), heads_[0]),
                 H(4, last_register_[row]),
                 H(H(5, last_register_[row]), last_register2_[row]),
                 H(unread_hash_, 6),
                 H(H(H(3, plains_[0]), plains_[1]), plains_[2]),
                 kLight ? H(H(7, led_here_), std::min<std::uint32_t>(in_function_, 40)) : H(H(H(7, led_here_), to_near_), head_),
                 H(origin_, 8),
                 H(H(H(9, heads_[0]), heads_[1]), heads_[2]),
                 H(H(call_, std::min<std::uint32_t>(since_call_, 20)), 10),
                 H(arguments_, 11),
                 H(H(arguments_, unread_hash_), 12)};
        return row;
    }
    std::uint32_t register_field(Field f, std::uint32_t x, int shift)
    {
        const std::size_t row = register_contexts(static_cast<std::uint32_t>(shift));
        const std::uint32_t r = kLight ? part(f, 5, x, shift) : followed_register(f, x, shift);
        last_register2_[row] = last_register_[row];
        last_register_[row] = r;
        current_ = H(current_, r);
        return r;
    }
    // A register, foreseen by the part it plays as well: which one, counted
    // from the register used last, stood here the last time that the same was
    // done after the same instructions.
    std::uint32_t followed_register(Field f, std::uint32_t x, int shift)
    {
        const auto place = static_cast<std::size_t>(std::find(kRegisterShifts.begin(), kRegisterShifts.end(), shift) - kRegisterShifts.begin());
        const std::size_t bank = floating_ >> place & 1;
        const std::uint64_t now = H(H(played_, head_), f);
        const std::uint64_t after = H(now, before_[0]);
        const std::array<std::uint64_t, 4> keys{H(H(after, before_[1]), 1), H(after, 2), H(H(H(now, heads_[0]), heads_[1]), 3), H(now, 4)};
        for (std::size_t k = 0; k < keys.size(); ++k) {
            const std::uint32_t role = roles_.value(keys[k]);
            const int times = roles_.times(keys[k]);
            if (role != 0 && (times > 0 || k == 0 || k == keys.size() - 1)) {
                model_.expected[3] = {used_[bank].at(role - 1), static_cast<int>(k) * 8 + times};
                break;
            }
        }
        const std::uint32_t r = part(f, 5, x, shift, static_cast<int>(place));
        const std::uint32_t role = used_[bank].rank(r) + 1;
        for (const std::uint64_t key : keys)
            roles_.learn(key, role);
        played_ = H(played_, role);
        registers_ |= 1u << place;
        return r;
    }
    // A field that lies in the word as it is; `place`: where in
    // kRegisterShifts, for a register.
    std::uint32_t part(Field f, int bits, std::uint32_t x, int shift, int place = -1)
    {
        const std::uint32_t v = field(f, bits, x >> shift & ((1u << bits) - 1), shift, place);
        word_ |= v << shift;
        return v;
    }
    // The same without setting it in the word. The places where the same was
    // done say what to expect, their registers translated.
    std::uint32_t field(Field f, int bits, std::uint32_t value, int shift, int place = -1)
    {
        if (kLight || shift < 0) {
            return Base::field(f, bits, value, shift);
        } else {
            std::array<std::uint32_t, 2> there{};
            for (std::size_t k = 0; k < alike_.size(); ++k) {
                if (alike_trust_[k] < 0)
                    continue;
                const Shape& s = shapes_[alike_[k].place()];
                there[k] = s.word >> shift & ((1u << bits) - 1);
                if (place >= 0 && (s.registers >> place & 1) != 0)
                    there[k] = alike_[k].here(s.floating >> place & 1, there[k]);
                if (s.on_stack && place < 0)
                    if (const StackNumber n = stack_number(s.word); n.shift == shift && n.bits == bits)
                        there[k] = moved(n, there[k], alike_[k].moved());
                if (model_.expected[4 + k].trust < 0)
                    model_.expected[4 + k] = {there[k], alike_trust_[k]};
            }
            const std::uint32_t end = (ending_.next() != nullptr ? *ending_.next() : return_) >> shift & ((1u << bits) - 1);
            if (may_end_ && model_.expected[3].trust < 0)
                model_.expected[3] = {end, end_trust()};
            const std::uint32_t v = Base::field(f, bits, value, shift);
            may_end_ = may_end_ && v == end;
            // Another register says little against a place, but any other difference that something else is done.
            for (std::size_t k = 0; k < alike_.size(); ++k)
                if (alike_trust_[k] >= 0 && there[k] != v)
                    alike_trust_[k] = place >= 0 ? alike_trust_[k] | 3 : -1;
            return v;
        }
    }

    // The instruction that would come if the function ended here, without its numbers and registers but for the one of an address.
    std::uint32_t end_head() const { return (ending_.next() != nullptr ? *ending_.next() : return_) & 0xffc003e0; }
    // Whether this may still be the start of a function whose length is known:
    // a long one saves more registers and makes more room on the stack.
    bool begins() const { return length_ != 0 && in_function_ < kStart; }
    // How far to trust that the function ends here.
    int end_trust() const { return (ending_.ends() ? 16 : 0) + (led_here_ ? 4 : 0) + (ending_.empty() ? 0 : 2) + (ending_.next() != nullptr ? 1 : 0); }
    // The instruction that undoes `word` at the end of a function: a load for
    // the store of registers that a function has to leave as they were, ADD
    // for SUB of the stack pointer; 0: none does.
    static std::uint32_t undoes(std::uint32_t word)
    {
        constexpr std::uint32_t kLoad = 1u << 22;
        if ((word & 0xffc003ff) == 0xd10003ff)
            return word & ~(1u << 30);
        const std::uint32_t r = word & 31;
        const bool vector = (word >> 26 & 1) != 0, saved = vector ? r >= 8 && r < 16 : r >= 19 && r < 31;
        if ((word >> 5 & 31) != kStack || !saved)
            return 0;
        // Of a pair and of one register; then the same where the stack pointer moves before: it moves back after the load.
        if ((word & 0x3bc00000) == 0x29000000 || (word & 0x3bc00000) == 0x39000000)
            return word | kLoad;
        const auto back = [&](int shift, int bits) {
            const std::uint32_t mask = (1u << bits) - 1;
            return (word & ~(mask << shift)) | ((0 - (word >> shift & mask)) & mask) << shift;
        };
        if ((word & 0x3bc00000) == 0x29800000)
            return (back(15, 7) & ~(1u << 24)) | kLoad;
        if ((word & 0x3be00c00) == 0x38000c00)
            return (back(12, 9) & ~(1u << 11)) | kLoad;
        return 0;
    }
    // After the instruction `word`: what of the start of the function it is, or of its end.
    void follow_stack(std::uint32_t word, bool called)
    {
        constexpr std::uint32_t kSignReturn = 0xd503237f;  // PACIBSP
        if (word == return_ && ending_.next() == nullptr)
            ending_.did_all();
        else
            ending_.did(word);
        if (word == kSignReturn)
            return_ = kSignedReturn;
        if (const std::uint32_t step = undoes(word); step != 0)
            ending_.add(step);
        if (called)
            ending_.called();
        if (leads_away(word))
            ending_.again();
    }

    // The contexts of a number that goes with the register `from`, for the register `to`.
    void number_contexts(std::uint32_t to, std::uint32_t from)
    {
        const std::uint32_t last = pair_number_[pair_row(to, from)];
        base_ = {from,
                 H(to, from),
                 H(1, kLight ? deep_[from] : chain_[from]),
                 H(2, flat_[from]),
                 H(H(3, from), based_[from]),
                 H(H(H(4, from), based_[from]), based2_[from]),
                 H(H(5, from), last),
                 H(6, plains_[0]),
                 H(H(7, plains_[0]), plains_[1]),
                 H(H(8, deep_[from]), to),
                 H(10, deep_[to]),
                 H(H(12, deep_[from]), based_[from]),
                 H(H(13, std::min<std::uint32_t>(in_function_, 60)), from),
                 H(H(H(14, plains_[0]), plains_[1]), plains_[2]),
                 begins() && from == kStack ? H(H(34, length_), in_function_) : H(H(15, arguments_), from),
                 H(H(H(16, call_), std::min<std::uint32_t>(since_call_, 20)), from)};
        current_ = head_;
    }
    void number_was(std::uint32_t to, std::uint32_t from, std::uint32_t v)
    {
        pair_number_[pair_row(to, from)] = v;
        based2_[from] = based_[from];
        based_[from] = v;
    }
    std::size_t pair_row(std::uint32_t to, std::uint32_t from) const { return (head_ * 0x9E3779B1u + to * 32 + from) >> 20; }

    // One decision under the contexts in `base_`, each with `with`, and the
    // values that are expected of it; `kind` chooses the weights.
    bool decide(Field f, bool value, std::size_t kind, std::uint64_t with)
    {
        const std::size_t kind_before = std::exchange(model_.kind, kind);
        const std::uint64_t current_before = std::exchange(current_, with);
        const bool r = Base::coded(f, 1, value ? 1 : 0) != 0;
        model_.kind = kind_before;
        current_ = current_before;
        for (Expected& e : model_.expected)
            e.trust = -1;
        return r;
    }

    // Codes whether the branch `x` leads forward to a place in its function.
    // Then its distance, `bits` bits at `shift`, is not coded here: the branch
    // is open until the instruction that it leads to (end_branches), and the
    // instructions before are kept with the distance 0 for it.
    bool goes_forward(Field f, int bits, std::uint32_t x, int shift, std::uint32_t here)
    {
        const std::uint32_t mask = (1u << bits) - 1, distance = x >> shift & mask;
        const bool goes = distance != 0 && distance >> (bits - 1) == 0 && distance <= kFarthestEnd && distance < room_ && distance < words_of_section_.size() - here;
        const auto went = [&](std::uint32_t word) { return (word >> shift & mask) == 0; };
        for (std::size_t q = 0; q < Repeats::kSearches; ++q)
            model_.expected[q] = {went(guess_[q]) ? 1u : 0u, trust_[q]};
        for (std::size_t k = 0; k < alike_.size(); ++k)
            if (alike_trust_[k] >= 0)
                model_.expected[4 + k] = {went(shapes_[alike_[k].place()].word) ? 1u : 0u, alike_trust_[k]};
        const std::size_t open = std::min<std::size_t>(open_.size(), 6);
        const std::uint32_t since = open_.empty() ? 0 : std::min(here - open_.back().at, 30u), to_last = last_target_ - here + 40;
        base_ = {0,
                 H(1, plains_[0]),
                 H(H(2, plains_[0]), plains_[1]),
                 H(H(H(3, plains_[0]), plains_[1]), plains_[2]),
                 H(4, heads_[0]),
                 H(H(5, heads_[0]), heads_[1]),
                 H(6, origin_),
                 H(7, to_start_),
                 H(H(8, call_), since_call_),
                 H(9, arguments_),
                 H(10, std::min<std::uint32_t>(in_function_, 60)),
                 H(H(11, open), since),
                 H(12, led_here_),
                 H(H(13, length_), std::min<std::uint32_t>(in_function_, 300) / 8),
                 H(14, unread_hash_),
                 H(H(15, std::min(to_last, 40u)), heads_[0])};
        const bool r = decide(kForward, goes, f, current_);
        for (std::size_t q = 0; q < Repeats::kSearches; ++q)
            if (went(guess_[q]) != r)
                trust_[q] = -1;
        for (std::size_t k = 0; k < alike_.size(); ++k)
            if (alike_trust_[k] >= 0 && went(shapes_[alike_[k].place()].word) != r)
                alike_trust_[k] = -1;
        if (r)
            open_.push_back({here, here + distance, shift, bits, head_, plains_[0], state()});
        return r;
    }
    // Expects of a decision about the branches that end before this
    // instruction what `of` says of those at the places followed.
    template <class Of> void expect_of_ended(const Of& of)
    {
        for (std::size_t q = 0; q < Repeats::kSearches; ++q)
            model_.expected[q] = {trust_[q] >= 0 && of(ended_[repeats_.place(q)]) ? 1u : 0u, trust_[q]};
        for (std::size_t k = 0; k < alike_.size(); ++k)
            model_.expected[4 + k] = {alike_trust_[k] >= 0 && of(ended_[alike_[k].place()]) ? 1u : 0u, alike_trust_[k]};
    }
    // Codes whether one of the first `among` open branches ends at the
    // instruction `here`, where `ended` others did; `with` as for decide().
    bool one_ends(std::uint32_t here, std::size_t among, std::uint32_t ended, std::uint64_t with)
    {
        const OpenBranch& last = open_[among - 1];
        const std::uint32_t since = std::min(here - last.at, 40u), left = std::min(to_start_, 40u);
        const std::size_t open = std::min<std::size_t>(among, 7);
        expect_of_ended([&](const Ended& e) { return e.count > ended; });
        base_ = {0,
                 H(1, plains_[0]),
                 H(H(2, plains_[0]), plains_[1]),
                 H(H(H(3, plains_[0]), plains_[1]), plains_[2]),
                 H(4, heads_[0]),
                 H(H(5, heads_[0]), heads_[1]),
                 H(H(6, heads_[0]), last.head),
                 H(H(7, since), last.head),
                 H(H(8, open), left),
                 H(H(9, heads_[0]), open),
                 H(H(10, heads_[0]), since),
                 H(H(H(11, last.head), among > 1 ? open_[among - 2].head : 0), open),
                 H(12, origin_),
                 H(H(H(13, heads_[0]), heads_[1]), heads_[2]),
                 H(H(14, unread_hash_), arguments_),
                 H(H(H(15, call_), std::min<std::uint32_t>(since_call_, 20)), left)};
        const auto candidates = std::span(open_).first(among);
        const bool one = !kDecode && std::any_of(candidates.begin(), candidates.end(), [here](const OpenBranch& b) { return b.target == here; });
        return decide(kEnds, one, std::min(since, 7u) * 8 + open, with);
    }
    // Codes which one that is, from the last one back, and returns its place in open_.
    std::size_t which_ends(std::uint32_t here, std::size_t among, std::uint32_t ended, std::uint64_t with)
    {
        const std::uint32_t left = std::min(to_start_, 40u);
        for (std::size_t k = among - 1; k > 0; --k) {
            const OpenBranch& b = open_[k];
            const OpenBranch& before = open_[k - 1];
            const std::size_t back = among - 1 - k, step = std::min<std::size_t>(back, 6), less = std::min<std::size_t>(k, 6);
            const std::uint32_t since = std::min(here - b.at, 60u), apart = std::min(b.at - before.at, 30u);
            if (ended == 0)
                expect_of_ended([&](const Ended& e) { return e.first == back; });
            base_ = {0,
                     H(1, step),
                     H(H(2, step), less),
                     H(H(3, b.head), step),
                     H(H(4, b.head), before.head),
                     H(H(5, since), step),
                     H(H(6, apart), step),
                     H(H(7, heads_[0]), step),
                     H(H(H(8, heads_[0]), b.head), step),
                     H(H(9, plains_[0]), step),
                     H(H(10, left), step),
                     H(H(H(11, since), apart), b.head),
                     H(H(12, b.plain), step),
                     H(H(H(13, b.head), less), since),
                     H(H(14, plains_[0]), plains_[1]),
                     H(H(H(15, heads_[0]), heads_[1]), step)};
            if (decide(kWhich, !kDecode && b.target == here, step * 8 + less, with))
                return k;
        }
        return 0;
    }
    // Before the instruction `here`: codes which of the open branches end at
    // it, one after the other, from the last one back.
    void end_branches(std::uint32_t here)
    {
        const bool jumped = leads_away(word_);
        std::uint32_t ended = 0;
        std::size_t first = 0;
        for (std::size_t among = open_.size(); among > 0; ++ended) {
            const std::uint64_t with = H(std::min(ended, 4u), jumped ? 1 : 0);
            if (!one_ends(here, among, ended, with))
                break;
            const std::size_t k = which_ends(here, among, ended, with);
            const OpenBranch& b = open_[k];
            if constexpr (kDecode)
                words_of_section_[b.at] |= ((here - b.at) & ((1u << b.bits) - 1)) << b.shift;
            if (ended == 0) {
                first = among - 1 - k;
                if (jumped)
                    go_on_from(b.state);
            }
            open_.erase(open_.begin() + static_cast<std::ptrdiff_t>(k));
            among = k;
        }
        // push_back() here makes GCC 13 warn of a write past the end.
        ended_.resize(ended_.size() + 1, Ended{static_cast<std::uint8_t>(ended), static_cast<std::uint8_t>(first)});
        if (ended != 0) {
            led_here_ = true;
            unread_hash_ = unread_.last();
            origin_ = deep_[written_[0]];
        }
    }

    // The displacement of a branch inside the function.
    void branch(Field f, int bits, std::uint32_t x, int shift, std::uint32_t here)
    {
        if constexpr (!kLight)
            if (open_.size() < kMostOpen && goes_forward(f, bits, x, shift, here))
                return;
        const std::uint32_t mask = (1u << bits) - 1, nearest = ahead_.nearest();
        const std::uint32_t to_near = nearest == Ahead::kNone ? 0 : nearest - here, to_last = last_target_ - here;
        const std::uint32_t near = std::min<std::uint32_t>(to_near, 300), last = to_last + 5000 < 10000 ? to_last : 99999;
        base_ = {0,
                 H(1, 1),
                 H(2, plains_[0]),
                 H(H(3, plains_[0]), plains_[1]),
                 H(4, near),
                 H(5, last),
                 H(6, heads_[0]),
                 H(H(7, heads_[0]), heads_[1]),
                 H(8, origin_),
                 H(H(9, near), last),
                 H(H(H(8, plains_[0]), plains_[1]), plains_[2]),
                 H(11, arguments_),
                 H(H(12, call_), since_call_),
                 H(unread_hash_, 13),
                 H(14, std::min<std::uint32_t>(in_function_, 60)),
                 kLight ? 15 : H(15, to_start_)};
        model_.expected[5] = {to_last & mask, static_cast<std::int32_t>(to_last) > 0 ? 3 : 4};
        if (nearest != Ahead::kNone)
            model_.expected[3] = {to_near & mask, static_cast<int>(std::min<std::size_t>(ahead_.count(), 8))};
        const std::uint32_t d = part(f, bits, x, shift);
        const std::int32_t distance = static_cast<std::int32_t>(d << (32 - bits)) >> (32 - bits);
        last_target_ = here + static_cast<std::uint32_t>(distance);
        if (distance > 0) {
            ahead_.add(last_target_);
            if (!kLight && arrivals_.size() < kMostArrivals)
                arrivals_.push_back({last_target_, state()});
        }
    }

    // What is known where a branch leaves, for where it leads to.
    struct State {
        std::array<std::uint64_t, 64> deep, flat, chain;
        std::array<std::uint32_t, 2> written;
        Unread unread;
        std::uint32_t arguments, call, since_call;
        std::uint32_t head, head2, plain, plain2;  // of the two instructions before
    };
    State state() const { return {deep_, flat_, chain_, written_, unread_, arguments_, call_, since_call_, heads_[0], heads_[1], plains_[0], plains_[1]}; }
    void go_on_from(const State& from)
    {
        deep_ = from.deep;
        flat_ = from.flat;
        chain_ = from.chain;
        written_ = from.written;
        unread_ = from.unread;
        arguments_ = from.arguments;
        call_ = from.call;
        since_call_ = from.since_call;
        heads_[1] = from.head;
        heads_[2] = from.head2;
        plains_[1] = from.plain;
        plains_[2] = from.plain2;
    }
    // Before the instruction `here`. After a jump or a return, or when
    // something was thrown, the code goes on from the last of the branches or
    // calls that lead here and not from the instruction before it: the
    // registers hold what they held there, and the instructions before the
    // branch come before this one.
    void arrive(std::uint32_t here, bool thrown)
    {
        const State* from = nullptr;
        for (const Arrival& a : arrivals_)
            if (a.target == here)
                from = &a.state;
        if (from != nullptr && (thrown || leads_away(word_)))
            go_on_from(*from);
        std::erase_if(arrivals_, [here](const Arrival& a) { return a.target <= here; });
    }
    // After a call that ends before the instruction `number`: when it throws,
    // the code goes on at its landing pad. The section starts at `first`.
    void may_throw(std::uint32_t number, std::uint32_t first)
    {
        const std::uint32_t pad = sites_->pad_of(number) - first;
        if (sites_->pad_of(number) != CallSites::kNone && arrivals_.size() < kMostArrivals && std::none_of(arrivals_.begin(), arrivals_.end(), [pad](const Arrival& a) { return a.target == pad; }))
            arrivals_.push_back({pad, state()});
    }
    // Before the instruction `number`, which may be a landing pad: what was
    // thrown and what to do about it are in the first two registers there. The
    // next pad of the function is a place that something leads to.
    void land(std::uint32_t number, std::uint32_t first)
    {
        const std::uint32_t pad = sites_->pad();
        arrive(number - first, pad == number);
        if (pad == number) {
            for (std::size_t r = 0; r < 2; ++r) {
                deep_[r] = H(r, 777);
                flat_[r] = H(r, 778);
            }
            heads_[0] = kPad;
            plains_[0] = static_cast<std::uint32_t>(H(36, 0));
        }
        if (pad != CallSites::kNone && pad - number < kFarthestPad && (next_start_ >= starts_.size() || pad < starts_[next_start_]))
            ahead_.add(pad - first);
    }
    // Whether the instruction `word` never leads to the one after it: B, RET,
    // BR, the last two also with pointer authentication, and BRK.
    static bool leads_away(std::uint32_t word)
    {
        return word >> 26 == 5 || (word & 0xfffffc1f) == 0xd65f0000 || (word & 0xfffff000) == 0xd65f0000 || (word & 0xfffffc00) == 0xd61f0000 ||
               (word & 0xfffff000) == 0xd71f0000 || (word & 0xffe0001f) == 0xd4200000;
    }

    // Codes whether the jump `x`, the instruction `number`, goes to the start
    // of a function, as a call does whose result is the function's own.
    bool leaves(std::uint32_t x, std::uint32_t number)
    {
        if (starts_.empty())
            return false;
        return Base::field(kToFunction, 1, number_of(x + number) < starts_.size() ? 1 : 0, -1) != 0;
    }
    // The number of the function that starts at the place `to`, of which the
    // lowest kPlaceBits bits count; starts_.size() where none is known to.
    std::size_t number_of(std::uint32_t to) const
    {
        const std::uint32_t first = starts_.front(), place = first + ((to - first) & kPlaceMask);
        const auto at = std::lower_bound(starts_.begin(), starts_.end(), place);
        return at != starts_.end() && *at == place ? static_cast<std::size_t>(at - starts_.begin()) : starts_.size();
    }
    // Before the instruction `number`: where the next function starts. One
    // that starts here knows nothing of the code before it.
    void reach(std::uint32_t number)
    {
        while (next_start_ < starts_.size() && starts_[next_start_] < number)
            ++next_start_;
        if (next_start_ < starts_.size() && starts_[next_start_] == number) {
            ++next_start_;
            in_function_ = since_call_ = arguments_ = call_ = 0;
            calls_ = {};
            heads_ = {};
            plains_ = {};
            unread_.clear();
            ahead_.clear();
            arrivals_.clear();
            fresh_function();
            length_ = next_start_ < starts_.size() ? length_class(starts_[next_start_] - number) : 0;
        }
        room_ = next_start_ < starts_.size() ? starts_[next_start_] - number : ~std::uint32_t{0};
        to_start_ = next_start_ < starts_.size() ? std::min(room_, kFar) : 0;
    }

    // A place anywhere in the program, by its number: a function called
    // (kCall) or a page addressed (kPage).
    std::uint32_t place(Field f, std::uint32_t value, int bits, std::uint32_t number, bool to_function = false)
    {
        const std::uint64_t kind = f == kCall ? 1 : 2;
        const std::uint64_t by_calls = H(H(H(calls_[0], calls_[1]), plains_[0]), kind), by_code = H(H(plains_[0], plains_[1]), kind + 777);
        const std::uint32_t mask = (1u << bits) - 1;
        base_ = {0,
                 H(1, calls_[0]),
                 H(H(2, calls_[0]), calls_[1]),
                 H(3, plains_[0]),
                 H(H(4, plains_[0]), plains_[1]),
                 H(H(H(5, plains_[0]), plains_[1]), plains_[2]),
                 H(6, deep_[0]),
                 H(H(7, deep_[0]), deep_[1]),
                 H(8, pages_[0]),
                 H(H(9, pages_[0]), pages_[1]),
                 H(10, arguments_),
                 H(11, number >> 12),
                 H(12, origin_),
                 H(H(13, heads_[0]), heads_[1]),
                 H(14, flat_[0]),
                 H(H(15, arguments_), deep_[1])};
        if (const std::uint32_t v = this->short_way_.value(by_calls))
            model_.expected[3] = {v & mask, 8 + this->short_way_.times(by_calls)};
        if (const std::uint32_t v = this->long_way_.value(by_code))
            model_.expected[4] = {v & mask, 8 + this->long_way_.times(by_code)};
        if (f == kCall && trust_[0] >= 0)
            model_.expected[5] = {(guess_[0] + numbers_[repeats_.place(0)]) & mask, trust_[0]};
        if constexpr (!kLight) {
            if (f == kPage) {
                if (const auto [page, known] = literals_->page(); known)
                    model_.expected[5] = {page & mask, 16 + (page == pages_[0] ? 1 : 0)};
            } else if (trust_[0] < 0) {
                for (const std::size_t k : {std::size_t{1}, std::size_t{0}})
                    if (alike_trust_[k] >= 0) {
                        model_.expected[5] = {(shapes_[alike_[k].place()].word + numbers_[alike_[k].place()]) & mask, alike_trust_[k]};
                        break;
                    }
            }
        }
        const std::uint32_t r = f == kCall && !starts_.empty() ? function_called(value & mask, to_function) : Base::field(f, bits, value & mask, -1);
        this->short_way_.learn(by_calls, r);
        this->long_way_.learn(by_code, r);
        return r;
    }

    // The place `value` of a function called, by the number of the function,
    // or as it is where none is known to start there, unless it is `sure` that
    // one does. The contexts and the expected places are set.
    std::uint32_t function_called(std::uint32_t value, bool sure)
    {
        const std::array<Expected, 3> places{model_.expected[3], model_.expected[4], model_.expected[5]};
        model_.expected[3].trust = model_.expected[4].trust = model_.expected[5].trust = -1;
        const std::size_t called = number_of(value);
        if (!sure && Base::field(kToFunction, 1, called < starts_.size() ? 1 : 0, -1) == 0) {
            std::copy(places.begin(), places.end(), model_.expected.begin() + 3);
            return Base::field(kCall, kPlaceBits, value, -1);
        }
        for (std::size_t k = 0; k < places.size(); ++k)
            if (places[k].trust >= 0)
                if (const std::size_t n = number_of(places[k].value); n < starts_.size())
                    model_.expected[3 + k] = {static_cast<std::uint32_t>(n), places[k].trust};
        const std::uint32_t k = Base::field(kNumbered, std::bit_width(starts_.size() - 1), static_cast<std::uint32_t>(called), -1);
        return starts_[std::min<std::size_t>(k, starts_.size() - 1)] & kPlaceMask;
    }

    // `deep` is made of deep_ of what the instruction read. In the first
    // version that is the whole history of the value. In the second, deep_ is
    // the last step alone, as flat_ is, so that `deep` holds the last two:
    // those are kept in chain_.
    void write_register(std::uint32_t r, std::uint64_t deep, std::uint64_t flat)
    {
        if constexpr (!kLight)
            chain_[r] = deep;
        Base::write_register(r, kLight ? deep : flat, flat);
        if (r < 8)
            arguments_ |= 1u << r;
    }
    void fresh_function()
    {
        this->fresh_registers();
        chain_ = deep_;
        ++function_;
        length_ = 0;
        ending_.clear();
        return_ = kReturn;
    }
    static std::uint64_t page_origin(std::uint32_t page) { return H(99, page); }
    // Whether the value in `r` is one of the last two pages addressed.
    bool holds_page(std::uint32_t r) const { return flat_[r] == page_origin(pages_[0]) || flat_[r] == page_origin(pages_[1]); }
    // The low half of an address, in units of 2^unit bytes, with the page in
    // `r`: the one used last with it, and that of the next constant there that
    // no code has named yet.
    void expect_low(std::uint32_t r, std::uint32_t unit)
    {
        if (!holds_page(r))
            return;
        const std::uint32_t* const low = lows_.find(static_cast<std::uint32_t>(flat_[r]));
        if (low != nullptr)
            model_.expected[3] = {(*low >> unit) & 0xfff, 12};
        if (kLight)
            return;
        const LiteralOrder::Next next = literals_->in_page(page_in(r));
        if (next.section >= 0 && (next.low & ((1u << unit) - 1)) == 0)
            model_.expected[5] = {next.low >> unit, 16 + std::min(next.section, 3) * 2 + (low != nullptr ? 1 : 0)};
    }
    // The page that `r` holds.
    std::uint32_t page_in(std::uint32_t r) const { return flat_[r] == page_origin(pages_[0]) ? pages_[0] : pages_[1]; }

    // Codes the instruction `x`, number `here` of its section, which runs at
    // the address 4 * number, and returns it.
    std::uint32_t instruction(std::uint32_t x, std::uint32_t here, std::uint32_t number)
    {
        if constexpr (!kLight) {
            if (just_called_)
                may_throw(number, number - here);
            sites_->reach(number);
            to_site_ = sites_->distance(number, kFarthestSeen, 4);
            reach(number);
            land(number, number - here);
            registers_ = floating_ = 0;
            played_ = 0;
            may_end_ = true;
            for (std::size_t k = 0; k < alike_.size(); ++k)
                alike_trust_[k] = alike_[k].found() ? alike_[k].trust() : -1;
        }
        this->begin(here);
        if constexpr (!kLight)
            end_branches(here);
        const std::uint32_t nearest = ahead_.nearest();
        to_near_ = nearest != Ahead::kNone ? std::min(nearest - here, kFarthestSeen) + 1 : open_.empty() ? 0 : kSomewhere;
        base_ = {0,
                 heads_[0],
                 H(heads_[0], heads_[1]),
                 H(H(heads_[0], heads_[1]), heads_[2]),
                 kLight ? H(H(H(heads_[0], heads_[1]), heads_[2]), heads_[3]) : H(H(H(H(end_head(), static_cast<std::uint64_t>(end_trust())), heads_[0]), to_near_), 33),
                 begins() ? H(H(H(H(length_, 35), heads_[0]), heads_[1]), heads_[2]) : H(H(H(H(H(heads_[0], heads_[1]), heads_[2]), heads_[3]), heads_[4]), heads_[5]),
                 H(1, plains_[0]),
                 H(H(2, plains_[0]), plains_[1]),
                 H(H(H(3, plains_[0]), plains_[1]), plains_[2]),
                 H(H(heads_[0], written_[0]), written_[1]),
                 H(H(std::min<std::uint32_t>(since_call_, 12), arguments_), heads_[0]),
                 kLight ? H(H(led_here_, 9), heads_[0]) : H(H(H(led_here_, 9), heads_[0]), std::min(to_start_, kNear) + to_near_ * 16 + to_site_ * 1024),
                 origin_,
                 H(kLight ? std::min<std::uint32_t>(in_function_, 40) : to_near_ + 100, heads_[0]),
                 H(unread_hash_, heads_[0]),
                 H(H(call_, std::min<std::uint32_t>(since_call_, 20)), 5 + to_site_ * 64)};
        word_ = 0;
        current_ = 0;
        // ADR and ADRP hold bits of their distance here: those are coded with the rest of it.
        const std::uint32_t shape = (x & 0x1f000000) == 0x10000000 ? x & ~(3u << 29 | 3u << 22) : x;
        const std::uint32_t top = part(kTop, 6, shape, 26);
        head_ = top << 16;
        plain_ = 0;
        current_ = top + 1;
        model_.kind = top;
        const std::uint32_t group = top & 7;  // bits 26 to 28
        bool called = false;
        if (top == 5 || top == 37) {
            called = top == 37;
            if (called) {
                const std::uint32_t to = place(kCall, x + number, kPlaceBits, number);
                word_ |= (to - number) & kPlaceMask;
                plain_ = top << 26 | to;
                calls_ = {to, calls_[0]};
                call_ = to;
            } else if (leaves(x, number)) {
                const std::uint32_t to = place(kCall, x + number, kPlaceBits, number, true);
                word_ |= (to - number) & kPlaceMask;
                plain_ = top << 26 | to;
            } else {
                branch(kJump, 26, x, 0, here);
                plain_ = top << 26;
            }
        } else if (group == 4) {
            immediate(x, shape, top, number);
        } else if (group == 5) {
            called = system_or_branch(x, top, here);
        } else if constexpr (kLight) {
            if (group == 2 || group == 3)
                memory(x, top);
            else
                registers(x, top);
        } else {
            // Bit 25 tells the operations on registers from the loads and
            // stores, among the words that are either.
            const std::uint32_t on_registers = part(kBit, 1, x, 25);
            head_ |= on_registers << 15;
            current_ = head_;
            if (on_registers == 0 && (top & 2) != 0) {
                memory(x, top);
            } else {
                if (group == 2 || group == 6)
                    model_.kind = (top & ~7u) | (top >> 2 & 1);  // apart from the loads and stores of the same `top`
                registers(x, top);
            }
        }
        if constexpr (!kLight)
            follow_stack(word_, called);
        ++since_call_;
        ++in_function_;
        just_called_ = called;
        if (called) {
            since_call_ = arguments_ = 0;
            for (std::size_t r = 0; r < 18; ++r)
                chain_[r] = deep_[r] = flat_[r] = H(r, r == 0 ? call_ : 0);
        }
        // After a return or a jump that no branch leads past, a function ends.
        if (((word_ & 0xfffffc1f) == 0xd65f0000 || (word_ & 0xfffff000) == 0xd65f0000 || top == 5) && ahead_.count() == 0 && open_.empty()) {
            in_function_ = 0;
            fresh_function();
        }
        this->end(word_, head_, plain_);
        numbers_.push_back(number);
        if constexpr (!kLight)
            follow();
        return word_;
    }
    // After an instruction: what it did, without the numbers of its registers.
    void follow()
    {
        std::uint32_t plain = plain_, pointers = 0;
        for (std::size_t i = 0; i < kRegisterShifts.size(); ++i)
            if ((registers_ >> i & 1) != 0) {
                const std::uint32_t r = word_ >> kRegisterShifts[i] & 31;
                plain &= ~(31u << kRegisterShifts[i]);
                pointers |= (r == kStack ? 1u : r == kFrame ? 2u : 0u) << 2 * i;
            }
        for (const std::size_t i : {std::size_t{1}, std::size_t{3}, std::size_t{2}, std::size_t{0}})
            if ((registers_ >> i & 1) != 0)
                used_[floating_ >> i & 1].use(word_ >> kRegisterShifts[i] & 31);
        const StackNumber number = stack_number(word_);
        const bool on_stack = number.bits != 0;
        if (on_stack)
            plain &= ~(((1u << number.bits) - 1) << number.shift);
        const auto rough = static_cast<std::uint32_t>(H(H(plain & ~numbers_of(word_), pointers), registers_ + 99));
        const auto shape = static_cast<std::uint32_t>(H(H(plain, pointers), registers_));
        before_ = {shape, before_[0]};
        shapes_.push_back({word_, shape, rough, static_cast<std::uint8_t>(registers_), static_cast<std::uint8_t>(floating_), on_stack, on_stack ? stack_place(number, word_) : 0});
        for (RenamedRepeats& a : alike_)
            a.next(shapes_);
    }
    // The number in an instruction that says which place of the stack it
    // names: where it lies in the word (0 bits: there is none) and in how many
    // bytes it counts, as a power of two.
    struct StackNumber {
        int shift = 0, bits = 0, unit = 0;
        bool is_signed = false, is_negative = false;
    };
    static StackNumber stack_number(std::uint32_t word)
    {
        const std::uint32_t from = word >> 5 & 31;
        if (from != kStack && from != kFrame)
            return {};
        const bool vector = (word >> 26 & 1) != 0;
        if ((word & 0x3b000000) == 0x39000000)  // a load or a store of one register
            return {10, 12, vector && (word >> 23 & 1) != 0 ? 4 : static_cast<int>(word >> 30)};
        if ((word & 0x3a000000) == 0x28000000 && (word >> 23 & 3) == 2)  // of a pair
            return {15, 7, vector ? 2 + static_cast<int>(word >> 30) : 2 + static_cast<int>(word >> 31), true};
        if ((word & 0x3b200c00) == 0x38000000)  // of one register, any number of bytes from the pointer
            return {12, 9, 0, true};
        if ((word & 0x3fc00000) == 0x11000000 && (word & 31) != kStack && (word & 31) != kFrame)  // ADD, SUB
            return {10, 12, 0, false, (word >> 30 & 1) != 0};
        return {};
    }
    static std::int32_t stack_place(const StackNumber& n, std::uint32_t word)
    {
        const std::uint32_t v = word >> n.shift & ((1u << n.bits) - 1);
        const std::int32_t place = n.is_signed && (v >> (n.bits - 1)) != 0 ? static_cast<std::int32_t>(v) - (1 << n.bits) : static_cast<std::int32_t>(v);
        return (n.is_negative ? -place : place) * (1 << n.unit);
    }
    // The number `v`, `by` bytes further, where it can say so.
    static std::uint32_t moved(const StackNumber& n, std::uint32_t v, std::int32_t by)
    {
        if (by % (1 << n.unit) != 0)
            return v;
        const auto steps = static_cast<std::uint32_t>(by / (1 << n.unit));
        return (n.is_negative ? v - steps : v + steps) & ((1u << n.bits) - 1);
    }
    // The bits of an instruction that are a number or a distance.
    static std::uint32_t numbers_of(std::uint32_t word)
    {
        const std::uint32_t top = word >> 26, group = top & 7;
        if (top == 5 || top == 37)
            return 0x3ffffff;
        if (group == 4) {
            const std::uint32_t kind = word >> 23 & 7;
            return kind < 2 ? 0x3ffffe0 : kind == 5 ? 0xffffu << 5 : 0xfffu << 10;  // of ADR and ADRP, of MOVZ and the like, of the others
        }
        if ((top & 2) == 0 || (word >> 25 & 1) != 0)
            return 0;
        if ((word >> 28 & 3) == 2)
            return 0x7fu << 15;
        if ((word >> 28 & 3) != 3)
            return 0;
        return (word >> 24 & 1) != 0 ? 0xfffu << 10 : (word >> 21 & 1) == 0 ? 0x1ffu << 12 : 0;
    }

    // Instructions with an immediate.
    void immediate(std::uint32_t x, std::uint32_t shape, std::uint32_t top, std::uint32_t number)
    {
        const std::uint32_t k = field(kMore, 4, shape >> 22 & 15, 22);
        if (k < 4) {  // ADR, ADRP
            current_ = H(current_, 1);
            const std::uint32_t to = register_field(kTarget, x, 0);
            const std::uint32_t distance = (x >> 5 & 0x7ffff) << 2 | (x >> 29 & 3), here = number >> 10;
            current_ = to;
            std::uint32_t d = 0;
            if (top >> 5 != 0) {
                const std::uint32_t page = place(kPage, distance + here, 21, number);
                d = (page - here) & 0x1fffff;
                pages_ = {page, pages_[0]};
                plain_ = 0x90000000u | page << 5 | to;
                write_register(to, page_origin(page), page_origin(page));
            } else {
                register_contexts(9);
                d = field(kRest, 21, distance, -1);
                plain_ = 0x10000000u | to;
                write_register(to, 98, 98);
            }
            word_ |= (d >> 2) << 5 | (d & 3) << 29;
            return;
        }
        word_ |= k << 22;
        head_ |= k;
        current_ = head_;
        const std::uint32_t to = register_field(kTarget, x, 0);
        if (k == 10 || k == 11) {  // a wide move
            const std::uint32_t s = part(kBit, 1, x, 21);
            current_ = H(head_, H(to, s));
            base_[4] = deep_[to];
            const std::uint32_t v = part(kImmediate16, 16, x, 5);
            plain_ = word_;
            write_register(to, H(97, word_ & 0xffffffe0u), H(97, v));
            return;
        }
        const std::uint32_t from = register_field(kFirst, x, 5);
        unread_.read(from);
        number_contexts(to, from);
        const std::uint64_t origin = flat_[from];
        const bool page = holds_page(from);
        if (k < 8)
            expect_low(from, 0);
        const std::uint32_t v = part(k >= 8 ? kBitmask : page ? kLow : kImmediate12, 12, x, 10);
        plain_ = word_;
        number_was(to, from, v);
        if (k < 8 && page) {
            lows_.put(static_cast<std::uint32_t>(origin), v);
            if (!kLight)
                literals_->named(page_in(from), v);
        }
        write_register(to, H(H(head_, v), deep_[from]), H(head_, v));
    }

    // Branches on a condition, a register or a bit, and system instructions; whether it is a call.
    bool system_or_branch(std::uint32_t x, std::uint32_t top, std::uint32_t here)
    {
        const std::uint32_t k = part(kMore, 2, x, 24);
        head_ |= k;
        current_ = head_;
        if (top == 21 && k == 0) {
            const std::uint32_t c = part(kTarget, 5, x, 0);
            current_ = H(head_, c);
            branch(kBranch19, 19, x, 5, here);
            plain_ = top << 26 | k << 24 | c;
            return false;
        }
        if ((top >> 3 & 3) == 1) {
            const std::uint32_t r = register_field(kTarget, x, 0);
            unread_.read(r);
            if (k < 2) {
                branch(kBranch19, 19, x, 5, here);
                plain_ = word_ & 0xff00001f;
            } else {
                const std::uint32_t b = part(kBit, 5, x, 19);
                current_ = H(head_, b);
                branch(kBranch14, 14, x, 5, here);
                plain_ = word_ & 0xfff8001f;
            }
            return false;
        }
        register_contexts(1);
        const std::uint32_t a = part(kRest, 12, x, 12);
        current_ = H(head_, a);
        const std::uint32_t b = part(kRest, 7, x, 5), r = b & 31;
        current_ = H(current_, b);
        base_[2] = deep_[r];
        part(kTarget, 5, x, 0);
        plain_ = word_;
        head_ |= a << 2;
        if (k != 2)
            return false;
        unread_.read(r);
        if ((a >> 9 & 3) != 1) {
            in_function_ = 0;
            return false;
        }
        call_ = static_cast<std::uint32_t>(H(deep_[r], 3));
        calls_ = {call_, calls_[0]};
        return true;
    }

    // Loads and stores.
    void memory(std::uint32_t x, std::uint32_t top)
    {
        floating_ = (top & 1) != 0 ? 5 : 0;  // the registers loaded or stored
        // Bits 28 and 29 tell the ways apart. The light version takes bits 29
        // and 30, and has bit 25 still to code.
        const std::uint32_t bank = (top & 1) != 0 ? kFloating : 0, way = top >> (kLight ? 3 : 2) & 3;
        constexpr int kMoreBits = kLight ? 4 : 3;
        if (way == 3) {  // one register
            const std::uint32_t k = part(kMore, kMoreBits, x, 22), operation = k & 3;
            head_ |= k;
            current_ = head_;
            const bool load = operation != 0 && !(bank != 0 && operation == 2);
            if (k >= 4 && k < 8) {  // a scaled displacement
                const std::uint32_t to = register_field(kTarget, x, 0), from = register_field(kFirst, x, 5);
                const bool page = holds_page(from);
                number_contexts(to + bank, from);
                expect_low(from, top >> 4);
                if (!kLight && !page)
                    model_.expected[3] = {(2 * based_[from] - based2_[from]) & 0xfff, 14 + (based_[from] == based2_[from] ? 1 : 0)};
                const std::uint32_t v = part(page ? kLow : kImmediate12, 12, x, 10);
                number_was(to + bank, from, v);
                if (page) {
                    lows_.put(static_cast<std::uint32_t>(flat_[from]), v << (top >> 4));
                    if (!kLight)
                        literals_->named(page_in(from), v << (top >> 4));
                }
                unread_.read(from);
                access(load, to + bank, from, v, v << (top >> 4));
            } else {
                const std::uint32_t b = part(kBit, 1, x, 21);
                register_contexts(3);
                const std::uint32_t mode = part(kFunction, 2, x, 10);
                head_ |= (b << 2 | mode) << 8;
                current_ = head_;
                const std::uint32_t to = register_field(kTarget, x, 0), from = register_field(kFirst, x, 5);
                unread_.read(from);
                if (b != 0) {
                    const std::uint32_t index = register_field(kSecond, x, 16);
                    unread_.read(index);
                    register_contexts(4);
                    part(kSix, 4, x, 12);
                    if (load)
                        write_register(to + bank, H(H(head_, deep_[index]), deep_[from]), H(head_, from));
                    else
                        unread_.read(to + bank);
                } else {
                    number_contexts(to + bank, from);
                    const std::uint32_t v = part(kImmediate9, 9, x, 12);
                    number_was(to + bank, from, v);
                    access(load, to + bank, from, v, static_cast<std::uint32_t>(static_cast<std::int32_t>(v << 23) >> 23));
                }
            }
        } else if (way == (kLight ? 1 : 2)) {  // two registers
            const std::uint32_t k = part(kMore, kMoreBits, x, 22);
            head_ |= k;
            current_ = head_;
            const std::uint32_t to = register_field(kTarget, x, 0), second = register_field(kPair, x, 10), from = register_field(kFirst, x, 5);
            unread_.read(from);
            number_contexts(to + bank, from);
            base_[9] = H(H(8, second), to * 32 + from);
            if (!kLight)
                model_.expected[3] = {(2 * based_[from] - based2_[from]) & 0x7f, 14 + (based_[from] == based2_[from] ? 1 : 0)};
            const std::uint32_t v = part(kImmediate7, 7, x, 15);
            number_was(to + bank, from, v);
            if ((k & 1) != 0) {
                const std::uint64_t pointer = deep_[from];
                write_register(second + bank, H(H(head_, v + 1), pointer), H(H(head_, v + 1), 99));
                write_register(to + bank, H(H(head_, v), pointer), H(H(head_, v), 99));
            } else {
                unread_.read(to + bank);
                unread_.read(second + bank);
            }
        } else {
            register_contexts(1);
            const std::uint32_t a = part(kRest, kLight ? 16 : 15, x, 10);
            head_ |= a >> 11;
            current_ = H(head_, a);
            const std::uint32_t to = register_field(kTarget, x, 0), from = register_field(kFirst, x, 5);
            unread_.read(from);
            write_register(to + bank, H(head_, deep_[from]), head_);
        }
        plain_ = word_;
    }
    // A load into `to` or a store of it, at the displacement `v` from `from`,
    // which is `distance` bytes. What a function stores on the stack and loads
    // again is still the value it was.
    void access(bool load, std::uint32_t to, std::uint32_t from, std::uint32_t v, std::uint32_t distance)
    {
        Slot* slot = nullptr;
        std::uint64_t place = 0;
        if (!kLight && (from == kStack || from == kFrame)) {
            place = H(H(function_, from), std::uint64_t{distance} << 1 | (to >= kFloating ? 1 : 0)) | 1;
            slot = &slots_[place >> 32 & (slots_.size() - 1)];
        }
        if (!load) {
            if (slot != nullptr)
                *slot = {place, chain_[to], flat_[to]};
            unread_.read(to);
        } else if (slot != nullptr && slot->place == place) {
            write_register(to, slot->chain, slot->flat);
        } else {
            write_register(to, H(H(head_, v), deep_[from]), H(H(head_, v), from == kStack ? 31 : 99));
        }
    }

    // Instructions on registers; vectors and floating point.
    void registers(std::uint32_t x, std::uint32_t top)
    {
        const bool vector = kLight ? (top & 7) == 7 : (top & 1) != 0;
        const std::uint32_t bank = vector ? kFloating : 0, k = part(kMore, kLight ? 5 : 4, x, 21);
        floating_ = vector ? 15 : 0;
        head_ |= k;
        current_ = head_;
        const bool operation_first = vector || (kLight ? (k >> 3) == 2 || (k >> 3) == 3 : (top & 4) != 0);  // else a shift follows the registers
        if (operation_first) {
            register_contexts(1);
            const std::uint32_t s = part(kSix, 6, x, 10);
            if (vector)
                head_ |= s << 8;
            current_ = H(head_, s);
        }
        const std::uint32_t to = register_field(kTarget, x, 0), first = register_field(kFirst, x, 5), second = register_field(kSecond, x, 16);
        unread_.read(first + bank);
        unread_.read(second + bank);
        if (!operation_first) {
            number_contexts(to, first);
            current_ = H(head_, second);
            part(kSix, 6, x, 10);
        }
        plain_ = word_;
        if (!kLight && (word_ & 0x7fe0ffe0) == 0x2a0003e0)  // a copy is the value it was
            write_register(to, chain_[second], flat_[second]);
        else
            write_register(to + bank, H(H(head_, deep_[first + bank]), deep_[second + bank]), H(H(head_, first), second));
    }

    static constexpr std::uint32_t kFrame = 29, kStack = 31;  // the registers that point to a function's part of the stack
    // What a function stored last at a place of the stack.
    struct Slot {
        std::uint64_t place = 0, chain = 0, flat = 0;
    };
    std::array<Slot, 256> slots_{};
    std::array<std::uint64_t, 64> chain_{};                                // the last two steps of how the value in each register came to be
    std::uint64_t function_ = 0;                                           // counts them
    PageVector<std::uint32_t> numbers_;                                    // of the instructions before
    std::array<std::uint32_t, 4096> pair_number_{};                        // the last number by operation and registers
    std::array<std::uint32_t, 4096> last_register_{}, last_register2_{};   // by operation and field
    std::array<std::uint32_t, 2> pages_{}, calls_{};
    Notes lows_;
    std::uint32_t word_ = 0, head_ = 0, plain_ = 0;
    std::uint32_t registers_ = 0, floating_ = 0;  // of this instruction, as in Shape

    // What the light version does not follow.
    static constexpr std::size_t kMostArrivals = 64;
    struct Arrival {
        std::uint32_t target;
        State state;
    };
    std::vector<Arrival> arrivals_;                // of the branches ahead
    // A branch that leads forward and whose end is not reached yet.
    struct OpenBranch {
        std::uint32_t at, target;    // instructions of the section; the encoder alone knows the latter
        int shift, bits;             // where its distance lies
        std::uint32_t head, plain;   // the latter: of the instruction before it
        State state;
    };
    std::vector<OpenBranch> open_;                 // in the order they left
    static constexpr std::size_t kMostOpen = 255;
    static constexpr std::uint32_t kFarthestEnd = 3000;  // instructions; one that leads farther is coded by its distance
    // Before an instruction: how many open branches ended there, and how many of them left after the first that was named.
    struct Ended {
        std::uint8_t count, first;
    };
    PageVector<Ended> ended_;                      // by instruction
    std::span<std::uint32_t> words_of_section_;
    std::uint32_t room_ = 0;                       // instructions before the next start of a function, where one is known
    static constexpr std::uint32_t kReturn = 0xd65f03c0, kSignedReturn = 0xd65f0fff;  // RET, RETAB
    Ending<std::uint32_t> ending_;                 // of this function, by whole instructions,
    std::uint32_t return_ = kReturn;               // and how it returns then
    bool may_end_ = false;                         // all fields of this instruction so far are those of the next step
    PageVector<Shape> shapes_;                     // of the instructions before
    std::array<std::uint32_t, 2> before_{};        // the last two of them
    std::array<RenamedRepeats, 2> alike_;
    std::array<int, 2> alike_trust_{-1, -1};       // in what they say of this instruction
    std::array<Order, 2> used_;                    // the registers of both banks
    Followers roles_;                              // the parts that registers played
    std::uint64_t played_ = 0;                     // by those of this instruction
    LiteralOrder* literals_ = nullptr;
    static constexpr std::uint32_t kNear = 12, kFar = 300;  // the farthest starts of functions told apart
    static constexpr std::uint32_t kFarthestSeen = 14;      // the same of the places that branches lead to
    static constexpr std::uint32_t kSomewhere = 20;         // stands for the way to one that is not known: branches are open
    static constexpr std::uint32_t kPad = 0x3ff << 11;      // stands for the head before a landing pad: no instruction has it
    static constexpr std::uint32_t kFarthestPad = 25000;    // how far ahead one counts
    CallSites* sites_ = nullptr;                   // for exceptions
    std::uint32_t to_site_ = 0;                    // CallSites::distance
    bool just_called_ = false;                     // by the instruction before
    std::span<const std::uint32_t> starts_;        // of functions and stubs
    std::size_t next_start_ = 0;                   // the first of them after this instruction
    std::uint32_t to_start_ = 0;                   // how many instructions before it, up to kFar; 0: not known
    static constexpr std::uint32_t kStart = 14;    // instructions, at most, at the start of a function that save and make room
    std::uint32_t length_ = 0;                     // of this function, as a class; 0: not known
    std::uint32_t to_near_ = 0;                    // how many before the nearest place that a branch leads to, and one; 0: none is known
};

// A section of Alpha code and what the tables around it say.
struct AlphaSection {
    std::span<std::uint32_t> words;
    std::uint64_t address = 0;         // of the first instruction
    std::uint64_t global_pointer = 0;
    // The named entries of the table of addresses: the displacement from the
    // global pointer, 16 bits, and a number for the name, never 0.
    std::vector<std::pair<std::uint32_t, std::uint32_t>> names;
    std::vector<std::uint32_t> starts;  // the instructions at which functions start, in order, each once
};

template <bool kDecode, FieldSettings kSettings> class AlphaCoder : InstructionCoder<kDecode, kSettings> {
    using Base = InstructionCoder<kDecode, kSettings>;
    using Base::H, Base::base_, Base::current_, Base::deep_, Base::flat_, Base::heads_, Base::plains_, Base::written_, Base::unread_, Base::ahead_, Base::based_,
        Base::based2_, Base::arguments_, Base::since_call_, Base::in_function_, Base::call_, Base::last_target_, Base::led_here_, Base::unread_hash_, Base::origin_,
        Base::model_, Base::guess_, Base::trust_, Base::repeats_, Base::field, Base::kFloating;

public:
    AlphaCoder(FieldModel<kDecode, kSettings>& model, std::size_t instructions) : Base(model, instructions) { named_.reserve(instructions); }
    // The bytes that one for `instructions` instructions takes.
    static constexpr std::uint64_t memory(std::uint64_t instructions) { return sizeof(AlphaCoder) + Base::lists(instructions) + instructions * sizeof(std::uint32_t); }

    void section(const AlphaSection& s)
    {
        section_ = &s;
        names_.assign(std::size_t{1} << 16, 0);
        entries_.clear();
        for (const auto& [displacement, name] : s.names) {
            names_[displacement & 0xffff] = name;
            entries_.emplace(name, displacement & 0xffff);
        }
        jumps_.clear();
        hints_.clear();
        based_ = {};
        based2_ = {};
        pair_displacement_ = {};
        last_register_ = {};
        last_register2_ = {};
        loaded_ = {};
        named_loads_ = {};
        call_ = last_target_ = last_call_ = 0;
        code_pointer_ = s.address;
        function(false);
        std::size_t next = 0;
        for (std::size_t i = 0; i < s.words.size(); ++i) {
            model_.coded.add(4);
            const auto here = static_cast<std::uint32_t>(i);
            while (next < s.starts.size() && s.starts[next] < here)
                ++next;
            to_start_ = next < s.starts.size() ? std::min<std::uint32_t>(s.starts[next] - here, 12) : 12;
            const bool starts = next < s.starts.size() && s.starts[next] == here;
            const std::uint32_t w = instruction(kDecode ? 0 : s.words[i], here, starts);
            if constexpr (kDecode)
                s.words[i] = w;
        }
    }

private:
    enum Field : std::size_t {
        kOperation, kFunction, kFloatingFunction, kJump, kFirst, kSecond, kTarget, kLiteral, kDisplacement, kFromPointer, kBranch, kCall, kHint, kRest, kUnused
    };
    static constexpr std::uint32_t kGlobalPointer = 29, kCodePointer = 27, kReturn = 26, kStack = 30, kZero = 31;
    // Where the two instructions that set the global pointer stand.
    enum Setting : std::uint32_t { kSet, kCalled, kHalfSet, kCalledNear };

    std::uint32_t part(Field f, int bits, std::uint32_t x, int shift)
    {
        const std::uint32_t v = field(f, bits, x >> shift & ((1u << bits) - 1), shift);
        word_ |= v << shift;
        return v;
    }

    // At the start of a function the code pointer (register 27) holds its address.
    void function(bool known)
    {
        this->fresh_registers();
        in_function_ = arguments_ = since_call_ = 0;
        written_ = {};
        unread_.clear();
        ahead_.clear();
        heads_ = {};
        plains_ = {};
        call_ = known ? 1 : 0;
        setting_ = kSet;
    }

    void register_contexts(std::uint32_t head, std::uint32_t more)
    {
        const std::size_t row = (head * 31 + more) & 2047;
        const std::uint64_t written = written_[0];
        base_ = {0,
                 heads_[0],
                 H(1, plains_[0]),
                 H(H(2, plains_[0]), plains_[1]),
                 H(H(written, written_[1]), 3),
                 H(H(written, 9), heads_[0]),
                 H(4, last_register_[row]),
                 H(H(5, last_register_[row]), last_register2_[row]),
                 H(unread_hash_, 6),
                 H(H(H(3, plains_[0]), plains_[1]), plains_[2]),
                 H(H(7, led_here_), std::min<std::uint32_t>(in_function_, 40)),
                 H(origin_, 8),
                 H(H(H(9, heads_[0]), heads_[1]), heads_[2]),
                 H(H(call_, std::min<std::uint32_t>(since_call_, 20)), 10),
                 H(arguments_, 11),
                 H(H(arguments_, unread_hash_), 12)};
    }

    void displacement_contexts(std::uint32_t to, std::uint32_t from, std::uint32_t operation)
    {
        const std::uint32_t last = pair_displacement_[to * 32 + from];
        const bool pointer = from == kGlobalPointer;
        const std::uint32_t bank = operation >= 0x20 && operation < 0x28 ? kFloating : 0;
        base_ = {from,
                 H(to, from),
                 H(1, deep_[from]),
                 H(2, flat_[from]),
                 H(H(3, from), based_[from]),
                 H(H(H(4, from), based_[from]), based2_[from]),
                 H(H(5, from), last),
                 H(6, plains_[0]),
                 H(H(7, plains_[0]), plains_[1]),
                 H(H(8, deep_[from]), to),
                 pointer ? H(H(9, loaded_[0]), 0) : H(10, deep_[to + bank]),
                 pointer ? H(H(11, loaded_[0]), loaded_[1]) : H(H(12, deep_[from]), based_[from]),
                 H(H(13, std::min<std::uint32_t>(in_function_, 60)), from),
                 H(H(H(14, plains_[0]), plains_[1]), plains_[2]),
                 H(H(15, arguments_), from),
                 H(H(H(16, call_), std::min<std::uint32_t>(since_call_, 20)), from)};
    }

    void write_register(std::uint32_t r, std::uint64_t deep, std::uint64_t flat)
    {
        if (r % 32 == kZero)
            return;
        Base::write_register(r, deep, flat);
        if (r == kCodePointer)
            code_pointer_ = 0;
        else if (r == kReturn)
            return_address_ = 0;
        if (r >= 16 && r < 22)
            arguments_ |= 1u << (r - 16);
    }

    std::uint32_t instruction(std::uint32_t x, std::uint32_t here, bool starts)
    {
        const std::uint64_t address = section_->address + std::uint64_t{4} * here;
        if (starts) {
            function(true);
            code_pointer_ = address;
        }
        this->begin(here);
        // A load through the table of addresses in a place like this one is
        // of the same name, whatever its entry was there.
        for (std::size_t q = 0; q < Repeats::kSearches; ++q)
            if (repeats_.found(q))
                if (const std::uint32_t name = named_[repeats_.place(q)])
                    if (const auto entry = entries_.find(name); entry != entries_.end())
                        guess_[q] = (guess_[q] & ~0xffffu) | entry->second;
        base_ = {0,
                 heads_[0],
                 H(heads_[0], heads_[1]),
                 H(H(heads_[0], heads_[1]), heads_[2]),
                 H(H(H(heads_[0], heads_[1]), heads_[2]), heads_[3]),
                 H(H(H(H(H(heads_[0], heads_[1]), heads_[2]), heads_[3]), heads_[4]), heads_[5]),
                 H(1, plains_[0]),
                 H(H(2, plains_[0]), plains_[1]),
                 H(H(H(3, plains_[0]), plains_[1]), plains_[2]),
                 H(H(heads_[0], written_[0]), written_[1]),
                 H(H(setting_, std::min<std::uint32_t>(since_call_, 12)), heads_[0]),
                 H(H(H(led_here_, here & 3), to_start_), heads_[0]),
                 origin_,
                 H(H(std::min<std::uint32_t>(in_function_, 40), to_start_), heads_[0]),
                 H(unread_hash_, heads_[0]),
                 H(H(call_, std::min<std::uint32_t>(since_call_, 20)), 5)};
        word_ = plain_ = name_ = 0;
        current_ = 0;
        model_.kind = heads_[0] >> 11;
        const std::uint32_t operation = part(kOperation, 6, x, 26);
        head_ = operation << 11;
        model_.kind = operation;
        current_ = operation + 1;
        if (operation >= 0x10 && operation <= 0x13) {
            integers(x);
        } else if (operation >= 0x14 && operation <= 0x17) {
            floating(x);
        } else if (operation == 0x1a) {
            jump(x, here);
        } else if (operation >= 0x30) {
            branch(x, operation, here, address);
        } else if ((operation >= 8 && operation <= 0xf) || (operation >= 0x20 && operation <= 0x2f)) {
            memory(x, operation);
        } else {
            current_ = operation;
            register_contexts(head_, 0);
            const std::uint32_t r = part(kRest, 13, x, 13);
            current_ = H(current_, r);
            part(kRest, 13, x, 0);
            plain_ = word_;
            if (operation == 0x18)
                head_ |= r;
        }
        for (std::uint32_t k = 0; k < 3; ++k) {
            const std::size_t row = (head_ * 31 + k) & 2047;
            last_register2_[row] = last_register_[row];
            last_register_[row] = word_ >> (k == 0 ? 21 : k == 1 ? 16 : 0) & 31;
        }
        ++since_call_;
        ++in_function_;
        if ((operation == 0x1a && (word_ >> 14 & 3) == 1) || operation == 0x34) {
            since_call_ = arguments_ = 0;
            return_address_ = address + 4;
            setting_ = operation == 0x34 ? kCalledNear : kCalled;
            // The registers that a call does not keep.
            constexpr std::uint32_t kKept = 1u << 9 | 1u << 10 | 1u << 11 | 1u << 12 | 1u << 13 | 1u << 14 | 1u << 15 | 1u << 26 | 1u << 28 | 1u << 29 | 1u << 30 | 1u << 31;
            for (std::uint32_t r = 0; r < 32; ++r)
                if ((kKept >> r & 1) == 0)
                    deep_[r] = flat_[r] = H(r, r == 0 ? call_ : 0);
        }
        // After a return or a jump that no branch leads past, a function starts.
        if (word_ >> 16 == 0x6bfa || (operation == 0x30 && ahead_.count() == 0)) {
            code_pointer_ = address + 4;
            in_function_ = 0;
        }
        this->end(word_, head_, plain_);
        named_.push_back(name_);
        return word_;
    }

    // Operations on two integers, the second a register or a literal.
    void integers(std::uint32_t x)
    {
        const std::uint32_t f = part(kFunction, 8, x, 5);
        head_ |= f;
        current_ = head_;
        register_contexts(head_, 0);
        const std::uint32_t a = part(kFirst, 5, x, 21);
        current_ = H(head_, a);
        unread_.read(a);
        std::uint64_t second = 0;
        register_contexts(head_, 1);
        if ((f & 0x80) != 0) {
            const std::uint32_t l = part(kLiteral, 8, x, 13);
            current_ = H(current_, l);
            second = 1000 + l;
        } else {
            const std::uint32_t b = part(kSecond, 5, x, 16);
            current_ = H(current_, b);
            second = deep_[b];
            unread_.read(b);
            part(kUnused, 3, x, 13);
        }
        register_contexts(head_, 2);
        const std::uint32_t c = part(kTarget, 5, x, 0);
        plain_ = word_;
        write_register(c, H(H(head_, deep_[a]), second), H(head_, second));
    }

    void floating(std::uint32_t x)
    {
        head_ |= part(kFloatingFunction, 11, x, 5);
        current_ = head_;
        register_contexts(head_, 0);
        const std::uint32_t a = part(kFirst, 5, x, 21);
        current_ = H(head_, a);
        unread_.read(a + kFloating);
        register_contexts(head_, 1);
        const std::uint32_t b = part(kSecond, 5, x, 16);
        current_ = H(current_, b);
        unread_.read(b + kFloating);
        register_contexts(head_, 2);
        const std::uint32_t c = part(kTarget, 5, x, 0);
        plain_ = word_;
        write_register(c + kFloating, H(H(head_, deep_[a + kFloating]), deep_[b + kFloating]), head_);
    }

    // Jumps through a register, with a hint at the place they lead to.
    void jump(std::uint32_t x, std::uint32_t here)
    {
        const std::uint32_t type = part(kJump, 2, x, 14);
        head_ |= type;
        current_ = head_;
        register_contexts(head_, 0);
        const std::uint32_t a = part(kFirst, 5, x, 21);
        current_ = H(head_, a);
        register_contexts(head_, 1);
        const std::uint32_t b = part(kSecond, 5, x, 16);
        current_ = H(current_, b);
        unread_.read(b);
        const auto through = static_cast<std::uint32_t>(flat_[b]);
        const std::uint32_t* const last = hints_.find(through);
        base_ = {b, H(1, flat_[b]), H(2, deep_[b]), H(3, plains_[0]), H(4, 0), 5, H(H(6, flat_[b]), last != nullptr ? *last : 0), 7, 8, 9, 10, 11, 12, 13, 14, 15};
        if (const std::uint32_t* const to = jumps_.find(through))
            model_.expected[5] = {(*to - here - 1) & 0x3fff, last == nullptr || *last == 0 ? 1 : 2};
        const std::uint32_t hint = field(kHint, 14, x & 0x3fff, -1);
        word_ |= hint;
        hints_.put(through, hint);
        jumps_.put(through, (here + 1 + hint) & 0x3fff);
        plain_ = word_ & ~0x3fffu;
        write_register(a, 77, 77);
        if (type == 1)
            call_ = static_cast<std::uint32_t>(deep_[b]);
    }

    void branch(std::uint32_t x, std::uint32_t operation, std::uint32_t here, std::uint64_t address)
    {
        const std::uint32_t bank = operation < 0x38 && operation != 0x30 && operation != 0x34 ? kFloating : 0;
        register_contexts(head_, 0);
        const std::uint32_t a = part(kFirst, 5, x, 21);
        current_ = H(head_, a);
        unread_.read(a + bank);
        if (operation == 0x34) {  // a call inside the section
            const auto next = static_cast<std::uint32_t>(address >> 2) + 1;
            base_ = {0, H(1, last_call_), H(2, plains_[0]), H(H(3, plains_[0]), plains_[1]), H(4, arguments_), H(5, deep_[16]), H(6, flat_[16]), H(7, call_), 8, 9, 10, 11, 12, 13, 14, 15};
            const std::uint32_t to = field(kCall, 21, (x + next) & 0x1fffff, -1);
            last_call_ = to;
            word_ |= (to - next) & 0x1fffff;
            plain_ = operation << 26 | a << 21 | to;
            call_ = to + 7;
            write_register(kReturn, 77, 77);
            return;
        }
        const std::uint32_t nearest = ahead_.nearest(), to_near = nearest == Ahead::kNone ? 0 : nearest - here, to_last = last_target_ - here;
        const std::uint32_t near = std::min<std::uint32_t>(to_near, 300), last = to_last + 5000 < 10000 ? to_last : 99999;
        base_ = {0,
                 H(1, a),
                 H(2, plains_[0]),
                 H(H(3, plains_[0]), plains_[1]),
                 H(4, near),
                 H(5, last),
                 H(6, heads_[0]),
                 H(H(7, heads_[0]), heads_[1]),
                 H(8, deep_[a + bank]),
                 H(H(9, near), last),
                 H(H(H(8, plains_[0]), plains_[1]), plains_[2]),
                 11,
                 12,
                 13,
                 14,
                 15};
        model_.expected[5] = {(to_last - 1) & 0x1fffff, static_cast<std::int32_t>(to_last) > 0 ? 3 : 4};
        if (nearest != Ahead::kNone)
            model_.expected[3] = {(to_near - 1) & 0x1fffff, static_cast<int>(std::min<std::size_t>(ahead_.count(), 8))};
        const std::uint32_t d = part(kBranch, 21, x, 0);
        plain_ = operation << 26 | a << 21;
        const std::int32_t distance = static_cast<std::int32_t>(d << 11) >> 11;
        last_target_ = here + 1 + static_cast<std::uint32_t>(distance);
        if (distance > 0)
            ahead_.add(last_target_);
        if (operation == 0x30)
            write_register(a, 78, 78);
    }

    // Loads, stores and the sums that make addresses.
    void memory(std::uint32_t x, std::uint32_t operation)
    {
        constexpr std::uint32_t kAdd = 8, kAddHigh = 9, kLoadAddress = 0x29;
        const std::uint32_t bank = operation >= 0x20 && operation < 0x28 ? kFloating : 0;
        const bool load = (operation >= 8 && operation <= 0xc) || (operation >= 0x20 && (operation & 4) == 0);
        register_contexts(head_, 0);
        const std::uint32_t a = part(kFirst, 5, x, 21);
        current_ = H(head_, a);
        register_contexts(head_, 1);
        const std::uint32_t b = part(kSecond, 5, x, 16);
        current_ = operation;
        unread_.read(b);
        if (!load)
            unread_.read(a + bank);
        displacement_contexts(a, b, operation);
        // The global pointer is set from an address known: that of the
        // function, or that a call returned to.
        const std::uint64_t from = b == kCodePointer ? code_pointer_ : b == kReturn ? return_address_ : 0;
        bool known = false;
        if (operation == kAddHigh && a == kGlobalPointer && from != 0) {
            const std::uint64_t distance = section_->global_pointer - from;
            const auto low = static_cast<std::uint64_t>(static_cast<std::int64_t>(static_cast<std::int16_t>(distance & 0xffff)));
            model_.expected[5] = {static_cast<std::uint32_t>((distance - low) >> 16) & 0xffff, 5};
            low_half_ = static_cast<std::uint32_t>(distance & 0xffff);
            known = true;
        } else if (operation == kAdd && a == kGlobalPointer && b == kGlobalPointer && setting_ == kHalfSet) {
            model_.expected[5] = {low_half_, 6};
            known = true;
        }
        const bool table = b == kGlobalPointer && operation != kAdd && operation != kAddHigh;
        const std::uint64_t by_names = H(H(H(named_loads_[0], named_loads_[1]), plains_[0]), operation * 32 + a);
        const std::uint64_t by_code = H(H(plains_[0], plains_[1]), operation * 32 + a + 7777);
        if (table) {
            expect_name(3, this->short_way_, by_names);
            expect_name(4, this->long_way_, by_code);
        }
        const std::uint32_t d = field(b == kGlobalPointer || known ? kFromPointer : kDisplacement, 16, x & 0xffff, known ? -1 : 0);
        word_ |= d;
        plain_ = known ? word_ & ~0xffffu : word_;
        name_ = table ? names_[d] : 0;
        const std::uint32_t told = name_ != 0 ? name_ : table ? d | 0x10000u : d;
        if (table) {
            plain_ = static_cast<std::uint32_t>(H(word_ & ~0xffffu, told) >> 32) | 1;
            this->short_way_.learn(by_names, name_);
            this->long_way_.learn(by_code, name_);
            named_loads_ = {told, named_loads_[0]};
        }
        based2_[b] = based_[b];
        based_[b] = d;
        pair_displacement_[a * 32 + b] = d;
        if (operation == kAddHigh && a == kGlobalPointer) {
            setting_ = kHalfSet;
            if (b == kCodePointer) {
                in_function_ = 0;
                this->fresh_registers();
            }
        }
        if (operation == kAdd && a == kGlobalPointer && b == kGlobalPointer)
            setting_ = kSet;
        if (b == kGlobalPointer && operation == kLoadAddress)
            loaded_ = {told, loaded_[0]};
        if (a != kGlobalPointer && load)
            write_register(a + bank, H(H(operation, told), deep_[b]), H(H(operation, told), b == kStack || b == kGlobalPointer ? b : 99));
    }
    // The entry of the name that followed a place like this one.
    void expect_name(std::size_t e, const Followers& followers, std::uint64_t place)
    {
        const std::uint32_t name = followers.value(place);
        if (name == 0)
            return;
        if (const auto entry = entries_.find(name); entry != entries_.end())
            model_.expected[e] = {entry->second, 8 + followers.times(place)};
    }

    const AlphaSection* section_ = nullptr;
    std::vector<std::uint32_t> names_;                          // by displacement from the global pointer
    std::unordered_map<std::uint32_t, std::uint32_t> entries_;  // the displacement by name
    PageVector<std::uint32_t> named_;                           // the names the instructions before loaded through the table; 0: none
    Notes hints_, jumps_;                                       // by what the register jumped through holds
    std::array<std::uint32_t, 1024> pair_displacement_{};       // the last displacement by pair of registers
    std::array<std::uint32_t, 2048> last_register_{}, last_register2_{};
    std::array<std::uint32_t, 2> loaded_{}, named_loads_{};     // the entries of the table loaded last: addresses, all
    std::uint64_t code_pointer_ = 0, return_address_ = 0;       // where known, else 0
    std::uint32_t last_call_ = 0, low_half_ = 0, setting_ = kSet, to_start_ = 0;
    std::uint32_t word_ = 0, head_ = 0, plain_ = 0, name_ = 0;
};

}  // namespace instruction_detail
}  // namespace flz::detail
