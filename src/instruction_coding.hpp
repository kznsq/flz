// Machine code of fixed 32-bit instructions coded as instructions: the
// 64-bit Arm code of today's programs; and what that shares with the Alpha
// code of older ones (alpha_coding.hpp).
//
// An instruction is taken apart into its fields: the operation, the registers
// it reads and writes, a displacement, an immediate, the target of a branch.
// Each field is coded by itself, a bit at a time, the highest first, by a
// model that mixes what sixteen contexts of the field say (FieldModel). What
// the contexts are made of follows the program rather than its bytes:
//
//   - For every register, how the value in it came to be: a hash of the
//     instruction that wrote it alone (`flat`), and one of that and of how the
//     values it read came to be (`deep`), which goes back one more step, and
//     in the light versions as far as the last call or the start of the
//     function. A displacement from a register is foreseen from where the
//     pointer in it came from. But in the light versions, a copy keeps the
//     origin of its value, and so does what a function puts on the stack and
//     loads again; and in Arm code the registers hold after a jump or a
//     return what they did at the branch that leads there.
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
// an address whose page is in the register, and the like. But for the light
// versions, which take less memory and are those of older archives, also:
//
//   - What followed the last places where the same was done with other
//     registers, after 5 and 2 instructions (RenamedRepeats). Which register
//     here stands for which there is learned while the place is followed, so
//     that the registers foreseen are those of this place.
//   - The register that plays the part it did when the same was done last: the
//     one used last, the one used before that, and so on (Order).
//   - The branches that lead forward inside their function. Such a branch says
//     only that it does; it is then open until the instruction that it leads
//     to. Before each instruction, while branches are open, one decision says
//     whether one of them ends there, and a few more which one. The code there
//     says more of that than the code at the branch does of the distance.
//   - The start of a function by its length, which the next start tells.
//   - For Arm, the next string of the program that no code has named yet
//     (LiteralOrder).
//   - For Arm, the calls that may throw, from the program's tables for
//     exceptions (CallSites): where they end, and what the registers hold at
//     the landing pads where the code goes on then.
//   - For Arm, the end of the function: what its start put on the stack is
//     taken away again in reverse order, and then the function returns
//     (Ending). For Alpha, the start and the end, both from the table for the
//     unwinding of the stack (AlphaFrame).
//
// The versions that weigh candidates (FieldSettings::ranked) take the values
// that a field may well have, say what is known of each of them, and learn how
// much each such fact speaks for a value (Ranking). What comes out, a share
// for each candidate, is one more thing that the model mixes, and the two best
// candidates are among the values expected. So are chosen:
//
//   - the registers, by what was done with each and what it holds
//     (RegisterRanking);
//   - and for Arm, the places of the stack (FrameRanking), the distances from
//     other pointers (DistanceRanking), the functions called, the pages, the
//     lower parts of addresses and the constants (RecallRanking), and the
//     operation, of which each field gets the shares of those that begin like
//     it (OperationRanking).
//
// These versions of Arm's coder also name the registers that an instruction
// reads before the one it writes, tell by one hash more where a value came
// from (`type`: operations and numbers alone, back to the start of the
// function), and follow repeats in which instructions were moved, left out or
// added (LooseRepeats). They know eight more contexts for each kind of field,
// and an order of the worth of all of them (`keep`): the first sixteen serve
// the narrow model, all of them the wide one.
//
// Other targets are coded as places in the program: a call by the number of the
// instruction it leads to, an ADRP by the page, so that all the calls of one
// function are the same number. Where the program's own tables say where its
// functions start (CodeHints), a call in Arm's code is coded by the number of
// the function, and a function begins and ends where they say.
//
// The code of one input is one range-coded stream; all that the model learns
// in one section serves the next. The models of Arm's code do not start from
// nothing: which contexts to trust they know from other programs
// (instruction_lesson.hpp, ranked_instruction_lesson.hpp). The model computes in
// whole numbers only.
#pragma once

#include <algorithm>
#include <array>
#include <bit>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <memory>
#include <span>
#include <type_traits>
#include <unordered_map>
#include <utility>
#include <vector>

#include "code_hints.hpp"
#include "field_model.hpp"
#include "number_ranking.hpp"
#include "word_coding.hpp"

namespace flz::detail {
namespace instruction_detail {

using word_detail::hash;

inline constexpr int kMinTableBits = 10, kMaxTableBits = 20;

using field_detail::Expected;
using field_detail::FieldModel;
using field_detail::FieldSettings;

// The light versions of the model, for Arm's and Alpha's code: a wide one, and
// one that takes two thirds of its time.
inline constexpr FieldSettings kWideSettings{.contexts = 32, .by_choice = true, .fine = true, .first_weight = 800};
inline constexpr FieldSettings kInstructionSettings{};
// The one of the regions of kind kPrograms, which are read and not written
// (program_coding.hpp).
inline constexpr FieldSettings kFirstSettings{.first_pace = 104, .node_fields = 0, .by_agreeing = false};
// The full versions for Arm's code, which start from what other programs
// taught, and weigh candidates against each other.
inline constexpr FieldSettings kWideRankedArmSettings{.contexts = 40, .by_choice = true, .fine = true, .first_weight = 800, .taught = true, .at_once = true, .expects = 14, .ranked = true, .runs = true, .made = true};
inline constexpr FieldSettings kRankedArmSettings{.by_choice = true, .fine = true, .first_weight = 1700, .taught = true, .at_once = true, .expects = 14, .ranked = true, .runs = true, .made = true};
// The plain ones, without the candidates, which take half the time.
inline constexpr FieldSettings kWideArmSettings{.contexts = 32, .by_choice = true, .fine = true, .first_weight = 800, .taught = true, .at_once = true};
inline constexpr FieldSettings kArmSettings{.by_choice = true, .fine = true, .first_weight = 1700, .taught = true, .at_once = true};

// A list of the last registers written and not read yet, the oldest first.
template <std::size_t kMost> class UnreadOf {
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
    std::size_t count() const { return count_; }
    // The k-th of them from the last one back.
    std::uint32_t at(std::size_t k) const { return list_[count_ - 1 - k]; }
    // A hash of the last `n`.
    std::uint64_t last(std::size_t n = 3) const
    {
        std::uint64_t h = 0;
        for (std::size_t k = 0; k < std::min(n, count_); ++k)
            h = hash(h, std::uint64_t{at(k)} + 1);
        return h;
    }

private:
    std::array<std::uint32_t, kMost> list_{};
    std::size_t count_ = 0;
};
using Unread = UnreadOf<8>;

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

// The places in the word of an Arm instruction where registers stand, and in
// Shape::word of any other.
inline constexpr std::array<int, 4> kRegisterShifts{0, 5, 10, 16};

// What an instruction does, whatever its registers are. A bit for each of
// kRegisterShifts tells whether a register stands there, and whether it is a
// floating-point (or vector) one.
struct Shape {
    std::uint32_t word = 0;      // of Arm, the whole instruction; else its registers where Arm has them
    std::uint32_t shape = 0;     // a hash of it without the numbers of its registers and of its place of the stack
    std::uint32_t rough = 0;     // a hash of it without any numbers
    std::uint8_t registers = 0, floating = 0;
    bool on_stack = false;       // it names a place of the stack,
    std::int32_t place = 0;      // so many bytes from the register that it is addressed with
};

// Which register here stands for each one at a place where the same was done,
// and how far the places of the stack moved between the two.
class Renaming {
public:
    // What stands here for the register `r` there.
    std::uint32_t here(std::size_t bank, std::uint32_t r) const { return standing_[bank][r]; }
    // How many bytes further the places of the stack lie here than there.
    std::int32_t moved() const { return moved_; }

protected:
    void start_renaming()
    {
        for (auto& bank : standing_)
            for (std::uint32_t r = 0; r < bank.size(); ++r)
                bank[r] = static_cast<std::uint8_t>(r);
        moved_ = 0;
    }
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

private:
    std::int32_t moved_ = 0;
    std::array<std::array<std::uint8_t, 32>, 2> standing_{};
};

// The last place where the same was done as in the last `need` instructions,
// but for the numbers that the hashes `of` them leave out; which register here
// stands for each one there, and how far the places of the stack moved
// between the two. A place followed for long is kept over single differences.
class RenamedRepeats : public Renaming {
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
                start_renaming();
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

    std::uint32_t Shape::* of_;
    std::size_t need_;
    int shift_;
    PageVector<std::uint32_t> heads_;
    std::size_t place_ = 0;
    std::uint32_t length_ = 0, missed_ = 0;
};

// The last place where the same was done as in the last kNeed instructions,
// for code whose instructions were moved, left out or added since: a window
// of the instructions there, and which of them came here already, in any
// order. Two of them may come next: the first that did not come, and the
// first of those behind the one that came last.
class LooseRepeats : public Renaming {
public:
    static constexpr std::size_t kWays = 2;

    static constexpr std::uint64_t bytes(std::uint64_t instructions) { return std::uint64_t{sizeof(std::uint32_t)} << table_bits(instructions); }
    explicit LooseRepeats(std::size_t instructions) : shift_(64 - table_bits(instructions)), heads_(std::size_t{1} << (64 - shift_)) {}

    // The place of the instruction that may come next in the first or in the
    // second way, among those before; whether there is one.
    bool found(std::size_t way) const { return length_ > 0 && (way == 0 || (behind() != base_ && behind() < end_)); }
    std::size_t place(std::size_t way) const { return way == 0 ? base_ : behind(); }
    int trust(std::size_t way) const
    {
        const std::uint32_t l = length_;
        const std::uint32_t c = l < 4 ? 0 : l < 6 ? 1 : l < 8 ? 2 : l < 12 ? 3 : l < 16 ? 4 : l < 24 ? 5 : l < 40 ? 6 : 7;
        const std::size_t apart = behind_ - base_;
        return static_cast<int>(c * 4 + (missed_ != 0 ? 2 : 0) + (apart > (way == 0 ? 0u : 2u) ? 1 : 0));
    }

    // After an instruction, which is the last of `all`.
    void next(const PageVector<Shape>& all)
    {
        const Shape& now = all.back();
        if (length_ > 0)
            follow(all, now);
        end_ = all.size();
        if (length_ > 0 && base_ >= end_)
            length_ = 0;
        if (end_ < kNeed)
            return;
        std::uint64_t h = kNeed;
        for (std::size_t k = 1; k <= kNeed; ++k)
            h = (h + all[end_ - k].shape + 1) * 0x9E3779B97F4A7C15ULL;
        std::uint32_t& head = heads_[static_cast<std::size_t>(word_detail::mix(h) >> shift_)];
        if (length_ == 0 && head != 0)
            start(all, head);
        head = static_cast<std::uint32_t>(end_);
    }

private:
    static constexpr std::size_t kNeed = 4, kLongest = 32, kWindow = 12;
    static constexpr int table_bits(std::uint64_t instructions) { return std::clamp(static_cast<int>(std::bit_width(instructions)), 10, 22); }

    // The first instruction from behind_ on that did not come yet.
    std::size_t behind() const { return behind_ + static_cast<std::size_t>(std::countr_one(came_ >> (behind_ - base_))); }
    bool came(std::size_t place) const { return (came_ >> (place - base_) & 1) != 0; }

    // Goes on at `place`, if what is before it is like the last instructions here.
    void start(const PageVector<Shape>& all, std::size_t place)
    {
        std::size_t n = 0;
        while (n < kLongest && n < place && all[place - 1 - n].shape == all[end_ - 1 - n].shape)
            ++n;
        if (n < kNeed)
            return;
        base_ = behind_ = place;
        came_ = 0;
        missed_ = 0;
        length_ = static_cast<std::uint32_t>(n);
        start_renaming();
        for (std::size_t k = n; k > 0; --k) {
            translate(all[place - k], all[end_ - k]);
            measure(all[place - k], all[end_ - k]);
        }
    }
    // Finds the instruction `now` in the window: at the two places foreseen, else at the first that has it.
    void follow(const PageVector<Shape>& all, const Shape& now)
    {
        const std::size_t end = all.size() - 1, last = std::min(base_ + kWindow, end);
        const auto fits = [&](std::size_t place) { return place < last && !came(place) && all[place].shape == now.shape; };
        std::size_t hit = base_;
        if (!fits(hit) && !fits(hit = behind()))
            for (hit = base_ + 1; hit < last && !fits(hit); ++hit) {
            }
        if (hit < last) {
            translate(all[hit], now);
            measure(all[hit], now);
            came_ |= std::uint64_t{1} << (hit - base_);
            behind_ = hit + 1;
            ++length_;
            if (missed_ != 0 && length_ % 4 == 0)
                --missed_;
        } else {
            length_ -= length_ / 4;
            if (++missed_ > (length_ < 8 ? 2u : length_ < 16 ? 4u : 8u))
                length_ = 0;
        }
        // The window moves past what came, and leaves behind what is too far back.
        while ((came_ & 1) != 0 || behind_ > base_ + kWindow / 2) {
            came_ >>= 1;
            ++base_;
        }
        behind_ = std::max(behind_, base_);
    }

    int shift_;
    PageVector<std::uint32_t> heads_;
    std::size_t base_ = 0;      // where the window begins,
    std::uint64_t came_ = 0;    // a bit for each of its instructions that came
    std::size_t behind_ = 0;    // the place behind the one that came last
    std::size_t end_ = 0;       // the number of instructions
    std::uint32_t length_ = 0;  // how many came at this place, fewer after others; 0: no place is followed
    std::uint32_t missed_ = 0;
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

// Whether a coder that passed so many open branches, looking for those that
// end, in `instructions` instructions may leave another one open. Each of them
// takes a bit through the whole model. In programs that is one for every two
// instructions at most, but up to 254 for each in code whose branches all
// cross, which would take that much longer to unpack.
constexpr bool few_passed(std::uint64_t passed, std::uint64_t instructions) { return passed <= instructions * 4 + (std::uint64_t{1} << 16); }

// What the coders of both kinds of code share. The light version, which
// follows less and so takes less memory, is the one of the settings without
// `at_once`.
template <bool kDecode, FieldSettings kSettings> class InstructionCoder {
protected:
    static constexpr std::size_t kContexts = FieldModel<kDecode, kSettings>::kContexts, kOwnContexts = 16;  // the latter: those of each field by itself
    static constexpr std::uint32_t kFloating = 32;  // the first floating-point (or vector) register

    static constexpr bool kLight = !kSettings.at_once;
    static constexpr bool kRanks = kSettings.ranked;  // whether candidates are weighed against each other

    // The logarithm of how many slots the RegisterRanking of so many instructions has.
    static constexpr int rank_bits(std::size_t instructions) { return std::clamp(static_cast<int>(std::bit_width(instructions)) + 5, 17, 24); }

    // How many instructions what the light version does not follow is kept for.
    static constexpr std::size_t followed(std::size_t instructions) { return kLight ? 0 : instructions; }
    // The bytes that the lists here take.
    static constexpr std::uint64_t lists(std::uint64_t instructions, int halvings)
    {
        const std::uint64_t n = followed(instructions);
        return instructions * sizeof(std::uint32_t) + Repeats::bytes(instructions, instructions) + 2 * Followers::bytes(instructions) + n * (sizeof(Shape) + sizeof(Ended)) + 2 * RenamedRepeats::bytes(n) +
               Followers::bytes(n * 4) + (kRanks ? field_detail::RegisterRanking::bytes(rank_bits(instructions >> halvings)) : 0);
    }

    // `halvings`: how often the tables of the rankings are halved.
    InstructionCoder(FieldModel<kDecode, kSettings>& model, std::size_t instructions, int halvings)
        : model_(model), repeats_(instructions, instructions), short_way_(instructions), long_way_(instructions),
          alike_{RenamedRepeats(followed(instructions), 2, &Shape::shape), RenamedRepeats(followed(instructions), 5, &Shape::rough)}, roles_(followed(instructions) * 4),
          ranks_(rank_bits(instructions >> halvings))
    {
        words_.reserve(instructions);
        shapes_.reserve(followed(instructions));
        ended_.reserve(followed(instructions));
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
        for (const Foretold& t : std::span(foretold_).first(foretold_count_))
            base_[t.at] = context_of(t);
        foretold_count_ = 0;
        const std::size_t chosen = kRanks && order_ != nullptr && given_ == kOwnContexts ? std::min(kContexts, kChosen) : 0;
        if (chosen != 0)
            given_ = chosen;
        if constexpr (kContexts > kOwnContexts)
            if (given_ < kContexts)
                widen();
        if constexpr (kSettings.taught && kRanks)
            model_.choice = H(heads_[0] >> 15 & 127, f) >> 56;  // the same as below, and the field
        else if constexpr (kSettings.taught)
            model_.choice = heads_[0] >> 15 & 127;  // Arm's operation: bits 26 to 31, and 25
        else if constexpr (kSettings.by_choice && !kRanks)  // else the coder set it
            model_.choice = heads_[0] >> 11 & 63;  // Alpha's operation
        const std::uint64_t field = std::uint64_t{f} << 32;
        for (std::size_t k = 0; k < chosen; ++k) {
            const std::size_t c = (*order_)[k] % kAnywhere;
            model_.context[k] = H(c < kOwnContexts ? base_[c] : c < kChosen ? kept_[c - kOwnContexts] : 0, ((*order_)[k] >= kAnywhere ? field : current_) + k);
        }
        for (std::size_t k = chosen; k < kContexts; ++k)
            model_.context[k] = H(base_[k], ((alone_ >> k & 1) != 0 ? field : current_) + k);
        given_ = kOwnContexts;
        alone_ = 0;
        return model_.code(f, bits, value);
    }
    // A context that is made of the first `count` of `values`, which are values
    // expected of the field, by their places in model_.expected: these are
    // known only right before it is coded.
    struct Foretold {
        std::uint8_t at = 0;  // its place in `base_`
        std::array<std::uint8_t, 3> values{};
        std::uint8_t count = 0;
        bool trust = false;      // with the class of trust in the first one,
        std::uint64_t with = 0;  // and with this
    };
    std::uint64_t context_of(const Foretold& t) const
    {
        std::uint64_t h = H(t.with, t.at);
        for (std::size_t k = 0; k < t.count; ++k)
            h = H(h, foreseen(t.values[k]));
        return t.trust ? H(h, static_cast<std::uint64_t>(model_.expected[t.values[0]].trust + 1)) : h;
    }
    // More contexts for the next field behind those in `base_`, as far as the model has room.
    void also(std::span<const std::uint64_t> contexts)
    {
        const std::size_t n = std::min(contexts.size(), kContexts - given_);
        std::copy_n(contexts.begin(), n, base_.begin() + static_cast<std::ptrdiff_t>(given_));
        given_ += n;
    }
    template <std::size_t kMore> void also(const std::uint64_t (&contexts)[kMore]) { also(std::span(contexts)); }
    // Contexts beside the first sixteen in `base_`, for all fields until others
    // are kept. `order` puts all of them in the order of their worth: the
    // sixteen by 0 to 15 and these by 16 to 23; kAnywhere is added for one that
    // says it without what is known of the instruction so far (`current_`), and
    // kFieldAlone stands for one that says which field it is and no more. The
    // model takes as many as it has room for.
    static constexpr std::size_t kMostKept = 8, kChosen = kOwnContexts + kMostKept;
    static constexpr std::uint8_t kAnywhere = 32, kFieldAlone = kAnywhere + kChosen;
    using ByWorth = std::array<std::uint8_t, kChosen>;
    void keep(const std::uint64_t (&contexts)[kMostKept], const ByWorth& order)
    {
        std::copy_n(contexts, kMostKept, kept_.begin());
        order_ = &order;
    }
    // The first contexts for the next field, in the place of any set before.
    // Those that `foretold` tells of take the places in `first` that these
    // name. `alone`: a bit for each that says it without what is known of the
    // instruction so far.
    template <std::size_t kFirst, std::size_t kForetold> void contexts(const std::uint64_t (&first)[kFirst], const std::array<Foretold, kForetold>& foretold, std::uint64_t alone = 0)
    {
        alone_ = alone;
        static_assert(kFirst >= kOwnContexts && kForetold <= kMostForetold);  // widen() has no more than the rest
        given_ = foretold_count_ = 0;
        also(std::span(first));
        for (const Foretold& t : foretold)
            if (t.at < given_)
                foretold_[foretold_count_++] = t;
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
        for (std::size_t e = Repeats::kSearches; e < model_.expected.size(); ++e)
            model_.expected[e].trust = -1;
        if (shift >= 0)
            for (std::size_t q = 0; q < Repeats::kSearches; ++q)
                if (trust_[q] >= 0 && (guess_[q] >> shift & mask) != r)
                    trust_[q] = -1;
        return r;
    }

    // The contexts that are the same for every field, which follow the given
    // ones where the model has more: what the repeats expect of it
    // (model_.expected), and more of the instructions before.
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
                                                 kLight ? h(11, plains_[2]) : h(11, foreseen(4), foreseen(5), first),
                                                 h(12, deep_[written_[0]], deep_[written_[1]]),
                                                 h(13, arguments_, call_),
                                                 h(14, unread_hash_, heads_[0]),
                                                 h(15, heads_[0], heads_[1], written_[0]),
                                                 h(16, first, second, guess(2), heads_[0])};
        std::copy_n(more.begin(), std::min(kContexts - given_, more.size()), base_.begin() + static_cast<std::ptrdiff_t>(given_));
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
    // A register, foreseen by the part it plays as well: which one, counted
    // from the register used last, stood here the last time that the same was
    // done after the same instructions. `code` codes the field `f`, a register
    // of `bank`, of an instruction with the head `head`.
    template <class Code> std::uint32_t by_role(std::size_t f, std::size_t bank, std::uint32_t head, const Code& code)
    {
        const std::uint64_t now = H(H(played_, head), f);
        const std::uint64_t after = H(now, before_[0]);
        const std::array<std::uint64_t, 4> keys{H(H(after, before_[1]), 1), H(after, 2), H(H(H(now, heads_[0]), heads_[1]), 3), H(now, 4)};
        for (std::size_t k = 0; k < keys.size(); ++k) {
            const std::uint32_t role = roles_.value(keys[k]);
            const int times = roles_.times(keys[k]);
            if (role != 0 && (times > 0 || k == 0 || k == keys.size() - 1)) {
                // Without the instructions before it is as weak a sign however often it came. In
                // Alpha's code the classes left free are those of the start of a function.
                const bool weak = !kSettings.taught && k == keys.size() - 1;
                model_.expected[3] = {used_[bank].at(role - 1), static_cast<int>(k) * 8 + (weak ? 0 : times)};
                break;
            }
        }
        const std::uint32_t r = code();
        const std::uint32_t role = used_[bank].rank(r) + 1;
        for (const std::uint64_t key : keys)
            roles_.learn(key, role);
        played_ = H(played_, role);
        return r;
    }

    // Codes a field with `code`, whose candidates `ranking` weighed: `votes`.
    template <class Ranking, class Code> std::uint32_t by_votes(const field_detail::Votes& votes, const Ranking& ranking, const Code& code)
    {
        if constexpr (kSettings.expects > 6) {
            const std::array<std::size_t, 2> best = ranking.best();
            for (std::size_t k = 0; k < best.size(); ++k)
                if (best[k] < votes.count)
                    model_.expected[8 + k] = {ranking.value(best[k]), ranking.trust(best[k])};
        }
        model_.votes = &votes;
        const std::uint32_t v = code();
        model_.votes = nullptr;
        return v;
    }
    // Codes a field with `code`; where its bits have to be coded, `voters` weighs its candidates.
    template <class Code> std::uint32_t by_voters(field_detail::Voters& voters, const Code& code)
    {
        model_.voters = &voters;
        const std::uint32_t v = code();
        model_.voters = nullptr;
        return v;
    }

    // Codes a register of `bank` with `code`. Where its bits have to be coded,
    // the registers of the bank are weighed against each other. `kinds`: see
    // RegisterRanking::ask. `reads`: the instruction does so; else it writes the register.
    template <class Code>
    std::uint32_t by_rank(const field_detail::RegisterRanking::Asked& asked, std::uint32_t bank, const field_detail::RegisterRanking::Values& values, const std::array<std::uint8_t, 64>& kinds,
                          bool reads, const Code& code)
    {
        ranks_.ask(asked, bank, values, kinds);
        const std::uint32_t r = by_voters(ranks_, code);
        ranks_.named(bank * 32 + r, asked.what, values.flat[bank * 32 + r], reads);
        return r;
    }

    // One decision under the contexts in `base_`, each with `with`, and the
    // values that are expected of it; `kind` chooses the weights.
    bool decide(std::size_t f, bool value, std::size_t kind, std::uint64_t with)
    {
        const std::size_t kind_before = std::exchange(model_.kind, kind);
        const std::uint64_t current_before = std::exchange(current_, with);
        const bool r = coded(f, 1, value ? 1 : 0) != 0;
        model_.kind = kind_before;
        current_ = current_before;
        for (Expected& e : model_.expected)
            e.trust = -1;
        return r;
    }

    // Codes whether a branch at `here` leads forward to a place in its function,
    // as it `goes`. Then its distance is not coded here: the branch is open
    // until the instruction `target` that it leads to, and the instructions
    // before are kept with the distance 0 for it, which `went` tells of a word.
    template <class Went> bool goes_forward(std::size_t f, bool goes, std::size_t kind, std::uint32_t here, std::uint32_t target, std::uint32_t head, const Went& went)
    {
        for (std::size_t q = 0; q < Repeats::kSearches; ++q)
            model_.expected[q] = {went(guess_[q]) ? 1u : 0u, trust_[q]};
        for (std::size_t k = 0; k < alike_.size(); ++k)
            if (alike_trust_[k] >= 0)
                model_.expected[4 + k] = {went(words_[alike_[k].place()]) ? 1u : 0u, alike_trust_[k]};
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
        const bool r = decide(f, goes, kind, current_);
        for (std::size_t q = 0; q < Repeats::kSearches; ++q)
            if (went(guess_[q]) != r)
                trust_[q] = -1;
        for (std::size_t k = 0; k < alike_.size(); ++k)
            if (alike_trust_[k] >= 0 && went(words_[alike_[k].place()]) != r)
                alike_trust_[k] = -1;
        if (r)
            open_.push_back({here, target, head, plains_[0]});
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
    // instruction `here`, where `ended` others did; `with` as for decide();
    // `row`: where `here` stands from a multiple of what places are put at, if that says something; `more`: further contexts.
    bool one_ends(std::size_t f, std::uint32_t here, std::size_t among, std::uint32_t ended, std::uint64_t with, std::uint64_t row = 0, std::span<const std::uint64_t> more = {})
    {
        const OpenBranch& last = open_[among - 1];
        const std::uint32_t since = std::min(here - last.at, 40u), left = std::min(to_start_, 40u);
        const std::size_t open = std::min<std::size_t>(among, 7);
        expect_of_ended([&](const Ended& e) { return e.count > ended; });
        base_ = {0,
                 H(1, plains_[0]),
                 H(H(2, plains_[0]), plains_[1]),
                 H(H(H(3, plains_[0]), plains_[1]), plains_[2]),
                 row == 0 ? H(4, heads_[0]) : H(H(4, heads_[0]), row),
                 H(H(5, heads_[0]), heads_[1]),
                 H(H(6, heads_[0]), last.head),
                 H(H(7, since), last.head),
                 H(H(8, open), left),
                 H(H(9, heads_[0]), open),
                 row == 0 ? H(H(10, heads_[0]), since) : H(H(H(10, heads_[0]), since), row),
                 H(H(H(11, last.head), among > 1 ? open_[among - 2].head : 0), open),
                 H(12, origin_),
                 H(H(H(13, heads_[0]), heads_[1]), heads_[2]),
                 H(H(14, unread_hash_), arguments_),
                 H(H(H(15, call_), std::min<std::uint32_t>(since_call_, 20)), left)};
        also(more);
        const auto candidates = std::span(open_).first(among);
        const bool one = !kDecode && std::any_of(candidates.begin(), candidates.end(), [here](const OpenBranch& b) { return b.target == here; });
        return decide(f, one, std::min(since, 7u) * 8 + open, with);
    }
    // Codes which one that is, from the last one back, and returns its place in open_.
    std::size_t which_ends(std::size_t f, std::uint32_t here, std::size_t among, std::uint32_t ended, std::uint64_t with)
    {
        const std::uint32_t left = std::min(to_start_, 40u);
        for (std::size_t k = among - 1; k > 0; --k) {
            ++passed_;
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
            if (decide(f, !kDecode && b.target == here, step * 8 + less, with))
                return k;
        }
        return 0;
    }
    // `count` open branches ended before this instruction, `first` of them left
    // after the first that was named.
    void ended(std::uint32_t count, std::size_t first)
    {
        // push_back() here makes GCC 13 warn of a write past the end.
        ended_.resize(ended_.size() + 1, Ended{static_cast<std::uint8_t>(count), static_cast<std::uint8_t>(first)});
        if (count != 0) {
            led_here_ = true;
            unread_hash_ = unread_.last();
            origin_ = deep_[written_[0]];
        }
    }
    // After an instruction of the shape `s`.
    void did(const Shape& s)
    {
        before_ = {s.shape, before_[0]};
        shapes_.push_back(s);
        for (RenamedRepeats& a : alike_)
            a.next(shapes_);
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
    std::size_t given_ = kOwnContexts;  // how many of these the coder set for this field,
    static constexpr std::size_t kMostForetold = 8;
    std::array<Foretold, kMostForetold> foretold_{};  // and those among them that are made of what is expected of it
    std::size_t foretold_count_ = 0;
    std::uint64_t alone_ = 0;  // a bit for each that does not go with `current_`
    std::array<std::uint64_t, kMostKept> kept_{};  // further contexts for all fields,
    const ByWorth* order_ = nullptr;                // and which of all come first (keep)
    std::uint64_t current_ = 0;        // what is known of this instruction

    // What the light version does not follow.
    static constexpr std::size_t kMostOpen = 255;
    // Whether one more may be left open. Only the version that weighs candidates minds how many it passed.
    bool may_open() const { return open_.size() < kMostOpen && (!kRanks || few_passed(passed_, words_.size())); }
    std::uint64_t passed_ = 0;  // open branches that which_ends went by
    static constexpr std::uint32_t kFarthestEnd = 3000;  // instructions; a branch that leads farther is coded by its distance
    static constexpr std::uint32_t kFar = 300;           // the farthest starts of functions told apart
    static constexpr std::uint32_t kFarthestSeen = 14;   // the same of the places that branches lead to
    static constexpr std::uint32_t kSomewhere = 20;      // stands for the way to one that is not known: branches are open
    // A branch that leads forward and whose end is not reached yet.
    struct OpenBranch {
        std::uint32_t at, target;   // instructions of the section; the encoder alone knows the latter
        std::uint32_t head, plain;  // the latter: of the instruction before it
    };
    std::vector<OpenBranch> open_;                // in the order they left
    // Before an instruction: how many open branches ended there, and how many of them left after the first that was named.
    struct Ended {
        std::uint8_t count, first;
    };
    PageVector<Ended> ended_;                     // by instruction
    PageVector<Shape> shapes_;                    // of the instructions before
    std::array<std::uint32_t, 2> before_{};       // the last two of them
    std::array<RenamedRepeats, 2> alike_;
    std::array<int, 2> alike_trust_{-1, -1};      // in what they say of this instruction
    std::array<Order, 2> used_;                   // the registers of both banks
    Followers roles_;                             // the parts that registers played
    std::uint64_t played_ = 0;                    // by those of this instruction
    std::uint32_t registers_ = 0, floating_ = 0;  // of this instruction, as in Shape
    std::uint32_t room_ = 0;                      // instructions before the next start of a function, where one is known
    std::uint32_t to_start_ = 0;                  // the same, up to kFar; 0: not known (the light version for Alpha's code has its own, up to 12)
    std::uint32_t to_near_ = 0;                   // how many before the nearest place that a branch leads to, and one; 0: none is known
    std::uint32_t length_ = 0;                    // of this function, as a class; 0: not known
    // A coder without a ranking has nothing here.
    struct NoRanking {
        explicit NoRanking(int) {}
    };
    [[no_unique_address]] std::conditional_t<kRanks, field_detail::RegisterRanking, NoRanking> ranks_;
};

// 64-bit Arm code. The light version takes the loads and stores that name one
// register for operations on registers, and operations on registers for loads
// and stores of two: they are coded whole all the same, but few contexts say
// what they are meant to.
template <bool kDecode, FieldSettings kSettings> class ArmCoder : InstructionCoder<kDecode, kSettings> {
    using Base = InstructionCoder<kDecode, kSettings>;
    using Base::H, Base::base_, Base::current_, Base::deep_, Base::flat_, Base::heads_, Base::plains_, Base::written_, Base::unread_, Base::ahead_, Base::based_,
        Base::based2_, Base::arguments_, Base::since_call_, Base::in_function_, Base::call_, Base::last_target_, Base::led_here_, Base::unread_hash_, Base::origin_,
        Base::model_, Base::guess_, Base::trust_, Base::repeats_, Base::kFloating;
    using Base::kLight, Base::kFar, Base::kFarthestSeen, Base::kSomewhere, Base::kFarthestEnd, Base::kMostOpen, Base::open_, Base::shapes_, Base::alike_,
        Base::alike_trust_, Base::used_, Base::played_, Base::registers_, Base::floating_, Base::room_, Base::to_start_, Base::to_near_, Base::length_, Base::kRanks, Base::ranks_;
    using FrameRanking = field_detail::FrameRanking;
    using RecallRanking = field_detail::RecallRanking;

public:
    // `halvings`: how often the tables of the rankings are halved.
    ArmCoder(FieldModel<kDecode, kSettings>& model, std::size_t instructions, int halvings = 0) : Base(model, instructions, halvings), full_(instructions, halvings) { numbers_.reserve(instructions); }
    // The bytes that one for `instructions` instructions takes.
    static constexpr std::uint64_t memory(std::uint64_t instructions, int halvings)
    {
        return sizeof(ArmCoder) + Base::lists(instructions, halvings) + instructions * sizeof(std::uint32_t) + std::conditional_t<kRanks, Full, Nothing>::bytes(instructions, halvings);
    }

    // The section `words`, whose first instruction runs at `address`, of a
    // program with the constants `literals`, whose functions and stubs start
    // at `starts` (CodeHints).
    void section(std::span<std::uint32_t> words, std::uint64_t address, LiteralOrder& literals, std::span<const std::uint32_t> starts, CallSites& sites)
    {
        words_of_section_ = words;
        literals_ = &literals;
        if constexpr (kRanks)
            if (starts.data() != starts_.data() || starts.size() != starts_.size())
                full_.start_program(starts.size());
        starts_ = starts;
        sites_ = &sites;
        sites.start(static_cast<std::uint32_t>(address >> 2));
        next_start_ = static_cast<std::size_t>(std::lower_bound(starts.begin(), starts.end(), static_cast<std::uint32_t>(address >> 2)) - starts.begin());
        arrivals_.clear();
        open_.clear();
        left_.clear();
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

    enum Field : std::size_t {
        kTop, kMore, kFunction, kTarget, kFirst, kSecond, kPair, kSix, kImmediate12, kBitmask, kImmediate16, kImmediate9, kImmediate7, kPage, kLow, kCall, kJump,
        kBranch19, kBranch14, kBit, kRest, kNumbered, kToFunction, kForward, kEnds, kWhich
    };

    // The order of the contexts (Base::keep) of operations, registers, numbers,
    // places, distances of branches, and decisions about open branches.
    using ByWorth = typename Base::ByWorth;
    static constexpr std::uint8_t kAnywhere = Base::kAnywhere, kFieldAlone = Base::kFieldAlone;
    static constexpr ByWorth kForOperations{0, 1, 5, 6, 7, 9, kAnywhere + 2, 11, 12, kAnywhere + 14, 15, 16, 17, 18, 19, 21, 2, 3, 4, 8, 13, 20, 22, 23};
    static constexpr ByWorth kForRegisters{0, kAnywhere + 2, 2, 3, 23, 5, 8, 9, 11, 12, kAnywhere + 6, kAnywhere + 15, 16, kAnywhere + 11, kAnywhere + 10, kAnywhere + 14, 13, 17, 21, 22, 20, 19, 10, 7};
    static constexpr ByWorth kForNumbers{0, 3, kAnywhere + 4, 5, kAnywhere + 9, 7, 8, 10, 11, 14, 16, 17, 18, 21, kAnywhere + 2, kFieldAlone, 20, 9, 15, 1, 23, 13, 2, 19};
    static constexpr ByWorth kForPlaces{1, kAnywhere + 6, 5, kAnywhere + 23, 8, 10, 11, 12, 13, 15, 16, 17, 3, 19, kAnywhere + 10, kAnywhere + 0, 14, 20, 22, 21, 0, 4, 2, 7};
    static constexpr ByWorth kForBranches{5, 6, kAnywhere + 18, 9, kAnywhere + 16, 12, 13, 14, 15, 16, kAnywhere + 21, 18, 20, kAnywhere + 8, 22, kAnywhere + 0, 2, 19, 23, 3, 7, 11, 4, 0};
    static constexpr ByWorth kForEnds{kFieldAlone, 1, 2, 4, 5, 6, 8, 11, 12, 13, kAnywhere + 19, 16, kAnywhere + 12, 18, kAnywhere + 8, 20, 3, 7, 9, 10, 14, 21, 22, 23};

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
        if constexpr (kRanks)
            this->keep({H(H(H(21, function_), head_), more), H(H(22, function_), arguments_), H(23, type_of(written_[0])), H(H(24, plains_[0]), heads_[1]), H(H(25, full_.normal[0]), full_.normal[1]),
                        H(H(H(H(26, function_), head_), more), heads_[0]), H(27, full_.normal[0]), H(H(28, type_of(word_ & 31)), type_of(word_ >> 5 & 31))}, kForRegisters);
        return row;
    }
    std::uint32_t register_field(Field f, std::uint32_t x, int shift)
    {
        const std::size_t row = register_contexts(static_cast<std::uint32_t>(shift));
        std::uint32_t r = 0;
        if constexpr (kLight) {
            r = part(f, 5, x, shift);
        } else {
            const auto place = static_cast<std::size_t>(std::find(kRegisterShifts.begin(), kRegisterShifts.end(), shift) - kRegisterShifts.begin());
            const std::uint32_t bank = floating_ >> place & 1;
            const auto code = [&] { return this->by_role(f, bank, head_, [&] { return part(f, 5, x, shift, static_cast<int>(place)); }); };
            if constexpr (kRanks)
                r = this->by_rank({.set = (head_ * 0x9E3779B1u >> 24) << 2 | place,
                                   .what = std::uint64_t{head_} * 8 + place,
                                   .before = heads_[0],
                                   .call = arguments_,
                                   .earlier = heads_[1],
                                   .group = head_ >> 11,
                                   .place = static_cast<std::uint32_t>(place)},
                                  bank, {flat_, chain_}, kRegisterKinds, true, code);
            else
                r = code();
            registers_ |= 1u << place;
        }
        last_register2_[row] = last_register_[row];
        last_register_[row] = r;
        current_ = H(current_, r);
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
                there[k] = translated(alike_[k].place(), alike_[k], bits, shift, place);
                if (model_.expected[4 + k].trust < 0)
                    model_.expected[4 + k] = {there[k], alike_trust_[k]};
            }
            std::array<std::uint32_t, LooseRepeats::kWays> loose{};
            if constexpr (kRanks)
                for (std::size_t k = 0; k < loose.size(); ++k)
                    if (full_.loose_trust[k] >= 0) {
                        loose[k] = translated(full_.loose.place(k), full_.loose, bits, shift, place);
                        model_.expected[6 + k] = {loose[k], full_.loose_trust[k]};
                    }
            const std::uint32_t end = (ending_.next() != nullptr ? *ending_.next() : return_) >> shift & ((1u << bits) - 1);
            if (may_end_ && model_.expected[3].trust < 0)
                model_.expected[3] = {end, end_trust()};
            const std::uint32_t v = of_operation(f, place) ? operation_part(f, bits, value, shift) : Base::field(f, bits, value, shift);
            may_end_ = may_end_ && v == end;
            if constexpr (kRanks)
                for (std::size_t k = 0; k < loose.size(); ++k)
                    if (loose[k] != v && place < 0)
                        full_.loose_trust[k] = -1;
            // Another register says little against a place, but any other difference that something else is done.
            for (std::size_t k = 0; k < alike_.size(); ++k)
                if (alike_trust_[k] >= 0 && there[k] != v)
                    alike_trust_[k] = place >= 0 ? alike_trust_[k] | 3 : -1;
            return v;
        }
    }

    // What the `bits` bits at `shift` of the instruction number `there` are
    // here, with its registers and its place of the stack as `renaming` has
    // them; `place`: as for field().
    std::uint32_t translated(std::size_t there, const Renaming& renaming, int bits, int shift, int place) const
    {
        const Shape& s = shapes_[there];
        const std::uint32_t v = s.word >> shift & ((1u << bits) - 1);
        if (place >= 0)
            return (s.registers >> place & 1) != 0 ? renaming.here(s.floating >> place & 1, v) : v;
        if (s.on_stack)
            if (const StackNumber n = stack_number(s.word); n.shift == shift && n.bits == bits)
                return moved(n, v, renaming.moved());
        return v;
    }
    // Whether a field says what the instruction does, and not with which registers and numbers.
    static constexpr bool of_operation(Field f, int place)
    {
        return kRanks && place < 0 && (f == kTop || f == kMore || f == kBit || f == kFunction || f == kSix || f == kRest || f == kTarget);
    }
    // Such a field, whose values are weighed by the operations that they lead to.
    std::uint32_t operation_part(Field f, int bits, std::uint32_t value, int shift)
    {
        if constexpr (kRanks) {
            full_.operations.field(shift, bits);
            const std::uint32_t v = this->by_voters(full_.operations, [&] { return Base::field(f, bits, value, shift); });
            full_.operations.field_was(v);
            return v;
        } else {
            return Base::field(f, bits, value, shift);
        }
    }
    // Before an instruction, whose contexts are set: what operations may come.
    void ask_operation()
    {
        RecallRanking::Guesses guesses = RecallRanking::kNoGuesses;
        for (std::size_t q = 0; q < trust_.size(); ++q)
            if (trust_[q] >= 0)
                guesses[q] = full_.done[repeats_.place(q)];
        for (std::size_t q = 0; q < alike_.size(); ++q)
            if (alike_trust_[q] >= 0)
                guesses[3 + q] = full_.done[alike_[q].place()];
        for (std::size_t q = 0; q < full_.loose_trust.size(); ++q)
            if (full_.loose_trust[q] >= 0)
                guesses[5 + q] = full_.done[full_.loose.place(q)];
        full_.operations.ask(heads_[0] * 0x9E3779B1u >> 23,
                             {base_[11], base_[6], base_[9], H(origin_, heads_[0]), H(arguments_, unread_hash_), base_[3], base_[1], H(H(full_.normal[0], full_.normal[1]), 1)}, guesses);
    }
    // The instruction without the numbers of its registers and any others, and
    // without the bits that are coded with the distance of an ADR or ADRP.
    std::uint32_t operation() const
    {
        if ((word_ & 0x1f000000) == 0x10000000)
            return word_ & 0x9f000000;
        std::uint32_t w = word_ & ~numbers_of(word_);
        if ((word_ & 0xfe000000) == 0x54000000 || (word_ & 0x7e000000) == 0x34000000)
            w &= ~(0x7ffffu << 5);
        else if ((word_ & 0x7e000000) == 0x36000000)
            w &= ~(0x3fffu << 5);
        return without_registers(w);
    }
    std::uint32_t without_registers(std::uint32_t word) const
    {
        for (std::size_t i = 0; i < kRegisterShifts.size(); ++i)
            if ((registers_ >> i & 1) != 0)
                word &= ~(31u << kRegisterShifts[i]);
        return word;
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
        if constexpr (kRanks)
            this->keep({31, H(H(21, flat_[to]), flat_[from]), H(H(22, function_), type_of(from)), H(23, type_of(from)), H(H(24, function_), to), H(H(25, function_), from), H(H(26, type_of(from)), to),
                        H(H(27, type_of(from)), based_[from])}, kForNumbers);
    }
    void number_was(std::uint32_t to, std::uint32_t from, std::uint32_t v)
    {
        pair_number_[pair_row(to, from)] = v;
        based2_[from] = based_[from];
        based_[from] = v;
    }
    std::size_t pair_row(std::uint32_t to, std::uint32_t from) const { return (head_ * 0x9E3779B1u + to * 32 + from) >> 20; }

    // Before the instruction `here`: codes which of the open branches end at
    // it, one after the other, from the last one back.
    void end_branches(std::uint32_t here)
    {
        const bool jumped = leads_away(word_);
        if constexpr (kRanks)
            if (!open_.empty())
                keep_for_branches();
        std::uint32_t ended = 0;
        std::size_t first = 0;
        for (std::size_t among = open_.size(); among > 0; ++ended) {
            const std::uint64_t with = H(std::min(ended, 4u), jumped ? 1 : 0);
            if (!this->one_ends(kEnds, here, among, ended, with))
                break;
            const std::size_t k = this->which_ends(kWhich, here, among, ended, with);
            const Left& b = left_[k];
            if constexpr (kDecode)
                words_of_section_[open_[k].at] |= ((here - open_[k].at) & ((1u << b.bits) - 1)) << b.shift;
            if (ended == 0) {
                first = among - 1 - k;
                if (jumped)
                    go_on_from(b.state);
            }
            open_.erase(open_.begin() + static_cast<std::ptrdiff_t>(k));
            left_.erase(left_.begin() + static_cast<std::ptrdiff_t>(k));
            among = k;
        }
        this->ended(ended, first);
    }

    // Further contexts of the decisions about open branches.
    void keep_for_branches()
    {
        const std::array<std::uint64_t, 3>& n = full_.normal;
        const std::uint64_t last = open_.empty() ? 0 : H(open_.back().head, open_.back().plain);
        this->keep({H(H(H(H(21, heads_[0]), heads_[1]), heads_[2]), heads_[3]), H(H(22, plains_[0]), open_.size()), H(H(H(23, n[0]), n[1]), n[2]), H(24, last), H(25, n[0]), H(H(26, n[0]), n[1]),
                    H(H(27, written_[0]), heads_[0]), H(H(H(28, static_cast<std::uint64_t>(trust_[0] + 1)), static_cast<std::uint64_t>(trust_[1] + 1)), static_cast<std::uint64_t>(trust_[2] + 1))}, kForEnds);
    }

    // Codes whether the branch `x`, whose distance is `bits` bits at `shift`, is one to leave open (goes_forward).
    bool leads_forward(Field f, int bits, std::uint32_t x, int shift, std::uint32_t here)
    {
        const std::uint32_t mask = (1u << bits) - 1, distance = x >> shift & mask;
        if constexpr (kRanks)
            keep_for_branches();
        const bool goes = distance != 0 && distance >> (bits - 1) == 0 && distance <= kFarthestEnd && distance < room_ && distance < words_of_section_.size() - here;
        if (!this->goes_forward(kForward, goes, f, here, here + distance, head_, [&](std::uint32_t word) { return (word >> shift & mask) == 0; }))
            return false;
        left_.push_back({shift, bits, state()});
        return true;
    }

    // The displacement of a branch inside the function.
    void branch(Field f, int bits, std::uint32_t x, int shift, std::uint32_t here)
    {
        if constexpr (!kLight)
            if (this->may_open() && leads_forward(f, bits, x, shift, here))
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
        if constexpr (kRanks)
            this->keep({H(H(H(H(21, heads_[0]), heads_[1]), heads_[2]), heads_[3]), H(22, type_of(written_[0])), H(H(23, full_.compared), last), H(H(24, function_), heads_[0]), H(25, function_),
                        H(26, full_.normal[0]), H(H(27, full_.normal[0]), full_.normal[1]), H(H(28, type_of(written_[0])), heads_[0])}, kForBranches);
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
        std::array<std::uint64_t, kRanks ? 64 : 0> type;
    };
    State state() const
    {
        State s{deep_, flat_, chain_, written_, unread_, arguments_, call_, since_call_, heads_[0], heads_[1], plains_[0], plains_[1], {}};
        if constexpr (kRanks)
            s.type = full_.type;
        return s;
    }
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
        if constexpr (kRanks)
            full_.type = from.type;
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
        if constexpr (kRanks)
            this->keep({H(H(H(H(21, heads_[0]), heads_[1]), heads_[2]), heads_[3]), H(22, type_of(0)), H(H(H(23, calls_[0]), calls_[1]), arguments_), H(H(24, function_), heads_[0]), H(H(25, type_of(0)), type_of(1)),
                        H(26, full_.normal[0]), H(H(27, full_.normal[0]), full_.normal[1]), H(H(H(H(28, type_of(0)), type_of(1)), type_of(2)), arguments_)}, kForPlaces);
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
        const auto code = [&] { return Base::field(f, bits, value & mask, -1); };
        std::uint32_t r = 0;
        if (f == kCall && !starts_.empty())
            r = function_called(value & mask, to_function);
        else if constexpr (kRanks)
            r = recalled(f == kCall ? 2 : 3, f, {pages_[0], H(pages_[0], pages_[1]), plains_[0], calls_[0], function_, H(plains_[0], plains_[1]), H(function_, heads_[0]), H(arguments_, heads_[0])},
                         expected_places(), bits, code);
        else
            r = code();
        this->short_way_.learn(by_calls, r);
        this->long_way_.learn(by_code, r);
        return r;
    }

    // Codes a field of `bits` bits with `code`, its candidates being values that
    // came after the same `contexts`; the rest is as for RecallRanking::ask.
    template <class Code> std::uint32_t recalled(std::size_t set, std::uint64_t key, const RecallRanking::Contexts& contexts, const RecallRanking::Guesses& guesses, int bits, const Code& code)
    {
        full_.recall.ask(set, key, contexts, guesses, bits);
        const std::uint32_t v = this->by_voters(full_.recall, code);
        full_.recall.came(v);
        return v;
    }
    // The places that are expected of a call or an ADRP.
    RecallRanking::Guesses expected_places() const
    {
        RecallRanking::Guesses g = RecallRanking::kNoGuesses;
        for (std::size_t e = 0; e < 3; ++e)
            if (model_.expected[3 + e].trust >= 0)
                g[e] = model_.expected[3 + e].value;
        return g;
    }
    // The functions that are expected, by their numbers. Those called for the
    // first time often follow each other, or stand next to the one that calls:
    // the next ones not yet called of both, in both directions, may come too.
    RecallRanking::Guesses expected_functions() const
    {
        RecallRanking::Guesses g = expected_places();
        const auto next = [&](std::size_t from, std::size_t step) {
            for (int n = 0; n < 64; ++n)
                if (from += step; from >= full_.called.size())
                    break;
                else if (!full_.called[from])
                    return static_cast<std::uint32_t>(from);
            return RecallRanking::kNone;
        };
        const std::size_t up = 1, down = ~std::size_t{0}, self = next_start_ - 1;
        g[3] = next(full_.first_called, up);
        g[4] = next(full_.first_called, down);
        g[5] = next(self, up);
        g[6] = next(self, down);
        return g;
    }
    // What the repeats say of the `bits` bits at `shift`.
    RecallRanking::Guesses repeated(int bits, int shift) const
    {
        const std::uint32_t mask = (1u << bits) - 1;
        RecallRanking::Guesses g = RecallRanking::kNoGuesses;
        for (std::size_t q = 0; q < trust_.size(); ++q)
            if (trust_[q] >= 0)
                g[q] = guess_[q] >> shift & mask;
        for (std::size_t q = 0; q < alike_.size(); ++q)
            if (alike_trust_[q] >= 0)
                g[3 + q] = shapes_[alike_[q].place()].word >> shift & mask;
        return g;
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
        const int bits = static_cast<int>(std::bit_width(starts_.size() - 1));
        const auto code = [&] { return Base::field(kNumbered, bits, static_cast<std::uint32_t>(called), -1); };
        std::uint32_t k = 0;
        if constexpr (kRanks)
            k = recalled(sure ? 1 : 0, kNumbered, {calls_[0], H(calls_[0], calls_[1]), plains_[0], H(H(type_of(0), type_of(1)), arguments_), H(flat_[0], arguments_), function_, H(plains_[0], plains_[1]),
                         H(arguments_, heads_[0])}, expected_functions(), bits, code);
        else
            k = code();
        if constexpr (kRanks)
            if (k < full_.called.size() && !full_.called[k]) {
                full_.called[k] = true;
                full_.first_called = k;
            }
        return starts_[std::min<std::size_t>(k, starts_.size() - 1)] & kPlaceMask;
    }

    // `deep` is made of deep_ of what the instruction read. In the first
    // version that is the whole history of the value. In the second, deep_ is
    // the last step alone, as flat_ is, so that `deep` holds the last two:
    // those are kept in chain_.
    // `type`: a third way to tell how the value came to be, by operations and
    // numbers alone, as far back as the start of the function.
    void write_register(std::uint32_t r, std::uint64_t deep, std::uint64_t flat, std::uint64_t type)
    {
        if constexpr (!kLight)
            chain_[r] = deep;
        if constexpr (kRanks) {
            ranks_.wrote(r);
            full_.type[r] = type;
        }
        Base::write_register(r, kLight ? deep : flat, flat);
        if (r < 8)
            arguments_ |= 1u << r;
    }
    void fresh_function()
    {
        this->fresh_registers();
        if constexpr (kRanks)
            ranks_.start_function(), full_.start_function();
        chain_ = deep_;
        ++function_;
        length_ = 0;
        if constexpr (kRanks)
            full_.type = deep_;
        ending_.clear();
        return_ = kReturn;
    }
    std::uint64_t type_of(std::uint32_t r) const
    {
        if constexpr (kRanks)
            return full_.type[r];
        else
            return 0;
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
            if constexpr (kRanks)
                ranks_.next();
            may_end_ = true;
            for (std::size_t k = 0; k < alike_.size(); ++k)
                alike_trust_[k] = alike_[k].found() ? alike_[k].trust() : -1;
            if constexpr (kRanks)
                for (std::size_t k = 0; k < full_.loose_trust.size(); ++k)
                    full_.loose_trust[k] = full_.loose.found(k) ? full_.loose.trust(k) : -1;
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
        if constexpr (kRanks) {
            const auto there = [&](std::size_t k) { return alike_trust_[k] >= 0 ? std::uint64_t{shapes_[alike_[k].place()].rough} + 1 : 0; };
            this->keep({H(H(21, arguments_), unread_hash_), H(H(H(22, heads_[0]), heads_[1]), arguments_), H(H(23, there(0)), there(1)), H(H(24, type_of(written_[0])), heads_[0]),
                        H(H(25, flat_[written_[0]]), flat_[written_[1]]), H(H(H(H(26, heads_[0]), heads_[1]), heads_[2]), heads_[3]), H(H(H(27, plains_[0]), heads_[1]), heads_[2]), H(28, full_.normal[0])}, kForOperations);
            ask_operation();
        }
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
        if constexpr (kRanks) {
            follow_pointers();
            full_.operations.came(operation());
            full_.done.push_back(operation());
            full_.normal = {H(without_registers(plain_), played_), full_.normal[0], full_.normal[1]};
            if (compares(word_))
                full_.compared = head_;
        }
        ++since_call_;
        ++in_function_;
        just_called_ = called;
        if (called) {
            since_call_ = arguments_ = 0;
            for (std::uint32_t r = 0; r < 18; ++r) {
                chain_[r] = deep_[r] = flat_[r] = H(r, r == 0 ? call_ : 0);
                if constexpr (kRanks) {
                    ranks_.forget(r, r == 0 ? 1 : 2);
                    full_.type[r] = flat_[r];
                }
            }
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
        this->did({word_, shape, rough, static_cast<std::uint8_t>(registers_), static_cast<std::uint8_t>(floating_), on_stack, on_stack ? stack_place(number, word_) : 0});
        if constexpr (kRanks)
            full_.loose.next(shapes_);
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
    // The same of an instruction that counts from any other pointer.
    static StackNumber pointer_number(std::uint32_t word)
    {
        if ((word >> 27 & 1) != 0)
            return stack_number((word & ~(31u << 5)) | kStack << 5);
        return (word & 0x7fc00000) == 0x11000000 ? StackNumber{10, 12, 0} : StackNumber{};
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
                write_register(to, page_origin(page), page_origin(page), kOnPage);
            } else {
                register_contexts(9);
                d = field(kRest, 21, distance, -1);
                plain_ = 0x10000000u | to;
                write_register(to, 98, 98, kInPage);
            }
            word_ |= (d >> 2) << 5 | (d & 3) << 29;
            return;
        }
        word_ |= k << 22;
        head_ |= k;
        current_ = head_;
        // Where the registers are weighed against each other, those that an instruction reads tell more of the one it writes than it does of them.
        const bool wide_move = k == 10 || k == 11, reads_first = kRanks && !wide_move;
        std::uint32_t from = reads_first ? register_field(kFirst, x, 5) : 0;
        const std::uint32_t to = register_field(kTarget, x, 0);
        if (wide_move) {
            const std::uint32_t s = part(kBit, 1, x, 21);
            current_ = H(head_, H(to, s));
            base_[4] = deep_[to];
            const auto code = [&] { return part(kImmediate16, 16, x, 5); };
            std::uint32_t v = 0;
            if constexpr (kRanks)
                v = recalled(512 + (head_ * 0x9E3779B1u >> 25) * 2 + s, H(head_, s), {to, plains_[0], H(plains_[0], plains_[1]), H(calls_[0], to), H(function_, to), deep_[to],
                             H(calls_[0], H(arguments_, since_call_)), H(to, heads_[0])}, RecallRanking::kNoGuesses, 16, code);
            else
                v = code();
            plain_ = word_;
            write_register(to, H(97, word_ & 0xffffffe0u), H(97, v), H(97, word_ & 0xffffffe0u));
            return;
        }
        if (!reads_first)
            from = register_field(kFirst, x, 5);
        unread_.read(from);
        number_contexts(to, from);
        const std::uint64_t origin = flat_[from];
        const bool page = holds_page(from);
        if (k < 8)
            expect_low(from, 0);
        const std::uint32_t v = number_field(k >= 8 ? kBitmask : page ? kLow : kImmediate12, 12, x, 10, FrameRanking::kAddress, to);
        plain_ = word_;
        number_was(to, from, v);
        if (k < 8 && page) {
            lows_.put(static_cast<std::uint32_t>(origin), v);
            if (!kLight)
                literals_->named(page_in(from), v);
        }
        write_register(to, H(H(head_, v), deep_[from]), H(head_, v), k < 8 && page ? kInPage : H(H(head_, v), type_of(from)));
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

    // A number in the `bits` bits at `shift` that goes with the register in
    // bits 5 to 9: a place of the stack or a distance from another pointer,
    // which the instruction uses as `use` says, or the lower part of an
    // address (kLow). `to`: its other register, and `second` that of a pair.
    std::uint32_t number_field(Field f, int bits, std::uint32_t x, int shift, FrameRanking::Use use, std::uint32_t to, std::uint32_t second = kNoRegister)
    {
        const auto code = [&] { return part(f, bits, x, shift); };
        if constexpr (!kRanks) {
            return code();
        } else {
            const std::uint32_t from = word_ >> 5 & 31;
            if (f == kLow) {
                const std::uint64_t page = flat_[from];
                const std::uint32_t before = std::exchange(full_.last_low, 0);
                full_.last_low = recalled(256 + (head_ * 0x9E3779B1u >> 25), head_, {page, H(page, function_), H(page, before), H(page, plains_[0]), H(page, calls_[0]), before,
                                          H(page, H(kRegisterKinds[to], arguments_)), H(page, plains_[1])}, repeated(bits, shift), bits, code);
                return full_.last_low;
            }
            if (const StackNumber n = stack_number(word_); n.bits != 0)
                return stack_field(n, use, to, second, code);
            if (const StackNumber n = pointer_number(word_); n.bits != 0 && from != kStack)
                return distance_field(n, use, to, second != kNoRegister, code);
            return code();
        }
    }
    // A number that names a place of the stack.
    template <class Code> std::uint32_t stack_field(const StackNumber& n, FrameRanking::Use use, std::uint32_t to, std::uint32_t second, const Code& code)
    {
        const bool from_stack = (word_ >> 5 & 31) == kStack, argument = kRegisterKinds[to] == 0 && use != FrameRanking::kLoad, pair = second != kNoRegister;
        const std::int32_t from = from_stack ? full_.stack_pointer : full_.frame_pointer;
        const std::uint32_t one = bytes_of(n);
        FrameRanking::Asked asked{.set = (head_ * 0x9E3779B1u >> 24) << 2 | (from_stack ? 0u : 1u),
                                  .what = H(head_, argument ? to : kRegisterKinds[to]),
                                  .use = use,
                                  .width = use == FrameRanking::kAddress ? 0 : pair ? 2 * one : one,
                                  .reg = to,
                                  .holds = flat_[to],
                                  .now = in_function_,
                                  .since_call = since_call_,
                                  .before = heads_[0],
                                  .earlier = heads_[1],
                                  .lowest = full_.stack_pointer};
        full_.frame.ask(asked, {from, n.bits, n.unit, n.is_signed, n.is_negative});
        const std::uint32_t v = this->by_voters(full_.frame, code);
        const std::int32_t at = sum(from, stack_place(n, word_));
        full_.frame.named(asked, at);
        if (pair) {
            asked.reg = second;
            asked.holds = flat_[second];
            asked.width = one;
            full_.frame.named(asked, sum(at, static_cast<std::int32_t>(one)));
        }
        return v;
    }
    // One that is a distance from another pointer.
    template <class Code> std::uint32_t distance_field(const StackNumber& n, FrameRanking::Use use, std::uint32_t to, bool pair, const Code& code)
    {
        const std::uint32_t from = word_ >> 5 & 31, kind = kRegisterKinds[to], one = bytes_of(n);
        std::array<std::int32_t, 2>& last = full_.distances_from[from];
        full_.distances.ask({.set = (head_ * 0x9E3779B1u >> 24) << 2 | std::min(kind, 3u),
                             .what = H(head_, kind),
                             .kind = kind * 2 + (use == FrameRanking::kLoad ? 1 : 0),
                             .width = pair ? 2 * one : one,
                             .pointer = from,
                             .flat = flat_[from],
                             .chain = chain_[from],
                             .type = type_of(from),
                             .last = last[0],
                             .before_last = last[1],
                             .before = heads_[0],
                             .function = function_,
                             .call = H(arguments_, call_)},
                            {0, n.bits, n.unit, n.is_signed, n.is_negative});
        const std::uint32_t v = this->by_voters(full_.distances, code);
        const std::int32_t distance = stack_place(n, word_);
        full_.distances.came(distance);
        last = {distance, last[0]};
        return v;
    }
    // How many bytes a load or a store with the number `n` moves of one register.
    std::uint32_t bytes_of(const StackNumber& n) const { return n.bits == 9 ? 1u << (word_ >> 30) : 1u << n.unit; }
    static std::int32_t sum(std::int32_t a, std::int32_t b) { return static_cast<std::int32_t>(static_cast<std::uint32_t>(a) + static_cast<std::uint32_t>(b)); }
    // After an instruction: how far the stack and the frame pointer stand from where the former did when the function began.
    void follow_pointers()
    {
        const std::uint32_t w = word_, to = w & 31, from = w >> 5 & 31;
        std::int32_t& stack = full_.stack_pointer;
        if ((w & 0x3f800000) == 0x11000000) {  // ADD and SUB
            const auto n = static_cast<std::int32_t>((w >> 10 & 0xfff) << ((w >> 22 & 1) * 12)), by = (w >> 30 & 1) != 0 ? -n : n;
            if (from == kStack && to == kStack)
                stack = sum(stack, by);
            else if (from == kStack && to == kFrame)
                full_.frame_pointer = sum(stack, by);
            else if (from == kFrame && to == kStack)
                stack = sum(full_.frame_pointer, by);
        } else if (from == kStack && (w & 0x3a800000) == 0x28800000) {  // a pair, and the pointer moves before or after
            stack = sum(stack, stack_place({15, 7, (w >> 26 & 1) != 0 ? 2 + static_cast<int>(w >> 30) : 2 + static_cast<int>(w >> 31), true}, w));
        } else if (from == kStack && (w & 0x3b200400) == 0x38000400) {  // the same with one register
            stack = sum(stack, stack_place({12, 9, 0, true}, w));
        }
        full_.lowest = std::min(full_.lowest, stack);
        if (leads_away(w))
            stack = full_.lowest;  // what follows is mostly inside the function again
    }
    // Whether the instruction leaves the flags for a condition: those of
    // integers with S in their names, and FCMP.
    static bool compares(std::uint32_t word)
    {
        const std::uint32_t kind = word & 0x1f000000;
        if (kind == 0x11000000 || kind == 0x0b000000)
            return (word >> 29 & 1) != 0;
        return (word & 0x7f800000) == 0x72000000 || (word & 0x7f000000) == 0x6a000000 || (word & 0x5f203c00) == 0x1e202000;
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
                std::uint32_t to = kRanks ? 0 : register_field(kTarget, x, 0);
                const std::uint32_t from = register_field(kFirst, x, 5);
                if (kRanks)
                    to = register_field(kTarget, x, 0);
                const bool page = holds_page(from);
                number_contexts(to + bank, from);
                expect_low(from, top >> 4);
                if (!kLight && !page)
                    model_.expected[3] = {(2 * based_[from] - based2_[from]) & 0xfff, 14 + (based_[from] == based2_[from] ? 1 : 0)};
                const std::uint32_t v = number_field(page ? kLow : kImmediate12, 12, x, 10, load ? FrameRanking::kLoad : FrameRanking::kStore, to + bank);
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
                std::uint32_t to = kRanks ? 0 : register_field(kTarget, x, 0);
                const std::uint32_t from = register_field(kFirst, x, 5);
                std::uint32_t index = kRanks && b != 0 ? register_field(kSecond, x, 16) : 0;
                if (kRanks)
                    to = register_field(kTarget, x, 0);
                unread_.read(from);
                if (b != 0) {
                    if (!kRanks)
                        index = register_field(kSecond, x, 16);
                    unread_.read(index);
                    register_contexts(4);
                    part(kSix, 4, x, 12);
                    if (load)
                        write_register(to + bank, H(H(head_, deep_[index]), deep_[from]), H(head_, from), H(H(head_, type_of(index)), type_of(from)));
                    else
                        unread_.read(to + bank);
                } else {
                    number_contexts(to + bank, from);
                    const std::uint32_t v = number_field(kImmediate9, 9, x, 12, load ? FrameRanking::kLoad : FrameRanking::kStore, to + bank);
                    number_was(to + bank, from, v);
                    access(load, to + bank, from, v, static_cast<std::uint32_t>(static_cast<std::int32_t>(v << 23) >> 23));
                }
            }
        } else if (way == (kLight ? 1 : 2)) {  // two registers
            const std::uint32_t k = part(kMore, kMoreBits, x, 22);
            head_ |= k;
            current_ = head_;
            const bool load = (k & 1) != 0;
            std::uint32_t from = kRanks ? register_field(kFirst, x, 5) : 0;
            const std::uint32_t to = register_field(kTarget, x, 0), second = register_field(kPair, x, 10);
            if (!kRanks)
                from = register_field(kFirst, x, 5);
            unread_.read(from);
            number_contexts(to + bank, from);
            base_[9] = H(H(8, second), to * 32 + from);
            if (!kLight)
                model_.expected[3] = {(2 * based_[from] - based2_[from]) & 0x7f, 14 + (based_[from] == based2_[from] ? 1 : 0)};
            const std::uint32_t v = number_field(kImmediate7, 7, x, 15, load ? FrameRanking::kLoad : FrameRanking::kStore, to + bank, second + bank);
            number_was(to + bank, from, v);
            if (load) {
                const std::uint64_t pointer = deep_[from], type = type_of(from);
                write_register(second + bank, H(H(head_, v + 1), pointer), H(H(head_, v + 1), 99), H(H(head_, v + 1), type));
                write_register(to + bank, H(H(head_, v), pointer), H(H(head_, v), 99), H(H(head_, v), type));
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
            write_register(to + bank, H(head_, deep_[from]), head_, H(head_, type_of(from)));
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
            if (slot != nullptr) {
                *slot = {place, chain_[to], flat_[to]};
                if constexpr (kRanks)
                    full_.slot_types[place >> 32 & (slots_.size() - 1)] = full_.type[to];
            }
            unread_.read(to);
        } else if (slot != nullptr && slot->place == place) {
            std::uint64_t type = 0;
            if constexpr (kRanks)
                type = full_.slot_types[place >> 32 & (slots_.size() - 1)];
            write_register(to, slot->chain, slot->flat, type);
        } else {
            write_register(to, H(H(head_, v), deep_[from]), H(H(head_, v), from == kStack ? 31 : 99), holds_page(from) ? H(head_, 97) : H(H(head_, v), type_of(from)));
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
        std::uint32_t to = kRanks ? 0 : register_field(kTarget, x, 0);
        const std::uint32_t first = register_field(kFirst, x, 5), second = register_field(kSecond, x, 16);
        if (kRanks)
            to = register_field(kTarget, x, 0);
        unread_.read(first + bank);
        unread_.read(second + bank);
        if (!operation_first) {
            number_contexts(to, first);
            current_ = H(head_, second);
            part(kSix, 6, x, 10);
        }
        plain_ = word_;
        if (!kLight && (word_ & 0x7fe0ffe0) == 0x2a0003e0)  // a copy is the value it was
            write_register(to, chain_[second], flat_[second], type_of(second));
        else
            write_register(to + bank, H(H(head_, deep_[first + bank]), deep_[second + bank]), H(H(head_, first), second), H(H(head_, type_of(first + bank)), type_of(second + bank)));
    }

    static constexpr std::uint32_t kFrame = 29, kStack = 31;  // the registers that point to a function's part of the stack
    static constexpr std::uint32_t kNoRegister = 99;
    static constexpr std::uint64_t kOnPage = 99, kInPage = 98;  // the types of the address of a page, and of a place in it
    // By what calls do with them: arguments, free, kept, and three with a use of their own; then the same of the vector registers.
    static constexpr std::array<std::uint8_t, 64> kRegisterKinds = [] {
        std::array<std::uint8_t, 64> a{};
        for (std::uint32_t r = 0; r < a.size(); ++r)
            a[r] = static_cast<std::uint8_t>(r < 8 ? 0 : r < 18 ? 1 : r < 29 ? 2 : r < 32 ? r : r < 40 ? 40 : r < 48 ? 41 : 42);
        return a;
    }();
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

    // What the light version does not follow.
    static constexpr std::size_t kMostArrivals = 64;
    struct Arrival {
        std::uint32_t target;
        State state;
    };
    std::vector<Arrival> arrivals_;                // of the branches ahead
    // More of a branch in open_.
    struct Left {
        int shift, bits;  // where its distance lies
        State state;
    };
    std::vector<Left> left_;
    std::span<std::uint32_t> words_of_section_;
    static constexpr std::uint32_t kReturn = 0xd65f03c0, kSignedReturn = 0xd65f0fff;  // RET, RETAB
    Ending<std::uint32_t> ending_;                 // of this function, by whole instructions,
    std::uint32_t return_ = kReturn;               // and how it returns then
    bool may_end_ = false;                         // all fields of this instruction so far are those of the next step
    LiteralOrder* literals_ = nullptr;
    static constexpr std::uint32_t kNear = 12;              // the farthest starts of functions told apart before an operation
    static constexpr std::uint32_t kPad = 0x3ff << 11;      // stands for the head before a landing pad: no instruction has it
    static constexpr std::uint32_t kFarthestPad = 25000;    // how far ahead one counts
    CallSites* sites_ = nullptr;                   // for exceptions
    std::uint32_t to_site_ = 0;                    // CallSites::distance
    bool just_called_ = false;                     // by the instruction before
    std::span<const std::uint32_t> starts_;        // of functions and stubs
    std::size_t next_start_ = 0;                   // the first of them after this instruction
    static constexpr std::uint32_t kStart = 14;    // instructions, at most, at the start of a function that save and make room

    // What only the version that weighs candidates has.
    struct Full {
        static constexpr std::size_t kMostCalled = std::size_t{1} << 23;  // functions of which it is known whether they were called
        static constexpr std::uint64_t bytes(std::uint64_t instructions, int halvings)
        {
            const std::uint64_t ranked = instructions >> halvings;
            return LooseRepeats::bytes(instructions) + FrameRanking::bytes(ranked) + field_detail::DistanceRanking::bytes(ranked) + RecallRanking::bytes(ranked) +
                   field_detail::OperationRanking::bytes(ranked) + instructions * sizeof(std::uint32_t) + kMostCalled / 8;
        }
        Full(std::size_t instructions, int halvings)
            : loose(instructions), frame(instructions >> halvings), distances(instructions >> halvings), recall(instructions >> halvings), operations(instructions >> halvings)
        {
            done.reserve(instructions);
        }
        void start_program(std::size_t functions)
        {
            called.assign(std::min(functions, kMostCalled), false);
            first_called = 0;
        }
        void start_function()
        {
            frame.start_function();
            stack_pointer = frame_pointer = lowest = 0;
        }

        LooseRepeats loose;
        std::array<int, LooseRepeats::kWays> loose_trust{-1, -1};         // in what they say of this instruction
        FrameRanking frame;
        field_detail::DistanceRanking distances;
        RecallRanking recall;
        field_detail::OperationRanking operations;
        PageVector<std::uint32_t> done;                                   // the operations of the instructions before
        std::array<std::uint64_t, 64> type{};                             // of the value in each register (write_register),
        std::array<std::uint64_t, std::tuple_size_v<decltype(slots_)>> slot_types{};  // and in each of slots_
        std::array<std::uint64_t, 3> normal{};                            // the last instructions, their registers by when each was used last
        std::array<std::array<std::int32_t, 2>, 32> distances_from{};     // the last two from each register
        std::int32_t stack_pointer = 0, frame_pointer = 0, lowest = 0;    // bytes from where the former stood when the function began, and the farthest that it was
        std::vector<bool> called;                                         // whether each of starts_ was,
        std::size_t first_called = 0;                                     // and the last that was called for the first time
        std::uint32_t last_low = 0;                                       // the last lower part of an address
        std::uint32_t compared = 0;                                       // the last instruction that left flags, without its registers and numbers
    };
    struct Nothing {
        static constexpr std::uint64_t bytes(std::uint64_t, int) { return 0; }
        Nothing(std::size_t, int) {}
    };
    [[no_unique_address]] std::conditional_t<kRanks, Full, Nothing> full_;
};

}  // namespace instruction_detail
}  // namespace flz::detail
