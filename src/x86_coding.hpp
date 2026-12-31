// Machine code of Intel's processors, 32-bit and 64-bit, coded as
// instructions: what instruction_coding.hpp does for the code of Arm and
// Alpha, for instructions of one byte to fifteen.
//
// An instruction is taken apart into its prefixes, its opcode, the registers
// and the way of addressing (the ModRM and SIB bytes and the bits that a REX
// prefix adds to them), a displacement and an immediate, and each is coded as
// a field of its own by a FieldModel (field_model.hpp). A REX prefix is not
// coded where it stands: whether there is one, and whether it makes the
// operands 64 bits wide, follows the opcode, and its other bits are the
// highest of the registers they belong to.
//
// The contexts follow the program: how the value in every register came to
// be, over the instructions that made it (`deep`) and by the last one alone
// (`flat`); the same for the places of the stack that a function uses, by
// their distance from its frame; the registers written and not read yet; what
// was set or pushed as an argument since the last call; the instructions
// before, whole and without their numbers; and the branches that lead ahead.
// Calls, jumps to other functions and addresses relative to the instruction
// are coded as the places they lead to, so that all the uses of one place are
// the same number. The repeats of whole stretches of instructions, the
// targets that followed the same calls before and the nearest place that a
// branch leads to are handed to the model as values to expect.
//
// The second version also follows, as for Arm's code (instruction_coding.hpp):
//
//   - What came after the last places where the same was done with other
//     registers (RenamedRepeats): by the last two instructions with their
//     numbers, but for places of the stack, and by the last five without any.
//     The registers there are translated to those of this place, and the
//     places of the stack moved by as much as the ones before were.
//   - The parts that registers play: which one, counted from the register
//     used last, stood here when the same was done last (Order).
//   - The branches: after a jump or a return, the registers hold what they
//     did at the branch that leads here. One that leads forward inside its
//     function says only that it does, and where it ends is told at the
//     instruction that it leads to.
//   - What the rest of the program says (CodeHints): where functions start, so
//     that a call is coded by the number of its function, and the next string
//     that no code has named yet.
//   - The start of a function by its length, which the next start tells.
//   - The end of the function: what its start put on the stack is taken away
//     again in reverse order, and then the function returns (Ending).
//   - The next of several displacements at even distances.
//   - The calls that may throw, from the tables for exceptions (CallSites):
//     where they begin and end, and what the registers hold at the landing
//     pads where the code goes on then.
//   - The gap after the end of a function, filled up to a round address.
//
// The third version weighs the candidates for a field against each other
// (candidate_ranking.hpp, x86_ranking.hpp), by what is known of each: their
// shares are a further input of the model, and the two best of them are values
// to expect.
//
//   - The registers, by what made their values, how long ago each was read
//     and named, how often it was read since it was written and what for, how
//     far its number is from those written and chosen last, and whether this
//     instruction named it already (Registers). Here the registers of the
//     operands are fields of their own, behind one that says how the memory
//     is addressed. Where an instruction changes a register it was both read
//     and written.
//   - The places of the stack that the function used, and those beside them,
//     for displacements from the stack pointer and from any register that is
//     known to point into the stack (StackPlaces). The depth of the stack is
//     followed over PUSH, POP, ADD, SUB, LEA and LEAVE, and in 32-bit code
//     over the arguments that a function takes away or leaves there
//     (PushedArguments).
//   - The displacements that came from pointers made in the same way (PointerOffsets).
//   - The data and the functions that the program named before, for calls,
//     jumps, addresses and wide immediates (ProgramPlaces).
//
// It also follows a second way to tell how a value came to be, by the
// operation alone (`type`), of the registers and of the places of the stack;
// and repeats go on over instructions that were moved, left out or added
// (LooseRepeats).
//
// Any bytes are code to this coder: what is no instruction is taken for one,
// and an instruction cut off by the end of its section is coded as if zeros
// followed. The models know from other programs which contexts to trust
// (x86_ranked_lesson.hpp, x86_lesson.hpp), and compute in whole numbers only.
#pragma once

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <span>
#include <type_traits>
#include <vector>

#include "code_filter.hpp"
#include "field_model.hpp"
#include "instruction_coding.hpp"
#include "x86_ranking.hpp"

namespace flz::detail {
namespace x86_detail {

using field_detail::FieldModel;
using field_detail::FieldSettings;
using instruction_detail::Ahead;
using instruction_detail::Ending;
using instruction_detail::Followers;
using instruction_detail::LooseRepeats;
using instruction_detail::Order;
using instruction_detail::RenamedRepeats;
using instruction_detail::Renaming;
using instruction_detail::Repeats;
using instruction_detail::Shape;
using instruction_detail::Unread;
using word_detail::hash;

// The model of the instructions: a wide one, and one that takes two thirds of
// its time. They weigh candidates against each other.
inline constexpr FieldSettings kWideRankedX86Settings{.contexts = 56, .by_choice = true, .refiner_bits = 16, .fine = true, .first_weight = 250, .taught = true, .at_once = true,
                                                     .expects = 14, .ranked = true, .runs = true, .made = true};
inline constexpr FieldSettings kRankedX86Settings{.contexts = 32, .by_choice = true, .refiner_bits = 16, .fine = true, .first_weight = 400, .taught = true, .at_once = true,
                                                 .expects = 14, .ranked = true, .runs = true, .made = true};
// The plain ones, which do not, and take half the time.
inline constexpr FieldSettings kWideX86Settings{.contexts = 48, .by_choice = true, .refiner_bits = 16, .fine = true, .first_weight = 800, .taught = true, .at_once = true};
inline constexpr FieldSettings kX86Settings{.contexts = 24, .by_choice = true, .refiner_bits = 16, .fine = true, .first_weight = 1200, .taught = true, .at_once = true};
// Those of the light version, which starts from equal weights, follows less
// and so takes less memory.
inline constexpr FieldSettings kFirstWideX86Settings{.contexts = 48, .by_choice = true, .refiner_bits = 16, .fine = true, .first_weight = 800};
inline constexpr FieldSettings kFirstX86Settings{.contexts = 24, .by_choice = true, .refiner_bits = 16};

// The code of the sections of one input that are for the same mode of the
// processor: 64 bits (`kLong`) or 32.
template <bool kDecode, bool kLong, FieldSettings kSettings> class X86Coder {
    using u32 = std::uint32_t;
    using u64 = std::uint64_t;

public:
    using Model = FieldModel<kDecode, kSettings>;

    // For sections of `bytes` bytes together. `halvings`: how often the tables of the rankings are halved.
    X86Coder(Model& model, std::size_t bytes, int halvings = 0)
        : model_(model), repeats_(bytes / 3 + 16, most_instructions(bytes)), short_way_(bytes / 3), long_way_(bytes / 3),
          alike_{RenamedRepeats(followed(bytes / 3), 2, &Shape::shape), RenamedRepeats(followed(bytes / 3), 5, &Shape::rough)}, roles_(followed(bytes / 3) * 4), weighed_(bytes / 3, halvings)
    {
        const std::size_t most = most_instructions(bytes);
        history_.reserve(most_fields(bytes));
        starts_.reserve(most);
        shapes_.reserve(followed(most));
        operations_.reserve(followed(most));
        ended_.reserve(followed(most));
        if constexpr (kRanks)
            weighed_.heads.reserve(most);
    }
    // The bytes that one for sections of `bytes` bytes together takes, which
    // have so many instructions; 0: as many as programs have at most.
    static constexpr u64 memory(u64 bytes, int halvings, u64 instructions)
    {
        const u64 n = followed(bytes / 3), most = instructions != 0 ? instructions : most_expected(bytes), room = most_instructions(bytes);
        return (most > room ? room * sizeof(u64) : 0) +  // a list that grows is there twice for a while
               sizeof(X86Coder) + most_fields(bytes) + most * sizeof(u32) + Repeats::bytes(bytes / 3 + 16, most) + 2 * Followers::bytes(bytes / 3) +
               followed(most) * (sizeof(Shape) + sizeof(Operation) + sizeof(Ended)) + 2 * RenamedRepeats::bytes(n) + Followers::bytes(n * 4) +
               (kRanks ? Weighed::bytes(n, halvings) + most * sizeof(u64) : 0);
    }

    // How many the sections had.
    u64 instructions() const { return starts_.size(); }

    // The section `code`, whose first byte runs at `address`, of a program with
    // the constants `literals`, whose functions and stubs start at `starts` (CodeHints).
    void section(std::span<std::uint8_t> code, u64 address, LiteralOrder& literals, std::span<const u32> starts, CallSites& sites)
    {
        code_ = code;
        whole_address_ = address;
        address_ = static_cast<u32>(address);
        at_ = 0;
        literals_ = &literals;
        function_starts_ = starts;
        sites_ = &sites;
        sites.start(address_);
        next_start_ = static_cast<std::size_t>(std::lower_bound(starts.begin(), starts.end(), address_) - starts.begin());
        arrivals_.clear();
        open_.clear();
        away_ = gap_ = false;
        fresh_function();
        while (at_ < code_.size()) {
            const std::size_t from = at_;
            instruction();
            model_.coded.add(at_ - from);
        }
    }

private:
    static constexpr std::size_t kContexts = Model::kContexts, kOwnContexts = 24;  // the latter: those of each field by itself,
    static constexpr std::size_t kWithMore = kSettings.ranked ? 32 : 24;           // and with those that only the ranked settings have
    enum Field : std::size_t {
        kOpcode, kSecond, kRegister, kOperand, kIndex, kDisplacement8, kFrame8, kStack8, kDisplacement32, kAddress, kImmediate8, kImmediate16, kImmediate32, kPushed,
        kShort, kCall, kJump, kConditional, kWide, kVector, kSpare, kHigh, kOwn, kRegisterMore, kOperandMore, kIndexMore, kNumbered, kToFunction, kForward, kEnds, kWhich, kInside,
        // Where registers are ranked: the operands field by field, and no register of an opcode in it.
        kForm = kRegisterMore, kDigit = kOperandMore, kScale = kIndexMore
    };
    // Beyond the registers: no register, and what immediates of 8, 16 and 32 bits go by.
    static constexpr u32 kVectors = 16, kNone = 32, kByte = 33, kHalf = 34, kWord = 35;  // kNone: also no operand
    static constexpr u32 kStack = 4, kFrame = 5, kPushSize = kLong ? 8 : 4;

    // The light version is the one of the settings that are not `taught`.
    static constexpr bool kLight = !kSettings.taught;
    static constexpr bool kRanks = kSettings.ranked;  // whether candidates are weighed against each other
    // The registers of a bank; those of vectors follow the general ones, as kVectors says.
    using Ranks = Registers;
    static_assert(Ranks::kBank == kVectors);
    // How many instructions what the light version does not follow is kept for.
    static constexpr std::size_t followed(std::size_t instructions) { return kLight ? 0 : instructions; }
    // The most instructions that programs have in `bytes` bytes of code, and
    // the most bytes of their fields. Those of 32 bits are shorter.
    static constexpr std::size_t most_instructions(std::size_t bytes) { return bytes / (kLong ? 3 : 2) + 16; }
    static constexpr std::size_t most_fields(std::size_t bytes) { return bytes + bytes / (kLong ? 2 : 4) + 64; }
    // Only small programs have as many instructions of 32-bit code as there is room for.
    static constexpr u64 most_expected(u64 bytes) { return kLong ? most_instructions(bytes) : bytes / 5 * 2 + 16; }
    static constexpr u32 kNear = 16, kFar = 1000, kFarthestSeen = 24;  // the most bytes to a start of a function, and to a place that a branch leads to, told apart
    static constexpr u32 kSomewhere = 30;        // stands for the way to a place that is not known: branches are open
    static constexpr std::size_t kMostArrivals = 64, kMostOpen = 255;
    static constexpr u32 kFarthestEnd = 12000;   // bytes; a branch that leads farther is coded by its distance
    static constexpr u32 kLongest = 32;          // more bytes than any instruction takes here, its prefixes included
    static constexpr u32 kPad = 0x777;            // stands for the opcode before a landing pad: no instruction has it
    static constexpr u32 kFarthestPad = 100000;  // how far ahead one counts

    static u64 H(u64 a, u64 b) { return hash(a, b); }
    template <class... More> static u64 H(u64 a, u64 b, u64 c, More... more) { return H(H(a, b), c, static_cast<u64>(more)...); }
    u32 seen(u32 count, u32 most) const { return std::min(count, most); }

    void fresh_function()
    {
        for (std::size_t r = 0; r < deep_.size(); ++r)
            deep_[r] = flat_[r] = r + 1;
        if constexpr (kRanks) {
            for (std::size_t r = 0; r < weighed_.known.type.size(); ++r)
                weighed_.known.type[r] = r + 1;
            weighed_.known.points.fill(kNowhere);
            weighed_.registers.start_function();
            weighed_.stack.start_function(kPushSize);
        }
        unread_.clear();
        ahead_.clear();
        in_function_ = depth_ = 0;
        length_ = 0;
        ending_.clear();
        arguments_ = 0;
        ++function_;
    }

    // What Shape does not say of an instruction and one like it wants to know:
    // the numbers in it, the fields of its ModRM and SIB bytes that are not
    // registers, and its REX prefix.
    struct Operation {
        u32 displacement = 0, immediate_at = 0;  // the latter: where in history_
        std::uint8_t mod = 3, scale = 0;
        std::uint8_t digit = 0, low = 0;         // the reg and rm fields, where they name no register
        std::uint8_t form = 3;                   // Form
        std::uint8_t state = 0;                  // 0: no REX prefix, 1: one, 2: one that makes the operands wide
        bool high = false;                       // a register needs that prefix
    };

    // The bytes of the section; zeros past its end.
    u32 byte(std::size_t at) const { return at < code_.size() ? code_[at] : 0u; }
    u32 number(std::size_t at, std::size_t bytes) const
    {
        u32 v = 0;
        for (std::size_t k = 0; k < bytes; ++k)
            v |= byte(at + k) << (8 * k);
        return v;
    }
    void put(std::size_t at, u32 value, std::size_t bytes)
    {
        if constexpr (kDecode)
            for (std::size_t k = 0; k < bytes && at + k < code_.size(); ++k)
                code_[at + k] = static_cast<std::uint8_t>(value >> (8 * k));
    }

    // Codes a field under the contexts in `base_`, each with `current_`; the
    // values that the repeats expect are those of the same field there.
    u32 field(std::size_t f, int bits, u32 value)
    {
        const std::size_t bytes = static_cast<std::size_t>(bits + 7) / 8;
        std::array<u32, Repeats::kSearches> guess{};
        for (std::size_t q = 0; q < Repeats::kSearches; ++q) {
            if (trust_[q] >= 0)
                for (std::size_t k = 0; k < bytes; ++k)
                    guess[q] |= u32{history_[from_[q] + k]} << (8 * k);
            from_[q] += bytes;
            model_.expected[q] = {guess[q], trust_[q]};
        }
        for (std::size_t k = 0; k < kAlike; ++k)
            if (told_[k] && model_.expected[4 + k].trust < 0)
                model_.expected[4 + k] = {there_[k], alike_trust_[k]};
        if constexpr (kContexts > kOwnContexts)
            widen();
        for (std::size_t k = 0; k < kContexts; ++k)
            model_.context[k] = H(base_[k], current_ + k);
        model_.choice = (f == kOpcode ? opcodes_[0] : head_ ^ f * 37) & 255;
        const u32 v = model_.code(f, bits, value);
        for (std::size_t e = Repeats::kSearches; e < model_.expected.size(); ++e)
            model_.expected[e].trust = -1;
        for (std::size_t q = 0; q < Repeats::kSearches; ++q)
            if (trust_[q] >= 0 && guess[q] != v)
                trust_[q] = -1;
        settle(v);
        for (std::size_t k = 0; k < bytes; ++k)
            history_.push_back(static_cast<std::uint8_t>(v >> (8 * k)));
        plain_ = H(plain_, v);
        return v;
    }
    // After a field: the places where the same was done that said something
    // else than `v`. Another register says little against a place, but any
    // other difference that something else is done.
    void settle(u32 v)
    {
        for (std::size_t k = 0; k < kAlike; ++k)
            if (told_[k]) {
                if (there_[k] != v)
                    alike_trust_[k] = of_register_ ? alike_trust_[k] | 3 : -1;
                told_[k] = false;
            }
        of_register_ = false;
    }
    // What those places say of the next field: `of(k)` for the place `k`.
    template <class Of> void foresee(bool of_register, const Of& of)
    {
        of_register_ = of_register;
        if constexpr (!kLight)
            for (std::size_t k = 0; k < kAlike; ++k)
                if ((told_[k] = alike_trust_[k] >= 0))
                    there_[k] = of(k);
    }
    // The same where they say the next `bytes` bytes of their own fields.
    void foresee_bytes(std::size_t bytes)
    {
        foresee(false, [&](std::size_t k) {
            u32 v = 0;
            for (std::size_t i = 0; i < bytes && alike_at_[k] + i < history_.size(); ++i)
                v |= u32{history_[alike_at_[k] + i]} << (8 * i);
            alike_at_[k] += bytes;
            return v;
        });
    }
    // What undoes something at the end of a function: POP of a register or ADD of a number to the stack pointer.
    struct Step {
        bool pops = false;
        u32 value = 0;
        bool operator==(const Step&) const = default;
    };
    // The opcode that would come if the function ended here, and how far to trust in it.
    u32 end_opcode() const
    {
        const Step* const step = ending_.next();
        return step == nullptr ? 0xC3 : step->pops ? 0x58 | (kRanks ? 0 : step->value & 7) : step->value < 128 ? 0x83 : 0x81;
    }
    int end_trust() const
    {
        const Step* const step = ending_.next();
        return (led_here_ ? 16 : 0) + (ending_.ends() ? 8 : 0) + (ending_.empty() ? 0 : 4) + (step == nullptr ? 3 : step->pops ? 1 : 2);
    }
    // Where the opcode was that one: expects `v` of the next field, as the rest of the step has it.
    void expect_end(bool pops, u32 v)
    {
        if (const Step* const step = ending_.next(); may_end_ && step != nullptr && step->pops == pops)
            model_.expected[3] = {v, end_trust()};
    }
    // After an instruction: what of the start of the function it is, or of its
    // end. `own`, `reg` and `rm` are its registers, `number` its immediate;
    // `direct`: it works on the register `rm`.
    void follow_stack(u32 reg, u32 rm, u32 own, u32 number, bool direct)
    {
        const bool by_number = map_ == 0 && (op_ == 0x81 || op_ == 0x83) && direct && rm == kStack;
        if (map_ == 0 && (op_ == 0xC9 || (op_ == 0xC3 && ending_.next() == nullptr)))  // LEAVE, RET
            ending_.did_all();
        else if (map_ == 0 && op_ >= 0x58 && op_ < 0x60)
            ending_.did({true, own});
        else if (by_number && (reg & 7) == 0)
            ending_.did({false, number});
        else
            ending_.did_none();
        if (map_ == 0 && op_ >= 0x50 && op_ < 0x58) {
            // One of a register that a function need not save makes room, near its start.
            if (const bool saved = own == 3 || (own >= 5 && own < 8) || own >= 12; saved || in_function_ < 8)
                ending_.add(saved ? Step{true, own} : Step{false, kPushSize});
        } else if (by_number && (reg & 7) == 5) {
            ending_.add({false, number});
        }
        if (map_ == 0 && (op_ == 0xE8 || (op_ == 0xFF && (reg & 7) == 2)))
            ending_.called();
        if (away_)
            ending_.again();
    }

    // The places where the same was done: those of RenamedRepeats, and where
    // registers are ranked, those of LooseRepeats after them.
    static constexpr std::size_t kAlike = kRanks ? 2 + LooseRepeats::kWays : 2;
    const Renaming& renaming([[maybe_unused]] std::size_t k) const
    {
        if constexpr (kRanks)
            if (k >= alike_.size())
                return weighed_.loose;
        return alike_[k];
    }
    std::size_t place_of(std::size_t k) const
    {
        if constexpr (kRanks)
            if (k >= alike_.size())
                return weighed_.loose.place(k - alike_.size());
        return alike_[k].place();
    }
    // How far to trust in the k-th; -1: there is none.
    int trust_of(std::size_t k) const
    {
        if constexpr (kRanks)
            if (k >= alike_.size())
                return weighed_.loose.found(k - alike_.size()) ? weighed_.loose.trust(k - alike_.size()) : -1;
        return alike_[k].found() ? alike_[k].trust() : -1;
    }

    // The register that stands here for the one in the place `i` of the
    // instruction there; kNone where it has none.
    u32 stands(std::size_t k, std::size_t i) const
    {
        const Shape& s = shapes_[place_of(k)];
        return (s.registers >> i & 1) != 0 ? renaming(k).here(s.floating >> i & 1, s.word >> instruction_detail::kRegisterShifts[i] & 31) : kNone;
    }
    const Operation& there(std::size_t k) const { return operations_[place_of(k)]; }
    // The places of registers in Shape: those of the ModRM and SIB bytes, and of the opcode.
    static constexpr std::size_t kReg = 0, kRm = 1, kIndexed = 2, kInOpcode = 3;

    // Under what the parts are kept that registers played in the field `f`: by
    // the shapes of the instructions before, the instruction before, and this one alone.
    std::array<u64, 4> role_keys(std::size_t f) const
    {
        const u64 now = H(played_, head_, f), after = H(now, before_[0]);
        return {H(after, before_[1], 1), H(after, 2), H(now, heads_[0], 3), H(now, 4)};
    }
    // Expects of the next field what `value` makes of the part played last;
    // kNever: that cannot be here.
    static constexpr u32 kNever = ~u32{0};
    template <class Value> void expect_role(const std::array<u64, 4>& keys, const Value& value)
    {
        if (kLight)
            return;
        for (std::size_t k = 0; k < keys.size(); ++k) {
            const u32 role = roles_.value(keys[k]);
            const int times = roles_.times(keys[k]);
            if (role != 0 && (times > 0 || k == 0 || k == keys.size() - 1))
                if (const u32 v = value(role - 1); v != kNever) {
                    model_.expected[3] = {v, static_cast<int>(k) * 8 + times};
                    break;
                }
        }
    }
    // The part that was played.
    void played(const std::array<u64, 4>& keys, u32 role)
    {
        if (kLight)
            return;
        for (const u64 key : keys)
            roles_.learn(key, role + 1);
        played_ = H(played_, role);
    }

    // The number of the function that starts at `to`; function_starts_.size() where none is known to.
    std::size_t number_of(u32 to) const
    {
        const auto i = std::lower_bound(function_starts_.begin(), function_starts_.end(), to);
        return i != function_starts_.end() && *i == to ? static_cast<std::size_t>(i - function_starts_.begin()) : function_starts_.size();
    }
    // Codes a field that says something of the ones after it, and that the
    // repeats know nothing of, under the contexts in `base_`.
    u32 aside(std::size_t f, int bits, u32 value)
    {
        if constexpr (kContexts > kOwnContexts)
            widen();
        for (std::size_t k = 0; k < kContexts; ++k)
            model_.context[k] = H(base_[k], current_ + k);
        model_.choice = (head_ ^ f * 37) & 255;
        const u32 v = model_.code(f, bits, value);
        for (auto& e : model_.expected)
            e.trust = -1;
        return v;
    }
    // The place `to` of a function called, by the number of the function, or as
    // it is where none is known to start there, unless it is `sure` that one
    // does. The contexts and the expected places are set.
    u32 function_place(u32 to, bool sure)
    {
        auto places = model_.expected;
        std::array<u32, Repeats::kSearches> guess{};
        for (std::size_t q = 0; q < Repeats::kSearches; ++q) {
            if (trust_[q] >= 0)
                for (std::size_t k = 0; k < 4; ++k)
                    guess[q] |= u32{history_[from_[q] + k]} << (8 * k);
            from_[q] += 4;
            places[q] = {guess[q], trust_[q]};
        }
        for (std::size_t k = 0; k < kAlike; ++k)
            if (told_[k] && places[4 + k].trust < 0)
                places[4 + k] = {there_[k], alike_trust_[k]};
        for (auto& e : model_.expected)
            e.trust = -1;
        const std::size_t n = kDecode ? 0 : number_of(to), all = function_starts_.size();
        if (!sure && aside(kToFunction, 1, n < all ? 1 : 0) == 0) {
            model_.expected = places;
            to = aside(kCall, 32, to);
        } else {
            for (std::size_t k = 0; k < places.size(); ++k)
                if (places[k].trust >= 0)
                    if (const std::size_t i = number_of(places[k].value); i < all)
                        model_.expected[k] = {static_cast<u32>(i), places[k].trust};
            const int bits = static_cast<int>(std::bit_width(all - 1));
            to = function_starts_[std::min<std::size_t>(place_named(true, 0, bits, [&] { return aside(kNumbered, bits, static_cast<u32>(n)); }), all - 1)];
        }
        for (std::size_t q = 0; q < Repeats::kSearches; ++q)
            if (trust_[q] >= 0 && guess[q] != to)
                trust_[q] = -1;
        settle(to);
        for (std::size_t k = 0; k < 4; ++k)
            history_.push_back(static_cast<std::uint8_t>(to >> (8 * k)));
        plain_ = H(plain_, to);
        return to;
    }

    // What is known of the registers only where they are ranked.
    struct Known {
        std::array<u64, 2 * kVectors> type{};         // by which operation the value in each was made
        std::array<std::int32_t, kVectors> points{};  // where on the stack the general ones point to, from where the stack pointer was when the function was entered; kNowhere: it is not known
    };
    static constexpr std::int32_t kNowhere = StackPlaces::kNowhere;
    // Stands for what is not there.
    struct None {
        None() = default;
        None(std::size_t, int) {}
    };

    // What is known where a branch leaves, for where it leads to.
    struct State {
        std::array<u64, 48> deep, flat;
        std::array<u32, 2> written;
        Unread unread;
        u64 arguments;
        u32 since_call, call, depth, depth_then;
        std::array<u64, 2> heads, plains, opcodes;
        [[no_unique_address]] std::conditional_t<kRanks, Known, None> known;
    };
    State state() const
    {
        State s{deep_, flat_, written_, unread_, arguments_, since_call_, call_, depth_, depth_then_, {heads_[0], heads_[1]}, {plains_[0], plains_[1]}, {opcodes_[0], opcodes_[1]}, {}};
        if constexpr (kRanks)
            s.known = weighed_.known;
        return s;
    }
    void go_on_from(const State& from)
    {
        deep_ = from.deep;
        flat_ = from.flat;
        written_ = from.written;
        unread_ = from.unread;
        arguments_ = from.arguments;
        since_call_ = from.since_call;
        call_ = from.call;
        depth_ = from.depth;
        depth_then_ = from.depth_then;
        if constexpr (kRanks)
            weighed_.known = from.known;
        for (std::size_t k = 0; k < from.heads.size(); ++k) {
            heads_[1 + k] = from.heads[k];
            plains_[1 + k] = from.plains[k];
            opcodes_[1 + k] = from.opcodes[k];
        }
    }
    struct Arrival {
        u32 target;
        State state;
    };
    // A branch that leads forward and whose end is not reached yet.
    struct OpenBranch {
        u32 at, bytes, end, target;  // where its distance lies, and of how many bytes; what that counts from; the encoder alone knows the last
        u64 head, plain;             // the latter: of the instruction before it
        State state;
    };
    // Before an instruction: how many open branches ended there, and how many of them left after the first that was named.
    struct Ended {
        std::uint8_t count, first;
    };
    // Before the instruction `here`. After a jump or a return, or when
    // something was thrown, the code goes on from the last of the branches or
    // calls that lead here and not from the instruction before it.
    void arrive(u32 here, bool thrown)
    {
        const State* from = nullptr;
        for (const Arrival& a : arrivals_)
            if (a.target == here)
                from = &a.state;
        if (from != nullptr && (thrown || away_))
            go_on_from(*from);
        std::erase_if(arrivals_, [here](const Arrival& a) { return a.target <= here; });
    }
    // After a call that ends at the address `here`: when it throws, the code
    // goes on at its landing pad.
    void may_throw(u32 here)
    {
        const u32 pad = sites_->pad_of(here) - address_;
        if (sites_->pad_of(here) != CallSites::kNone && arrivals_.size() < kMostArrivals && std::none_of(arrivals_.begin(), arrivals_.end(), [pad](const Arrival& a) { return a.target == pad; }))
            arrivals_.push_back({pad, state()});
    }
    // Before the instruction at the address `here`, which may be a landing
    // pad: what was thrown and what to do about it are in the first and the
    // third register there. The next pad of the function is a place that
    // something leads to.
    void land(u32 here)
    {
        const u32 pad = sites_->pad();
        arrive(here - address_, pad == here);
        if (pad == here) {
            for (const std::size_t r : {std::size_t{2}, std::size_t{0}}) {
                deep_[r] = H(r, 777);
                flat_[r] = H(r, 778);
                unread_.wrote(static_cast<u32>(r));
            }
            heads_[0] = H(33, 0);
            plains_[0] = H(33, 1);
            opcodes_[0] = kPad;
        }
        if (pad != CallSites::kNone && pad - here < kFarthestPad && (next_start_ >= function_starts_.size() || pad < function_starts_[next_start_]))
            ahead_.add(pad - address_);
    }
    // Before the instruction at the address `here`: where the next function
    // starts. One that starts here knows nothing of the code before it.
    void reach(u32 here)
    {
        while (next_start_ < function_starts_.size() && function_starts_[next_start_] < here)
            ++next_start_;
        if (next_start_ < function_starts_.size() && function_starts_[next_start_] == here) {
            ++next_start_;
            since_call_ = call_ = 0;
            calls_ = {};
            heads_ = {};
            plains_ = {};
            opcodes_ = {};
            arrivals_.clear();
            fresh_function();
            length_ = next_start_ < function_starts_.size() ? instruction_detail::length_class(function_starts_[next_start_] - here) : 0;
        }
        to_start_ = next_start_ < function_starts_.size() ? std::min(function_starts_[next_start_] - here, kFar) : 0;
    }

    // What the place `k` where the same was done says of the next field, and one; 0: nothing.
    u64 foreseen(std::size_t k) const { return told_[k] ? u64{there_[k]} + 1 : 0; }

    // The contexts of the wide model that are the same for every field: what
    // is expected of it, what is known of this instruction so far, and more
    // of those before.
    void widen()
    {
        if constexpr (kRanks)
            std::copy(more_.begin(), more_.end(), base_.begin() + kOwnContexts);
        if constexpr (kContexts > kWithMore)
            widen_further();
    }
    void widen_further()
    {
        const auto guess = [&](std::size_t q) { return model_.expected[q].trust >= 0 ? u64{model_.expected[q].value} + 1 : 0; };
        const u64 first = guess(0), second = guess(1), part = guess(3);
        const std::array<u64, 24> more{H(1, first),
                                       H(2, first, second),
                                       H(3, first, plains_[0]),
                                       H(4, first, static_cast<u64>(model_.expected[0].trust + 1)),
                                       H(5, plain_, plains_[0]),
                                       H(6, plain_, plains_[0], plains_[1]),
                                       H(7, plain_, opcodes_[0], opcodes_[1]),
                                       H(8, heads_[1], heads_[2]),
                                       H(9, plain_, plains_[1]),
                                       H(10, plain_),
                                       H(11, plains_[1], plains_[2]),
                                       H(12, plains_[0], plains_[1], plains_[2], plains_[3], plains_[4]),
                                       H(13, plain_, deep_[written_[0]]),
                                       H(14, plain_, unread_.last()),
                                       H(15, plain_, arguments_),
                                       H(16, first, second, guess(2), heads_[0]),
                                       H(17, plains_[0], heads_[1], heads_[2]),
                                       kLight ? H(18, heads_[0], plains_[1]) : H(18, part, foreseen(1), head_),
                                       kLight ? H(19, heads_[1], heads_[2], heads_[3]) : H(19, foreseen(0), foreseen(1), head_),
                                       H(H(20, opcodes_[0], opcodes_[1], opcodes_[2]), opcodes_[3], opcodes_[4], opcodes_[5], opcodes_[6]),
                                       H(21, depth_, heads_[0]),
                                       H(22, plain_, heads_[0], call_),
                                       H(23, plain_, written_[0], written_[1], opcodes_[0]),
                                       kLight ? H(24, plain_, plains_[2]) : H(24, plain_, to_near(), heads_[0])};
        static_assert(kContexts == kWithMore || kContexts == kWithMore + more.size());
        std::copy(more.begin(), more.end(), base_.begin() + kWithMore);
    }
    // A field that is `bytes` whole bytes of the section, as they are.
    u32 whole(std::size_t f, std::size_t bytes)
    {
        const u32 v = field(f, static_cast<int>(bytes * 8), kDecode ? 0 : number(at_, bytes));
        put(at_, v, bytes);
        at_ += bytes;
        return v;
    }

    // Two classes, `x` of at most 64, as one number.
    static constexpr u32 both(u32 x, u32 y) { return x + y * 64; }
    // How many bytes are left to the nearest place that a branch leads to, up to kFarthestSeen, and one; 0: there is none; kSomewhere: it is not known.
    u32 to_near() const
    {
        const u32 nearest = ahead_.nearest();
        return nearest != Ahead::kNone ? std::min(nearest - static_cast<u32>(at_), kFarthestSeen) + 1 : open_.empty() ? 0 : kSomewhere;
    }
    // The contexts of an opcode or a register: `more` tells the fields of one instruction apart.
    void shape_contexts(u64 more)
    {
        const u64 written = written_[0], before = written_[1], open = unread_.last();
        row_ = static_cast<std::size_t>(H(more, head_) >> 52);
        const u64 three = H(20, opcodes_[0], opcodes_[1], opcodes_[2]), round = (address_ + at_) % 16;
        base_ = {0,
                 heads_[0],
                 H(1, plains_[0]),
                 H(2, plains_[0], plains_[1]),
                 H(3, heads_[0], heads_[1]),
                 H(9, written, heads_[0]),
                 kLight ? H(4, last_[row_], last2_[row_]) : H(4, last_[row_], both(to_near(), to_site_)),
                 H(5, written, before, open),
                 H(6, open, heads_[0]),
                 H(3, plains_[0], plains_[1], plains_[2]),
                 kLight ? H(7, led_here_, seen(in_function_, 40)) : H(7, led_here_, seen(in_function_, 40), std::min(to_start_, kNear), both(to_near(), to_site_)),
                 gap_ ? H(28, round, heads_[0]) : H(8, deep_[written], heads_[0]),
                 H(9, heads_[0], heads_[1], heads_[2]),
                 H(10, call_, both(seen(since_call_, 20), to_site_)),
                 gap_ ? H(28, round) : H(11, arguments_ | u64{to_site_} << 32, heads_[0]),
                 H(12, heads_[0], heads_[1], heads_[2], heads_[3]),
                 three,
                 H(21, three, opcodes_[3], opcodes_[4]),
                 kLight ? H(22, heads_[0], heads_[1], heads_[2], heads_[3], heads_[4]) : H(29, end_opcode(), static_cast<u64>(end_trust()), heads_[0], both(to_near(), to_site_)),
                 kLight ? H(23, plains_[1], opcodes_[0]) : H(30, written),
                 kLight ? H(24, plains_[1], plains_[2], opcodes_[0]) : H(31, latest_[0], latest_[1], latest_[2]),
                 H(25, deep_[written], deep_[before]),
                 H(26, opcodes_[0], opcodes_[1], arguments_),
                 kLight ? H(27, plains_[0], plains_[1], plains_[2], plains_[3]) : length_ != 0 && in_function_ < kStart ? H(32, length_, heads_[0], heads_[1], heads_[2]) : H(27, before_[0], before_[1], before_[2])};
        more_of_shape();
        current_ = H(head_, more);
    }
    // The contexts that every field has only where registers are ranked: of an
    // opcode, a register or a branch.
    void more_of_shape()
    {
        if constexpr (kRanks)
            more_ = {H(33, function_), H(34, weighed_.works[0], weighed_.works[1], heads_[0]), H(35, function_, plains_[0]), H(36, calls_[0], heads_[0], heads_[1]), H(37, waits(0, deep_), waits(1, deep_)),
                     H(38, flat_[written_[0]], flat_[written_[1]]), H(39, function_, opcodes_[0], opcodes_[1]), H(40, alike_trust_[0] >= 0 ? weighed_.heads[place_of(0)] : 1, loose_head(), static_cast<u64>(alike_trust_[2] + 1))};
    }
    // The operation, without its numbers, of the instruction that the first way of the loose repeats says is this one.
    u64 loose_head() const { return alike_trust_[alike_.size()] >= 0 ? weighed_.heads[place_of(alike_.size())] : 0; }
    // What `values` holds of the register that was written as the k-th from the last of those not read yet.
    template <class Values> u64 waits(std::size_t k, const Values& values) const { return k < unread_.count() ? values[unread_.at(k)] : 0; }
    u64 type_of([[maybe_unused]] std::size_t r) const
    {
        if constexpr (kRanks)
            return r < kNone ? weighed_.known.type[r] : r;
        else
            return 0;
    }
    u32 shape(std::size_t f, int bits, u64 more, u32 value)
    {
        shape_contexts(more);
        const u32 v = field(f, bits, value);
        last2_[row_] = last_[row_];
        last_[row_] = v;
        return v;
    }
    // One that is the next byte.
    u32 shape_byte(std::size_t f, u64 more)
    {
        const u32 v = shape(f, 8, more, kDecode ? 0 : byte(at_));
        put(at_++, v, 1);
        return v;
    }

    // The contexts of a displacement or an immediate: `from` the register it goes with, `to` the other one.
    void number_contexts(u32 to, u32 from)
    {
        pair_row_ = static_cast<std::size_t>(H(head_, to, from) >> 52);
        const u64 d = deep_[from], near = based_[from], far = based2_[from];
        base_ = {from,
                 H(to, from),
                 H(1, d),
                 H(2, flat_[from]),
                 H(3, from, near),
                 H(4, from, near, far),
                 H(5, from, pair_[pair_row_]),
                 H(6, plains_[0]),
                 H(7, plains_[0], plains_[1]),
                 H(8, d, to),
                 H(10, deep_[to], from),
                 H(12, d, near),
                 H(13, seen(in_function_, 60), from),
                 H(14, plains_[0], plains_[1], plains_[2]),
                 H(15, arguments_, from),
                 H(16, call_, seen(since_call_, 20), from),
                 H(17, flat_[from], to),
                 H(18, d, near, far),
                 H(19, opcodes_[0], opcodes_[1], from),
                 H(20, heads_[0], from, near),
                 H(21, depth_, from, to),
                 kLight ? H(22, plains_[1], from) : H(25, near),
                 H(23, unread_.last(), from),
                 H(24, heads_[0], heads_[1], from, to)};
        if constexpr (kRanks)
            more_ = {H(33, function_, flat_[from]), H(34, calls_[0], from), H(35, function_, from), H(36, function_, plains_[0]), H(37, plains_[0], near), H(38, heads_[0], type_of(from)),
                     H(39, type_of(from), near), H(40, waits(0, weighed_.known.type), from)};
        current_ = head_;
        number_of_ = from;
    }
    void number_was(u32 v)
    {
        pair_[pair_row_] = v;
        based2_[number_of_] = based_[number_of_];
        based_[number_of_] = v;
    }

    // Codes a field with `code`; where its bits have to be coded, `voters` weighs its candidates.
    template <class Code> u32 by_voters(field_detail::Voters& voters, const Code& code)
    {
        model_.voters = &voters;
        const u32 v = code();
        model_.voters = nullptr;
        return v;
    }
    // Codes with `code` a field of `bits` bits that names a place in the
    // program, or for a call the number of a function where these are known:
    // after the places that it may name were weighed. `with`: the register that
    // the place is for.
    template <class Code> u32 place_named([[maybe_unused]] bool call, [[maybe_unused]] u32 with, [[maybe_unused]] int bits, const Code& code)
    {
        if constexpr (kRanks) {
            const u64 what = H(head_, call ? 1 : 0), first = deep_[first_argument()];
            ProgramPlaces::Asked a{.what = what, .before = plains_[0], .with = call ? first : opcodes_[0], .function = function_, .now = now_, .last = places_[0], .before_last = places_[1], .bits = bits};
            if (call) {
                a.contexts = {H(calls_[0], 1), H(calls_[0], calls_[1], 2), H(plains_[0], 3), H(plains_[0], plains_[1], 4), H(function_, 5), H(first, arguments_, 6), H(places_[0], 7),
                              H(weighed_.known.type[first_argument()], 8)};
                if (function_starts_.empty()) {
                    a.last = calls_[0];
                    a.before_last = calls_[1];
                    a.near = {places_[0], a.last + 16, a.last + 32, a.last - 16, a.last + 48, a.last + 6, a.last + 5, address_ + static_cast<u32>(at_)};
                } else {
                    const u32 own = static_cast<u32>(next_start_);
                    a.last = static_cast<u32>(number_of(calls_[0]));
                    a.before_last = static_cast<u32>(number_of(calls_[1]));
                    a.near = {own, own - 1, own - 2, own + 1, a.last + 1, a.last - 1, a.last + 2, own - 3};
                }
            } else {
                const u32 step = std::max(width(), u32{4});
                const auto [literal, known] = literals_->next();
                a.contexts = {H(places_[0], 11), H(places_[0], places_[1], 12), H(what, plains_[0], 13), H(what, H(plains_[0], plains_[1]), 14), H(function_, 15), H(what, calls_[0], 16),
                              H(what, H(heads_[0], heads_[1]), 17), H(what, with, call_, 18)};
                a.near = {known ? literal : a.last, a.last + step, a.last - step, a.last + 8, a.last + 16, a.before_last + step, 2 * a.last - a.before_last, a.last + 1};
            }
            weighed_.program.ask(a);
            const u32 v = by_voters(weighed_.program, code);
            weighed_.program.came(v);
            return v;
        } else {
            return code();
        }
    }

    // How the value in the register `r` came to be, or what this instruction stores beside registers.
    Made made(u32 r) const { return r == kNone ? Made{head_, head_} : Made{flat_[r], weighed_.known.type[r]}; }
    // Where the register `r` points to on the stack, by the distance from where
    // the stack pointer was when the function was entered; kNowhere: it is not known to.
    std::int32_t position(u32 r) const { return r == kStack ? static_cast<std::int32_t>(0 - depth_) : r < kVectors ? weighed_.known.points[r] : kNowhere; }
    // Codes with `code` the displacement from the register `base` alone, of
    // `bytes` bytes, after the places that it may name were weighed; `a`: what is done there.
    template <class Code> u32 displacement_from([[maybe_unused]] u32 base, [[maybe_unused]] std::size_t bytes, [[maybe_unused]] const Access& a, const Code& code)
    {
        if constexpr (kRanks) {
            const Reach reach{static_cast<int>(8 * bytes), (base & 7) == kFrame};
            if (const std::int32_t from = position(base); from != kNowhere) {
                weighed_.stack.ask({.access = a, .made = made(a.reg), .before = plains_[0], .heads = H(heads_[0], heads_[1]), .from = from, .on_pointer = base == kStack, .reach = reach});
                return by_voters(weighed_.stack, code);
            }
            weighed_.offsets.ask({.access = a, .head = head_, .before = plains_[0], .function = function_, .pointer = base, .made = made(base), .deep = deep_[base], .last = based_[base],
                                  .before_last = based2_[base], .reach = reach});
            const u32 v = by_voters(weighed_.offsets, code);
            weighed_.offsets.came(bytes == 1 ? static_cast<u32>(static_cast<std::int32_t>(static_cast<std::int8_t>(v))) : v);
            return v;
        } else {
            return code();
        }
    }

    // A place in the program, `size` bytes of displacement from `next`, coded by its address.
    u32 place(std::size_t f, u32 next)
    {
        const u64 by_calls = H(f, calls_[0], calls_[1]), by_code = H(f, plains_[0], plains_[1], head_), first = deep_[first_argument()];
        base_ = {0,
                 H(1, calls_[0]),
                 H(2, calls_[0], calls_[1]),
                 H(3, plains_[0]),
                 H(4, plains_[0], plains_[1]),
                 H(5, plains_[0], plains_[1], plains_[2]),
                 H(6, first),
                 H(7, arguments_, first),
                 H(8, places_[0]),
                 H(9, places_[0], places_[1]),
                 H(10, arguments_),
                 H(11, next >> 12),
                 H(12, deep_[written_[0]]),
                 H(13, heads_[0], heads_[1]),
                 H(14, flat_[first_argument()]),
                 H(15, heads_[0], heads_[1], heads_[2]),
                 H(16, opcodes_[0], opcodes_[1], opcodes_[2]),
                 H(17, plains_[1], plains_[2]),
                 H(18, calls_[0], calls_[1], arguments_),
                 H(19, call_, since_call_),
                 H(20, first, arguments_),
                 H(21, calls_[0], heads_[0]),
                 H(22, plains_[0], plains_[1], plains_[2], plains_[3]),
                 H(23, deep_[0])};
        if constexpr (kRanks)
            more_ = {H(33, weighed_.works[0], heads_[0]), H(34, type_of(first_argument()), arguments_), H(35, function_), H(36, waits(0, weighed_.known.type), waits(1, weighed_.known.type)),
                     H(37, places_[0], heads_[0]), H(38, opcodes_[0], opcodes_[1], opcodes_[2], opcodes_[3]), H(39, call_, heads_[0], heads_[1]), H(40, places_[0], calls_[0])};
        current_ = head_;
        if (const u32 v = short_way_.value(by_calls))
            model_.expected[3] = {v, 8 + short_way_.times(by_calls)};
        if (const u32 v = long_way_.value(by_code))
            model_.expected[4] = {v, 8 + long_way_.times(by_code)};
        if constexpr (!kLight) {
            const auto constant = literals_->next();
            if (f == kAddress && constant.second) {
                model_.expected[5] = {constant.first, 16 + (told_[0] ? 1 : 0)};
            } else {
                for (const std::size_t k : {std::size_t{1}, std::size_t{0}})
                    if (told_[k]) {
                        model_.expected[5] = {there_[k], alike_trust_[k]};
                        break;
                    }
            }
        }
        const u64 here = whole_address_ + at_;
        const u32 given = kDecode ? 0 : number(at_, 4) + next;
        const bool numbered = !kLight && (f == kCall || f == kJump) && !function_starts_.empty();
        const u32 v = numbered ? function_place(given, f == kJump) : place_named(f != kAddress, 0, 32, [&] { return field(f, 32, given); });
        if constexpr (!kLight)
            if (f == kAddress)  // one relative to the instruction is within 2 GiB of it, whatever its high bits are
                literals_->named(next != 0 ? here + static_cast<u64>(std::int64_t{static_cast<std::int32_t>(v - static_cast<u32>(here))}) : u64{v});
        put(at_, v - next, 4);
        at_ += 4;
        short_way_.learn(by_calls, v);
        long_way_.learn(by_code, v);
        return v;
    }

    // One decision under the contexts in `base_`, each with `with`, and the
    // values that are expected of it; `kind` chooses the weights.
    bool decide(std::size_t f, bool value, std::size_t kind, u64 with)
    {
        const std::size_t kind_before = std::exchange(model_.kind, kind);
        if constexpr (kContexts > kOwnContexts)
            widen();
        for (std::size_t k = 0; k < kContexts; ++k)
            model_.context[k] = H(base_[k], with + k);
        model_.choice = opcodes_[0] & 255;
        const bool r = model_.code(f, 1, value ? 1 : 0) != 0;
        model_.kind = kind_before;
        for (auto& e : model_.expected)
            e.trust = -1;
        return r;
    }

    // Codes whether the branch leads forward to a place in its function. Then
    // its distance, `bytes` bytes, is not coded here: the branch is open until
    // the instruction that it leads to (end_branches), and history_ has the
    // distance 0 for it.
    bool goes_forward(std::size_t bytes)
    {
        const u32 end = static_cast<u32>(at_ + bytes), given = kDecode ? 0 : number(at_, bytes);
        const std::int32_t distance = bytes == 1 ? static_cast<std::int8_t>(given) : static_cast<std::int32_t>(given);
        const u64 target = u64{end} + static_cast<u32>(distance), next = next_start_ < function_starts_.size() ? function_starts_[next_start_] - address_ : ~u32{0};
        const bool goes = distance > 0 && static_cast<u32>(distance) <= kFarthestEnd && target < next && target + kLongest < code_.size();
        std::array<bool, Repeats::kSearches> went{};
        for (std::size_t q = 0; q < Repeats::kSearches; ++q)
            if (trust_[q] >= 0) {
                const auto there = history_.begin() + static_cast<std::ptrdiff_t>(from_[q]);
                went[q] = std::all_of(there, there + static_cast<std::ptrdiff_t>(bytes), [](std::uint8_t v) { return v == 0; });
                model_.expected[q] = {went[q] ? 1u : 0u, trust_[q]};
            } else {
                model_.expected[q].trust = -1;
            }
        for (std::size_t k = 0; k < kAlike; ++k)
            if (told_[k])
                model_.expected[4 + k] = {there_[k] == 0 ? 1u : 0u, alike_trust_[k]};
        const std::size_t open = std::min<std::size_t>(open_.size(), 6);
        const u32 since = open_.empty() ? 0 : std::min(end - open_.back().end, 60u), last = std::min(last_target_ - end + 128, 256u);
        more_of_shape();
        base_ = {0,
                 H(1, plains_[0]),
                 H(2, plains_[0], plains_[1]),
                 H(3, plains_[0], plains_[1], plains_[2]),
                 H(4, heads_[0]),
                 H(5, heads_[0], heads_[1]),
                 H(6, deep_[written_[0]]),
                 H(7, to_start_),
                 H(8, call_, since_call_),
                 H(9, arguments_),
                 H(10, seen(in_function_, 60)),
                 H(11, open, since),
                 H(12, led_here_),
                 H(13, length_, seen(in_function_, 300) / 8),
                 H(14, unread_.last()),
                 H(15, last, heads_[0]),
                 H(16, opcodes_[0], opcodes_[1], opcodes_[2]),
                 H(17, open),
                 H(18, last),
                 H(19, heads_[0], heads_[1], heads_[2]),
                 H(20, deep_[written_[0]], heads_[0]),
                 H(21, before_[0]),
                 H(22, before_[0], before_[1]),
                 H(23, length_, open)};
        const bool r = decide(kForward, goes, bytes, head_);
        for (std::size_t q = 0; q < Repeats::kSearches; ++q)
            if (went[q] != r)
                trust_[q] = -1;
        if (!r)
            return false;
        settle(0);
        open_.push_back({static_cast<u32>(at_), static_cast<u32>(bytes), end, static_cast<u32>(target), head_, plains_[0], state()});
        history_.insert(history_.end(), bytes, 0);
        for (std::size_t& from : from_)
            from += bytes;
        plain_ = H(plain_, 0);
        at_ += bytes;
        return true;
    }
    // Expects of a decision about the branches that end before this
    // instruction what `of` says of those at the places followed.
    template <class Of> void expect_of_ended(const Of& of)
    {
        for (std::size_t q = 0; q < Repeats::kSearches; ++q)
            model_.expected[q] = {trust_[q] >= 0 && of(ended_[repeats_.place(q)]) ? 1u : 0u, trust_[q]};
        for (std::size_t k = 0; k < kAlike; ++k)
            model_.expected[4 + k] = {alike_trust_[k] >= 0 && of(ended_[place_of(k)]) ? 1u : 0u, alike_trust_[k]};
    }
    // Codes whether one of the first `among` open branches ends at the
    // instruction `here`, where `ended` others did; `with` as for decide().
    bool one_ends(u32 here, std::size_t among, u32 ended, u64 with)
    {
        const OpenBranch& last = open_[among - 1];
        const u32 since = std::min(here - last.end, 140u), left = std::min(to_start_, 40u);
        const std::size_t open = std::min<std::size_t>(among, 7);
        expect_of_ended([&](const Ended& e) { return e.count > ended; });
        more_of_shape();
        base_ = {0,
                 H(1, plains_[0]),
                 H(2, plains_[0], plains_[1]),
                 H(3, plains_[0], plains_[1], plains_[2]),
                 H(4, heads_[0]),
                 H(5, heads_[0], heads_[1]),
                 H(6, heads_[0], last.head),
                 H(7, since, last.head),
                 H(8, open, left),
                 H(9, heads_[0], open),
                 H(10, heads_[0], since, last.bytes),
                 H(11, last.head, among > 1 ? open_[among - 2].head : 0, open),
                 H(12, deep_[written_[0]]),
                 H(13, heads_[0], heads_[1], heads_[2]),
                 H(14, unread_.last(), arguments_),
                 H(15, call_, seen(since_call_, 20), left),
                 H(16, last.bytes, since, open),
                 H(17, opcodes_[0], opcodes_[1], last.bytes),
                 H(18, opcodes_[0], opcodes_[1], opcodes_[2], open),
                 H(19, before_[0], last.head),
                 H(20, before_[0], before_[1], before_[2]),
                 H(21, gap_, (address_ + here) % 16, opcodes_[0]),
                 H(22, last.plain, since),
                 H(23, static_cast<u64>(end_trust()), heads_[0], open)};
        const auto candidates = std::span(open_).first(among);
        const bool one = !kDecode && std::any_of(candidates.begin(), candidates.end(), [here](const OpenBranch& b) { return b.target <= here; });
        return decide(kEnds, one, std::min(since / 4, 7u) * 8 + open, with);
    }
    // Codes which one that is, from the last one back, and returns its place
    // in open_; `head`: of the branch that ended here before it.
    std::size_t which_ends(u32 here, std::size_t among, u32 ended, u64 with, u64 head)
    {
        const u32 left = std::min(to_start_, 40u);
        for (std::size_t k = among - 1; k > 0; --k) {
            ++passed_;
            const OpenBranch& b = open_[k];
            const OpenBranch& before = open_[k - 1];
            const std::size_t back = among - 1 - k, step = std::min<std::size_t>(back, 6), less = std::min<std::size_t>(k, 6);
            const u32 since = std::min(here - b.end, 200u), apart = std::min(b.end - before.end, 60u);
            if (ended == 0)
                expect_of_ended([&](const Ended& e) { return e.first == back; });
            more_of_shape();
            base_ = {0,
                     H(1, step),
                     H(2, step, less),
                     H(3, b.head, step),
                     H(4, b.head, before.head),
                     H(5, since, step, b.bytes),
                     H(6, apart, step),
                     H(7, heads_[0], step),
                     H(8, heads_[0], b.head, step),
                     H(9, plains_[0], step),
                     H(10, left, step),
                     H(11, since, apart, b.head),
                     H(12, b.plain, step),
                     H(13, b.head, less, since),
                     H(14, plains_[0], plains_[1]),
                     H(15, heads_[0], heads_[1], step),
                     H(16, b.bytes, before.bytes, step, less),
                     H(17, since / 8, b.bytes, step),
                     H(18, opcodes_[0], opcodes_[1], step),
                     H(19, b.head, before.head, before.bytes, step),
                     H(20, b.plain, before.plain),
                     H(21, before_[0], step),
                     H(22, away_, b.head, before.head),
                     H(23, head, b.head, step)};
            if (decide(kWhich, !kDecode && b.target <= here, step * 8 + less, with))
                return k;
        }
        return 0;
    }
    // Before the instruction at at_: codes which of the open branches end at
    // it, one after the other, from the last one back. One that leads into the
    // instruction before says how many bytes before this one.
    void end_branches()
    {
        const auto here = static_cast<u32>(at_);
        u32 ended = 0;
        std::size_t first = 0;
        u64 head = 0;
        for (std::size_t among = open_.size(); among > 0; ++ended) {
            const u64 with = H(std::min(ended, 4u), away_ ? 1 : 0);
            if (!one_ends(here, among, ended, with))
                break;
            const std::size_t k = which_ends(here, among, ended, with, head);
            const OpenBranch& b = open_[k];
            base_ = {};
            more_ = {};
            u32 inside = 0;
            if (decide(kInside, !kDecode && b.target != here, 0, 0)) {
                current_ = 1;
                inside = aside(kInside, 5, kDecode ? 0 : here - b.target);
            }
            put(b.at, here - inside - b.end, b.bytes);
            if (ended == 0) {
                first = among - 1 - k;
                if (away_)
                    go_on_from(b.state);
            }
            head = b.head;
            open_.erase(open_.begin() + static_cast<std::ptrdiff_t>(k));
            among = k;
        }
        // push_back() here makes GCC 13 warn of a write past the end.
        ended_.resize(ended_.size() + 1, Ended{static_cast<std::uint8_t>(ended), static_cast<std::uint8_t>(first)});
        led_here_ = led_here_ || ended != 0;
    }

    // The displacement of a branch inside the function, of 1 or 4 bytes.
    void branch(std::size_t f, std::size_t bytes)
    {
        if constexpr (!kLight)
            if (open_.size() < kMostOpen && (!kRanks || instruction_detail::few_passed(passed_, starts_.size())) && goes_forward(bytes))
                return;
        const u32 end = static_cast<u32>(at_ + bytes), nearest = ahead_.nearest();
        const u32 near = nearest == Ahead::kNone ? 0 : nearest - end, last = last_target_ - end;
        more_of_shape();
        base_ = {0,
                 H(1, heads_[1]),
                 H(2, plains_[0]),
                 H(3, plains_[0], plains_[1]),
                 H(4, near),
                 H(5, last),
                 H(6, heads_[0]),
                 H(7, heads_[0], heads_[1]),
                 H(8, deep_[written_[0]]),
                 H(9, near, last),
                 H(10, plains_[0], plains_[1], plains_[2]),
                 H(11, arguments_),
                 H(12, call_, since_call_),
                 H(13, unread_.last()),
                 kLight ? H(14, seen(in_function_, 60)) : H(14, to_start_),
                 H(15, near, heads_[0]),
                 H(16, opcodes_[0], opcodes_[1], opcodes_[2]),
                 H(17, near, plains_[0]),
                 H(18, last, heads_[0]),
                 H(19, deep_[0]),
                 H(20, deep_[written_[0]], heads_[0]),
                 H(21, ahead_.count(), near),
                 H(22, plains_[1], plains_[2]),
                 H(23, near, last, heads_[0])};
        current_ = head_;
        if (bytes == 4 || last + 128 < 256)
            model_.expected[5] = {bytes == 1 ? last & 255 : last, static_cast<std::int32_t>(last) > 0 ? 3 : 4};
        if (nearest != Ahead::kNone && (bytes == 4 || near < 128))
            model_.expected[3] = {near, static_cast<int>(std::min<std::size_t>(ahead_.count(), 8))};
        const u32 v = whole(f, bytes);
        const std::int32_t distance = bytes == 1 ? static_cast<std::int8_t>(v) : static_cast<std::int32_t>(v);
        last_target_ = end + static_cast<u32>(distance);
        if (distance > 0) {
            ahead_.add(last_target_);
            if (!kLight && arrivals_.size() < kMostArrivals)
                arrivals_.push_back({last_target_, state()});
        }
    }

    void instruction()
    {
        plain_ = 0;
        head_ = 0;
        if constexpr (kRanks) {
            named_ = 0;
            weighed_.registers.next();
            ++now_;
        }
        const std::size_t start = history_.size();
        if constexpr (!kLight) {
            const u32 here = address_ + static_cast<u32>(at_);
            if (just_called_)
                may_throw(here);
            sites_->reach(here);
            to_site_ = sites_->distance(here, kFarthestSeen, 8);
            reach(here);
            land(here);
            gap_ = away_ || (gap_ && (opcodes_[0] == 0x90 || opcodes_[0] == 0x11F));  // NOP of one byte and of more
            played_ = 0;
            operation_ = {};
            shape_ = {};
            for (std::size_t k = 0; k < kAlike; ++k) {
                alike_trust_[k] = trust_of(k);
                alike_at_[k] = alike_trust_[k] >= 0 ? starts_[place_of(k)] : 0;
            }
        }
        led_here_ = ahead_.reach(static_cast<u32>(at_));
        repeats_.search();
        for (std::size_t q = 0; q < Repeats::kSearches; ++q) {
            trust_[q] = repeats_.found(q) ? repeats_.trust(q) : -1;
            from_[q] = repeats_.found(q) ? starts_[repeats_.place(q)] : 0;
        }
        if constexpr (!kLight)
            end_branches();
        away_ = just_called_ = false;
        parse();
        std::copy_backward(heads_.begin(), heads_.end() - 1, heads_.end());
        std::copy_backward(plains_.begin(), plains_.end() - 1, plains_.end());
        std::copy_backward(opcodes_.begin(), opcodes_.end() - 1, opcodes_.end());
        heads_[0] = head_;
        plains_[0] = plain_;
        opcodes_[0] = head_ & 0x3ff;
        starts_.push_back(static_cast<u32>(start));
        repeats_.add(static_cast<u32>(plain_ >> 32));
        if constexpr (!kLight)
            follow();
        ++since_call_;
        ++in_function_;
    }

    // After an instruction: what it did, without the numbers of its registers.
    void follow()
    {
        for (const std::size_t i : {std::size_t{1}, std::size_t{3}, std::size_t{2}, std::size_t{0}})
            if ((shape_.registers >> i & 1) != 0)
                used_[shape_.floating >> i & 1].use(shape_.word >> instruction_detail::kRegisterShifts[i] & 31);
        before_ = {shape_.shape, before_[0], before_[1]};
        shapes_.push_back(shape_);
        operations_.push_back(operation_);
        if constexpr (kRanks) {
            weighed_.heads.push_back(head_);
            const bool moves = map_ == 0 && ((op_ >= 0x50 && op_ < 0x60) || (op_ >= 0x88 && op_ < 0x8E) || (op_ >= 0xB0 && op_ < 0xC0) || op_ == 0xC6 || op_ == 0xC7);  // MOV, PUSH, POP, LEA
            if (!moves)
                weighed_.works = {head_, weighed_.works[0]};
        }
        for (RenamedRepeats& a : alike_)
            a.next(shapes_);
        if constexpr (kRanks)
            weighed_.loose.next(shapes_);
    }
    // Whether the lowest bits of the one-byte opcode `op` name a register.
    static constexpr bool in_opcode(u32 op) { return (op >= 0x50 && op < 0x60) || (op >= 0x90 && op < 0x98) || (op >= 0xB0 && op < 0xC0) || (!kLong && op >= 0x40 && op < 0x50); }
    // Whether that register is a field of its own where registers are ranked.
    static constexpr bool splits(u32 op) { return in_opcode(op) && (op < 0x90 || op >= 0xB0); }
    // Whether the reg field of the ModRM byte names a register.
    bool names_register() const
    {
        if (map_ == 0)
            return !is_group(op_);
        return map_ != 1 || !(op_ < 2 || op_ == 0x0D || (op_ >= 0x18 && op_ < 0x20) || (op_ >= 0x71 && op_ < 0x74) || (op_ >= 0x90 && op_ < 0xA0) || op_ == 0xAE || op_ == 0xBA || op_ == 0xC7);
    }
    // Whether the rm field of an instruction without a place in memory names one of the old floating-point registers.
    bool on_stack_of_floats() const { return map_ == 0 && op_ >= 0xD8 && op_ < 0xE0; }
    // Whether the register of the reg field is one of vectors, and that of the rm field.
    bool vector_reg() const
    {
        if (!on_vectors())
            return false;
        if (space_ == 1)
            return !(op_ == 0x2C || op_ == 0x2D || op_ == 0x50 || op_ == 0xC5 || op_ == 0xD7);
        return !on_general();
    }
    bool vector_rm() const
    {
        if (!on_vectors())
            return false;
        if (space_ == 1)
            return !(op_ == 0x2A || op_ == 0x6E || (op_ == 0x7E && !repeated_) || op_ == 0xC4);
        return !on_general() && !(space_ == 3 && ((op_ >= 0x14 && op_ < 0x18) || op_ == 0x20 || op_ == 0x22));
    }
    // Whether one of the opcodes of three bytes works on general registers only.
    bool on_general() const { return space_ == 2 ? op_ >= 0xF0 && op_ < 0xF8 : space_ == 3 && op_ == 0xF0; }
    // Whether the instruction writes the register in the place `i`, or the memory, without reading it.
    bool only_writes(std::size_t i) const
    {
        if (map_ == 0)
            return i == kReg ? op_ == 0x8A || op_ == 0x8B || op_ == 0x8D || (kLong && op_ == 0x63) || op_ == 0x69 || op_ == 0x6B
                 : i == kRm  ? op_ == 0x88 || op_ == 0x89 || op_ == 0xC6 || op_ == 0xC7 || op_ == 0x8F
                             : op_ >= 0x58;
        if (map_ != 1)
            return false;
        const bool stores = op_ == 0x11 || op_ == 0x13 || op_ == 0x17 || op_ == 0x29 || op_ == 0x2B || op_ == 0x7F || op_ == 0xD6 || op_ == 0xE7 || (op_ == 0x7E && !repeated_);
        if (i == kRm)
            return stores || (op_ >= 0x90 && op_ < 0xA0);
        return !stores && (op_ == 0x10 || op_ == 0x28 || op_ == 0x2A || op_ == 0x2C || op_ == 0x2D || op_ == 0x50 || op_ == 0x5A || op_ == 0x5B || op_ == 0x6E || op_ == 0x6F || op_ == 0x70 ||
                           op_ == 0x7E || (op_ >= 0xB6 && op_ < 0xC0) || op_ == 0xC5 || op_ == 0xD7 || op_ == 0xE6);
    }

    // How the rm operand is named: by a register (3); in memory, by a base and
    // a displacement of the size that the mod field says (0 to 2); the same
    // with an index (4 to 6); by a displacement alone, relative to the
    // instruction in 64-bit code (7); or by an index and a displacement (8).
    // A SIB byte that names a base and nothing else belongs to 0 to 2.
    enum Form : u32 { kOnRegister = 3, kIndexed0 = 4, kAlone = 7, kIndexAlone = 8 };
    static constexpr u32 kPlainSib = 0x24;
    static constexpr u32 form_of(u32 mod, u32 rm, u32 sib, bool high_index)
    {
        if (mod == 3)
            return kOnRegister;
        if (rm != 4)
            return mod == 0 && rm == 5 ? kAlone : mod;
        return sib == kPlainSib && !high_index ? mod : mod == 0 && (sib & 7) == 5 ? kIndexAlone : kIndexed0 + mod;
    }
    // The one that the place `k` where the same was done asks for here.
    u32 form_there(std::size_t k) const
    {
        const Operation& o = there(k);
        const u32 base = stands(k, kRm);
        if (o.form >= kOnRegister || base == kNone)
            return o.form;
        if (o.form == 0 && (base & 7) == 5)
            return 1;
        const u32 was = shapes_[place_of(k)].word >> 5 & 31;
        return o.form == 1 && o.displacement == 0 && (was & 7) == 5 && (base & 7) != 5 ? 0 : o.form;
    }
    // Codes the register in the place `i` of the instruction, one of vectors
    // for `bank` 1, as the field `f`, after the registers that it may be are
    // weighed against each other. `whole`: with its high bit, else that is
    // `high`. `expect` may expect one, by the number that it is given.
    template <class Expect> u32 ranked_register(std::size_t f, std::size_t i, u32 bank, bool whole, u32 high, u64 more, u32 given, const Expect& expect)
    {
        const u32 count = whole ? 16 : 8, first = whole ? 0 : high * 8;
        const auto number = [&](u32 r) { return r - first < count ? r - first : kNever; };
        foresee(true, [&](std::size_t k) { return stands(k, i) & (count - 1); });
        const auto keys = role_keys(f);
        expect_role(keys, [&](u32 role) { return number(used_[bank].at(role & 31)); });
        expect(number);
        const u64 what = head_ * 8 + i;
        const auto known = [](const auto& a) { return std::span<const u64, Ranks::kAll>(a.data(), Ranks::kAll); };
        const Ranks::Values values{known(flat_), known(deep_), known(weighed_.known.type)};
        Ranks& registers = weighed_.registers;
        registers.ask({.what = what, .before = heads_[0], .earlier = heads_[1], .call = arguments_, .place = static_cast<u32>(i)}, values, bank * kVectors + first, count);
        const u32 v = by_voters(registers, [&] { return shape(f, whole ? 4 : 3, H(more, named_), given & (count - 1)); });
        const u32 r = v + first;
        registers.named(bank * kVectors + r, what, flat_[bank * kVectors + r], !only_writes(i) || (i != kReg && f != kOwn && operation_.form != kOnRegister));
        played(keys, used_[bank].rank(r));
        named_ = H(named_, r);
        return r;
    }
    u32 ranked_register(std::size_t f, std::size_t i, u32 bank, bool whole, u32 high, u64 more, u32 given)
    {
        return ranked_register(f, i, bank, whole, high, more, given, [](const auto&) {});
    }
    // A field of the operands that is no register, which `there` tells of the places where the same was done.
    template <class There> u32 ranked_part(std::size_t f, int bits, u64 more, u32 given, const There& there)
    {
        foresee(false, there);
        const auto keys = role_keys(f);
        expect_role(keys, [&](u32 role) { return role; });
        const u32 v = shape(f, bits, more, given);
        played(keys, v);
        return v;
    }

    // What the instruction does with the memory that it names; `digit`: its reg field.
    Does does(u32 digit) const
    {
        if (only_writes(kRm))
            return kWrites;
        if (map_ == 0) {
            if (op_ == 0x8D)
                return kPoints;
            if (op_ < 0x40)
                return (op_ & 7) < 2 && op_ < 0x38 ? kChanges : kReads;
            if (op_ >= 0x80 && op_ < 0x84)
                return digit == 7 ? kReads : kChanges;
            if (op_ == 0xF6 || op_ == 0xF7)
                return digit == 2 || digit == 3 ? kChanges : kReads;
            if (op_ == 0xFE || op_ == 0xFF)
                return digit < 2 ? kChanges : kReads;
            if (op_ >= 0xD8 && op_ < 0xE0)
                return (op_ & 1) != 0 && (digit == 2 || digit == 3 || digit == 7) ? kWrites : kReads;
            return op_ == 0x86 || op_ == 0x87 || (op_ >= 0xC0 && op_ < 0xC2) || (op_ >= 0xD0 && op_ < 0xD4) ? kChanges : kReads;
        }
        return map_ == 1 && ((op_ >= 0xB0 && op_ < 0xB2) || op_ == 0xC0 || op_ == 0xC1) ? kChanges : kReads;
    }
    // The bytes of the operand in memory, as far as the opcode tells.
    u32 width() const
    {
        const u32 whole = operation_.state >= 2 ? 8 : half_ ? 2 : 4;
        if (map_ == 0) {
            if (op_ >= 0xD8 && op_ < 0xE0)
                return op_ == 0xDC || op_ == 0xDD ? 8 : 4;
            return op_ < 0x40 || (op_ >= 0x80 && op_ < 0x8C) || op_ >= 0xC0 ? ((op_ & 1) == 0 || op_ == 0x83 ? (op_ == 0x82 || (op_ & 1) == 0 ? 1 : whole) : whole) : whole;
        }
        if (!on_vectors())
            return op_ == 0xB6 || op_ == 0xBE || (op_ >= 0x90 && op_ < 0xA0) ? 1 : op_ == 0xB7 || op_ == 0xBF ? 2 : whole;
        if (op_ == 0x2A || op_ == 0x6E || (op_ == 0x7E && !repeated_))
            return whole;
        return repeated_ && op_ != 0x6F && op_ != 0x7F ? (op_ == 0x7E ? 8 : 4) : doubled_ || op_ == 0xD6 || op_ == 0x13 || op_ == 0x17 ? 8 : 16;
    }

    struct Operands {
        u32 mod = 3, reg = kNone, rm = kNone, base = kNone, index = kNone;
        std::size_t displacement_bytes = 0;
        bool relative = false;
    };
    // The operands that the ModRM and SIB bytes name, field by field; the
    // former is `modrm` where it is known. `with_rex`: `high` tells the
    // encoder the high bits of the registers, and is told them; else it holds
    // them. `unused`: those that belong to no register. `pairs`: of the
    // addressing of 16-bit code, which is by pairs of registers.
    Operands operands(u32 modrm, bool with_rex, bool vector, bool pairs, u32& high, u32& unused)
    {
        Operands o;
        const bool known = modrm != kNoByte;
        const std::size_t modrm_at = known ? at_ - 1 : at_;
        if (!known) {
            modrm = kDecode ? 0 : byte(at_);
            ++at_;
        }
        const u32 sib_given = kDecode ? 0 : byte(at_);
        const u32 given = high, none_used = unused;
        named_ = 0;
        if (known) {
            o.mod = modrm >> 6;
            o.reg = modrm >> 3 & 7;
            o.rm = modrm & 7;
            head_ |= u64{o.mod} << 10;
            if (o.mod != 3) {
                o.base = o.rm;
                o.displacement_bytes = o.mod == 1 ? 1 : o.mod == 2 ? 4 : 0;
                if (pairs) {
                    o.displacement_bytes = (o.mod == 0 && o.rm == 6) || o.mod == 2 ? 2 : o.mod;
                    o.base = kNone;
                } else if (o.rm == 4) {
                    foresee(false, [&](std::size_t k) { return u32{there(k).low}; });
                    const u32 sib = shape_byte(kVector, 450);
                    o.base = sib & 7;
                    o.index = (sib >> 3 & 7) == 4 ? kNone : sib >> 3 & 7;
                }
                if (o.mod == 0 && o.base == 5) {
                    o.base = kNone;
                    o.displacement_bytes = 4;
                }
            }
            return o;
        }
        const bool names = names_register();
        const auto coded = [&](u32 r) { return with_rex ? r & 15 : r & 7; };
        const auto taken = [&](u32 bit, u32 r) {  // a register was coded with its high bit
            if (with_rex)
                high = (high & ~bit) | (r >> 3 & 1) * bit;
        };
        const u32 reg_given = (modrm >> 3 & 7) | (given & 4) << 1;
        if (!names) {
            o.reg = ranked_part(kDigit, with_rex ? 4 : 3, 600, coded(reg_given), [&](std::size_t k) { return u32{there(k).digit}; });
            taken(4, o.reg);
            head_ |= u64{(o.reg & 7) + 1} << 14;
        }
        const u32 form = pairs ? ranked_part(kForm, 4, 601, modrm >> 6, [&](std::size_t k) { return u32{there(k).form}; })
                               : ranked_part(kForm, 4, 602, form_of(modrm >> 6, modrm & 7, sib_given, (given & 2) != 0), [&](std::size_t k) { return form_there(k); });
        operation_.form = static_cast<std::uint8_t>(form);
        head_ |= u64{form} << 10;
        o.mod = form <= kOnRegister ? form : form < kAlone ? form - kIndexed0 : 0;
        if (names) {
            o.reg = ranked_register(kRegister, kReg, vector_reg(), with_rex, high >> 2 & 1, 610, reg_given);
            taken(4, o.reg);
        }
        const u32 rm_given = (modrm & 7) | (given & 1) << 3;
        u32 sib = 0;
        bool has_sib = false;
        if (pairs && form != kOnRegister) {
            o.rm = shape(kOperand, 3, 620, modrm & 7);
            o.displacement_bytes = (o.mod == 0 && o.rm == 6) || o.mod == 2 ? 2 : o.mod;
        } else if (form == kOnRegister) {
            if (on_stack_of_floats()) {
                foresee(false, [&](std::size_t k) { return u32{there(k).low}; });
                o.rm = shape(kOperand, with_rex ? 4 : 3, 621, coded(rm_given));
            } else {
                o.rm = ranked_register(kOperand, kRm, vector_rm(), with_rex, high & 1, 622, rm_given);
            }
            taken(1, o.rm);
            unused = 2;
        } else if (form < kOnRegister) {
            o.base = ranked_register(kOperand, kRm, 0, with_rex, high & 1, 623, rm_given == 4 || rm_given == 12 ? (sib_given & 7) | (given & 1) << 3 : rm_given);
            taken(1, o.base);
            o.rm = o.base;
            has_sib = (o.base & 7) == 4;
            sib = kPlainSib;
            unused = has_sib ? 0 : 2;
        } else if (form == kAlone) {
            o.rm = 5;
            o.relative = kLong;
            unused = 3;
        } else {
            o.rm = 4;
            has_sib = true;
            const u32 scale = ranked_part(kScale, 2, 630, sib_given >> 6, [&](std::size_t k) { return u32{there(k).scale}; });
            operation_.scale = static_cast<std::uint8_t>(scale);
            head_ |= u64{scale + 1} << 18;
            if (form != kIndexAlone) {
                o.base = ranked_register(kOperand, kRm, 0, with_rex, high & 1, 631, (sib_given & 7) | (given & 1) << 3);
                taken(1, o.base);
            }
            const u32 index = ranked_register(kIndex, kIndexed, 0, with_rex, high >> 1 & 1, 632, (sib_given >> 3 & 7) | (given & 2) << 2);
            taken(2, index);
            sib = scale << 6 | (index & 7) << 3 | (form == kIndexAlone ? 5 : o.base & 7);
            o.index = index == 4 ? kNone : index;
            unused = form == kIndexAlone ? 1 : 0;
        }
        if (!with_rex)
            unused = none_used;
        if (!pairs && o.mod != 3)
            o.displacement_bytes = o.mod == 1 ? 1 : o.mod == 2 || form >= kAlone ? 4 : 0;
        put(modrm_at, o.mod << 6 | (o.reg & 7) << 3 | (o.rm & 7), 1);
        if (has_sib)
            put(at_++, sib, 1);
        if (vector) {
            o.rm |= (high & 1) << 3;
            if (!names)
                o.reg |= (high & 4) << 1;
        }
        return o;
    }

    // The way of addressing that the place `k` where the same was done asks for here.
    u32 mod_there(std::size_t k) const
    {
        const Operation& o = there(k);
        const u32 base = stands(k, kRm);
        if (o.mod == 3 || base == kNone)
            return o.mod;
        if (o.mod == 0 && (base & 7) == 5)
            return 1;
        const u32 was = shapes_[place_of(k)].word >> 5 & 31;
        return o.mod == 1 && o.displacement == 0 && (was & 7) == 5 && (base & 7) != 5 ? 0 : o.mod;
    }

    static constexpr bool is_prefix(u32 v)
    {
        return v == 0xF0 || v == 0xF2 || v == 0xF3 || v == 0x2E || v == 0x36 || v == 0x3E || v == 0x26 || v == 0x64 || v == 0x65 || v == 0x66 || v == 0x67;
    }
    // Whether the reg field of the ModRM byte of the one-byte opcode `op` names an operation, not a register.
    static constexpr bool is_group(u32 op)
    {
        return op >= 0xD8 || (op >= 0x80 && op < 0x84) || op == 0xC0 || op == 0xC1 || (op >= 0xD0 && op < 0xD4) || op == 0xC6 || op == 0xC7 || op == 0x8F;
    }

    void parse()
    {
        // The prefixes and the opcode. A REX prefix is coded after the opcode
        // that follows it; one that another prefix follows, or another REX
        // prefix, is taken for an opcode without operands.
        op_ = map_ = 0;
        rex_ = 0;
        bool half = false, short_address = false;
        std::uint64_t prefixes = 0;
        std::size_t skipped = 0;
        u32 own_given = 0;  // the lowest bits of a register in the opcode
        for (int n = 0;; ++n) {
            u32 v = kDecode ? 0 : byte(at_);
            if constexpr (kLong && !kDecode)
                if (const u32 after = byte(at_ + 1); (v & 0xF0) == 0x40 && (after & 0xF0) != 0x40 && !is_prefix(after)) {
                    rex_ = v;
                    skipped = 1;
                    v = after;
                }
            if constexpr (kRanks)
                if (splits(v)) {
                    own_given = v & 7;
                    v &= ~7u;
                }
            model_.kind = kLight ? 0 : to_near() * 2 + (led_here_ ? 1 : 0);
            foresee(false, [&](std::size_t k) {
                const u32 t = history_[alike_at_[k]++], own = stands(k, kInOpcode);
                return in_opcode(t) && !(kRanks && splits(t)) && own != kNone ? (t & ~7u) | (own & 7) : t;
            });
            const auto said = there_;
            const auto trusted = alike_trust_;
            const u32 end = end_opcode();
            if (!kLight && n == 0)
                model_.expected[3] = {end, end_trust()};
            op_ = shape(kOpcode, 8, prefixes, v);
            may_end_ = !kLight && n == 0 && op_ == end;
            for (std::size_t k = 0; k < kAlike; ++k)  // another register in the opcode is no other opcode
                if (trusted[k] >= 0 && alike_trust_[k] < 0 && in_opcode(said[k]) && (said[k] ^ op_) < 8)
                    alike_trust_[k] = trusted[k] | 3;
            if (!is_prefix(op_) || n == 14)
                break;
            put(at_++, op_, 1);
            half = half || op_ == 0x66;
            short_address = short_address || op_ == 0x67;
            prefixes = (prefixes * 16 + (op_ & 15) + 1) & 0xFFFFFFFF;
        }
        repeated_ = (prefixes & 15) == 4;  // the one before the opcode is F3
        doubled_ = (prefixes & 15) == 3;
        std::array<u32, 3> opcode{op_, 0, 0};
        std::size_t opcodes = 1;
        head_ = op_ | prefixes << 24;
        code_detail::X86Form form = kLong ? code_detail::kOneByte64[op_] : code_detail::kOneByte32[op_];
        if (op_ == 0x0F) {
            const auto next = [&](u64 more) {
                foresee_bytes(1);
                op_ = shape(kSecond, 8, more, kDecode ? 0 : byte(at_ + skipped + opcodes));
                opcode[opcodes++] = op_;
            };
            next(1);
            map_ = space_ = 1;
            form = code_detail::kTwoByte[op_];
            if (op_ == 0x38 || op_ == 0x3A) {
                const u32 lead = op_;
                next(lead);
                map_ = 2;
                space_ = lead == 0x3A ? 3 : 2;
                form = {true, lead == 0x3A ? code_detail::kImm8 : code_detail::kImmNone};
                prefixes += lead == 0x3A ? 7 : 0;
            }
            head_ = op_ | map_ << 8 | prefixes << 24;
        }
        model_.kind = map_ != 0 ? 32 + (op_ >> 3) : 1 + (op_ >> 3) % 31;
        bool wide = false;
        const std::size_t rex_at = at_;
        if constexpr (kLong)
            if ((op_ & 0xF0) != 0x40 || map_ != 0) {
                foresee(true, [&](std::size_t k) {
                    const Operation& o = there(k);
                    ++alike_at_[k];
                    if (o.state >= 2)
                        return u32{o.state};
                    bool high = o.state == 1 && !o.high;
                    for (std::size_t i = 0; i < 4; ++i)
                        high = high || (stands(k, i) != kNone && stands(k, i) >= 8);
                    return high ? 1u : 0u;
                });
                if (const Step* const step = ending_.next(); step != nullptr)
                    expect_end(step->pops, !step->pops ? 2 : step->value >= 8 ? 1 : 0);
                else if (may_end_)
                    model_.expected[3] = {0, end_trust()};
                const u32 state = shape(kWide, 2, 300, rex_ == 0 ? 0 : (rex_ & 8) != 0 ? 2 : 1);
                wide = state >= 2;
                if constexpr (kDecode)
                    rex_ = state == 0 ? 0 : wide ? 0x48 : 0x40;
                at_ += state != 0 ? 1 : 0;
                head_ |= std::uint64_t{state} << (kRanks ? 21 : 19);
                half = half && !wide;
                operation_.state = static_cast<std::uint8_t>(state);
            }
        half_ = half;
        const bool rex = rex_ != 0;
        u32 own = 0;  // the register in the opcode
        const bool ranked_own = kRanks && map_ == 0 && splits(op_);
        if constexpr (kRanks)
            if (ranked_own) {
                own = ranked_register(kOwn, kInOpcode, 0, rex, 0, 700, own_given | (rex_ & 1) << 3, [&](const auto& number) {
                    if (const Step* const step = ending_.next(); step != nullptr)
                        expect_end(true, number(step->value));
                });
                op_ |= own & 7;
                opcode[0] = op_;
            }
        for (std::size_t k = 0; k < opcodes; ++k)
            put(at_++, opcode[k], 1);

        // A VEX or EVEX prefix, which holds the rest of the opcode. In 32-bit
        // mode the byte after it says whether it is one or the ModRM byte of
        // an old instruction.
        u32 modrm = kNoByte;
        bool vector = false;
        u64 vex = 0;      // a hash of its bytes
        u32 high = rex_;  // the REX bits of the registers
        if (map_ == 0 && (op_ == 0xC4 || op_ == 0xC5 || op_ == 0x62)) {
            const auto next = [&](Field f, u64 more) {
                foresee_bytes(1);
                return shape_byte(f, more);
            };
            const u32 lead = op_, first = next(kVector, 400);
            vector = kLong || first >= 0xC0;
            if (vector) {
                u32 last = first;
                vex = first;
                high = ~first >> 5 & 7;
                for (std::size_t k = lead == 0xC5 ? 2u : lead == 0xC4 ? 1u : 0u; k < 2; ++k) {
                    last = next(kVector, H(401 + k, last));
                    vex = H(vex, last);
                }
                if (lead == 0xC5)
                    high &= 4;
                const u32 space = lead == 0xC5 ? 1 : lead == 0xC4 ? first & 0x1F : first & 7;
                head_ = lead | 3u << 8 | std::uint64_t{space | (last & 3) << 5} << 24;
                op_ = next(kSecond, 2);
                map_ = 3;
                space_ = space;
                repeated_ = (last & 3) == 2;
                doubled_ = (last & 3) == 3;
                head_ = op_ | 3u << 8 | std::uint64_t{space | (last & 3) << 5} << 24;
                form.modrm = !(lead != 0x62 && space == 1 && op_ == 0x77);
                const bool number = space == 3 || (space == 1 && (op_ == 0x70 || op_ == 0x71 || op_ == 0x72 || op_ == 0x73 || op_ == 0xC2 || op_ == 0xC4 || op_ == 0xC5 || op_ == 0xC6));
                form.immediate = number ? code_detail::kImm8 : code_detail::kImmNone;
                model_.kind = 32 + (op_ >> 3);
            } else {
                modrm = first;
            }
        }

        // The operands. The bits of a REX prefix go with their registers;
        // those that belong to none are coded by themselves.
        u32 mod = 3, reg = kNone, rm = kNone, base = kNone, index = kNone, displacement = 0, unused = rex ? 7 : 0;
        std::size_t displacement_bytes = 0;
        bool relative = false;
        if constexpr (kRanks) {
            if (ranked_own)
                unused &= 6;
            if (form.modrm) {
                const Operands o = operands(modrm, rex && !vector, vector, !kLong && short_address, high, unused);
                mod = o.mod, reg = o.reg, rm = o.rm, base = o.base, index = o.index;
                displacement_bytes = o.displacement_bytes;
                relative = o.relative;
            }
        } else if (form.modrm) {
            if (modrm == kNoByte) {
                modrm = kDecode ? 0 : byte(at_);
                const bool with_rex = rex && !vector;
                const bool names = names_register(), vectors = on_vectors();
                // The mod and reg fields, and the rm field, with the bits that REX adds.
                const auto encode_top = [&](u32 m, u32 r) { return with_rex ? m << 4 | (r & 15) : m << 3 | (r & 7); };
                foresee(true, [&](std::size_t k) { return encode_top(mod_there(k), stands(k, kReg) != kNone ? stands(k, kReg) : u32{there(k).digit}); });
                const auto keys = role_keys(kRegister);
                expect_role(keys, [&](u32 role) {
                    const u32 r = names ? used_[vectors].at(role & 31) : role & 7;
                    return !with_rex && r >= 8 && (!vector || (high & 4) == 0) ? kNever : encode_top(role >> 5, r);
                });
                const u32 top = with_rex ? shape(kRegisterMore, 6, 2, (modrm >> 6) << 4 | (rex_ & 4) << 1 | (modrm >> 3 & 7)) : shape(kRegister, 5, 2, modrm >> 3);
                mod = with_rex ? top >> 4 : top >> 3;
                reg = top & 7;
                if (with_rex)
                    high = (high & ~4u) | (top >> 1 & 4);
                head_ |= mod << 10 | (map_ == 0 && is_group(op_) ? (reg + 1) << 12 : 0);
                played(keys, mod << 5 | (names ? used_[vectors].rank(reg | (high & 4) << 1) : reg));
                const auto encode_bottom = [&](u32 r) { return with_rex ? r & 15 : r & 7; };
                foresee(true, [&](std::size_t k) {
                    const Operation& o = there(k);
                    const u32 r = stands(k, kRm);
                    if (o.mod != 3 && (stands(k, kIndexed) != kNone || r == kNone || (r & 7) == 4))
                        return r == kNone ? u32{o.low} : encode_bottom((r & 8) | 4);
                    return r == kNone ? u32{o.low} : encode_bottom(r);
                });
                const auto keys2 = role_keys(kOperand);
                constexpr u32 kIndexFollows = 40, kNoBase = 41;
                expect_role(keys2, [&](u32 role) {
                    if (role >= kIndexFollows)
                        return mod == 3 ? kNever : role == kIndexFollows ? 4u : 5u;
                    const u32 r = used_[mod == 3 && vectors].at(role);
                    return !with_rex && r >= 8 && (!vector || (high & 1) == 0) ? kNever : encode_bottom(r);
                });
                const u32 bottom = with_rex ? shape(kOperandMore, 4, top + 64, (rex_ & 1) << 3 | (modrm & 7)) : shape(kOperand, 3, top + 64, modrm & 7);
                rm = bottom & 7;
                if (with_rex) {
                    high = (high & ~1u) | bottom >> 3;
                    unused = 2;
                }
                played(keys2, mod != 3 && rm == 4 ? kIndexFollows : mod == 0 && rm == 5 ? kNoBase : used_[mod == 3 && vectors].rank(rm | (high & 1) << 3));
                modrm = mod << 6 | reg << 3 | rm;
                put(at_, modrm, 1);
                ++at_;
            } else {
                mod = modrm >> 6;
                reg = modrm >> 3 & 7;
                rm = modrm & 7;
                head_ |= mod << 10;
            }
            if (mod != 3) {
                base = rm;
                if (!kLong && short_address) {  // 16-bit addressing, by pairs of registers
                    displacement_bytes = (mod == 0 && rm == 6) || mod == 2 ? 2 : mod;
                    base = kNone;
                } else {
                    displacement_bytes = mod == 1 ? 1 : mod == 2 ? 4 : 0;
                    if (rm == 4) {
                        const u32 sib = kDecode ? 0 : byte(at_);
                        u32 v = 0;
                        const bool with_rex = rex && !vector;
                        const auto encode = [&](u32 scale, u32 i, u32 b) { return (with_rex && i != kNone ? (i & 8) << 5 : 0) | scale << 6 | (i == kNone ? 4 : i & 7) << 3 | (b == kNone ? 5 : b & 7); };
                        foresee(true, [&](std::size_t k) { return encode(there(k).scale, stands(k, kIndexed), stands(k, kRm)); });
                        const auto keys = role_keys(kIndex);
                        expect_role(keys, [&](u32 role) {
                            const u32 b = (role & 31) == 31 ? kNone : used_[0].at(role & 31), i = (role >> 5 & 31) == 31 ? kNone : used_[0].at(role >> 5 & 31);
                            return (b != kNone && (b >> 3) != (high & 1)) || (i != kNone && i >= 8 && !with_rex && (!vector || (high & 2) == 0)) ? kNever : encode(role >> 10, i, b);
                        });
                        if (rex && !vector) {
                            v = shape(kIndexMore, 9, modrm + 256, (rex_ & 2) << 7 | sib);
                            high = (high & ~2u) | (v >> 7 & 2);
                            unused = 0;
                        } else {
                            v = shape(kIndex, 8, modrm + 256, sib);
                        }
                        put(at_++, v & 255, 1);
                        base = v & 7;
                        index = (v >> 3 & 7) | (high & 2) << 2;
                        if (index == 4)
                            index = kNone;
                        else
                            head_ |= (1 + (v >> 6 & 3)) << 16;
                        if (mod == 0 && base == 5) {
                            base = kNone;
                            displacement_bytes = 4;
                        }
                        played(keys, (v >> 6 & 3) << 10 | (index == kNone ? 31 : used_[0].rank(index)) << 5 | (base == kNone ? 31 : used_[0].rank(base | (high & 1) << 3)));
                        operation_.scale = v >> 6 & 3;
                    } else if (mod == 0 && rm == 5) {
                        base = kNone;
                        displacement_bytes = 4;
                        relative = kLong;
                    }
                }
                if (base != kNone)
                    base |= (high & 1) << 3;
            }
            reg |= (high & 4) << 1;
            rm |= (high & 1) << 3;
        }
        if constexpr (kLong && kRanks) {
            if (rex) {
                if (unused != 0) {
                    const u32 v = shape(kSpare, 3, 500 + unused, rex_ & unused);
                    if (!vector)
                        high = (high & ~unused) | (v & unused) | (ranked_own ? own >> 3 : 0);
                    else if constexpr (kDecode)
                        rex_ |= v & unused;
                }
                if constexpr (kDecode)
                    if (!vector)
                        rex_ = (rex_ & 0x48) | (high & 7);
                put(rex_at, rex_, 1);
            }
        } else if constexpr (kLong)
            if (rex) {
                if (unused != 0) {
                    const int bits = unused == 7 ? 3 : 1;
                    if (ending_.next() != nullptr)
                        expect_end(true, ending_.next()->value >> 3);
                    const u32 v = shape(unused == 7 ? kOwn : kSpare, bits, 500, unused == 7 ? rex_ & 7 : rex_ >> 1 & 1);
                    if (!vector)
                        high = unused == 7 ? v : (high & ~2u) | v << 1;
                    else if constexpr (kDecode)
                        rex_ |= v;
                }
                if constexpr (kDecode)
                    if (!vector)
                        rex_ = (rex_ & 0x48) | (high & 7);
                put(rex_at, rex_, 1);
            }
        if (!ranked_own)
            own = !form.modrm && !vector ? (op_ & 7) | (high & 1) << 3 : 0;
        const auto foresee_displacement = [&](std::size_t bytes) {
            foresee(false, [&](std::size_t k) {
                const bool on_stack = shapes_[place_of(k)].on_stack && (base == kStack || base == kFrame);
                const u32 d = there(k).displacement + (on_stack ? static_cast<u32>(renaming(k).moved()) : 0);
                return bytes == 4 ? d : d & ((1u << (8 * bytes)) - 1);
            });
        };
        // Things in memory are often taken one after the other, at even steps.
        const auto expect_step = [&](u32 r, u32 mask) {
            if (!kLight)
                model_.expected[3] = {(2 * based_[r] - based2_[r]) & mask, 2 + (based_[r] == based2_[r] ? 1 : 0)};
        };

        [[maybe_unused]] Access access;  // to what the operands name in memory
        if constexpr (kRanks) {
            access = {.does = does(reg & 7), .width = width(), .reg = form.modrm && names_register() ? reg + (vector_reg() ? kVectors : 0) : kNone, .now = now_};
            if (!kLong && mod != 3)
                depth_ += weighed_.arguments.settle(0);
        }
        const std::size_t immediate_bytes = size_of(form.immediate, reg & 7, half, wide, short_address);
        if (base != kNone)
            unread_.read(base);
        if (index != kNone)
            unread_.read(index);
        if (displacement_bytes == 1) {
            number_contexts(reg, base);
            if (base == kStack) {
                base_[14] = H(15, depth_, 1);
                model_.expected[3] = {(based_[kStack] + depth_ - depth_then_) & 255, 1};
                depth_then_ = depth_;
            }
            foresee_displacement(1);
            if (base != kStack)
                expect_step(base, 255);
            displacement = displacement_from(base, 1, access, [&] { return whole(base == kFrame ? kFrame8 : base == kStack ? kStack8 : kDisplacement8, 1); });
            number_was(displacement);
            displacement = static_cast<u32>(static_cast<std::int32_t>(static_cast<std::int8_t>(displacement)));
        } else if (displacement_bytes == 2) {
            number_contexts(reg, kHalf);
            foresee_displacement(2);
            displacement = whole(kImmediate16, 2);
        } else if (displacement_bytes == 4) {
            if (base == kNone && index == kNone) {
                foresee_displacement(4);
                displacement = place(kAddress, relative ? address_ + static_cast<u32>(at_ + 4 + immediate_bytes) : 0);
                places_ = {displacement, places_[0]};
            } else {
                number_contexts(reg, base == kNone ? index : base);
                foresee_displacement(4);
                expect_step(base == kNone ? index : base, ~u32{0});
                const auto code = [&] { return whole(kDisplacement32, 4); };
                displacement = base != kNone && index == kNone ? displacement_from(base, 4, access, code) : code();
                number_was(displacement);
            }
        }
        if constexpr (kRanks)
            if (base != kNone && index == kNone && position(base) != kNowhere)
                weighed_.stack.used(access, static_cast<std::int32_t>(static_cast<u32>(position(base)) + displacement), made(access.reg));
        const u64 origin = mod == 3 ? (rm != kNone ? deep_[operand_register(rm)] : 0)
                                    : H(base != kNone ? deep_[base] : 99, displacement, index != kNone ? deep_[index] : 7, 3);
        operation_.immediate_at = static_cast<u32>(history_.size());
        for (std::size_t k = 0; k < kAlike; ++k)
            if (alike_trust_[k] >= 0)
                alike_at_[k] = there(k).immediate_at;
        const u32 v = immediate(form.immediate, immediate_bytes, mod, reg, rm, own, base, displacement, origin);
        if constexpr (!kLight) {
            const bool names = form.modrm && names_register(), vectors = map_ != 0 && on_vectors();
            const bool names_own = !form.modrm && !vector && ((map_ == 0 && in_opcode(op_)) || (map_ == 1 && op_ >= 0xC8 && op_ < 0xD0));
            const auto add = [&](std::size_t i, u32 r, bool floating) {
                shape_.word |= r << instruction_detail::kRegisterShifts[i];
                shape_.registers |= static_cast<std::uint8_t>(1u << i);
                shape_.floating |= static_cast<std::uint8_t>((floating ? 1u : 0u) << i);
                operation_.high = operation_.high || r >= 8;
            };
            if (names)
                add(kReg, reg, kRanks ? vector_reg() : vectors);
            if (form.modrm && mod == 3) {
                if (!kRanks || !on_stack_of_floats())
                    add(kRm, rm, kRanks ? vector_rm() : vectors);
            } else if (base != kNone) {
                add(kRm, base, false);
            }
            if (index != kNone)
                add(kIndexed, index, false);
            if (names_own)
                add(kInOpcode, own, false);
            operation_.displacement = displacement;
            operation_.mod = static_cast<std::uint8_t>(mod);
            operation_.digit = static_cast<std::uint8_t>(names || reg == kNone ? 0 : reg & 7);
            operation_.low = static_cast<std::uint8_t>(form.modrm ? rm & 7 : 0);
            const u32 what = (names_own ? op_ & ~7u : op_) | map_ << 8 | (wide ? 1u : 0u) << 10 | (mod == 3 ? 1u : 0u) << 11 | u32{operation_.digit} << 12 | u32{operation_.scale} << 15 |
                             (base == kNone ? 0u : base == kStack ? 1u : 2u) << 17 | u32{shape_.registers} << 19 | (relative ? 1u : 0u) << 23;
            shape_.on_stack = form.modrm && mod != 3 && mod != 0 && index == kNone && (base == kStack || base == kFrame);
            shape_.place = shape_.on_stack ? static_cast<std::int32_t>(displacement) : 0;
            shape_.shape = static_cast<u32>(H(what, prefixes, shape_.on_stack ? 0 : displacement, v, vex) >> 32);
            shape_.rough = static_cast<u32>(H(what, prefixes, vex) >> 32);
            away_ = leads_away(reg);
            if constexpr (kRanks && !kLong)
                take_arguments(reg, rm, own, v, form.modrm && mod == 3);
            follow_stack(reg, rm, own, v, form.modrm && mod == 3);
        }
        if constexpr (kRanks) {
            const std::pair<u32, std::int32_t> pointer = form.modrm ? pointer_made(mod, reg, rm, base, index, displacement, v) : std::pair{kNone, kNowhere};
            const std::int32_t frame = position(kFrame);
            effects(mod, reg, rm, own, base, displacement, v, origin, form.modrm);
            if (pointer.first == kStack)
                depth_ = pointer.second != kNowhere ? 0 - static_cast<u32>(pointer.second) : depth_;
            else if (pointer.first != kNone)
                weighed_.known.points[pointer.first] = pointer.second;
            if (map_ == 0 && op_ == 0xC9 && frame != kNowhere)  // LEAVE
                depth_ = 0 - static_cast<u32>(frame) - kPushSize;
        } else {
            effects(mod, reg, rm, own, base, displacement, v, origin, form.modrm);
        }
    }

    // The register that the instruction makes a pointer, and where on the stack
    // that points: MOV, LEA, and ADD and SUB of a number, but to the stack
    // pointer itself. kNone: there is none.
    std::pair<u32, std::int32_t> pointer_made(u32 mod, u32 reg, u32 rm, u32 base, u32 index, u32 displacement, u32 number) const
    {
        const auto moved = [this](u32 r, u32 by) { return static_cast<std::int32_t>(static_cast<u32>(position(r)) + by); };
        if (map_ != 0)
            return {kNone, kNowhere};
        if ((op_ == 0x89 || op_ == 0x8B) && mod == 3)
            return op_ == 0x89 ? std::pair{rm, position(reg)} : std::pair{reg, position(rm)};
        if (op_ == 0x8D && base != kNone && index == kNone && position(base) != kNowhere)
            return {reg, moved(base, displacement)};
        if ((op_ == 0x81 || op_ == 0x83) && mod == 3 && rm != kStack && position(rm) != kNowhere && ((reg & 7) == 0 || (reg & 7) == 5))
            return {rm, moved(rm, (reg & 7) == 0 ? number : 0 - number)};
        return {kNone, kNowhere};
    }

    // Whether the instruction never leads to the one after it: JMP, RET, INT3,
    // HLT and UD2; `reg`: the field of its ModRM byte.
    bool leads_away(u32 reg) const
    {
        if (map_ != 0)
            return map_ == 1 && op_ == 0x0B;
        return op_ == 0xE9 || op_ == 0xEB || op_ == 0xC2 || op_ == 0xC3 || op_ == 0xCC || op_ == 0xF4 || (op_ == 0xFF && ((reg & 7) == 4 || (reg & 7) == 5));
    }

    // The bytes of the immediate of a form.
    static std::size_t size_of(code_detail::X86Immediate form, u32 reg, bool half, bool wide, bool short_address)
    {
        switch (form) {
        case code_detail::kImmNone: return 0;
        case code_detail::kImm8: return 1;
        case code_detail::kImm16: return 2;
        case code_detail::kImmZ: return half ? 2 : 4;
        case code_detail::kImmV: return wide ? 8 : half ? 2 : 4;
        case code_detail::kRel32: return !kLong && half ? 2 : 4;
        case code_detail::kMoffs: return kLong ? (short_address ? 4 : 8) : (short_address ? 2 : 4);
        case code_detail::kEnter: return 3;
        case code_detail::kTestByte: return reg <= 1 ? 1 : 0;
        case code_detail::kTestWord: return reg <= 1 ? (half ? 2 : 4) : 0;
        case code_detail::kFar: return half ? 4 : 6;
        }
        return 0;
    }

    // Codes the immediate, `bytes` bytes, and returns it (its low 32 bits; a target as its address).
    u32 immediate(code_detail::X86Immediate form, std::size_t bytes, u32 mod, u32 reg, u32 rm, u32 own, u32 base, u32 displacement, u64 origin)
    {
        const u32 with = mod == 3 && rm != kNone ? rm : reg != kNone ? reg : own;
        const bool on_pointer = mod == 3 && rm == kStack && (reg & 7) == 0;  // ADD, of the opcodes that expect_end asks for
        if (bytes == 1) {
            if (map_ == 0 && ((op_ >= 0x70 && op_ < 0x80) || (op_ >= 0xE0 && op_ < 0xE4) || op_ == 0xEB)) {
                foresee_bytes(1);
                branch(kShort, 1);
                if (op_ == 0xEB)
                    unread_.clear();
                return 0;
            }
            number_contexts(with, kByte);
            base_[2] = H(1, origin);
            base_[3] = H(2, displacement, base);
            base_[9] = H(8, origin, 77);
            foresee_bytes(1);
            if (on_pointer)
                expect_end(false, ending_.next() != nullptr ? ending_.next()->value & 255 : 0);
            const u32 v = whole(op_ == 0x6A && map_ == 0 ? kPushed : kImmediate8, 1);
            number_was(v);
            return static_cast<u32>(static_cast<std::int32_t>(static_cast<std::int8_t>(v)));
        }
        if (form == code_detail::kRel32 && bytes == 4) {
            foresee_bytes(4);
            if (map_ != 0) {
                branch(kConditional, 4);
                return 0;
            }
            if constexpr (!kLight)
                if (op_ == 0xE9 && !function_starts_.empty()) {
                    // To the start of a function, as a call whose result is the function's own, or inside this one.
                    const u32 to = address_ + static_cast<u32>(at_) + 4 + (kDecode ? 0 : number(at_, 4));
                    shape_contexts(600);
                    if (aside(kToFunction, 1, number_of(to) < function_starts_.size() ? 1 : 0) == 0) {
                        branch(kConditional, 4);
                        return 0;
                    }
                }
            return place(op_ == 0xE8 ? kCall : kJump, address_ + static_cast<u32>(at_) + 4);
        }
        if (form == code_detail::kMoffs && bytes >= 4) {
            foresee_bytes(4);
            const u32 v = place(kAddress, 0);
            places_ = {v, places_[0]};
            if (bytes == 8)
                high_half();
            return v;
        }
        u32 v = 0;
        if (bytes >= 4) {
            number_contexts(with, kWord);
            base_[2] = H(1, origin);
            base_[3] = H(2, displacement, base);
            base_[9] = H(8, places_[0]);
            base_[10] = H(17, arguments_, calls_[0]);
            const u64 by_code = H(77, plains_[0], plains_[1], head_);
            if (const u32 guess = long_way_.value(by_code))
                model_.expected[4] = {guess, 8 + long_way_.times(by_code)};
            foresee_bytes(4);
            if constexpr (!kLight) {  // PUSH and MOV may name a constant
                const bool may_name = map_ == 0 && ((op_ >= 0xB8 && op_ < 0xC0) || op_ == 0xC7 || (!kLong && op_ == 0x68));
                if (const auto [address, known] = literals_->next(); known && may_name)
                    model_.expected[3] = {address, 16};
            }
            if (on_pointer)
                expect_end(false, ending_.next() != nullptr ? ending_.next()->value : 0);
            const auto code = [&] { return whole(op_ == 0x68 && map_ == 0 ? kPushed : kImmediate32, 4); };
            const bool may_be_place = map_ == 0 && ((op_ >= 0xB8 && op_ < 0xC0) || op_ == 0xC7 || op_ == 0x68 || op_ == 0x81 || op_ == 0x3D);
            v = may_be_place ? place_named(false, with, 32, code) : code();
            long_way_.learn(by_code, v);
            number_was(v);
            if (v >> 16 != 0)
                places_ = {v, places_[0]};
            if constexpr (!kLight)
                if (v >> 16 != 0)
                    literals_->named(u64{v});
            if (bytes == 8)
                high_half();
            bytes = bytes == 6 ? 2 : 0;
        }
        if (bytes >= 2) {
            number_contexts(with, kHalf);
            foresee_bytes(2);
            const u32 w = whole(kImmediate16, 2);
            number_was(w);
            v = v != 0 ? v : w;
            if (bytes == 3) {
                number_contexts(kNone, kByte);
                whole(kImmediate8, 1);
            }
        }
        return v;
    }
    // The high four bytes of a number whose low ones were coded last.
    void high_half()
    {
        number_contexts(kNone, kWord);
        foresee_bytes(4);
        whole(kHigh, 4);
    }

    // The register that a call's first argument is most likely in.
    std::size_t first_argument() const { return kLong && (arguments_ >> 7 & 1) != 0 ? 7 : 1; }
    // Whether the instruction works on the vector registers; `rm` of one that does.
    bool on_vectors() const
    {
        return map_ >= 2 || (map_ == 1 && ((op_ >= 0x10 && op_ < 0x18) || (op_ >= 0x28 && op_ < 0x30) || (op_ >= 0x50 && op_ < 0x80) || op_ == 0xC2 || op_ == 0xC6 || op_ >= 0xD0));
    }
    std::size_t operand_register(u32 rm) const { return (kRanks ? vector_rm() : on_vectors()) ? kVectors + rm : rm; }

    void write(std::size_t r, u64 deep, u64 flat) { write(r, deep, flat, head_); }
    void write(std::size_t r, u64 deep, u64 flat, [[maybe_unused]] u64 type)
    {
        deep_[r] = deep;
        flat_[r] = flat;
        if constexpr (kRanks) {
            weighed_.known.type[r] = type;
            weighed_.registers.wrote(static_cast<u32>(r));
            if (r < kVectors)
                weighed_.known.points[r] = kNowhere;
        }
        latest_ = {static_cast<u32>(r), latest_[0] == r ? latest_[1] : latest_[0], latest_[0] == r || latest_[1] == r ? latest_[2] : latest_[1]};
        written_ = {static_cast<u32>(r), written_[0]};
        unread_.wrote(static_cast<u32>(r));
        if constexpr (kLong)
            if (r >= 6 && r < 10)
                arguments_ |= u64{1} << r;
    }
    // A place of the stack, by the register it is addressed with and the distance from the frame.
    std::size_t slot(u32 base, u32 displacement) const { return (H(base, displacement) ^ function_) >> 32 & (slots_.size() - 1); }
    // The value of the register `r` is put there.
    void set_slot(u32 base, u32 displacement, u32 r)
    {
        const std::size_t k = slot(base, displacement);
        slots_[k] = deep_[r];
        if constexpr (kRanks)
            weighed_.slot_types[k] = weighed_.known.type[r];
    }

    void called(u32 target)
    {
        just_called_ = true;
        if constexpr (kRanks && !kLong) {
            if (target == address_ + static_cast<u32>(at_))  // to have the place of the next instruction
                depth_ += kPushSize;
            else
                weighed_.arguments.called(target);
        }
        calls_ = {target, calls_[0]};
        call_ = target;
        since_call_ = 0;
        // The registers that a function may leave changed.
        static constexpr std::array<std::size_t, 8> kLost{1, 2, 6, 7, 8, 9, 10, 11};
        for (const std::size_t r : std::span(kLost).first(kLong ? 8 : 2)) {
            deep_[r] = H(r, 555);
            flat_[r] = H(r, 556);
        }
        if constexpr (kRanks) {
            for (const std::size_t r : std::span(kLost).first(kLong ? 8 : 2)) {
                weighed_.known.type[r] = r + 100;
                weighed_.registers.forget(static_cast<u32>(r), 2);
            }
            for (std::size_t r = kVectors; r < 2 * kVectors; ++r) {
                deep_[r] = flat_[r] = weighed_.known.type[r] = r + 200;
                weighed_.registers.forget(static_cast<u32>(r), 2);
            }
        }
        write(0, H(target, 444), H(target, 445));
        if constexpr (kRanks)
            weighed_.registers.forget(0, 1);
        unread_.clear();
        unread_.wrote(0);
        arguments_ = 0;
    }

    // What the instruction does to the registers and the stack.
    void effects(u32 mod, u32 reg, u32 rm, u32 own, u32 base, u32 displacement, u32 number, u64 origin, bool operands)
    {
        const u64 what = H(head_, number);
        const bool in_register = mod == 3 && operands, on_stack = operands && mod != 3 && (base == kFrame || base == kStack);
        u32 stack_place = base == kStack ? displacement - depth_ : displacement;
        if constexpr (kRanks)
            if (on_stack && position(base) != kNowhere) {
                stack_place = static_cast<u32>(position(base)) + displacement;
                base = kStack;
            }
        const u64 from = on_stack ? slots_[slot(base, stack_place)] : origin;
        u64 stored = 0;  // the type of what lies there; 0: not known
        if constexpr (kRanks)
            stored = on_stack ? weighed_.slot_types[slot(base, stack_place)] : 0;
        if (map_ != 0) {
            if (!operands) {
                if (map_ == 1 && op_ >= 0xC8 && op_ < 0xD0)  // BSWAP
                    write(own, H(what, deep_[own]), what);
                return;
            }
            if (on_vectors()) {
                const bool stores = map_ != 2 && (op_ == 0x11 || op_ == 0x13 || op_ == 0x17 || op_ == 0x29 || op_ == 0x2B || op_ == 0x7F || op_ == 0xD6 || op_ == 0xE7);
                const bool to_general = map_ != 2 && (op_ == 0x2C || op_ == 0x2D || op_ == 0x50 || op_ == 0xD7), compares = map_ != 2 && (op_ == 0x2E || op_ == 0x2F);
                if (stores || compares)
                    unread_.read(kVectors + reg);
                if (in_register)
                    unread_.read(kVectors + rm);
                if (stores && on_stack)
                    set_slot(base, stack_place, kVectors + reg);
                if (!stores && !compares)
                    write(to_general ? reg : kVectors + reg, H(what, from), H(what, displacement), to_general ? 0 : stored);
                return;
            }
            const bool sets = op_ >= 0x90 && op_ < 0xA0;  // SETcc
            if ((op_ >= 0x40 && op_ < 0x50) || op_ == 0xB6 || op_ == 0xB7 || op_ == 0xBE || op_ == 0xBF || op_ == 0xAF) {
                if (in_register)
                    unread_.read(rm);
                write(reg, H(what, from), H(what, displacement));
            } else if (sets && in_register) {
                write(rm, H(what, heads_[0]), what);
            }
            return;
        }
        const u32 low = op_ & 7;
        if (op_ < 0x40 && low < 6) {  // ADD, OR, ADC, SBB, AND, SUB, XOR, CMP
            const bool compares = op_ >= 0x38;
            if (low >= 4) {
                if (compares)
                    unread_.read(0);
                else
                    write(0, H(what, deep_[0]), what);
            } else if ((op_ & 2) != 0) {
                if (in_register)
                    unread_.read(rm);
                if (compares)
                    unread_.read(reg);
                else
                    write(reg, H(what, deep_[reg], from), H(what, displacement));
            } else {
                unread_.read(reg);
                if (in_register && compares)
                    unread_.read(rm);
                else if (in_register)
                    write(rm, reg == rm ? H(op_, 1234) : H(what, deep_[rm], deep_[reg]), reg == rm ? op_ : what);
            }
        } else if (!kLong && op_ >= 0x40 && op_ < 0x50) {  // INC, DEC
            write(low, H(op_ & 8, deep_[low], 40), op_);
        } else if (op_ >= 0x50 && op_ < 0x58) {  // PUSH
            unread_.read(own);
            if constexpr (kRanks && !kLong)
                if (!((own == 3 || own >= 5) && deep_[own] == own + 1))  // not to save it
                    weighed_.arguments.push(kPushSize);
            if (!kLong)
                arguments_ = H(arguments_, 50);
            depth_ += kPushSize;
        } else if (op_ == 0x68 || op_ == 0x6A) {
            if constexpr (kRanks && !kLong)
                weighed_.arguments.push(kPushSize);
            if (!kLong)
                arguments_ = H(arguments_, op_);
            depth_ += kPushSize;
        } else if (op_ >= 0x58 && op_ < 0x60) {  // POP
            write(own, H(58, own), op_);
            depth_ -= kPushSize;
        } else if (op_ == 0x63 && kLong) {  // MOVSXD
            if (in_register)
                unread_.read(rm);
            write(reg, H(what, from), H(what, displacement));
        } else if (op_ == 0x69 || op_ == 0x6B) {  // IMUL
            write(reg, H(what, from), what);
        } else if (op_ == 0x81 || op_ == 0x83) {
            const u32 does = reg & 7;
            if (in_register && rm == kStack) {
                depth_ += does == 5 ? number : does == 0 ? 0 - number : 0;
            } else if (in_register) {
                if (does == 7)
                    unread_.read(rm);
                else
                    write(rm, H(what, deep_[rm]), what);
            }
        } else if (op_ == 0x84 || op_ == 0x85) {  // TEST
            unread_.read(reg);
            if (in_register)
                unread_.read(rm);
        } else if (op_ == 0x88 || op_ == 0x89) {  // MOV
            unread_.read(reg);
            if (in_register)
                write(rm, deep_[reg], flat_[reg], type_of(reg));
            else if (on_stack)
                set_slot(base, stack_place, reg);
        } else if (op_ == 0x8A || op_ == 0x8B) {
            if (in_register) {
                unread_.read(rm);
                write(reg, deep_[rm], flat_[rm], type_of(rm));
            } else {
                write(reg, on_stack ? from : H(op_, 1, origin), H(op_, displacement, base), stored);
            }
        } else if (op_ == 0x8D) {  // LEA
            write(reg, H(what, origin), H(op_, displacement, base));
        } else if (op_ == 0xA0 || op_ == 0xA1) {
            write(0, H(op_, displacement, number), H(op_, number));
        } else if (op_ >= 0xB0 && op_ < 0xC0) {
            write(own, H(0xB8, number), H(0xB8, number));
        } else if (op_ == 0xC0 || op_ == 0xC1 || (op_ >= 0xD0 && op_ < 0xD4) || op_ == 0xF6 || op_ == 0xF7) {
            if (in_register && !(op_ >= 0xF6 && (reg & 7) < 2))
                write(rm, H(what, deep_[rm]), what);
        } else if (op_ == 0xE8) {
            called(number);
        } else if (op_ == 0xE9) {
            if (kLight || number != 0)
                calls_ = {number, calls_[0]};
        } else if (op_ == 0xFF) {
            const u32 does = reg & 7;
            if (does == 2) {
                called(static_cast<u32>(H(origin, base == kNone ? displacement : 5)));
            } else if (does == 6) {
                if (!kLong)
                    arguments_ = H(arguments_, 0xFF);
                depth_ += kPushSize;
                if constexpr (kRanks && !kLong)
                    weighed_.arguments.push(kPushSize);
                if (in_register)
                    unread_.read(rm);
            } else if (does < 2 && in_register) {
                write(rm, H(what, deep_[rm]), what);
            }
        } else if (op_ == 0xC2 || op_ == 0xC3 || op_ == 0xCC) {  // RET, INT3
            if (kLight || (ahead_.count() == 0 && open_.empty()))
                fresh_function();
            if constexpr (kRanks && !kLong)
                weighed_.arguments.clear();
        } else if (op_ == 0xC9) {  // LEAVE
            depth_ = 0;
        } else if (op_ == 0x99) {  // CDQ
            write(2, H(0x99, deep_[0]), 0x99);
        }
    }

    // 32-bit code: what the instruction says of the arguments of the calls
    // before; its registers and number as in follow_stack, before that.
    void take_arguments(u32 reg, u32 rm, u32 own, u32 number, bool direct)
    {
        const bool sums = map_ == 0 && (op_ == 0x81 || op_ == 0x83) && direct && rm == kStack, pops = map_ == 0 && op_ >= 0x58 && op_ < 0x60 && own < 3;
        const u32 added = sums && (reg & 7) == 0 ? number : pops ? kPushSize : 0;
        const Step* const step = ending_.next();
        depth_ += weighed_.arguments.settle(step != nullptr && *step == Step{false, added} ? 0 : added);  // not what gives back the room for variables
        if (sums && (reg & 7) == 5)
            weighed_.arguments.clear_pushed();
    }

    static constexpr u32 kNoByte = 256;

    Model& model_;
    std::span<std::uint8_t> code_;
    u32 address_ = 0;
    std::size_t at_ = 0;
    // The instruction being coded: its opcode, the map that is in (0: of one
    // byte, 1: of two, 2: of three, 3: with a VEX or EVEX prefix), its REX
    // prefix (0: none), its hash and what is known of it without registers
    // and numbers.
    u32 op_ = 0, map_ = 0, rex_ = 0;
    u32 space_ = 0;          // the map of one of two or three bytes, whatever its prefix: 1 to 3
    bool repeated_ = false;  // F3 is one of its prefixes, or VEX says so
    u64 plain_ = 0, head_ = 0;

    PageVector<std::uint8_t> history_;   // the fields of all instructions, each as whole bytes
    PageVector<u32> starts_;             // of the instructions in it
    Repeats repeats_;
    Followers short_way_, long_way_;     // the place that followed, by the places before and by the instructions before
    std::array<int, Repeats::kSearches> trust_{};
    std::array<std::size_t, Repeats::kSearches> from_{};

    std::array<u64, kContexts> base_{};
    std::array<u64, kRanks ? 8 : 0> more_{};    // those of them that only the ranked settings have
    u64 current_ = 0;
    std::array<u64, 48> deep_{}, flat_{};       // how the value in each register came to be
    std::array<u32, 48> based_{}, based2_{};    // the last two numbers that went with each
    std::array<u64, 8> heads_{}, plains_{}, opcodes_{};  // of the instructions before
    std::array<u32, 2> written_{}, calls_{}, places_{};  // the last registers written, places called and places addressed
    std::array<u32, 4096> last_{}, last2_{}, pair_{};
    std::size_t row_ = 0, pair_row_ = 0, number_of_ = 0;
    std::array<u64, 1024> slots_{};
    u64 function_ = 0;                          // counts them
    Unread unread_;
    Ahead ahead_;
    u64 arguments_ = 0;                         // pushed (as a hash) or set (as a mask of registers) since the last call
    u32 since_call_ = 0, in_function_ = 0;      // instructions
    u32 call_ = 0;                              // what was called last
    u32 last_target_ = 0;                       // of a branch
    u32 depth_ = 0, depth_then_ = 0;            // of the stack, now and when it was addressed last
    bool led_here_ = false;                     // a branch leads to this instruction

    // What the light version does not follow.
    LiteralOrder* literals_ = nullptr;
    u64 whole_address_ = 0;                     // of the section
    CallSites* sites_ = nullptr;                // for exceptions
    u32 to_site_ = 0;                           // CallSites::distance
    bool just_called_ = false;                  // by the instruction before
    std::span<const u32> function_starts_;      // and of stubs
    std::size_t next_start_ = 0;                // the first of them after this instruction
    u32 to_start_ = 0;                          // how many bytes before it, up to kFar; 0: not known
    std::vector<Arrival> arrivals_;             // of the branches ahead
    std::vector<OpenBranch> open_;              // in the order they left
    u64 passed_ = 0;                            // of these, those that which_ends went by
    PageVector<Ended> ended_;                   // by instruction
    bool away_ = false;                         // the instruction before never leads to this one
    bool gap_ = false;                          // nothing but NOPs came since one that never leads on
    std::array<u32, 3> latest_{};               // the last three registers written, each once
    static constexpr u32 kStart = 14;           // instructions, at most, at the start of a function that save registers and make room
    u32 length_ = 0;                            // of this function, as a class; 0: not known
    Ending<Step> ending_;                       // of this function
    bool may_end_ = false;                      // the opcode of this instruction is that of the next step
    PageVector<Shape> shapes_;                  // of the instructions before; the registers in `word` lie where Arm has them
    PageVector<Operation> operations_;          // the same instructions
    Shape shape_;                               // of this one
    Operation operation_;
    std::array<u64, 3> before_{};               // the last shapes
    std::array<RenamedRepeats, 2> alike_;       // the places where the same was done
    std::array<int, kAlike> alike_trust_{-1, -1};  // in what they say of this instruction; -1: nothing any more
    std::array<std::size_t, kAlike> alike_at_{};   // their next field in history_
    std::array<u32, kAlike> there_{};              // what they say of the next field,
    std::array<bool, kAlike> told_{};              // where they do
    bool of_register_ = false;                  // that is a register
    std::array<Order, 2> used_;                 // the general registers and those of vectors
    Followers roles_;                           // the parts that registers played
    // Where registers are ranked.
    struct Weighed {
        Weighed(std::size_t instructions, int halvings)
            : registers(instructions >> halvings), stack(instructions >> halvings), offsets(instructions >> halvings), program(instructions >> halvings), loose(instructions)
        {
        }
        static constexpr u64 bytes(u64 instructions, int halvings)
        {
            const u64 ranked = instructions >> halvings;
            return Ranks::bytes(ranked) + StackPlaces::bytes(ranked) + PointerOffsets::bytes(ranked) + ProgramPlaces::bytes(ranked) + LooseRepeats::bytes(instructions);
        }
        Known known;
        Ranks registers;
        StackPlaces stack;
        PointerOffsets offsets;
        ProgramPlaces program;
        LooseRepeats loose;
        PushedArguments arguments;
        PageVector<u64> heads;         // the operations, without their numbers, of the instructions before
        std::array<u64, 2> works{};    // the last two that did more than to move a value
        std::array<u64, 1024> slot_types{};  // the types of what lies in slots_
    };
    [[no_unique_address]] std::conditional_t<kRanks, Weighed, None> weighed_;
    u64 named_ = 0;                             // the registers that this instruction named so far
    u32 now_ = 1000;                            // counts the instructions
    bool half_ = false, doubled_ = false;       // of this instruction: its operands have 16 bits; F2 is one of its prefixes, or VEX says so
    u64 played_ = 0;                            // by those of this instruction
};

}  // namespace x86_detail
}  // namespace flz::detail
