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
// Any bytes are code to this coder: what is no instruction is taken for one,
// and an instruction cut off by the end of its section is coded as if zeros
// followed. The models know from other programs which contexts to trust
// (x86_lesson.hpp), and compute in whole numbers only.
#pragma once

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

#include "code_filter.hpp"
#include "field_model.hpp"
#include "instruction_coding.hpp"

namespace flz::detail {
namespace x86_detail {

using field_detail::FieldModel;
using field_detail::FieldSettings;
using instruction_detail::Ahead;
using instruction_detail::Followers;
using instruction_detail::Repeats;
using instruction_detail::Unread;
using word_detail::hash;

// The model of the instructions: a wide one, and one that takes two thirds of its time.
inline constexpr FieldSettings kWideX86Settings{.contexts = 48, .by_choice = true, .refiner_bits = 16, .fine = true, .first_weight = 800, .taught = true};
inline constexpr FieldSettings kX86Settings{.contexts = 24, .by_choice = true, .refiner_bits = 16, .fine = true, .first_weight = 1200, .taught = true};
// Those of the first version, which starts from equal weights; only read.
inline constexpr FieldSettings kFirstWideX86Settings{.contexts = 48, .by_choice = true, .refiner_bits = 16, .fine = true, .first_weight = 800};
inline constexpr FieldSettings kFirstX86Settings{.contexts = 24, .by_choice = true, .refiner_bits = 16};

// The code of the sections of one input that are for the same mode of the
// processor: 64 bits (`kLong`) or 32.
template <bool kDecode, bool kLong, FieldSettings kSettings> class X86Coder {
    using u32 = std::uint32_t;
    using u64 = std::uint64_t;

public:
    using Model = FieldModel<kDecode, kSettings>;

    // For sections of `bytes` bytes together.
    X86Coder(Model& model, std::size_t bytes) : model_(model), repeats_(bytes / 3 + 16), short_way_(bytes / 3), long_way_(bytes / 3)
    {
        history_.reserve(bytes + bytes / 8 + 64);
        starts_.reserve(bytes / 3 + 16);
    }

    // The section `code`, whose first byte runs at `address`.
    void section(std::span<std::uint8_t> code, u64 address)
    {
        code_ = code;
        address_ = static_cast<u32>(address);
        at_ = 0;
        fresh_function();
        while (at_ < code_.size())
            instruction();
    }

private:
    static constexpr std::size_t kContexts = Model::kContexts, kOwnContexts = 24;  // the latter: those of each field by itself
    enum Field : std::size_t {
        kOpcode, kSecond, kRegister, kOperand, kIndex, kDisplacement8, kFrame8, kStack8, kDisplacement32, kAddress, kImmediate8, kImmediate16, kImmediate32, kPushed,
        kShort, kCall, kJump, kConditional, kWide, kVector, kSpare, kHigh, kOwn, kRegisterMore, kOperandMore, kIndexMore
    };
    // Beyond the registers: no register, and what immediates of 8, 16 and 32 bits go by.
    static constexpr u32 kVectors = 16, kNone = 32, kByte = 33, kHalf = 34, kWord = 35;  // kNone: also no operand
    static constexpr u32 kStack = 4, kFrame = 5, kPushSize = kLong ? 8 : 4;

    static u64 H(u64 a, u64 b) { return hash(a, b); }
    template <class... More> static u64 H(u64 a, u64 b, u64 c, More... more) { return H(H(a, b), c, static_cast<u64>(more)...); }
    u32 seen(u32 count, u32 most) const { return std::min(count, most); }

    void fresh_function()
    {
        for (std::size_t r = 0; r < deep_.size(); ++r)
            deep_[r] = flat_[r] = r + 1;
        unread_.clear();
        ahead_.clear();
        in_function_ = depth_ = 0;
        arguments_ = 0;
        ++function_;
    }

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
        if constexpr (kContexts > kOwnContexts)
            widen();
        for (std::size_t k = 0; k < kContexts; ++k)
            model_.context[k] = H(base_[k], current_ + k);
        model_.choice = (f == kOpcode ? opcodes_[0] : head_ ^ f * 37) & 255;
        const u32 v = model_.code(f, bits, value);
        model_.expected[3].trust = model_.expected[4].trust = model_.expected[5].trust = -1;
        for (std::size_t q = 0; q < Repeats::kSearches; ++q)
            if (trust_[q] >= 0 && guess[q] != v)
                trust_[q] = -1;
        for (std::size_t k = 0; k < bytes; ++k)
            history_.push_back(static_cast<std::uint8_t>(v >> (8 * k)));
        plain_ = H(plain_, v);
        return v;
    }
    // The contexts of the wide model that are the same for every field: what
    // the repeats expect of it (model_.expected), what is known of this
    // instruction so far, and more of those before.
    void widen()
    {
        const auto guess = [&](std::size_t q) { return model_.expected[q].trust >= 0 ? u64{model_.expected[q].value} + 1 : 0; };
        const u64 first = guess(0), second = guess(1);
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
                                       H(18, heads_[0], plains_[1]),
                                       H(19, heads_[1], heads_[2], heads_[3]),
                                       H(H(20, opcodes_[0], opcodes_[1], opcodes_[2]), opcodes_[3], opcodes_[4], opcodes_[5], opcodes_[6]),
                                       H(21, depth_, heads_[0]),
                                       H(22, plain_, heads_[0], call_),
                                       H(23, plain_, written_[0], written_[1], opcodes_[0]),
                                       H(24, plain_, plains_[2])};
        static_assert(kContexts == kOwnContexts || kContexts == kOwnContexts + more.size());
        std::copy(more.begin(), more.end(), base_.begin() + kOwnContexts);
    }
    // A field that is `bytes` whole bytes of the section, as they are.
    u32 whole(std::size_t f, std::size_t bytes)
    {
        const u32 v = field(f, static_cast<int>(bytes * 8), kDecode ? 0 : number(at_, bytes));
        put(at_, v, bytes);
        at_ += bytes;
        return v;
    }

    // The contexts of an opcode or a register: `more` tells the fields of one instruction apart.
    void shape_contexts(u64 more)
    {
        const u64 written = written_[0], before = written_[1], open = unread_.last();
        row_ = static_cast<std::size_t>(H(more, head_) >> 52);
        const u64 three = H(20, opcodes_[0], opcodes_[1], opcodes_[2]);
        base_ = {0,
                 heads_[0],
                 H(1, plains_[0]),
                 H(2, plains_[0], plains_[1]),
                 H(3, heads_[0], heads_[1]),
                 H(9, written, heads_[0]),
                 H(4, last_[row_], last2_[row_]),
                 H(5, written, before, open),
                 H(6, open, heads_[0]),
                 H(3, plains_[0], plains_[1], plains_[2]),
                 H(7, led_here_, seen(in_function_, 40)),
                 H(8, deep_[written], heads_[0]),
                 H(9, heads_[0], heads_[1], heads_[2]),
                 H(10, call_, seen(since_call_, 20)),
                 H(11, arguments_, heads_[0]),
                 H(12, heads_[0], heads_[1], heads_[2], heads_[3]),
                 three,
                 H(21, three, opcodes_[3], opcodes_[4]),
                 H(22, heads_[0], heads_[1], heads_[2], heads_[3], heads_[4]),
                 H(23, plains_[1], opcodes_[0]),
                 H(24, plains_[1], plains_[2], opcodes_[0]),
                 H(25, deep_[written], deep_[before]),
                 H(26, opcodes_[0], opcodes_[1], arguments_),
                 H(27, plains_[0], plains_[1], plains_[2], plains_[3])};
        current_ = H(head_, more);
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
                 H(22, plains_[1], from),
                 H(23, unread_.last(), from),
                 H(24, heads_[0], heads_[1], from, to)};
        current_ = head_;
        number_of_ = from;
    }
    void number_was(u32 v)
    {
        pair_[pair_row_] = v;
        based2_[number_of_] = based_[number_of_];
        based_[number_of_] = v;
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
        current_ = head_;
        if (const u32 v = short_way_.value(by_calls))
            model_.expected[3] = {v, 8 + short_way_.times(by_calls)};
        if (const u32 v = long_way_.value(by_code))
            model_.expected[4] = {v, 8 + long_way_.times(by_code)};
        const u32 v = field(f, 32, kDecode ? 0 : number(at_, 4) + next);
        put(at_, v - next, 4);
        at_ += 4;
        short_way_.learn(by_calls, v);
        long_way_.learn(by_code, v);
        return v;
    }

    // The displacement of a branch inside the function, of 1 or 4 bytes.
    void branch(std::size_t f, std::size_t bytes)
    {
        const u32 end = static_cast<u32>(at_ + bytes), nearest = ahead_.nearest();
        const u32 near = nearest == Ahead::kNone ? 0 : nearest - end, last = last_target_ - end;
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
                 H(14, seen(in_function_, 60)),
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
        if (distance > 0)
            ahead_.add(last_target_);
    }

    void instruction()
    {
        plain_ = 0;
        head_ = 0;
        const std::size_t start = history_.size();
        led_here_ = ahead_.reach(static_cast<u32>(at_));
        repeats_.search();
        for (std::size_t q = 0; q < Repeats::kSearches; ++q) {
            trust_[q] = repeats_.found(q) ? repeats_.trust(q) : -1;
            from_[q] = repeats_.found(q) ? starts_[repeats_.place(q)] : 0;
        }
        parse();
        std::copy_backward(heads_.begin(), heads_.end() - 1, heads_.end());
        std::copy_backward(plains_.begin(), plains_.end() - 1, plains_.end());
        std::copy_backward(opcodes_.begin(), opcodes_.end() - 1, opcodes_.end());
        heads_[0] = head_;
        plains_[0] = plain_;
        opcodes_[0] = head_ & 0x3ff;
        starts_.push_back(static_cast<u32>(start));
        repeats_.add(static_cast<u32>(plain_ >> 32));
        ++since_call_;
        ++in_function_;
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
        for (int n = 0;; ++n) {
            u32 v = kDecode ? 0 : byte(at_);
            if constexpr (kLong && !kDecode)
                if (const u32 after = byte(at_ + 1); (v & 0xF0) == 0x40 && (after & 0xF0) != 0x40 && !is_prefix(after)) {
                    rex_ = v;
                    skipped = 1;
                    v = after;
                }
            model_.kind = 0;
            op_ = shape(kOpcode, 8, prefixes, v);
            if (!is_prefix(op_) || n == 14)
                break;
            put(at_++, op_, 1);
            half = half || op_ == 0x66;
            short_address = short_address || op_ == 0x67;
            prefixes = (prefixes * 16 + (op_ & 15) + 1) & 0xFFFFFFFF;
        }
        std::array<u32, 3> opcode{op_, 0, 0};
        std::size_t opcodes = 1;
        head_ = op_ | prefixes << 24;
        code_detail::X86Form form = kLong ? code_detail::kOneByte64[op_] : code_detail::kOneByte32[op_];
        if (op_ == 0x0F) {
            const auto next = [&](u64 more) {
                op_ = shape(kSecond, 8, more, kDecode ? 0 : byte(at_ + skipped + opcodes));
                opcode[opcodes++] = op_;
            };
            next(1);
            map_ = 1;
            form = code_detail::kTwoByte[op_];
            if (op_ == 0x38 || op_ == 0x3A) {
                const u32 lead = op_;
                next(lead);
                map_ = 2;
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
                const u32 state = shape(kWide, 2, 300, rex_ == 0 ? 0 : (rex_ & 8) != 0 ? 2 : 1);
                wide = state >= 2;
                if constexpr (kDecode)
                    rex_ = state == 0 ? 0 : wide ? 0x48 : 0x40;
                at_ += state != 0 ? 1 : 0;
                head_ |= std::uint64_t{state} << 19;
                half = half && !wide;
            }
        const bool rex = rex_ != 0;
        for (std::size_t k = 0; k < opcodes; ++k)
            put(at_++, opcode[k], 1);

        // A VEX or EVEX prefix, which holds the rest of the opcode. In 32-bit
        // mode the byte after it says whether it is one or the ModRM byte of
        // an old instruction.
        u32 modrm = kNoByte;
        bool vector = false;
        u32 high = rex_;  // the REX bits of the registers
        if (map_ == 0 && (op_ == 0xC4 || op_ == 0xC5 || op_ == 0x62)) {
            const u32 lead = op_, first = shape_byte(kVector, 400);
            vector = kLong || first >= 0xC0;
            if (vector) {
                u32 last = first;
                high = ~first >> 5 & 7;
                for (std::size_t k = lead == 0xC5 ? 2u : lead == 0xC4 ? 1u : 0u; k < 2; ++k)
                    last = shape_byte(kVector, H(401 + k, last));
                if (lead == 0xC5)
                    high &= 4;
                const u32 space = lead == 0xC5 ? 1 : lead == 0xC4 ? first & 0x1F : first & 7;
                head_ = lead | 3u << 8 | std::uint64_t{space | (last & 3) << 5} << 24;
                op_ = shape_byte(kSecond, 2);
                map_ = 3;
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
        if (form.modrm) {
            if (modrm == kNoByte) {
                modrm = kDecode ? 0 : byte(at_);
                const bool with_rex = rex && !vector;
                const u32 top = with_rex ? shape(kRegisterMore, 6, 2, (modrm >> 6) << 4 | (rex_ & 4) << 1 | (modrm >> 3 & 7)) : shape(kRegister, 5, 2, modrm >> 3);
                mod = with_rex ? top >> 4 : top >> 3;
                reg = top & 7;
                if (with_rex)
                    high = (high & ~4u) | (top >> 1 & 4);
                head_ |= mod << 10 | (map_ == 0 && is_group(op_) ? (reg + 1) << 12 : 0);
                const u32 bottom = with_rex ? shape(kOperandMore, 4, top + 64, (rex_ & 1) << 3 | (modrm & 7)) : shape(kOperand, 3, top + 64, modrm & 7);
                rm = bottom & 7;
                if (with_rex) {
                    high = (high & ~1u) | bottom >> 3;
                    unused = 2;
                }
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
        if constexpr (kLong)
            if (rex) {
                if (unused != 0) {
                    const int bits = unused == 7 ? 3 : 1;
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
        const u32 own = !form.modrm && !vector ? (op_ & 7) | (high & 1) << 3 : 0;  // the register in the opcode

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
            displacement = whole(base == kFrame ? kFrame8 : base == kStack ? kStack8 : kDisplacement8, 1);
            number_was(displacement);
            displacement = static_cast<u32>(static_cast<std::int32_t>(static_cast<std::int8_t>(displacement)));
        } else if (displacement_bytes == 2) {
            number_contexts(reg, kHalf);
            displacement = whole(kImmediate16, 2);
        } else if (displacement_bytes == 4) {
            if (base == kNone && index == kNone) {
                displacement = place(kAddress, relative ? address_ + static_cast<u32>(at_ + 4 + immediate_bytes) : 0);
                places_ = {displacement, places_[0]};
            } else {
                number_contexts(reg, base == kNone ? index : base);
                displacement = whole(kDisplacement32, 4);
                number_was(displacement);
            }
        }
        const u64 origin = mod == 3 ? (rm != kNone ? deep_[operand_register(rm)] : 0)
                                    : H(base != kNone ? deep_[base] : 99, displacement, index != kNone ? deep_[index] : 7, 3);
        const u32 v = immediate(form.immediate, immediate_bytes, mod, reg, rm, own, base, displacement, origin);
        effects(mod, reg, rm, own, base, displacement, v, origin, form.modrm);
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
        if (bytes == 1) {
            if (map_ == 0 && ((op_ >= 0x70 && op_ < 0x80) || (op_ >= 0xE0 && op_ < 0xE4) || op_ == 0xEB)) {
                branch(kShort, 1);
                if (op_ == 0xEB)
                    unread_.clear();
                return 0;
            }
            number_contexts(with, kByte);
            base_[2] = H(1, origin);
            base_[3] = H(2, displacement, base);
            base_[9] = H(8, origin, 77);
            const u32 v = whole(op_ == 0x6A && map_ == 0 ? kPushed : kImmediate8, 1);
            number_was(v);
            return static_cast<u32>(static_cast<std::int32_t>(static_cast<std::int8_t>(v)));
        }
        if (form == code_detail::kRel32 && bytes == 4) {
            if (map_ != 0) {
                branch(kConditional, 4);
                return 0;
            }
            return place(op_ == 0xE8 ? kCall : kJump, address_ + static_cast<u32>(at_) + 4);
        }
        if (form == code_detail::kMoffs && bytes >= 4) {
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
            v = whole(op_ == 0x68 && map_ == 0 ? kPushed : kImmediate32, 4);
            long_way_.learn(by_code, v);
            number_was(v);
            if (v >> 16 != 0)
                places_ = {v, places_[0]};
            if (bytes == 8)
                high_half();
            bytes = bytes == 6 ? 2 : 0;
        }
        if (bytes >= 2) {
            number_contexts(with, kHalf);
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
        whole(kHigh, 4);
    }

    // The register that a call's first argument is most likely in.
    std::size_t first_argument() const { return kLong && (arguments_ >> 7 & 1) != 0 ? 7 : 1; }
    // Whether the instruction works on the vector registers; `rm` of one that does.
    bool on_vectors() const
    {
        return map_ >= 2 || (map_ == 1 && ((op_ >= 0x10 && op_ < 0x18) || (op_ >= 0x28 && op_ < 0x30) || (op_ >= 0x50 && op_ < 0x80) || op_ == 0xC2 || op_ == 0xC6 || op_ >= 0xD0));
    }
    std::size_t operand_register(u32 rm) const { return on_vectors() ? kVectors + rm : rm; }

    void write(std::size_t r, u64 deep, u64 flat)
    {
        deep_[r] = deep;
        flat_[r] = flat;
        written_ = {static_cast<u32>(r), written_[0]};
        unread_.wrote(static_cast<u32>(r));
        if constexpr (kLong)
            if (r >= 6 && r < 10)
                arguments_ |= u64{1} << r;
    }
    // A place of the stack, by the register it is addressed with and the distance from the frame.
    u64& slot(u32 base, u32 displacement) { return slots_[(H(base, displacement) ^ function_) >> 32 & (slots_.size() - 1)]; }

    void called(u32 target)
    {
        calls_ = {target, calls_[0]};
        call_ = target;
        since_call_ = 0;
        // The registers that a function may leave changed.
        static constexpr std::array<std::size_t, 8> kLost{1, 2, 6, 7, 8, 9, 10, 11};
        for (const std::size_t r : std::span(kLost).first(kLong ? 8 : 2)) {
            deep_[r] = H(r, 555);
            flat_[r] = H(r, 556);
        }
        write(0, H(target, 444), H(target, 445));
        unread_.clear();
        unread_.wrote(0);
        arguments_ = 0;
    }

    // What the instruction does to the registers and the stack.
    void effects(u32 mod, u32 reg, u32 rm, u32 own, u32 base, u32 displacement, u32 number, u64 origin, bool operands)
    {
        const u64 what = H(head_, number);
        const bool in_register = mod == 3 && operands, on_stack = operands && mod != 3 && (base == kFrame || base == kStack);
        const u32 stack_place = base == kStack ? displacement - depth_ : displacement;
        const u64 from = on_stack ? slot(base, stack_place) : origin;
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
                    slot(base, stack_place) = deep_[kVectors + reg];
                if (!stores && !compares)
                    write(to_general ? reg : kVectors + reg, H(what, from), H(what, displacement));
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
            if (!kLong)
                arguments_ = H(arguments_, 50);
            depth_ += kPushSize;
        } else if (op_ == 0x68 || op_ == 0x6A) {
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
                write(rm, deep_[reg], flat_[reg]);
            else if (on_stack)
                slot(base, stack_place) = deep_[reg];
        } else if (op_ == 0x8A || op_ == 0x8B) {
            if (in_register) {
                unread_.read(rm);
                write(reg, deep_[rm], flat_[rm]);
            } else {
                write(reg, on_stack ? from : H(op_, 1, origin), H(op_, displacement, base));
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
            calls_ = {number, calls_[0]};
        } else if (op_ == 0xFF) {
            const u32 does = reg & 7;
            if (does == 2) {
                called(static_cast<u32>(H(origin, base == kNone ? displacement : 5)));
            } else if (does == 6) {
                if (!kLong)
                    arguments_ = H(arguments_, 0xFF);
                depth_ += kPushSize;
                if (in_register)
                    unread_.read(rm);
            } else if (does < 2 && in_register) {
                write(rm, H(what, deep_[rm]), what);
            }
        } else if (op_ == 0xC2 || op_ == 0xC3 || op_ == 0xCC) {  // RET, INT3
            fresh_function();
        } else if (op_ == 0xC9) {  // LEAVE
            depth_ = 0;
        } else if (op_ == 0x99) {  // CDQ
            write(2, H(0x99, deep_[0]), 0x99);
        }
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
    u64 plain_ = 0, head_ = 0;

    std::vector<std::uint8_t> history_;  // the fields of all instructions, each as whole bytes
    std::vector<u32> starts_;            // of the instructions in it
    Repeats repeats_;
    Followers short_way_, long_way_;     // the place that followed, by the places before and by the instructions before
    std::array<int, Repeats::kSearches> trust_{};
    std::array<std::size_t, Repeats::kSearches> from_{};

    std::array<u64, kContexts> base_{};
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
};

}  // namespace x86_detail
}  // namespace flz::detail
