// Machine code of Alpha processors, coded as instructions: what
// instruction_coding.hpp does for the code of Arm.
//
// Alpha code reaches its data and the functions of other libraries through a
// table of addresses next to a global pointer (GOT). The tables around the
// code say which name each entry belongs to and where the functions start;
// both are known when the code is unpacked (AlphaSection), so a load through
// the table is known by its name, which is the same in every library, and the
// two instructions that set the global pointer again after each call are
// foreseen exactly. A call through a register carries a hint at the place it
// leads to; but in the light version, it follows from the address in the entry
// the register was loaded from, and a near call is coded by the number of the
// function.
#pragma once

#include <algorithm>
#include <array>
#include <bit>
#include <cstddef>
#include <cstdint>
#include <span>
#include <string_view>
#include <type_traits>
#include <utility>
#include <vector>

#include "alpha_data.hpp"
#include "alpha_entries.hpp"
#include "alpha_operations.hpp"
#include "alpha_signature.hpp"
#include "code_hints.hpp"
#include "field_model.hpp"
#include "instruction_coding.hpp"
#include "memory_ranking.hpp"
#include "word_coding.hpp"

namespace flz::detail {
namespace instruction_detail {

// The full versions for Alpha's code, which start from equal weights.
inline constexpr FieldSettings kWideAlphaSettings{
    .contexts = 24, .last_pace = 20, .first_pace = 280, .by_choice = true, .refiner_bits = 16, .fine = true, .others = 2, .others_by_bit = true, .first_weight = 250, .at_once = true, .expects = 14, .ranked = true, .runs = true, .made = true};
inline constexpr FieldSettings kAlphaSettings{
    .contexts = 16, .last_pace = 20, .first_pace = 280, .by_choice = true, .refiner_bits = 16, .fine = true, .others = 2, .others_by_bit = true, .first_weight = 300, .at_once = true, .expects = 14, .ranked = true, .runs = true, .made = true};

// What the table for the unwinding of the stack says of a function, in
// instructions and in units of 8 bytes: it makes room on the stack with one
// instruction, and saves the return address and the registers it has to leave
// as they were one behind the other.
struct AlphaFrame {
    std::uint16_t size = 0;                 // of the room; 0: it makes none, or nothing is known
    std::uint8_t first = 0;                 // where in it the return address lies
    std::uint8_t integers = 0, floats = 0;  // a bit for each register saved, from the registers 8 and 2 on
    std::uint8_t makes_room = 0;            // the number of the instruction that does, from the start of the function
    std::uint8_t start_ends = 0;            // that of the first one after the last register is saved
};

// A section of Alpha code and what the tables around it say.
struct AlphaSection {
    std::span<std::uint32_t> words;
    std::uint64_t address = 0;         // of the first instruction
    std::uint64_t global_pointer = 0;
    std::vector<AlphaEntry> entries;    // of the table of addresses, those that the code reaches from the global pointer, one behind the other
    std::vector<std::uint32_t> starts;  // the instructions at which functions start, in order, each once
    std::vector<AlphaFrame> frames;     // of these functions
    std::vector<std::uint32_t> functions;    // the same: their signatures
    std::vector<AlphaSignature> signatures;  // the first one says nothing
    std::span<const std::uint8_t> table;   // of addresses,
    std::uint64_t table_displacement = 0;  // which starts so far from the global pointer
    std::vector<AlphaData> data;           // the other sections beside the code

    std::uint32_t add_signature(std::string_view name)
    {
        if (name.empty())
            return 0;
        signatures.push_back(SignatureReader(name).read());
        return static_cast<std::uint32_t>(signatures.size() - 1);
    }
    // The entry at `displacement`, whose address lies in the section number `leads_to` of the file.
    void add_entry(std::uint32_t displacement, std::string_view name, std::uint32_t leads_to)
    {
        AlphaEntry e{.displacement = displacement};
        if (!name.empty()) {
            std::uint64_t h = name.size();
            for (const char ch : name)
                h = (h ^ static_cast<std::uint8_t>(ch)) * 0x100000001B3u;
            e.name = static_cast<std::uint32_t>(word_detail::mix(h)) | 1;
            e.signature = add_signature(name);
        }
        e.kind = std::min(leads_to, AlphaEntry::kKinds / 3 - 1) * 3 + (e.name == 0 ? 0u : signatures[e.signature].complete ? 2u : 1u);
        entries.push_back(e);
    }

    // The address in the entry at `displacement` from the global pointer; 0 where there is none.
    std::uint64_t entry(std::uint32_t displacement) const
    {
        const std::uint64_t at = extended(displacement) - table_displacement;
        if (table.size() < 8 || at > table.size() - 8)
            return 0;
        const std::uint8_t* const p = table.data() + at;
        return std::uint64_t{code_detail::load_le(p + 4)} << 32 | code_detail::load_le(p);
    }
    // The 16 bits of a displacement as the signed number that they are.
    static std::uint64_t extended(std::uint32_t displacement) { return static_cast<std::uint64_t>(std::int64_t{static_cast<std::int16_t>(displacement & 0xffff)}); }
};

// Alpha code. Its compilers move instructions of different purpose between
// each other, so that the processor finds two or four to start at once. The
// light version knows neither the frames of the functions nor the addresses in
// the table, and codes near calls by the place they lead to.
template <bool kDecode, FieldSettings kSettings> class AlphaCoder : InstructionCoder<kDecode, kSettings> {
    using Base = InstructionCoder<kDecode, kSettings>;
    using Base::H, Base::base_, Base::current_, Base::deep_, Base::flat_, Base::heads_, Base::plains_, Base::written_, Base::unread_, Base::ahead_, Base::based_,
        Base::based2_, Base::arguments_, Base::since_call_, Base::in_function_, Base::call_, Base::last_target_, Base::led_here_, Base::unread_hash_, Base::origin_,
        Base::model_, Base::guess_, Base::trust_, Base::repeats_, Base::words_, Base::kFloating;
    using Base::kLight, Base::kFar, Base::kFarthestSeen, Base::kSomewhere, Base::kFarthestEnd, Base::open_, Base::shapes_, Base::alike_,
        Base::alike_trust_, Base::used_, Base::played_, Base::registers_, Base::floating_, Base::room_, Base::to_start_, Base::to_near_, Base::length_, Base::kRanks, Base::ranks_, Base::also,
        Base::contexts;
    using typename Base::Foretold;
    using StackRanking = field_detail::StackRanking;

public:
    // `halvings`: how often the tables of the rankings are halved.
    AlphaCoder(FieldModel<kDecode, kSettings>& model, std::size_t instructions, int halvings = 0) : Base(model, instructions, halvings), full_(instructions, halvings) { named_.reserve(instructions); }
    // The bytes that one for `instructions` instructions takes.
    static constexpr std::uint64_t memory(std::uint64_t instructions, int halvings)
    {
        return sizeof(AlphaCoder) + Base::lists(instructions, halvings) + instructions * sizeof(std::uint32_t) + std::conditional_t<kRanks, Full, Nothing>::bytes(instructions, halvings);
    }

    void section(const AlphaSection& s)
    {
        section_ = &s;
        table_.start(s.entries);
        if constexpr (kLight) {
            jumps_.clear();
        } else {
            full_.entries.start(table_, s.signatures);
            full_.data.start(s.data);
            full_.addresses.start();
        }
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
        open_.clear();
        own_ = &s.signatures[0];
        word_ = length_ = number_ = began_ = 0;
        function(false);
        open_frame({});
        std::size_t next = 0;
        for (std::size_t i = 0; i < s.words.size(); ++i) {
            model_.coded.add(4);
            const auto here = static_cast<std::uint32_t>(i);
            while (next < s.starts.size() && s.starts[next] < here)
                ++next;
            const bool starts = next < s.starts.size() && s.starts[next] == here;
            if constexpr (kLight) {
                to_start_ = next < s.starts.size() ? std::min<std::uint32_t>(s.starts[next] - here, 12) : 12;
            } else {
                const std::size_t after = next + (starts ? 1 : 0);
                room_ = static_cast<std::uint32_t>(std::min<std::size_t>(after < s.starts.size() ? s.starts[after] : s.words.size(), s.words.size())) - here;
                to_start_ = std::min(room_, kFar);
                if (starts) {
                    number_ = static_cast<std::uint32_t>(next);
                    began_ = here;
                    length_ = length_class(room_);
                    open_frame(s.frames[next]);
                    own_ = &s.signatures[s.functions[next]];
                }
            }
            const std::uint32_t w = instruction(kDecode ? 0 : s.words[i], here, starts);
            if constexpr (kDecode)
                s.words[i] = w;  // a branch that is open gets its distance later
        }
    }

private:
    enum Field : std::size_t {
        kOperation, kFunction, kFloatingFunction, kJump, kFirst, kSecond, kTarget, kLiteral, kDisplacement, kFromPointer, kBranch, kCall, kHint, kRest, kUnused,
        kForward, kEnds, kWhich, kNear, kNumbered
    };
    // Where model_.others begins for each kind of field; for operations it does at 0.
    static constexpr std::size_t kForFunctions = 512, kForDisplacements = 576, kForRegisters = 1024;
    static constexpr std::uint32_t kGlobalPointer = 29, kCodePointer = 27, kReturn = 26, kStack = 30, kZero = 31;
    // By what calls do with them: free, kept, arguments, and six with a use of their own; then the floating-point registers.
    static constexpr std::uint8_t kScratch = 0, kSaved = 1, kFloatingKind = 40;
    static constexpr std::array<std::uint8_t, 64> kRegisterKinds = [] {
        std::array<std::uint8_t, 64> a{};
        for (std::uint32_t r = 0; r < a.size(); ++r)
            a[r] = static_cast<std::uint8_t>(r < 9 || (r >= 22 && r < 26) ? kScratch : r < 16 ? kSaved : r < 22 ? 2 : r < 32 ? r : kFloatingKind);
        return a;
    }();
    // Where the two instructions that set the global pointer stand.
    enum Setting : std::uint32_t { kSet, kCalled, kHalfSet, kCalledNear };
    // Operations of the highest 6 bits.
    enum Operation : std::uint32_t {
        kAdd = 0x08, kAddHigh = 0x09, kLoadUnaligned = 0x0b, kLogic = 0x11, kJumps = 0x1a, kLoadFloating = 0x23, kStoreFloating = 0x27, kLoad = 0x29, kStore = 0x2d, kGoes = 0x30, kCalls = 0x34
    };
    static constexpr std::uint32_t kReturns = 0x6bfa8001;      // RET through register 26
    static constexpr std::uint32_t kDistance = (1u << 21) - 1;  // the bits of a branch that say how far it leads
    // Where in kRegisterShifts a register is noted: what is read before what may be written (RenamedRepeats).
    enum Place : int { kNoPlace = -1, kWritten = 0, kRead = 1, kStored = 2, kReadToo = 3 };

    // A field that lies in the word as it is; `place`: that of a register, of which `bank` it is.
    std::uint32_t part(Field f, int bits, std::uint32_t x, int shift, int place = kNoPlace, std::size_t bank = 0)
    {
        const std::uint32_t v = field(f, bits, x >> shift & ((1u << bits) - 1), shift, place, bank);
        word_ |= v << shift;
        return v;
    }
    // The same without setting it in the word; `shift` -1: the word does not
    // hold the value coded. The places where the same was done say what to
    // expect, their registers translated, and so does the next step of the
    // start or the end of the function.
    std::uint32_t field(Field f, int bits, std::uint32_t value, int shift, int place = kNoPlace, std::size_t bank = 0)
    {
        if constexpr (!kLight)
            if (shift >= 0)
                return field_of_word(f, bits, value, shift, place, bank);
        return Base::field(f, bits, value, shift);
    }
    std::uint32_t field_of_word(Field f, int bits, std::uint32_t value, int shift, int place, std::size_t bank)
    {
        const std::uint32_t mask = (1u << bits) - 1;
        std::array<std::uint32_t, 2> there{}, moved{};
        for (std::size_t k = 0; k < alike_.size(); ++k) {
            if (alike_trust_[k] < 0)
                continue;
            there[k] = translated(alike_[k].place(), alike_[k], bits, shift, place, bank);
            if (model_.expected[4 + k].trust < 0)
                model_.expected[4 + k] = {there[k], alike_trust_[k]};
        }
        for (std::size_t k = 0; k < loose_trust_.size(); ++k)
            if (loose_trust_[k] >= 0) {
                moved[k] = translated(full_.loose.place(k), full_.loose, bits, shift, place, bank);
                model_.expected[6 + k] = {moved[k], loose_trust_[k]};
            }
        const std::uint32_t step = step_ >> shift & mask;
        if (may_step_ && (step_trust_ >= kAfterStep || model_.expected[3].trust < 0))
            model_.expected[3] = {step, step_trust_};
        const std::uint32_t v = Base::field(f, bits, value, shift);
        may_step_ = may_step_ && v == step;
        // Another register says little against a place, but any other difference that something else is done.
        for (std::size_t k = 0; k < alike_.size(); ++k)
            if (alike_trust_[k] >= 0 && there[k] != v)
                alike_trust_[k] = place != kNoPlace ? alike_trust_[k] | 3 : -1;
        for (std::size_t k = 0; k < loose_trust_.size(); ++k)
            if (place == kNoPlace && moved[k] != v)
                loose_trust_[k] = -1;
        return v;
    }
    // What a field here would be if the instruction were the number `at` of
    // those before, with the registers and the places of the stack that stand for those there.
    std::uint32_t translated(std::size_t at, const Renaming& standing, int bits, int shift, int place, std::size_t bank) const
    {
        const Shape& s = shapes_[at];
        const std::uint32_t mask = (1u << bits) - 1, there = words_[at] >> shift & mask;
        if (place != kNoPlace)
            return (s.registers >> place & 1) != 0 ? standing.here(bank, there) : there;
        if (bits != kDisplacementBits)
            return there;
        return entry_here(at, s.on_stack ? (there + static_cast<std::uint32_t>(standing.moved())) & mask : there);
    }
    // What the instruction number `at` of those before named by its address, as DataTable::content; 0: nothing.
    std::uint32_t data_at(std::size_t at) const { return (named_[at] & 1) == 0 ? named_[at] : 0; }
    // The displacement here of the name that the instruction number `at` of
    // those before loaded through the table of addresses, or of what lay at
    // the address that it named; else `otherwise`.
    std::uint32_t entry_here(std::size_t at, std::uint32_t otherwise) const
    {
        if constexpr (kRanks)
            if (from_ != 0)
                if (const std::uint64_t address = full_.addresses.place_of(data_at(at), full_.data); address != DataTable::kNowhere)
                    return static_cast<std::uint32_t>(address - from_) & 0xffff;
        const std::uint32_t entry = table_.of(named_[at]);
        return entry != EntryTable::kNone ? table_[entry].displacement : otherwise;
    }
    std::uint32_t register_field(Field f, std::uint32_t x, int shift, Place place, std::size_t bank = 0)
    {
        if constexpr (kLight) {
            return part(f, 5, x, shift);
        } else {
            // How many values wait and arguments are set; the operation and which of its registers this is; the two used last.
            if constexpr (kRanks) {
                model_.choice = std::min<std::size_t>(waiting_.count(), 15) + 16 * static_cast<std::size_t>(std::popcount(arguments_));
                model_.others = {kForRegisters + static_cast<std::size_t>(H(H(head_, 1), static_cast<std::uint64_t>(place)) >> 54), kForRegisters + used_[bank].at(0) + 32 * used_[bank].at(1)};
            }
            const auto code = [&] { return part(f, 5, x, shift, place, bank); };
            const std::uint32_t r = this->by_rank({.set = head_ >> 11 << 2 | static_cast<std::uint32_t>(place),
                                                   .what = std::uint64_t{head_} * 8 + static_cast<std::uint32_t>(place),
                                                   .before = heads_[0],
                                                   .call = next_call(),
                                                   .earlier = heads_[1],
                                                   .group = head_ >> 11,
                                                   .place = static_cast<std::uint32_t>(place)},
                                                  static_cast<std::uint32_t>(bank), {flat_, type_}, kRegisterKinds, place != kWritten,
                                                  [&] { return this->by_role(f, bank, head_, code); });
            if constexpr (kRanks)
                model_.others = {kForFunctions + (head_ >> 11), kForFunctions + (head_ >> 11)};
            registers_ |= 1u << place;
            floating_ |= static_cast<std::uint32_t>(bank) << place;
            placed_ |= r << kRegisterShifts[static_cast<std::size_t>(place)];
            return r;
        }
    }

    // At the start of a function the code pointer (register 27) holds its address.
    void function(bool known)
    {
        this->fresh_registers();
        chain_ = deep_;
        if constexpr (kRanks) {
            ranks_.start_function();
            type_ = deep_;
            waiting_.clear();
            scratch_ = {};
            kept_ = 0;
            call_from_ = 0;
            callee_ = nullptr;
        }
        holds_ = {};
        nameless_ = 0;
        ++function_;
        in_function_ = arguments_ = since_call_ = 0;
        written_ = {};
        unread_.clear();
        ahead_.clear();
        heads_ = {};
        plains_ = {};
        call_ = known ? 1 : 0;
        setting_ = kSet;
    }

    // A function with the frame `f` starts: first it makes room and saves
    // registers. At each of its ends it loads them again, in the same order,
    // gives the room back, and returns.
    void open_frame(const AlphaFrame& f)
    {
        frame_ = f;
        saves_ = saved_ = restored_ = 0;
        saved_last_ = restored_last_ = false;
        if constexpr (kRanks)
            full_.stack.start_function(8 * (f.size == 0 ? 0u : 1u + f.first + static_cast<std::uint32_t>(std::popcount(f.integers) + std::popcount(f.floats))), frame_bytes());
        if (f.size == 0)
            return;
        std::uint32_t place = std::uint32_t{f.first} * 8;
        const auto saves = [&](std::uint32_t operation, std::uint32_t r) {
            save_[saves_++] = operation << 26 | r << 21 | kStack << 16 | (place & 0xffff);
            place += 8;
        };
        saves(kStore, kReturn);
        for (std::uint32_t k = 0; k < 8; ++k)
            if ((f.integers >> k & 1) != 0)
                saves(kStore, 8 + k);
        for (std::uint32_t k = 0; k < 8; ++k)
            if ((f.floats >> k & 1) != 0)
                saves(kStoreFloating, 2 + k);
    }
    // The load that undoes the store `save`: kLoad for kStore, kLoadFloating for kStoreFloating.
    static constexpr std::uint32_t undone(std::uint32_t save) { return save - (4u << 26); }
    static_assert(kStore - kLoad == 4 && kStoreFloating - kLoadFloating == 4);
    // Moves the stack pointer by `bytes`.
    static constexpr std::uint32_t moves_stack(std::uint32_t bytes) { return kAdd << 26 | kStack << 21 | kStack << 16 | (bytes & 0xffff); }
    std::uint32_t frame_bytes() const { return std::uint32_t{frame_.size} * 8; }

    // Before the instruction number `n` of the function: the step of its start
    // or of its end that would come now, and how far to trust in it. At the
    // start the table says when room is made and when the last register is
    // saved; only what is between the steps is not known.
    void foresee_step(std::uint32_t n)
    {
        may_step_ = true;
        if (frame_.size != 0 && n < frame_.start_ends) {
            if (n <= frame_.makes_room) {
                step_ = moves_stack(0 - frame_bytes());
                step_trust_ = n == frame_.makes_room ? kStarts + 6 : kStarts + 2;
                return;
            }
            if (saved_ < saves_) {
                const std::uint32_t left = frame_.start_ends - n, others = left - std::min(left, saves_ - saved_);
                step_ = save_[saved_];
                step_trust_ = kStarts + (others == 0 ? 5 : (saved_last_ ? 3 : 0) + (others > 2 ? 1 : 0));
                return;
            }
        }
        const std::uint32_t steps = saves_ != 0 ? saves_ + 1 : 0;
        step_ = restored_ < saves_ ? undone(save_[restored_]) : restored_ < steps ? moves_stack(frame_bytes()) : kReturns;
        step_trust_ = (restored_last_ ? kAfterStep : 0) + (led_here_ ? 6 : 0) + (steps == 0 ? 0 : restored_ == 0 ? 2 : restored_ < saves_ ? 3 : restored_ == saves_ ? 4 : 5);
    }
    // After the instruction `word`: which of the steps it was. Some may be left out.
    void follow_stack(std::uint32_t word)
    {
        saved_last_ = restored_last_ = false;
        for (std::uint32_t k = saved_; k < saves_ && !saved_last_; ++k)
            if (word == save_[k]) {
                saved_ = k + 1;
                saved_last_ = true;
            }
        for (std::uint32_t k = restored_; k < saves_ && !restored_last_; ++k)
            if (word == undone(save_[k])) {
                restored_ = k + 1;
                restored_last_ = true;
            }
        if (saves_ != 0 && word == moves_stack(frame_bytes())) {
            restored_ = saves_ + 1;
            restored_last_ = true;
        }
        if (leads_away(word))
            restored_ = 0;
    }
    // How many instructions of the start of the function are left before the instruction `here`.
    std::uint32_t start_left(std::uint32_t here) const { return frame_.start_ends - std::min<std::uint32_t>(here - began_, frame_.start_ends); }

    // The contexts of a register of an instruction with the head `head`, the
    // number `more` of them. Here and below, a 0 in the list holds the place of
    // a context that the list behind it tells of; the values that the numbers
    // there name are those of the repeats (0 to 2), of the instructions done
    // alike (4, 5), of the loose repeats (6, 7) and the best candidates (8, 9).
    void register_contexts(std::uint32_t head, std::uint32_t more)
    {
        const std::size_t row = (head * 31 + more) & 2047;
        const std::uint64_t written = written_[0];
        if constexpr (kRanks) {
            const auto& used = used_[bank_of(head)];
            const std::uint64_t missing = H(lacking(), 51), kept = H(H(kept_, frame_.integers), 60);
            contexts({missing,
                      H(H(call_, std::min<std::uint32_t>(since_call_, 20)), 10),
                      0,
                      H(origin_, 8),
                      of_last(plains_, 5, 6),
                      kept,
                      H(unread_hash_, 6),
                      H(H(H(41, used.at(0)), used.at(1)), used.at(2)),
                      kept,
                      0,
                      H(H(H(written, written_[1]), 47), heads_[0]),
                      of_last(rough_, 3, 9),
                      missing,
                      H(H(waiting_.last(2), 61), scratch_[0]),
                      0,
                      H(makers(3), 44),
                      H(H(call_from_, arguments_), 50),
                      H(H(function_, head), more),
                      of_last(rough_, 2, 9),
                      of_last(useful_.plains, 3, 7),
                      H(H(arguments_, unread_hash_), 12),
                      0,
                      H(H(call_from_, unread_hash_), 59),
                      H(H(40, used.at(0)), used.at(1))},
                     std::array<Foretold, 3>{{{2, {0}, 1, false, plains_[0]}, {14, {6, 7}, 2}, {21, {0, 2, 1}, 3}}}, 1 << 5 | 1 << 12);
        } else {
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
    }
    // The bank of the registers that an operation on two of them names.
    static std::size_t bank_of(std::uint32_t head) { return (head >> 11) >= 0x14 && (head >> 11) < 0x18 ? 1 : 0; }

    void displacement_contexts(std::uint32_t to, std::uint32_t from, std::uint32_t operation)
    {
        const std::uint32_t last = pair_displacement_[to * 32 + from];
        const bool pointer = from == kGlobalPointer;
        const std::uint32_t bank = operation >= 0x20 && operation < 0x28 ? kFloating : 0;
        if constexpr (kRanks) {
            const std::uint64_t before = pointer ? H(H(11, loaded_[0]), loaded_[1]) : H(H(12, deep_[from]), based_[from]);
            contexts({H(2, flat_[from]),
                      H(H(H(16, call_), std::min<std::uint32_t>(since_call_, 20)), from),
                      type_[from],
                      0,
                      before,
                      H(H(type_[from], to), 5),
                      H(H(chain_[from], based_[from]), 48),
                      H(H(function_, chain_[from]), 51),
                      H(H(function_, from), operation),
                      0,
                      of_last(useful_.shapes, 2, 7),
                      0,
                      pointer ? H(H(9, loaded_[0]), 0) : H(10, deep_[to + bank]),
                      H(H(5, from), last),
                      H(H(H(lacking(), to), from), 36),
                      H(H(H(4, from), based_[from]), based2_[from]),
                      from == kStack ? H(H(H(34, frame_.size), saves_), operation) : H(H(15, arguments_), from),
                      before,
                      H(H(type_[from], operation), 31),
                      H(H(H(43, shapes_before_[0]), shapes_before_[1]), shapes_before_[2]),
                      H(H(H(argument_type(to), type_[from]), to), 38),
                      H(H(own_->method, in_function_), 29),
                      0,
                      0},
                     std::array<Foretold, 5>{{{3, {4, 5}, 2}, {9, {8}, 1, false, heads_[0]}, {11, {0, 2, 1}, 3}, {22, {6, 7}, 2}, {23, {8, 9}, 2}}}, 1 << 4);
        } else {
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
    }

    // Before the instruction `here`, whose operation comes next.
    void operation_contexts(std::uint32_t here)
    {
        const std::uint32_t to_start = std::min(to_start_, 12u);
        if constexpr (kRanks) {
            const std::uint64_t made = makers(8);
            contexts({heads_[0],
                      H(H(lacking(), heads_[0]), 53),
                      H(made, 45),
                      H(H(H(led_here_, here & 3), to_start), heads_[0]),
                      of_last(plains_, 4, 5),
                      H(H(call_, std::min<std::uint32_t>(since_call_, 20)), 5),
                      0,
                      of_last(useful_.heads, 2, setting_),
                      of_last(rough_, 3, 9),
                      of_last(rough_, 5, 9),
                      in_function_ < kStart ? H(H(H(H(H(length_, 35), heads_[0]), heads_[1]), start_left(here)), saves_ - saved_) : of_last(heads_, 6, 0),
                      of_last(useful_.plains, 1, setting_),
                      H(H(call_from_, arguments_), 51),
                      H(H(waiting_.count() > 0 ? type_[waiting_.at(0)] : 1, heads_[0]), 51),
                      H(H(H(H(step_ >> 16, static_cast<std::uint64_t>(step_trust_)), heads_[0]), to_near_), 33),
                      of_last(rough_, 2, 8),
                      H(H(H(made, setting_), arguments_), 61),
                      origin_,
                      of_last(useful_.shapes, 3, setting_),
                      of_last(plains_, 3, 3),
                      H(H(H(call_from_, arguments_), heads_[0]), 56),
                      of_last(useful_.heads, 6, setting_),
                      H(H(waits(0), waits(1)), 58),
                      of_last(useful_.heads, 4, setting_)},
                     std::array<Foretold, 1>{{{6, {0}, 1, true}}});
        } else {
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
                     H(H(H(led_here_, here & 3), to_start), heads_[0]),
                     origin_,
                     H(H(std::min<std::uint32_t>(in_function_, 40), to_start), heads_[0]),
                     H(unread_hash_, heads_[0]),
                     H(H(call_, std::min<std::uint32_t>(since_call_, 20)), 5)};
        }
    }

    // The operations are weighed against each other, where the bits of the next one are coded.
    void ask_operations(std::uint32_t here)
    {
        OperationRanking& operations = full_.operations;
        const std::uint64_t row = ((section_->address >> 2) + here) & 3, trust = static_cast<std::uint64_t>(step_trust_);
        operations.ask(heads_[0] >> 11, {plains_[0],
                                         H(setting_, std::min<std::uint32_t>(since_call_, 12)),
                                         H(H(led_here_, here & 3), std::min(to_start_, 12u)),
                                         H(step_ >> 26, trust),
                                         unread_hash_,
                                         H(H(class_of(heads_[0] >> 11), row), led_here_),
                                         of_last(heads_, 4, 0),
                                         H(call_from_, arguments_),
                                         H(H(H(step_ >> 16, trust), heads_[0]), to_near_),
                                         H(call_, since_call_),
                                         of_last(rough_, 3, 9),
                                         of_last(useful_.shapes, 3, setting_),
                                         of_last(useful_.heads, 6, setting_),
                                         origin_,
                                         H(lacking(), makers(3))});
        for (std::size_t k = 0; k < waiting_.count(); ++k)
            operations.waits(flat_[waiting_.at(k)]);
        model_.voters = &operations;
    }

    // The first `n` of `list` together.
    template <class List> static std::uint64_t of_last(const List& list, std::size_t n, std::uint64_t h)
    {
        for (std::size_t k = 0; k < n; ++k)
            h = H(h, list[k]);
        return h;
    }
    // What made the last `n` of the values that wait in scratch registers.
    std::uint64_t makers(std::size_t n) const
    {
        std::uint64_t h = 5;
        for (std::size_t k = 0; k < std::min(n, waiting_.count()); ++k)
            h = H(h, made_[waiting_.at(k)]);
        return h;
    }

    // What is known of the call that comes next: where the address of the
    // function came from, and which registers of its arguments are set; and
    // where its signature is known, of what types the others are.
    std::uint64_t lacking() const
    {
        if (call_from_ == 0)
            return arguments_ + 1;
        if (callee_ == nullptr)
            return 77 + arguments_;
        std::uint64_t h = callee_->count + 1000u;
        for (std::uint32_t k = 0; k < callee_->count; ++k)
            if ((arguments_ >> k & 1) == 0)
                h = H(h, callee_->types[k]);
        return H(h, arguments_);
    }
    std::uint64_t next_call() const
    {
        if constexpr (kRanks)
            return callee_ != nullptr ? lacking() : H(call_from_, arguments_);
        else
            return arguments_;
    }
    // The type of the argument of that call that the register `r` is for; 0: none is known.
    std::uint32_t argument_type(std::uint32_t r) const { return callee_ != nullptr && r >= 16 && r - 16 < callee_->count ? callee_->types[r - 16] : 0; }
    // Where the value came from that is the k-th from the last of those in scratch registers that wait for their use.
    std::uint64_t waits(std::size_t k) const { return k < waiting_.count() ? flat_[waiting_.at(k)] : k; }
    // The register `r` is read.
    void reads(std::uint32_t r)
    {
        unread_.read(r);
        if constexpr (kRanks) {
            waiting_.read(r);
            full_.operations.read(flat_[r], head_ >> 11);
        }
    }

    // `deep` is made of deep_ of what the instruction read. In the light
    // version that is the whole history of the value. In the other, deep_ is
    // what flat_ is, the last step (for an operation on two integers with that
    // of the second), so that `deep` goes back one more: it is kept in chain_.
    // `holds`: the address that is the value, where it is known. `type`: the
    // whole history of the value, 0 for `deep`.
    void write_register(std::uint32_t r, std::uint64_t deep, std::uint64_t flat, std::uint64_t holds = 0, std::uint64_t type = 0)
    {
        if (r % 32 == kZero)
            return;
        chain_[r] = deep;
        if constexpr (kRanks) {
            ranks_.wrote(r);
            made_[r] = head_;
            type_[r] = type != 0 ? type : deep;
            const std::uint32_t kind = kRegisterKinds[r];
            if (kind == kScratch && r != 0)
                scratch_ = {r, scratch_[0]};
            if (kind == kScratch || kind == kFloatingKind)
                waiting_.wrote(r);
            else if (kind == kSaved)
                kept_ |= 1u << r;
            if (r == kCodePointer)
                call_from_ = type_[r];
        }
        holds_[r] = holds;
        nameless_ &= ~(std::uint64_t{1} << r);
        Base::write_register(r, kLight ? deep : flat, flat);
        if (r == kCodePointer)
            code_pointer_ = 0;
        else if (r == kReturn)
            return_address_ = 0;
        if (r >= 16 && r < 22)
            arguments_ |= 1u << (r - 16);
    }

    // Whether the instruction `word` never leads to the one after it: BR without a link, JMP and RET.
    static bool leads_away(std::uint32_t word) { return word >> 21 == (kGoes << 5 | kZero) || (word >> 26 == kJumps && (word >> 14 & 1) == 0); }
    // Before the instruction `here`: codes which of the open branches end at
    // it, one after the other, from the last one back.
    void end_branches(std::uint32_t here)
    {
        const bool jumped = leads_away(word_);
        // Compilers put places that branches lead to at multiples of 16 bytes.
        const std::uint64_t row = ((section_->address >> 2) + here) & 3;
        std::uint32_t ended = 0;
        std::size_t first = 0;
        for (std::size_t among = open_.size(); among > 0; ++ended) {
            const std::uint64_t with = H(std::min(ended, 4u), jumped ? 1 : 0);
            if constexpr (kRanks) {
                const auto& last = open_[among - 1];
                const std::array<std::uint64_t, 8> more{H(H(20, waiting_.count()), heads_[0]), H(H(H(21, setting_), std::min(since_call_, 12u)), row), H(22, lacking()), H(H(23, waits(0)), waits(1)),
                                                        H(H(24, last.plain), std::min(here - last.at, 12u)), H(H(H(25, last.head), std::min(here - last.at, 40u)), row),
                                                        H(H(26, waiting_.last(6)), row), H(H(27, step_ >> 16), static_cast<std::uint64_t>(step_trust_))};
                if (!this->one_ends(kEnds, here, among, ended, with, row, more))
                    break;
            } else if (!this->one_ends(kEnds, here, among, ended, with, row)) {
                break;
            }
            const std::size_t k = this->which_ends(kWhich, here, among, ended, with);
            if constexpr (kDecode)
                section_->words[open_[k].at] |= (here - open_[k].at - 1) & kDistance;
            if (ended == 0)
                first = among - 1 - k;
            open_.erase(open_.begin() + static_cast<std::ptrdiff_t>(k));
            among = k;
        }
        this->ended(ended, first);
    }

    std::uint32_t instruction(std::uint32_t x, std::uint32_t here, bool starts)
    {
        const std::uint64_t address = section_->address + std::uint64_t{4} * here;
        if (starts) {
            function(true);
            code_pointer_ = address;
        }
        if constexpr (kRanks)
            if (starts)
                for (std::uint32_t k = 0; k < own_->count; ++k)
                    type_[((own_->floating >> k & 1) != 0 ? 48 : 16) + k] = H(999, own_->types[k]);
        this->begin(here);
        from_ = 0;
        if constexpr (!kLight) {
            registers_ = floating_ = placed_ = 0;
            played_ = 0;
            ranks_.next();
            for (std::size_t k = 0; k < alike_.size(); ++k)
                alike_trust_[k] = alike_[k].found() ? alike_[k].trust() : -1;
            end_branches(here);
            for (std::size_t k = 0; k < loose_trust_.size(); ++k)
                loose_trust_[k] = full_.loose.found(k) ? full_.loose.trust(k) : -1;
            const std::uint32_t nearest = ahead_.nearest();
            to_near_ = nearest != Ahead::kNone ? std::min(nearest - here, kFarthestSeen) + 1 : open_.empty() ? 0 : kSomewhere;
            foresee_step(here - began_);
        }
        // A load through the table of addresses in a place like this one is
        // of the same name, whatever its entry was there.
        for (std::size_t q = 0; q < Repeats::kSearches; ++q)
            if (repeats_.found(q))
                guess_[q] = (guess_[q] & ~0xffffu) | entry_here(repeats_.place(q), guess_[q] & 0xffff);
        operation_contexts(here);
        word_ = plain_ = name_ = 0;
        current_ = 0;
        model_.kind = heads_[0] >> 11;
        // How much waits, what the last instruction was, and how far the last
        // call is; the last instruction but one, and where in its group of four
        // this one stands; the step foreseen and the trust in it.
        if constexpr (kRanks) {
            model_.choice = std::min<std::size_t>(waiting_.count(), 7) + 8 * class_of(heads_[0] >> 11) + 64 * std::min(since_call_ / 2, 3u);
            model_.others = {(heads_[1] >> 11 & 63) + 64 * (((section_->address >> 2) + here) & 3), (step_ >> 26) + 64 * std::min<std::size_t>(static_cast<std::size_t>(step_trust_) / 4, 7)};
            ask_operations(here);
        }
        const std::uint32_t operation = part(kOperation, 6, x, 26);
        if constexpr (kRanks) {
            model_.voters = nullptr;
            model_.others = {kForFunctions + operation, kForFunctions + operation};
        }
        head_ = operation << 11;
        model_.kind = operation;
        current_ = operation + 1;
        if (operation >= 0x10 && operation <= 0x13) {
            integers(x, operation);
        } else if (operation >= 0x14 && operation <= 0x17) {
            floating(x);
        } else if (operation == kJumps) {
            jump(x, here);
        } else if (operation >= kGoes) {
            branch(x, operation, here, address);
        } else if (in_memory(operation)) {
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
        if constexpr (!kLight)
            follow_stack(word_);
        ++since_call_;
        ++in_function_;
        if ((operation == kJumps && (word_ >> 14 & 3) == 1) || operation == kCalls) {
            since_call_ = arguments_ = 0;
            return_address_ = address + 4;
            setting_ = operation == kCalls ? kCalledNear : kCalled;
            std::uint64_t returned = 0;  // what the call was to
            if constexpr (kRanks) {
                returned = operation == kCalls ? H(call_, 1) : type_[kCodePointer];
                call_from_ = 0;
                callee_ = nullptr;
                waiting_.clear();
            }
            // The registers that a call does not keep.
            constexpr std::uint32_t kKept = 1u << 9 | 1u << 10 | 1u << 11 | 1u << 12 | 1u << 13 | 1u << 14 | 1u << 15 | 1u << 26 | 1u << 28 | 1u << 29 | 1u << 30 | 1u << 31;
            for (std::uint32_t r = 0; r < 32; ++r)
                if ((kKept >> r & 1) == 0) {
                    if constexpr (kRanks) {
                        ranks_.forget(r, r == 0 ? 1 : 2);
                        type_[r] = H(r, r == 0 ? returned : 0);
                    }
                    chain_[r] = deep_[r] = flat_[r] = H(r, r == 0 ? call_ : 0);
                    holds_[r] = 0;
                }
        }
        // After a return or a jump that no branch leads past, a function starts.
        if (word_ >> 16 == kReturns >> 16 || (operation == kGoes && ahead_.count() == 0 && open_.empty())) {
            code_pointer_ = address + 4;
            in_function_ = 0;
        }
        this->end(word_, head_, plain_);
        named_.push_back(name_);
        if constexpr (!kLight)
            follow(operation);
        return word_;
    }
    // The class of an operation, below 8.
    static std::uint32_t class_of(std::uint32_t operation)
    {
        return operation == kLogic ? 1 : operation == 0x10 ? 2 : operation < 0x10 ? 3 : operation < kJumps ? 4 : operation < 0x28 ? 5 : operation < 0x2c ? 6 : operation < kGoes ? 7 : 0;
    }
    // Whether an operation is a load, a store or a sum that makes an address.
    static bool in_memory(std::uint32_t operation) { return (operation >= 8 && operation <= 0xf) || (operation >= 0x20 && operation <= 0x2f); }

    // After an instruction: what it did, without the numbers of its registers.
    void follow(std::uint32_t operation)
    {
        std::uint32_t pointers = 0;
        for (const std::size_t i : {std::size_t{1}, std::size_t{3}, std::size_t{2}, std::size_t{0}})
            if ((registers_ >> i & 1) != 0) {
                const std::uint32_t r = placed_ >> kRegisterShifts[i] & 31;
                pointers |= (r == kStack ? 1u : r == kGlobalPointer ? 2u : r == kZero ? 3u : 0u) << 2 * i;
                used_[floating_ >> i & 1].use(r);
            }
        // What it is without registers and numbers, and its number, where that is not one of the place it stands at.
        std::uint32_t plain = word_, number = 0;
        bool on_stack = false;
        if (in_memory(operation)) {
            on_stack = (word_ >> 16 & 31) == kStack && (word_ >> 21 & 31) != kStack;
            plain = operation << 26;
            number = name_ != 0 ? name_ : on_stack ? 0 : word_ & 0xffff;
        } else if (operation >= kGoes) {
            plain = operation << 26;
            number = operation == kCalls ? plain_ & kDistance : 0;
        } else if (operation >= 0x10 && operation <= 0x13) {
            const bool literal = (word_ & 0x1000) != 0;
            plain = word_ & (literal ? 0xfc001fe0u : 0xfc00ffe0u);
            number = literal ? word_ >> 13 & 0xff : 0;
        } else if (operation >= 0x14 && operation <= 0x17) {
            plain = word_ & 0xfc00ffe0u;
        } else if (operation == kJumps) {
            plain = word_ & 0xfc00c000u;
        }
        const auto rough = static_cast<std::uint32_t>(H(H(plain, pointers), registers_ + 99));
        const auto shape = static_cast<std::uint32_t>(H(H(H(plain, number), pointers), registers_));
        this->did({placed_, shape, rough, static_cast<std::uint8_t>(registers_), static_cast<std::uint8_t>(floating_), on_stack, on_stack ? static_cast<std::int16_t>(word_ & 0xffff) : 0});
        if constexpr (kRanks) {
            full_.loose.next(shapes_);
            const auto push = [](auto& list, std::uint32_t v) {
                std::copy_backward(list.begin(), list.end() - 1, list.end());
                list[0] = v;
            };
            push(rough_, rough);
            push(shapes_before_, shape);
            const bool sets_pointer = (operation == kAdd || operation == kAddHigh) && (word_ >> 21 & 31) == kGlobalPointer;
            if (!sets_pointer && !does_nothing(word_)) {
                push(useful_.heads, head_);
                push(useful_.plains, plain_);
                push(useful_.shapes, shape);
            }
        }
    }

    // Whether an instruction only fills its place: LDQ_U into no register, BIS or CPYS of the registers that are zero.
    static bool does_nothing(std::uint32_t word) { return (word >> 26 == kLoadUnaligned && (word >> 21 & 31) == kZero) || word == 0x47ff041f || word == 0x5fff041f; }

    // Operations on two integers, the second a register or a literal.
    void integers(std::uint32_t x, std::uint32_t operation)
    {
        constexpr std::uint32_t kOr = 0x20;
        if constexpr (kRanks) {
            ByteRanking& functions = full_.functions;
            functions.ask(operation, operation, {heads_[0], plains_[0], waits(0), H(waits(0), waits(1)), H(lacking(), makers(3)), unread_hash_, of_last(rough_, 3, 9), origin_,
                                                 0, of_last(heads_, 4, 0), H(step_ >> 16, static_cast<std::uint64_t>(step_trust_)), function_, H(call_, since_call_)});
            model_.voters = &functions;
        }
        const std::uint32_t f = part(kFunction, 8, x, 5);
        if constexpr (kRanks) {
            model_.voters = nullptr;
            full_.functions.note(f);
        }
        head_ |= f;
        current_ = head_;
        register_contexts(head_, 0);
        const std::uint32_t a = register_field(kFirst, x, 21, kRead);
        current_ = H(head_, a);
        reads(a);
        std::uint64_t second = 0;
        std::uint32_t copied = kZero;
        register_contexts(head_, 1);
        if ((f & 0x80) != 0) {
            if constexpr (kRanks) {
                ByteRanking& literals = full_.literals;
                literals.ask(head_ >> 2, head_, {type_[a], H(function_, a), flat_[a], 0, plains_[0], H(own_->owner, chain_[a]), last_literal_, H(type_[a], last_literal_),
                                                 a, H(heads_[0], heads_[1]), next_call(), H(flat_[a], heads_[0]), H(function_, type_[a])});
                model_.voters = &literals;
            }
            const std::uint32_t l = part(kLiteral, 8, x, 13);
            if constexpr (kRanks) {
                model_.voters = nullptr;
                full_.literals.note(l);
                last_literal_ = l;
            }
            current_ = H(current_, l);
            second = 1000 + l;
        } else {
            const std::uint32_t b = register_field(kSecond, x, 16, kReadToo);
            current_ = H(current_, b);
            second = deep_[b];
            reads(b);
            part(kUnused, 3, x, 13);
            if (operation == kLogic && f == kOr && a == kZero)
                copied = b;
        }
        register_contexts(head_, 2);
        const std::uint32_t c = register_field(kTarget, x, 0, kWritten);
        plain_ = word_;
        if (!kLight && copied != kZero)  // a copy is the value it was
            write_register(c, chain_[copied], flat_[copied], holds_[copied], type_[copied]);
        else
            write_register(c, H(H(head_, deep_[a]), second), H(head_, second), 0, H(H(H(head_, type_[a]), (f & 0x80) != 0 ? second : type_[word_ >> 16 & 31]), 8));
    }

    void floating(std::uint32_t x)
    {
        head_ |= part(kFloatingFunction, 11, x, 5);
        current_ = head_;
        register_contexts(head_, 0);
        const std::uint32_t a = register_field(kFirst, x, 21, kRead, 1);
        current_ = H(head_, a);
        reads(a + kFloating);
        register_contexts(head_, 1);
        const std::uint32_t b = register_field(kSecond, x, 16, kReadToo, 1);
        current_ = H(current_, b);
        reads(b + kFloating);
        register_contexts(head_, 2);
        const std::uint32_t c = register_field(kTarget, x, 0, kWritten, 1);
        plain_ = word_;
        write_register(c + kFloating, H(H(head_, deep_[a + kFloating]), deep_[b + kFloating]), head_);
    }

    // Jumps through a register, with a hint at the place they lead to: the
    // lowest 14 bits of its distance. Where the register holds an entry of the
    // table of addresses, the hint follows from that; where nothing is known,
    // it leads to the next multiple of 16 bytes.
    void jump(std::uint32_t x, std::uint32_t here)
    {
        const std::uint32_t type = part(kJump, 2, x, 14);
        head_ |= type;
        current_ = head_;
        register_contexts(head_, 0);
        const std::uint32_t a = register_field(kFirst, x, 21, kWritten);
        current_ = H(head_, a);
        register_contexts(head_, 1);
        const std::uint32_t b = register_field(kSecond, x, 16, kReadToo);
        current_ = H(current_, b);
        reads(b);
        const auto through = static_cast<std::uint32_t>(flat_[b]);
        const std::uint32_t* const last = hints_.find(through);
        base_ = {b, H(1, flat_[b]), H(2, deep_[b]), H(3, plains_[0]), H(4, 0), 5, H(H(6, flat_[b]), last != nullptr ? *last : 0), 7, 8, 9, 10, 11, 12, 13, 14, 15};
        if constexpr (kLight) {
            if (const std::uint32_t* const to = jumps_.find(through))
                model_.expected[5] = {(*to - here - 1) & 0x3fff, last == nullptr || *last == 0 ? 1 : 2};
        } else {
            const auto next = static_cast<std::uint32_t>(section_->address >> 2) + here + 1;
            if (type < 2)
                model_.expected[3] = {(0 - next) & 3, 6 + static_cast<int>(type)};
            if (holds_[b] != 0)
                model_.expected[4] = {(static_cast<std::uint32_t>(holds_[b] >> 2) - next) & 0x3fff, 5};
        }
        const std::uint32_t hint = field(kHint, 14, x & 0x3fff, -1);
        word_ |= hint;
        hints_.put(through, hint);
        if constexpr (kLight)
            jumps_.put(through, (here + 1 + hint) & 0x3fff);
        plain_ = word_ & ~0x3fffu;
        write_register(a, 77, 77);
        if (type == 1)
            call_ = static_cast<std::uint32_t>(deep_[b]);
    }

    void branch(std::uint32_t x, std::uint32_t operation, std::uint32_t here, std::uint64_t address)
    {
        const bool links = operation == kGoes || operation == kCalls;
        const std::size_t bank = operation < 0x38 && !links ? 1 : 0;
        register_contexts(head_, 0);
        const std::uint32_t a = register_field(kFirst, x, 21, links ? kWritten : kRead, bank), tested = a + (bank != 0 ? kFloating : 0);
        current_ = H(head_, a);
        reads(tested);
        if (operation == kCalls) {
            if (kLight || section_->starts.empty())
                call_by_place(x, a, address);
            else
                call_by_number(x, a, here);
            return;
        }
        plain_ = operation << 26 | a << 21;
        if constexpr (!kLight) {
            const std::uint32_t distance = x & kDistance;
            const bool goes = distance != 0 && distance <= kFarthestEnd && distance + 1 < room_;
            if (this->may_open() && this->goes_forward(kForward, goes, operation, here, here + 1 + distance, head_, [](std::uint32_t word) { return (word & kDistance) == 0; })) {
                if (operation == kGoes)
                    write_register(a, 78, 78);
                return;
            }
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
                 H(8, deep_[tested]),
                 H(H(9, near), last),
                 H(H(H(8, plains_[0]), plains_[1]), plains_[2]),
                 kLight ? 11 : H(11, arguments_),
                 kLight ? 12 : H(H(12, call_), since_call_),
                 kLight ? 13 : H(unread_hash_, 13),
                 kLight ? 14 : H(14, std::min<std::uint32_t>(in_function_, 60)),
                 kLight ? 15 : H(15, to_start_)};
        model_.expected[5] = {(to_last - 1) & kDistance, static_cast<std::int32_t>(to_last) > 0 ? 3 : 4};
        if (nearest != Ahead::kNone)
            model_.expected[3] = {(to_near - 1) & kDistance, static_cast<int>(std::min<std::size_t>(ahead_.count(), 8))};
        const std::uint32_t d = part(kBranch, 21, x, 0);
        last_target_ = here + 1 + signed_distance(d);
        if (static_cast<std::int32_t>(d << 11) > 0)
            ahead_.add(last_target_);
        if (operation == kGoes)
            write_register(a, 78, 78);
    }
    static std::uint32_t signed_distance(std::uint32_t word) { return static_cast<std::uint32_t>(static_cast<std::int32_t>(word << 11) >> 11); }

    // The place that a call inside the section leads to.
    void call_by_place(std::uint32_t x, std::uint32_t a, std::uint64_t address)
    {
        const auto next = static_cast<std::uint32_t>(address >> 2) + 1;
        base_ = {0, H(1, last_call_), H(2, plains_[0]), H(H(3, plains_[0]), plains_[1]), H(4, arguments_), H(5, deep_[16]), H(6, flat_[16]), H(7, call_), 8, 9, 10, 11, 12, 13, 14, 15};
        const std::uint32_t to = field(kCall, 21, (x + next) & kDistance, -1);
        last_call_ = to;
        calls(a, to, to - next);
    }
    // The same by the number of the function: the call leads to its start, or
    // past the first four instructions, where those only set the global
    // pointer, which is the caller's own.
    void call_by_number(std::uint32_t x, std::uint32_t a, std::uint32_t here)
    {
        constexpr std::uint32_t kPast = 4, kElsewhere = 2;
        const std::vector<std::uint32_t>& starts = section_->starts;
        const std::uint32_t target = here + 1 + signed_distance(x);
        std::uint32_t way = kElsewhere, number = 0;
        for (const std::uint32_t w : {1u, 0u})
            if (const auto at = std::lower_bound(starts.begin(), starts.end(), target - w * kPast); at != starts.end() && *at == target - w * kPast) {
                way = w;
                number = static_cast<std::uint32_t>(at - starts.begin());
            }
        base_ = {0,
                 H(1, last_call_),
                 H(2, plains_[0]),
                 H(H(3, plains_[0]), plains_[1]),
                 H(4, arguments_),
                 H(5, flat_[16]),
                 H(6, number_),
                 H(7, call_),
                 H(8, number_ >> 2),
                 H(9, number_ >> 4),
                 H(H(10, number_), last_call_),
                 H(H(H(11, plains_[0]), plains_[1]), plains_[2]),
                 H(12, chain_[16]),
                 H(13, heads_[0]),
                 H(H(14, last_call_), number_ >> 3),
                 H(H(15, arguments_), number_ >> 2)};
        current_ = head_;
        way = field(kNear, 2, way, -1);
        current_ = H(head_, way);
        std::uint32_t to = 0;
        if (way < kElsewhere) {
            model_.expected[3] = {number_ + 1, 11};
            model_.expected[4] = {number_, 10};
            model_.expected[5] = {last_call_, 9};
            number = field(kNumbered, std::max(1, static_cast<int>(std::bit_width(starts.size() - 1))), number, -1);
            to = starts[std::min<std::size_t>(number, starts.size() - 1)] + way * kPast;
            last_call_ = number;
        } else {
            to = field(kCall, 21, target & kDistance, -1);
            last_call_ = 0;
        }
        calls(a, to & kDistance, to - here - 1);
    }
    // The call leads to `to`, so far from the instruction after it.
    void calls(std::uint32_t a, std::uint32_t to, std::uint32_t distance)
    {
        word_ |= distance & kDistance;
        plain_ = kCalls << 26 | a << 21 | to;
        call_ = to + 7;
        write_register(kReturn, 77, 77);
    }

    // Loads, stores and the sums that make addresses.
    void memory(std::uint32_t x, std::uint32_t operation)
    {
        const bool is_floating = operation >= 0x20 && operation < 0x28;
        const std::uint32_t bank = is_floating ? kFloating : 0;
        const bool load = (operation >= 8 && operation <= 0xc) || (operation >= 0x20 && (operation & 4) == 0);
        std::uint32_t a = 0, b = 0;
        // The pointer says more of what is loaded or stored than that of the pointer.
        for (const bool pointer : {!kLight, kLight}) {
            register_contexts(head_, pointer ? 1 : 0);
            (pointer ? b : a) = pointer ? register_field(kSecond, x, 16, kRead) : register_field(kFirst, x, 21, load ? kWritten : kStored, is_floating ? 1 : 0);
            current_ = H(head_, pointer ? b : a);
        }
        current_ = operation;
        reads(b);
        if (!load)
            reads(a + bank);
        displacement_contexts(a, b, operation);
        // The global pointer is set from an address known: that of the
        // function, or that a call returned to.
        const std::uint64_t from = b == kCodePointer ? code_pointer_ : b == kReturn ? return_address_ : 0;
        bool known = false;
        if (operation == kAddHigh && a == kGlobalPointer && from != 0) {
            const std::uint64_t distance = section_->global_pointer - from;
            const std::uint64_t low = AlphaSection::extended(static_cast<std::uint32_t>(distance & 0xffff));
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
        } else if (!kLight && !known && !may_step_) {  // the step from the last one again
            model_.expected[3] = {(2 * based_[b] - based2_[b]) & 0xffff, 14 + (based_[b] == based2_[b] ? 1 : 0)};
        }
        if constexpr (kRanks) {
            const std::size_t through = b == kStack ? 0 : b == kGlobalPointer ? 1 : 2;
            model_.choice = kind_of(a) % 32 + 32 * through + 128 * (trust_[0] >= 0 || trust_[2] >= 0 ? 1 : 0);
            model_.others = {kForDisplacements + operation + 64 * through, kForDisplacements + (heads_[0] >> 11 & 63) + 64 * through};
        }
        const auto code = [&] { return field(b == kGlobalPointer || known ? kFromPointer : kDisplacement, kDisplacementBits, x & 0xffff, known ? -1 : 0); };
        // LDQ_U through the stack pointer into no register does nothing.
        const bool on_stack = !kLight && b == kStack && a != kStack && operation != kLoadUnaligned;
        std::uint32_t d = 0;
        if constexpr (kRanks) {
            if (on_stack)
                d = by_place(operation, a, bank, load, code);
            else if ((nameless_ >> b & 1) != 0 && operation != kAddHigh)
                d = by_address(operation, a, holds_[b], code);
            else if (table)
                d = by_entry(operation, a, by_names, by_code, code);
            else if (!known && b != kZero && b != kStack && b != kGlobalPointer && operation != kAddHigh)
                d = by_offset(operation, a, b, code);
            else
                d = code();
        } else {
            d = code();
        }
        word_ |= d;
        plain_ = known ? word_ & ~0xffffu : word_;
        name_ = table ? table_.name_at(d) : 0;
        std::uint32_t told = name_ != 0 ? name_ : table ? d | 0x10000u : d;
        // The upper half of a distance from the global pointer says nothing by itself, and what it is for is said by the data there.
        const bool half = kRanks && operation == kAddHigh && b == kGlobalPointer && a != kGlobalPointer;
        if (half) {
            told = 0;
            plain_ = word_ & ~0xffffu;
        }
        if constexpr (kRanks)
            if (from_ != 0)
                if (const std::uint32_t content = full_.data.content(from_ + AlphaSection::extended(d)); content != 0) {
                    name_ = told = content;
                    plain_ = static_cast<std::uint32_t>(H(word_ & ~0xffffu, told) >> 32) | 1;
                }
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
                chain_ = deep_;
            }
        }
        if (operation == kAdd && a == kGlobalPointer && b == kGlobalPointer)
            setting_ = kSet;
        if (table && operation == kLoad)
            loaded_ = {told, loaded_[0]};
        // What a function stores on the stack and loads again is still the value it was.
        Slot* slot = nullptr;
        std::uint64_t place = 0;
        if (!kLight && b == kStack && operation != kAdd && operation != kAddHigh) {
            place = H(H(function_, d), is_floating) | 1;
            slot = &slots_[place >> 32 & (slots_.size() - 1)];
        }
        if (!load) {
            if (slot != nullptr)
                *slot = {place, chain_[a + bank], flat_[a + bank], type_[a + bank]};
        } else if (slot != nullptr && slot->place == place) {
            write_register(a + bank, slot->chain, slot->flat, 0, slot->type);
        } else if (a != kGlobalPointer) {
            const std::uint64_t pointer = half && setting_ == kSet ? section_->global_pointer : holds_[b];
            const std::uint64_t sum = pointer + (AlphaSection::extended(d) << (operation == kAddHigh ? 16 : 0));
            const std::uint64_t holds = table && operation == kLoad ? section_->entry(d) : (operation == kAdd || operation == kAddHigh) && pointer != 0 ? sum : 0;
            write_register(a + bank, H(H(operation, told), deep_[b]), H(H(operation, told), b == kStack || b == kGlobalPointer ? b : 99), holds, H(H(H(operation, told), type_[b]), 9));
            if (holds != 0 && (half || (table && name_ == 0)))
                nameless_ |= std::uint64_t{1} << (a + bank);
            if (a == kCodePointer && !is_floating) {
                const std::uint32_t entry = table ? table_.at(d) : EntryTable::kNone;
                const AlphaSignature& called = section_->signatures[entry != EntryTable::kNone ? table_[entry].signature : 0];
                callee_ = called.complete ? &called : nullptr;
            }
        }
    }

    // What is loaded or stored, as a class: a byte or two, a half or a whole register; 0: nothing.
    static std::uint32_t width_of(std::uint32_t operation)
    {
        return operation == kAdd ? 0 : operation < 0x20 ? 1 : (operation & 3) == 0 || (operation & 7) == 2 || (operation & 7) == 6 ? 4 : 8;
    }
    // The class of the other register of a load or a store: each of those that
    // calls use for something by itself.
    static std::uint32_t kind_of(std::uint32_t a)
    {
        const std::uint32_t kind = kRegisterKinds[a];
        return kind == 2 ? a : kind;
    }
    // The set of weights for it.
    static std::size_t set_of(std::uint32_t kind) { return kind < 2 ? kind : kind < 22 ? 2 : 3; }

    // Codes with `code` the displacement from the stack pointer of a load
    // into, a store of or an address for the register `a` of the bank that begins at `bank`.
    template <class Code> std::uint32_t by_place(std::uint32_t operation, std::uint32_t a, std::uint32_t bank, bool load, const Code& code)
    {
        StackRanking& places = full_.stack;
        const std::uint32_t kind = kind_of(a);
        const StackRanking::Use use = operation == kAdd ? StackRanking::kAddress : load ? StackRanking::kLoad : StackRanking::kStore;
        const StackRanking::Named named{use, width_of(operation), a + bank, in_function_, H(argument_type(a), a)};
        const StackRanking::Asked asked{.set = named.use * 16 + set_of(kind), .what = operation * 64 + kind, .before = plains_[0], .two_before = H(heads_[0], heads_[1]), .since_call = since_call_};
        const field_detail::Votes votes = places.weigh(asked, named);
        const std::uint32_t d = this->by_votes(votes, places.ranking(), code);
        places.learn(d);
        places.named(named, d, flat_[a + bank], type_[a + bank]);
        return d;
    }
    // The same for an entry of the table of addresses. `by_names` and
    // `by_code`: the contexts whose followers are foreseen.
    template <class Code> std::uint32_t by_entry(std::uint32_t operation, std::uint32_t a, std::uint64_t by_names, std::uint64_t by_code, const Code& code)
    {
        EntryRanking& entries = full_.entries;
        const std::uint32_t kind = kind_of(a);
        const std::uint64_t what = operation * 64 + kind;
        const EntryRanking::Asked asked{.set = operation == kLoad ? kind : 63,
                                        .what = what,
                                        .reg = a,
                                        .function = static_cast<std::uint32_t>(function_),
                                        .before = plains_[0],
                                        .two_before = H(plains_[0], plains_[1]),
                                        .owner = own_->owner,
                                        .method = own_->method,
                                        .call = call_,
                                        .first_argument = (arguments_ & 1) != 0 ? type_[16] : 0,
                                        .arguments = arguments_,
                                        .guessed = {table_.of(this->short_way_.value(by_names)), table_.of(this->long_way_.value(by_code))}};
        const field_detail::Votes votes = entries.weigh(asked);
        const std::uint32_t d = this->by_votes(votes, entries.ranking(), code);
        entries.learn(asked, d);
        return d;
    }
    // The same for the displacement from another pointer, the register `b`.
    template <class Code> std::uint32_t by_offset(std::uint32_t operation, std::uint32_t a, std::uint32_t b, const Code& code)
    {
        field_detail::OffsetRanking& offsets = full_.offsets;
        const std::uint32_t kind = kind_of(a);
        const field_detail::Votes votes = offsets.weigh({.set = operation * 4 + set_of(kind),
                                                         .what = operation * 64 + kind,
                                                         .operation = operation,
                                                         .width = std::max(width_of(operation), 1u),
                                                         .pointer = b,
                                                         .flat = flat_[b],
                                                         .chain = chain_[b],
                                                         .type = type_[b],
                                                         .last = based_[b],
                                                         .before_last = based2_[b],
                                                         .before = plains_[0],
                                                         .head = heads_[0],
                                                         .function = function_,
                                                         .owner = own_->owner,
                                                         .call = next_call()});
        const std::uint32_t d = this->by_votes(votes, offsets.ranking(), code);
        offsets.learn(d);
        return d;
    }
    // The same for the distance from the address `from` to a place in the data.
    template <class Code> std::uint32_t by_address(std::uint32_t operation, std::uint32_t a, std::uint64_t from, const Code& code)
    {
        AddressRanking& addresses = full_.addresses;
        from_ = from;
        AddressRanking::Asked asked{.set = operation,
                                    .what = operation * 64 + kind_of(a),
                                    .from = from,
                                    .before = plains_[0],
                                    .owner = own_->owner,
                                    .method = own_->method,
                                    .argument = argument_type(a),
                                    .function = static_cast<std::uint32_t>(function_)};
        for (std::size_t q = 0; q < Repeats::kSearches; ++q)
            if (trust_[q] >= 0)
                guess_[q] = (guess_[q] & ~0xffffu) | entry_here(repeats_.place(q), guess_[q] & 0xffff);
        for (std::size_t q = 0; q < 2; ++q)
            asked.guessed[q] = trust_[2 - q] >= 0 ? data_at(repeats_.place(2 - q)) : 0;
        asked.guessed[2] = alike_trust_[0] >= 0 ? data_at(alike_[0].place()) : 0;
        for (std::size_t q = 0; q < 2; ++q)
            asked.guessed[3 + q] = loose_trust_[q] >= 0 ? data_at(full_.loose.place(q)) : 0;
        const field_detail::Votes votes = addresses.weigh(asked, full_.data);
        const std::uint32_t d = this->by_votes(votes, addresses.ranking(), code);
        addresses.learn(asked, full_.data, d, from + AlphaSection::extended(d));
        return d;
    }
    // The entry of the name that followed a place like this one.
    void expect_name(std::size_t e, const Followers& followers, std::uint64_t place)
    {
        if (const std::uint32_t entry = table_.of(followers.value(place)); entry != EntryTable::kNone)
            model_.expected[e] = {table_[entry].displacement, 8 + followers.times(place)};
    }

    static constexpr int kDisplacementBits = 16;  // no other field that lies in the word has so many
    // For so many instructions of a function its length and what is left of its start are a context of the operation.
    static constexpr std::uint32_t kStart = 14;
    // The first class of trust in a step of the end of a function that comes
    // right after another one, and in one of the start.
    static constexpr int kAfterStep = 12, kStarts = 25;

    const AlphaSection* section_ = nullptr;
    EntryTable table_;                                       // of addresses
    PageVector<std::uint32_t> named_;                        // the names the instructions before loaded through the table, or what lay at the address they named (even); 0: none
    Notes hints_, jumps_;                                    // by what the register jumped through holds; the light version alone uses the latter
    std::array<std::uint32_t, 1024> pair_displacement_{};       // the last displacement by pair of registers
    std::array<std::uint32_t, 2048> last_register_{}, last_register2_{};
    std::array<std::uint32_t, 2> loaded_{}, named_loads_{};     // the entries of the table loaded last: addresses, all
    std::uint64_t code_pointer_ = 0, return_address_ = 0;       // where known, else 0
    std::uint32_t last_call_ = 0, low_half_ = 0, setting_ = kSet;
    std::uint32_t word_ = 0, head_ = 0, plain_ = 0, name_ = 0;

    // What the light version does not follow.
    std::array<std::uint64_t, 64> chain_{};  // how the value in each register came to be, one step further back than deep_
    std::array<std::uint64_t, 64> holds_{};  // the address that each register holds, where known, else 0
    std::uint64_t nameless_ = 0;             // a bit for each register whose address no name tells
    std::uint64_t from_ = 0;                 // that address in the register that a place in the data is addressed with; 0: none is
    // What a function stored last at a place of the stack.
    struct Slot {
        std::uint64_t place = 0, chain = 0, flat = 0, type = 0;
    };
    std::array<Slot, 256> slots_{};
    std::uint64_t function_ = 0;                          // counts them
    std::uint32_t number_ = 0, began_ = 0;                // of this function among all; its first instruction
    AlphaFrame frame_;                                    // of this function,
    std::array<std::uint32_t, 17> save_{};                // the instructions that save registers in it,
    std::uint32_t saves_ = 0, saved_ = 0, restored_ = 0;  // how many these are, were done, and were undone at an end; one more for the room
    bool saved_last_ = false, restored_last_ = false;     // by the instruction before
    std::uint32_t step_ = 0;                              // foresee_step
    int step_trust_ = 0;
    bool may_step_ = false;                               // all fields of this instruction so far are those of `step_`
    std::uint32_t placed_ = 0;                            // the registers of this instruction, where kRegisterShifts has them
    std::array<std::uint64_t, 64> type_{};                // the whole history of the value in each register, back to the types of the arguments and to what calls returned
    const AlphaSignature* own_ = nullptr;                 // the signature of this function,
    const AlphaSignature* callee_ = nullptr;              // and of the one whose address was loaded since the last call, where all of it is known
    std::uint64_t call_from_ = 0;                         // where that address came from; 0: none was loaded
    UnreadOf<12> waiting_;                                // the scratch registers written and not read yet,
    std::array<std::uint32_t, 2> scratch_{};              // those written last,
    std::uint32_t kept_ = 0;                              // and a bit for each other one that was written though a call keeps it
    std::array<int, LooseRepeats::kWays> loose_trust_{-1, -1};  // in what the loose repeats say of this instruction
    struct Full {
        Full(std::size_t instructions, int halvings)
            : loose(instructions), stack(halvings), entries(instructions, halvings), offsets(instructions, halvings), addresses(halvings), operations(halvings), functions(instructions, halvings),
              literals(instructions, halvings)
        {
        }
        static constexpr std::uint64_t bytes(std::uint64_t instructions, int halvings)
        {
            return LooseRepeats::bytes(instructions) + StackRanking::bytes(halvings) + EntryRanking::bytes(instructions, halvings) +
                   field_detail::OffsetRanking::bytes(instructions, halvings) + DataTable::bytes() + AddressRanking::bytes(halvings) + OperationRanking::bytes(halvings) +
                   2 * ByteRanking::bytes(instructions, halvings);
        }
        LooseRepeats loose;
        StackRanking stack;
        EntryRanking entries;
        field_detail::OffsetRanking offsets;
        DataTable data;
        AddressRanking addresses;
        OperationRanking operations;
        ByteRanking functions, literals;  // of the operations on integers
    };
    struct Nothing {
        Nothing(std::size_t, int) {}
        static constexpr std::uint64_t bytes(std::uint64_t, int) { return 0; }
    };
    std::uint32_t last_literal_ = 0;                   // of an operation on integers
    std::array<std::uint32_t, 64> made_{};             // the head of the instruction that wrote each register
    std::array<std::uint32_t, 5> rough_{};             // Shape::rough of the last instructions,
    std::array<std::uint32_t, 3> shapes_before_{};     // and Shape::shape
    struct Useful {
        std::array<std::uint32_t, 6> heads{};
        std::array<std::uint32_t, 3> plains{}, shapes{};
    } useful_;  // the last instructions without those that fill a place or set the global pointer
    [[no_unique_address]] std::conditional_t<kRanks, Full, Nothing> full_;
};

}  // namespace instruction_detail
}  // namespace flz::detail
