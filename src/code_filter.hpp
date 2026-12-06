// Reversible transforms of machine code in executables, applied before
// compression and undone after decompression.
//
// A call instruction stores the distance from itself to the function it calls,
// so calls to the same function from different places are different bytes. The
// transforms store the target itself instead, which makes such calls identical
// and lets matches and literal contexts find them:
//
//   kArm64: in every aligned 4-byte word of the region, a BL (branch with link)
//     gets the word index of its target in place of the distance (modulo 2^26),
//     and an ADRP (address of a 4 KiB page) the page index of its target in place
//     of the page distance (modulo 2^21). Each word is then stored with its bytes
//     in reverse order, most significant first, so that the opcode bits come
//     before the operands.
//   kX86 (32-bit x86): a CALL or JMP with a 32-bit displacement (opcode E8 or
//     E9) whose displacement fits 25 signed bits gets the position of its
//     target in place of the displacement (modulo 2^25, sign-extended back to
//     32 bits).
//   kX86_64 (64-bit x86): the region is decoded instruction by instruction
//     (x64_instruction), and two kinds of 32-bit field get the position of
//     their target in place of the distance to it from the end of the
//     instruction (modulo 2^32): the displacement of a CALL (E8), and the
//     displacement of a memory operand addressed relative to the instruction
//     pointer (ModRM mod 00, r/m 101), which reaches global data. Instruction
//     boundaries depend only on prefixes, opcodes and ModRM and SIB bytes,
//     which the transform leaves alone.
//
// Positions are offsets in the whole input. Every transform is a bijection that
// keeps the bytes that decide which words or bytes it touches, so the decoder
// finds the same instructions in the transformed data.
//
// The regions are the code sections named by the input's own headers: 64-bit
// Mach-O (also inside universal binaries), ELF and PE executables for 64-bit
// Arm and for x86 (32 and 64 bits).
#pragma once

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

namespace flz::detail {

enum class CodeKind : std::uint8_t { kArm64 = 1, kX86 = 2, kX86_64 = 3 };

struct CodeRegion {
    std::uint64_t offset = 0;
    std::uint64_t size = 0;
    CodeKind kind = CodeKind::kArm64;
};

namespace code_detail {

// Bounds-checked reads of little- and big-endian numbers.
class Bytes {
public:
    explicit Bytes(std::span<const std::uint8_t> data) : data_(data) {}

    std::uint64_t size() const { return data_.size(); }
    bool has(std::uint64_t at, std::uint64_t count) const { return at <= data_.size() && count <= data_.size() - at; }

    // The `count`-byte number at `at`; 0 past the end (callers check has() first).
    std::uint64_t le(std::uint64_t at, int count) const
    {
        if (!has(at, static_cast<std::uint64_t>(count)))
            return 0;
        std::uint64_t v = 0;
        for (int i = count - 1; i >= 0; --i)
            v = v << 8 | data_[static_cast<std::size_t>(at) + static_cast<std::size_t>(i)];
        return v;
    }
    std::uint64_t be(std::uint64_t at, int count) const
    {
        if (!has(at, static_cast<std::uint64_t>(count)))
            return 0;
        std::uint64_t v = 0;
        for (int i = 0; i < count; ++i)
            v = v << 8 | data_[static_cast<std::size_t>(at) + static_cast<std::size_t>(i)];
        return v;
    }

private:
    std::span<const std::uint8_t> data_;
};

// Adds the part of [offset, offset + size) inside the file, relative to `base`
// and inside [base, base + limit).
inline void add(std::vector<CodeRegion>& out, const Bytes& b, std::uint64_t base, std::uint64_t limit, std::uint64_t offset,
                std::uint64_t size, CodeKind kind)
{
    if (offset >= limit || size == 0)
        return;
    size = std::min(size, limit - offset);
    const std::uint64_t start = base + offset;
    if (start >= b.size())
        return;
    out.push_back({start, std::min(size, b.size() - start), kind});
}

constexpr std::uint64_t kMaxCommands = 65536;

// A 64-bit Mach-O image of `size` bytes at `base`.
inline void mach_o_64(const Bytes& b, std::uint64_t base, std::uint64_t size, std::vector<CodeRegion>& out)
{
    if (size < 32 || !b.has(base, 32) || b.le(base, 4) != 0xFEEDFACFu)
        return;
    CodeKind kind;
    const std::uint64_t cpu = b.le(base + 4, 4);
    if (cpu == 0x0100000Cu)
        kind = CodeKind::kArm64;
    else if (cpu == 0x01000007u)
        kind = CodeKind::kX86_64;
    else
        return;
    const std::uint64_t commands = b.le(base + 16, 4);
    std::uint64_t at = 32;
    for (std::uint64_t i = 0; i < commands && i < kMaxCommands; ++i) {
        if (at + 8 > size || !b.has(base + at, 8))
            return;
        const std::uint64_t command = b.le(base + at, 4), command_size = b.le(base + at + 4, 4);
        if (command_size < 8 || command_size > size - at)
            return;
        constexpr std::uint64_t kSegment64 = 0x19, kSegmentHeader = 72, kSection = 80;
        if (command == kSegment64 && command_size >= kSegmentHeader) {
            const std::uint64_t sections = b.le(base + at + 64, 4);
            if (sections > (command_size - kSegmentHeader) / kSection)
                return;
            for (std::uint64_t k = 0; k < sections; ++k) {
                const std::uint64_t s = base + at + kSegmentHeader + k * kSection;
                const std::uint64_t section_size = b.le(s + 40, 8), offset = b.le(s + 48, 4), flags = b.le(s + 64, 4);
                const std::uint64_t type = flags & 0xFF;
                constexpr std::uint64_t kInstructions = 0x80000000u | 0x400u;  // pure or some instructions
                const bool zero_fill = type == 0x01 || type == 0x0C || type == 0x12;
                if ((flags & kInstructions) != 0 && !zero_fill && offset != 0)
                    add(out, b, base, size, offset, section_size, kind);
            }
        }
        at += command_size;
    }
}

// A Mach-O universal binary: the 64-bit images it holds.
inline void universal(const Bytes& b, std::vector<CodeRegion>& out)
{
    const std::uint64_t magic = b.be(0, 4);
    if (magic != 0xCAFEBABEu && magic != 0xCAFEBABFu)
        return;
    const bool wide = magic == 0xCAFEBABFu;
    const std::uint64_t count = b.be(4, 4);
    if (count == 0 || count > 64)
        return;
    const std::uint64_t entry = wide ? 32 : 20;
    for (std::uint64_t i = 0; i < count; ++i) {
        const std::uint64_t e = 8 + i * entry;
        if (!b.has(e, entry))
            return;
        const std::uint64_t offset = wide ? b.be(e + 8, 8) : b.be(e + 8, 4);
        const std::uint64_t size = wide ? b.be(e + 16, 8) : b.be(e + 12, 4);
        if (offset >= b.size())
            continue;
        mach_o_64(b, offset, std::min(size, b.size() - offset), out);
    }
}

// A little-endian ELF file, 32 or 64 bits.
inline void elf(const Bytes& b, std::vector<CodeRegion>& out)
{
    if (b.be(0, 4) != 0x7F454C46u || b.le(5, 1) != 1)
        return;
    const bool wide = b.le(4, 1) == 2;
    if (!wide && b.le(4, 1) != 1)
        return;
    const std::uint64_t machine = b.le(18, 2);
    CodeKind kind;
    if (machine == 183 && wide)
        kind = CodeKind::kArm64;
    else if (machine == 62 && wide)
        kind = CodeKind::kX86_64;
    else if (machine == 3 && !wide)
        kind = CodeKind::kX86;
    else
        return;
    const std::uint64_t table = wide ? b.le(0x28, 8) : b.le(0x20, 4);
    const std::uint64_t entry = wide ? b.le(0x3A, 2) : b.le(0x2E, 2);
    const std::uint64_t count = wide ? b.le(0x3C, 2) : b.le(0x30, 2);
    if (entry < (wide ? 64u : 40u))
        return;
    for (std::uint64_t i = 0; i < count; ++i) {
        const std::uint64_t s = table + i * entry;
        if (!b.has(s, entry))
            return;
        const std::uint64_t type = b.le(s + 4, 4);
        const std::uint64_t flags = wide ? b.le(s + 8, 8) : b.le(s + 8, 4);
        const std::uint64_t offset = wide ? b.le(s + 0x18, 8) : b.le(s + 0x10, 4);
        const std::uint64_t size = wide ? b.le(s + 0x20, 8) : b.le(s + 0x14, 4);
        constexpr std::uint64_t kExecutable = 4, kNoBits = 8;
        if ((flags & kExecutable) != 0 && type != kNoBits)
            add(out, b, 0, b.size(), offset, size, kind);
    }
}

// A PE (Windows) executable.
inline void pe(const Bytes& b, std::vector<CodeRegion>& out)
{
    if (b.le(0, 2) != 0x5A4D || !b.has(0x3C, 4))
        return;
    const std::uint64_t header = b.le(0x3C, 4);
    if (!b.has(header, 24) || b.le(header, 4) != 0x00004550u)
        return;
    const std::uint64_t machine = b.le(header + 4, 2);
    CodeKind kind;
    if (machine == 0xAA64)
        kind = CodeKind::kArm64;
    else if (machine == 0x8664)
        kind = CodeKind::kX86_64;
    else if (machine == 0x14C)
        kind = CodeKind::kX86;
    else
        return;
    const std::uint64_t count = b.le(header + 6, 2);
    const std::uint64_t table = header + 24 + b.le(header + 20, 2);
    for (std::uint64_t i = 0; i < count; ++i) {
        const std::uint64_t s = table + i * 40;
        if (!b.has(s, 40))
            return;
        const std::uint64_t size = b.le(s + 16, 4), offset = b.le(s + 20, 4), flags = b.le(s + 36, 4);
        constexpr std::uint64_t kCode = 0x20, kExecute = 0x20000000;
        if ((flags & (kCode | kExecute)) != 0)
            add(out, b, 0, b.size(), offset, size, kind);
    }
}

inline std::uint32_t load_le(const std::uint8_t* p)
{
    return static_cast<std::uint32_t>(p[0]) | static_cast<std::uint32_t>(p[1]) << 8 | static_cast<std::uint32_t>(p[2]) << 16 |
           static_cast<std::uint32_t>(p[3]) << 24;
}
inline std::uint32_t load_be(const std::uint8_t* p)
{
    return static_cast<std::uint32_t>(p[3]) | static_cast<std::uint32_t>(p[2]) << 8 | static_cast<std::uint32_t>(p[1]) << 16 |
           static_cast<std::uint32_t>(p[0]) << 24;
}
inline void store_le(std::uint8_t* p, std::uint32_t v)
{
    for (int i = 0; i < 4; ++i)
        p[i] = static_cast<std::uint8_t>(v >> (8 * i));
}
inline void store_be(std::uint8_t* p, std::uint32_t v)
{
    for (int i = 0; i < 4; ++i)
        p[3 - i] = static_cast<std::uint8_t>(v >> (8 * i));
}

inline void arm64(std::span<std::uint8_t> data, const CodeRegion& r, bool encode)
{
    for (std::uint64_t at = r.offset; at + 4 <= r.offset + r.size; at += 4) {
        std::uint8_t* p = data.data() + at;
        std::uint32_t w = encode ? load_le(p) : load_be(p);
        if ((w & 0xFC000000u) == 0x94000000u) {
            const auto index = static_cast<std::uint32_t>(at >> 2);
            const std::uint32_t imm = w & 0x03FFFFFFu;
            w = 0x94000000u | ((encode ? imm + index : imm - index) & 0x03FFFFFFu);
        } else if ((w & 0x9F000000u) == 0x90000000u) {
            const auto page = static_cast<std::uint32_t>(at >> 12);
            const std::uint32_t imm = (w >> 5 & 0x7FFFFu) << 2 | (w >> 29 & 3u);
            const std::uint32_t a = (encode ? imm + page : imm - page) & 0x1FFFFFu;
            w = (w & 0x9F00001Fu) | (a & 3u) << 29 | (a >> 2) << 5;
        }
        if (encode)
            store_be(p, w);
        else
            store_le(p, w);
    }
}

inline void x86(std::span<std::uint8_t> data, const CodeRegion& r, bool encode)
{
    const std::uint64_t end = r.offset + r.size;
    for (std::uint64_t at = r.offset; at + 5 <= end;) {
        std::uint8_t* p = data.data() + at;
        if (p[0] != 0xE8 && p[0] != 0xE9) {
            ++at;
            continue;
        }
        const std::uint32_t v = load_le(p + 1);
        if ((v >> 24) == 0 || (v >> 24) == 0xFF) {
            const auto next = static_cast<std::uint32_t>(at + 5);
            const std::uint32_t u = (encode ? v + next : v - next) & 0x1FFFFFFu;
            store_le(p + 1, (u & 0x1000000u) ? u | 0xFE000000u : u);
        }
        at += 5;
    }
}

// What x64_instruction finds out about one instruction.
struct X64Instruction {
    std::uint64_t length = 0;
    std::uint64_t call = 0;  // offset of a CALL's 32-bit displacement in the instruction, 0 for none
    std::uint64_t rip = 0;   // offset of an instruction-pointer-relative displacement, 0 for none
};

// Operand forms of the one- and two-byte opcode maps of 64-bit mode.
enum X64Immediate : std::uint8_t {
    kImmNone,
    kImm8,
    kImm16,
    kImmZ,      // 16 bits with the operand size prefix, else 32
    kImmV,      // B8-BF: 64 bits with REX.W, 16 with the operand size prefix, else 32
    kRel32,     // a 32-bit displacement to a branch target
    kMoffs,     // A0-A3: a 64-bit address, 32-bit with the address size prefix
    kEnter,     // C8: 16 + 8 bits
    kTestByte,  // F6: 8 bits for TEST (ModRM reg 0 or 1), else none
    kTestWord,  // F7: like kImmZ for TEST, else none
};

struct X64Form {
    bool modrm = false;
    X64Immediate immediate = kImmNone;
};

inline constexpr std::array<X64Form, 256> kX64OneByte = [] {
    std::array<X64Form, 256> t{};
    for (int base = 0; base < 0x40; base += 8) {
        for (int k = 0; k < 4; ++k)
            t[static_cast<std::size_t>(base + k)] = {true, kImmNone};
        t[static_cast<std::size_t>(base + 4)] = {false, kImm8};
        t[static_cast<std::size_t>(base + 5)] = {false, kImmZ};
    }
    t[0x63] = {true, kImmNone};
    t[0x68] = {false, kImmZ};
    t[0x69] = {true, kImmZ};
    t[0x6A] = {false, kImm8};
    t[0x6B] = {true, kImm8};
    for (int op = 0x70; op < 0x80; ++op)
        t[static_cast<std::size_t>(op)] = {false, kImm8};
    t[0x80] = {true, kImm8};
    t[0x81] = {true, kImmZ};
    t[0x82] = {true, kImm8};
    t[0x83] = {true, kImm8};
    for (int op = 0x84; op < 0x90; ++op)
        t[static_cast<std::size_t>(op)] = {true, kImmNone};
    for (int op = 0xA0; op < 0xA4; ++op)
        t[static_cast<std::size_t>(op)] = {false, kMoffs};
    t[0xA8] = {false, kImm8};
    t[0xA9] = {false, kImmZ};
    for (int op = 0xB0; op < 0xB8; ++op)
        t[static_cast<std::size_t>(op)] = {false, kImm8};
    for (int op = 0xB8; op < 0xC0; ++op)
        t[static_cast<std::size_t>(op)] = {false, kImmV};
    t[0xC0] = {true, kImm8};
    t[0xC1] = {true, kImm8};
    t[0xC2] = {false, kImm16};
    t[0xC6] = {true, kImm8};
    t[0xC7] = {true, kImmZ};
    t[0xC8] = {false, kEnter};
    t[0xCA] = {false, kImm16};
    t[0xCD] = {false, kImm8};
    for (int op = 0xD0; op < 0xD4; ++op)
        t[static_cast<std::size_t>(op)] = {true, kImmNone};
    for (int op = 0xD8; op < 0xE0; ++op)
        t[static_cast<std::size_t>(op)] = {true, kImmNone};
    for (int op = 0xE0; op < 0xE8; ++op)
        t[static_cast<std::size_t>(op)] = {false, kImm8};
    t[0xE8] = {false, kRel32};
    t[0xE9] = {false, kRel32};
    t[0xEB] = {false, kImm8};
    t[0xF6] = {true, kTestByte};
    t[0xF7] = {true, kTestWord};
    t[0xFE] = {true, kImmNone};
    t[0xFF] = {true, kImmNone};
    return t;
}();

inline constexpr std::array<X64Form, 256> kX64TwoByte = [] {
    std::array<X64Form, 256> t{};
    for (auto& f : t)
        f = {true, kImmNone};
    for (int op : {0x04, 0x05, 0x06, 0x07, 0x08, 0x09, 0x0A, 0x0B, 0x0C, 0x0E, 0x30, 0x31, 0x32, 0x33, 0x34, 0x35, 0x36,
                   0x37, 0x77, 0xA0, 0xA1, 0xA2, 0xA8, 0xA9, 0xAA, 0xC8, 0xC9, 0xCA, 0xCB, 0xCC, 0xCD, 0xCE, 0xCF})
        t[static_cast<std::size_t>(op)] = {false, kImmNone};
    for (int op : {0x0F, 0x70, 0x71, 0x72, 0x73, 0xA4, 0xAC, 0xBA, 0xC2, 0xC4, 0xC5, 0xC6})
        t[static_cast<std::size_t>(op)] = {true, kImm8};
    for (int op = 0x80; op < 0x90; ++op)
        t[static_cast<std::size_t>(op)] = {false, kRel32};
    return t;
}();

// Decodes the length of the 64-bit x86 instruction at `at`, and where its
// transformed fields are; false when the instruction would not end by `end`.
// Only prefixes, opcodes and ModRM and SIB bytes are read.
inline bool x64_instruction(const std::uint8_t* d, std::uint64_t at, std::uint64_t end, X64Instruction& out)
{
    std::uint64_t i = at;
    bool operand16 = false, address32 = false;
    while (i < end && i - at < 14) {
        const std::uint8_t b = d[i];
        if (b != 0xF0 && b != 0xF2 && b != 0xF3 && b != 0x2E && b != 0x36 && b != 0x3E && b != 0x26 && b != 0x64 &&
            b != 0x65 && b != 0x66 && b != 0x67)
            break;
        operand16 |= b == 0x66;
        address32 |= b == 0x67;
        ++i;
    }
    bool rex_w = false;
    if (i < end && (d[i] & 0xF0) == 0x40) {
        rex_w = (d[i] & 8) != 0;
        ++i;
    }
    if (i >= end)
        return false;
    const std::uint8_t op = d[i++];
    X64Form form;
    if (op == 0xC4 || op == 0xC5 || op == 0x62) {  // VEX (C4, C5) or EVEX (62)
        std::uint8_t map = 1;
        const std::uint64_t payload = op == 0xC5 ? 1 : op == 0xC4 ? 2 : 3;
        if (i + payload > end)
            return false;
        if (op == 0xC4)
            map = d[i] & 0x1F;
        else if (op == 0x62)
            map = d[i] & 0x7;
        i += payload;
        if (i >= end)
            return false;
        const std::uint8_t vex_op = d[i++];
        form.modrm = !(op != 0x62 && map == 1 && vex_op == 0x77);  // VZEROUPPER and VZEROALL have none
        const bool imm8 = map == 3 || (map == 1 && (vex_op == 0x70 || vex_op == 0x71 || vex_op == 0x72 || vex_op == 0x73 ||
                                                    vex_op == 0xC2 || vex_op == 0xC4 || vex_op == 0xC5 || vex_op == 0xC6));
        form.immediate = imm8 ? kImm8 : kImmNone;
    } else if (op == 0x0F) {
        if (i >= end)
            return false;
        const std::uint8_t op2 = d[i++];
        if (op2 == 0x38 || op2 == 0x3A) {
            if (i >= end)
                return false;
            ++i;
            form = {true, op2 == 0x3A ? kImm8 : kImmNone};
        } else {
            form = kX64TwoByte[op2];
        }
    } else {
        form = kX64OneByte[op];
    }
    out = X64Instruction{};
    std::uint64_t reg = 8;
    if (form.modrm) {
        if (i >= end)
            return false;
        const std::uint8_t modrm = d[i++];
        const std::uint8_t mod = modrm >> 6, rm = modrm & 7;
        reg = modrm >> 3 & 7;
        if (mod != 3) {
            if (rm == 4) {
                if (i >= end)
                    return false;
                const std::uint8_t sib = d[i++];
                if (mod == 0 && (sib & 7) == 5)
                    i += 4;
            } else if (mod == 0 && rm == 5) {
                out.rip = i - at;
                i += 4;
            }
            if (mod == 1)
                i += 1;
            else if (mod == 2)
                i += 4;
        }
    }
    std::uint64_t immediate = 0;
    switch (form.immediate) {
        case kImmNone: break;
        case kImm8: immediate = 1; break;
        case kImm16: immediate = 2; break;
        case kImmZ: immediate = operand16 ? 2 : 4; break;
        case kImmV: immediate = rex_w ? 8 : operand16 ? 2 : 4; break;
        case kRel32:
            if (op == 0xE8)
                out.call = i - at;
            immediate = 4;
            break;
        case kMoffs: immediate = address32 ? 4 : 8; break;
        case kEnter: immediate = 3; break;
        case kTestByte: immediate = reg <= 1 ? 1 : 0; break;
        case kTestWord: immediate = reg <= 1 ? (operand16 ? 2 : 4) : 0; break;
    }
    i += immediate;
    if (i > end)
        return false;
    out.length = i - at;
    return true;
}

inline void x86_64(std::span<std::uint8_t> data, const CodeRegion& r, bool encode)
{
    const std::uint64_t end = r.offset + r.size;
    for (std::uint64_t at = r.offset; at < end;) {
        X64Instruction ins;
        if (!x64_instruction(data.data(), at, end, ins)) {
            ++at;
            continue;
        }
        const auto next = static_cast<std::uint32_t>(at + ins.length);
        for (const std::uint64_t field : {ins.call, ins.rip}) {
            if (field == 0)
                continue;
            std::uint8_t* p = data.data() + at + field;
            store_le(p, encode ? load_le(p) + next : load_le(p) - next);
        }
        at += ins.length;
    }
}

}  // namespace code_detail

// The code regions of `input`, in order, without overlaps, 64-bit Arm regions
// on 4-byte boundaries; empty when `input` is no executable FLZ knows.
inline std::vector<CodeRegion> find_code_regions(std::span<const std::uint8_t> input)
{
    const code_detail::Bytes b(input);
    std::vector<CodeRegion> found;
    code_detail::mach_o_64(b, 0, b.size(), found);
    code_detail::universal(b, found);
    code_detail::elf(b, found);
    code_detail::pe(b, found);
    std::sort(found.begin(), found.end(), [](const CodeRegion& x, const CodeRegion& y) { return x.offset < y.offset; });
    std::vector<CodeRegion> regions;
    std::uint64_t covered = 0;
    for (CodeRegion r : found) {
        std::uint64_t start = std::max(r.offset, covered), end = r.offset + r.size;
        if (r.kind == CodeKind::kArm64) {
            start = (start + 3) & ~std::uint64_t{3};
            end &= ~std::uint64_t{3};
        }
        if (end <= start)
            continue;
        regions.push_back({start, end - start, r.kind});
        covered = end;
    }
    return regions;
}

// Applies (`encode`) or undoes the transforms of `regions` in `data`.
inline void filter_code(std::span<std::uint8_t> data, const std::vector<CodeRegion>& regions, bool encode)
{
    for (const CodeRegion& r : regions) {
        if (r.kind == CodeKind::kArm64)
            code_detail::arm64(data, r, encode);
        else if (r.kind == CodeKind::kX86_64)
            code_detail::x86_64(data, r, encode);
        else
            code_detail::x86(data, r, encode);
    }
}

// The region table that follows the header byte: the number of regions, then
// per region its kind (1 byte), its distance from the end of the region
// before (or from the start) and its size, numbers as LEB128 varints.
inline void write_code_regions(std::vector<std::uint8_t>& out, const std::vector<CodeRegion>& regions)
{
    const auto varint = [&](std::uint64_t v) {
        for (; v >= 0x80; v >>= 7)
            out.push_back(static_cast<std::uint8_t>(v | 0x80));
        out.push_back(static_cast<std::uint8_t>(v));
    };
    varint(regions.size());
    std::uint64_t end = 0;
    for (const CodeRegion& r : regions) {
        out.push_back(static_cast<std::uint8_t>(r.kind));
        varint(r.offset - end);
        varint(r.size);
        end = r.offset + r.size;
    }
}

// Reads a region table at `at` for unpacked data of `size` bytes and moves `at`
// past it; false for a table that is truncated or describes impossible regions.
inline bool read_code_regions(std::span<const std::uint8_t> in, std::size_t& at, std::uint64_t size, std::vector<CodeRegion>& regions)
{
    const auto varint = [&](std::uint64_t& v) {
        v = 0;
        for (int shift = 0; shift < 64; shift += 7) {
            if (at >= in.size())
                return false;
            const std::uint8_t byte = in[at++];
            v |= static_cast<std::uint64_t>(byte & 0x7F) << shift;
            if ((byte & 0x80) == 0)
                return shift < 63 || byte <= 1;
        }
        return false;
    };
    std::uint64_t count = 0;
    if (!varint(count) || count == 0 || count > size)
        return false;
    std::uint64_t end = 0;
    for (std::uint64_t i = 0; i < count; ++i) {
        if (at >= in.size())
            return false;
        const std::uint8_t kind = in[at++];
        std::uint64_t gap = 0, length = 0;
        if (kind < static_cast<std::uint8_t>(CodeKind::kArm64) || kind > static_cast<std::uint8_t>(CodeKind::kX86_64) ||
            !varint(gap) || !varint(length) || length == 0 || gap > size - end || length > size - end - gap)
            return false;
        const CodeRegion r{end + gap, length, static_cast<CodeKind>(kind)};
        if (r.kind == CodeKind::kArm64 && (r.offset % 4 != 0 || r.size % 4 != 0))
            return false;
        regions.push_back(r);
        end = r.offset + r.size;
    }
    return true;
}

}  // namespace flz::detail
