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
//   kX86 (32-bit x86, a byte scan): a CALL or JMP with a 32-bit displacement
//     (opcode E8 or E9) whose displacement fits 25 signed bits gets the
//     position of its target in place of the displacement (modulo 2^25,
//     sign-extended back to 32 bits). The encoder does not produce this kind
//     (it uses kX86Split for 32-bit code); the decoder reads it.
//   kX86_64 (64-bit x86): the region is decoded instruction by instruction
//     (x86_instruction), and two kinds of 32-bit field get the position of
//     their target in place of the distance to it from the end of the
//     instruction (modulo 2^32): the displacement of a CALL (E8), and the
//     displacement of a memory operand addressed relative to the instruction
//     pointer (ModRM mod 00, r/m 101), which reaches global data.
//   kX86Split (32-bit x86, after the BCJ2 filter of 7-Zip): the region is
//     decoded instruction by instruction, and the 32-bit displacement of every
//     CALL (E8), JMP (E9) and conditional jump (0F 80-8F) leaves the data for
//     one of three branch streams (split_branches): calls, jumps and
//     conditional jumps. A stream holds either the positions of the targets
//     (displacement + end of the instruction, modulo 2^32) or the
//     displacements themselves, four bytes each, most significant first. The
//     data left behind no longer differs between branches to different
//     places, and the targets, which repeat, sit side by side.
//
// Positions are offsets in the whole input. The x86 decoders read only
// prefixes, opcodes and ModRM and SIB bytes, which no transform changes, and a
// walk through a region stops at the first instruction that does not end
// inside it, so the decoder finds the same instructions in the transformed data
// as the encoder found in the original. Every transform is a bijection.
//
// The regions are the code sections named by the input's own headers: 64-bit
// Mach-O (also inside universal binaries), ELF and PE executables for 64-bit
// Arm and for x86 (32 and 64 bits). Regions of the other kinds hold the unwind
// and exception tables of ELF files, for any machine (unwind_filter.hpp).
#pragma once

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <span>
#include <utility>
#include <vector>

#include "unwind_filter.hpp"

namespace flz::detail {

// Machine code (kArm64 to kX86Split, kX86_64Fields, kX86Fields), tables
// (unwind_filter.hpp): .eh_frame, .eh_frame_hdr, .gcc_except_table,
// .ARM.exidx and .ARM.extab, XML documents, source text, the sensor data of
// raw photographs, JPEG images, and camera data kept as it is.
enum class CodeKind : std::uint8_t {
    kArm64 = 1,
    kX86 = 2,
    kX86_64 = 3,
    kX86Split = 4,
    kEhFrame = 5,
    kEhFrameHeader = 6,
    kExceptionTable = 7,
    kArmIndex = 8,
    kArmTable = 9,
    kX86_64Fields = 10,
    kX86Fields = 11,
    kXml = 12,     // a whole XML document (xml_filter.hpp), the only region
    kSource = 13,  // a whole source text (source_filter.hpp), the only region
    kSensor = 14,  // sensor data of a raw photograph (raw_filter.hpp); only with photo regions (kSensor to kPng)
    kJpeg = 15,    // a JPEG image coded through its coefficients (jpeg_coding.hpp); only with photo regions
    kStored = 16,  // camera data no model takes that hardly shrinks, kept as it is; only with photo regions
    kPng = 17,     // a PNG file coded through its pixels (png_coding.hpp); only with photo regions
    kPdf = 18,     // an input whose PDF zlib streams are decompressed in place (pdf_coding.hpp), the only region
    kVideo = 19,   // an input whose H.264 slice data is coded by a model (video_coding.hpp), the only region
    kZip = 20,     // an input whose ZIP and gzip deflate members are decompressed in place (zip_coding.hpp), the only region
    kNumbers = 21, // an input whose numerals are taken out and coded as numbers (number_coding.hpp), the only region
    kSamples = 22, // an input whose arrays of binary samples are taken out and coded as samples (sample_coding.hpp), the only region
    kWords = 23,   // a text coded as words whose classes the encoder chooses (word_coding.hpp), the only region
    kPdfText = 24, // an input whose PDF text operands are taken out into a text of their own (pdf_text_coding.hpp), the only region
    kGif = 25,     // an input whose GIF pictures' LZW data is decompressed in place (gif_coding.hpp), the only region
    kPrograms = 26, // an input whose Arm and Alpha code is coded as instructions and whose page checksums are left out (program_coding.hpp), the only region; read, not written
    kObjects = 27, // an input whose Alpha ECOFF files have their sections sorted by kind (object_coding.hpp), the only region
    kMachineCode = 28, // what kPrograms is, with more machines and relocation tables (program_coding.hpp), the only region
    kRecords = 29, // binary data coded byte by byte by its place in records (record_coding.hpp), the only region
    kTextApart = 30, // an input whose text and other data are packed apart (text_split.hpp), the only region
    kMolecules = 31, // an input whose tables of molecules are taken out and coded (molecule_coding.hpp), the only region
    kRules = 32,   // an input whose tables hold numbers that a rule makes short (rule_coding.hpp), the only region
    kBitmaps = 33, // an input whose black-and-white pictures are taken out and coded pixel by pixel (bitmap_coding.hpp), the only region
    kDatabases = 34, // an input whose SQLite databases are opened into columns (database_coding.hpp), the only region
    kGenerated = 35, // an input whose strings made by a generator of random numbers are replaced by their seeds (generated_coding.hpp), the only region
    kNumberTables = 36, // tables of numbers, each stretch of the input coded by its own layout and by earlier tables (number_table_coding.hpp), the only region
    kTarOrder = 37, // a tar archive whose files are sorted by kind (tar_coding.hpp), the only region
};

// Kinds of regions that come only with each other: parts of photographs and images.
inline constexpr bool is_photo(CodeKind k) { return k >= CodeKind::kSensor && k <= CodeKind::kPng; }

inline constexpr bool has_fields(CodeKind k) { return k == CodeKind::kX86_64Fields || k == CodeKind::kX86Fields; }

inline constexpr bool is_table(CodeKind k) { return k >= CodeKind::kEhFrame && k <= CodeKind::kArmTable; }

// The branch streams of kX86Split regions, in the order of the stream table.
enum class Branch : std::uint8_t { kNone, kCall, kJump, kConditional };
inline constexpr std::size_t kBranchStreams = 3;
inline constexpr std::size_t branch_stream(Branch b) { return static_cast<std::size_t>(b) - 1; }

// The three branch streams of a split input, and for each whether it holds
// displacements (true) or target positions (false).
struct BranchStreams {
    std::array<std::vector<std::uint8_t>, kBranchStreams> data;
    std::array<bool, kBranchStreams> relative{};
};

// The field streams of kX86_64Fields and kX86Fields regions, in the order of
// the stream table: absolute targets of addresses relative to the instruction pointer,
// absolute targets of calls, displacements of 32-bit jumps and conditional
// jumps, displacements of 8-bit jumps, 8-bit and other displacements of
// memory operands, 8-bit and other immediates.
enum class Field : std::uint8_t {
    kAddresses,
    kCalls,
    kJumps,
    kShortJumps,
    kSmallDisplacements,
    kDisplacements,
    kSmallImmediates,
    kImmediates,
};
inline constexpr std::size_t kFieldStreams = 8;
using FieldStreams = std::array<std::vector<std::uint8_t>, kFieldStreams>;

struct CodeRegion {
    std::uint64_t offset = 0;
    std::uint64_t size = 0;
    CodeKind kind = CodeKind::kArm64;
    std::uint64_t address = 0;  // at which a code section found by its headers runs; not written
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
    // Whether the bytes at `at` spell `name` followed by a zero byte.
    bool names(std::uint64_t at, const char* name) const
    {
        for (std::uint64_t i = 0;; ++i) {
            if (!has(at + i, 1) || data_[static_cast<std::size_t>(at + i)] != static_cast<std::uint8_t>(name[i]))
                return false;
            if (name[i] == 0)
                return true;
        }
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
                std::uint64_t size, CodeKind kind, std::uint64_t address = 0)
{
    if (offset >= limit || size == 0)
        return;
    size = std::min(size, limit - offset);
    const std::uint64_t start = base + offset;
    if (start >= b.size())
        return;
    out.push_back({start, std::min(size, b.size() - start), kind, address});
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
                    add(out, b, base, size, offset, section_size, kind, b.le(s + 32, 8));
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

// A little-endian ELF file, 32 or 64 bits: its executable sections when its
// machine is one whose code FLZ transforms, and its unwind and exception
// tables for any machine.
inline void elf(const Bytes& b, std::vector<CodeRegion>& out)
{
    if (b.be(0, 4) != 0x7F454C46u || b.le(5, 1) != 1)
        return;
    const bool wide = b.le(4, 1) == 2;
    if (!wide && b.le(4, 1) != 1)
        return;
    const std::uint64_t machine = b.le(18, 2);
    bool code = true;
    CodeKind kind = CodeKind::kArm64;
    if (machine == 183 && wide)
        kind = CodeKind::kArm64;
    else if (machine == 62 && wide)
        kind = CodeKind::kX86_64;
    else if (machine == 3 && !wide)
        kind = CodeKind::kX86Split;
    else
        code = false;
    const std::uint64_t table = wide ? b.le(0x28, 8) : b.le(0x20, 4);
    const std::uint64_t entry = wide ? b.le(0x3A, 2) : b.le(0x2E, 2);
    const std::uint64_t count = wide ? b.le(0x3C, 2) : b.le(0x30, 2);
    if (entry < (wide ? 64u : 40u))
        return;
    // The section that holds the section names.
    const std::uint64_t names_index = wide ? b.le(0x3E, 2) : b.le(0x32, 2);
    const std::uint64_t names_header = table + names_index * entry;
    std::uint64_t names = 0, names_size = 0;
    if (names_index < count && b.has(names_header, entry)) {
        names = wide ? b.le(names_header + 0x18, 8) : b.le(names_header + 0x10, 4);
        names_size = wide ? b.le(names_header + 0x20, 8) : b.le(names_header + 0x14, 4);
    }
    static constexpr std::pair<const char*, CodeKind> kTables[] = {
        {".eh_frame", CodeKind::kEhFrame},
        {".eh_frame_hdr", CodeKind::kEhFrameHeader},
        {".gcc_except_table", CodeKind::kExceptionTable},
        {".ARM.exidx", CodeKind::kArmIndex},
        {".ARM.extab", CodeKind::kArmTable},
    };
    for (std::uint64_t i = 0; i < count; ++i) {
        const std::uint64_t s = table + i * entry;
        if (!b.has(s, entry))
            return;
        const std::uint64_t name = b.le(s, 4);
        const std::uint64_t type = b.le(s + 4, 4);
        const std::uint64_t flags = wide ? b.le(s + 8, 8) : b.le(s + 8, 4);
        const std::uint64_t offset = wide ? b.le(s + 0x18, 8) : b.le(s + 0x10, 4);
        const std::uint64_t size = wide ? b.le(s + 0x20, 8) : b.le(s + 0x14, 4);
        constexpr std::uint64_t kExecutable = 4, kNoBits = 8;
        if (type == kNoBits)
            continue;
        if ((flags & kExecutable) != 0) {
            if (code)
                add(out, b, 0, b.size(), offset, size, kind, wide ? b.le(s + 0x10, 8) : b.le(s + 0xC, 4));
            continue;
        }
        if (name >= names_size)
            continue;
        for (const auto& [section, table_kind] : kTables)
            if (b.names(names + name, section))
                add(out, b, 0, b.size(), offset, size, table_kind);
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
        kind = CodeKind::kX86Split;
    else
        return;
    const std::uint64_t count = b.le(header + 6, 2);
    const std::uint64_t table = header + 24 + b.le(header + 20, 2);
    constexpr std::uint64_t kWide = 0x20B;
    const std::uint64_t base = b.le(header + 24, 2) == kWide ? b.le(header + 48, 8) : b.le(header + 52, 4);  // where the program lies in memory
    for (std::uint64_t i = 0; i < count; ++i) {
        const std::uint64_t s = table + i * 40;
        if (!b.has(s, 40))
            return;
        const std::uint64_t size = b.le(s + 16, 4), offset = b.le(s + 20, 4), flags = b.le(s + 36, 4);
        constexpr std::uint64_t kCode = 0x20, kExecute = 0x20000000;
        if ((flags & (kCode | kExecute)) != 0)
            add(out, b, 0, b.size(), offset, size, kind, base + b.le(s + 12, 4));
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

// What x86_instruction finds out about one instruction.
// An instruction is its head (prefixes, opcode, ModRM and SIB bytes), then a
// displacement and an immediate, each of which may be empty.
struct X86Instruction {
    std::uint64_t length = 0;
    std::uint64_t rip = 0;     // offset of an instruction-pointer-relative displacement (64-bit mode), 0 for none
    std::uint64_t branch = 0;  // offset of the 32-bit displacement of a CALL, JMP or conditional jump, 0 for none
    Branch kind = Branch::kNone;
    std::uint64_t head = 0;          // length of the head: the offset of the displacement
    std::uint64_t displacement = 0;  // size of the displacement: 0, 1, 2 or 4 bytes
    std::uint64_t immediate = 0;     // size of the immediate, branch displacements and addresses included
    bool short_branch = false;       // the immediate is the 8-bit displacement of a jump (70-7F, E0-E3, EB)
};

// Operand forms of the one- and two-byte opcode maps.
enum X86Immediate : std::uint8_t {
    kImmNone,
    kImm8,
    kImm16,
    kImmZ,      // 16 bits with the operand size prefix, else 32
    kImmV,      // B8-BF: 64 bits with REX.W, 16 with the operand size prefix, else 32
    kRel32,     // a displacement to a branch target: 32 bits (16 with the operand size prefix in 32-bit mode)
    kMoffs,     // A0-A3: an address of the address size (64 or 32 bits in 64-bit mode, 32 or 16 in 32-bit mode)
    kEnter,     // C8: 16 + 8 bits
    kTestByte,  // F6: 8 bits for TEST (ModRM reg 0 or 1), else none
    kTestWord,  // F7: like kImmZ for TEST, else none
    kFar,       // 9A, EA (32-bit mode): a 16-bit segment and an offset of the operand size
};

struct X86Form {
    bool modrm = false;
    X86Immediate immediate = kImmNone;
};

// The one-byte map of 64-bit mode.
inline constexpr std::array<X86Form, 256> kOneByte64 = [] {
    std::array<X86Form, 256> t{};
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

// The one-byte map of 32-bit mode: 40-4F are INC and DEC (one byte, no REX),
// 62, C4 and C5 are BOUND, LES and LDS unless a VEX or EVEX prefix (checked
// before this map), and a few opcodes invalid in 64-bit mode take operands.
inline constexpr std::array<X86Form, 256> kOneByte32 = [] {
    std::array<X86Form, 256> t = kOneByte64;
    t[0x62] = {true, kImmNone};
    t[0xC4] = {true, kImmNone};
    t[0xC5] = {true, kImmNone};
    t[0x9A] = {false, kFar};
    t[0xEA] = {false, kFar};
    t[0xD4] = {false, kImm8};
    t[0xD5] = {false, kImm8};
    return t;
}();

// The two-byte map (0F xx), both modes.
inline constexpr std::array<X86Form, 256> kTwoByte = [] {
    std::array<X86Form, 256> t{};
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

// The longest run of bytes x86_instruction reads from the start of an
// instruction: 14 prefixes, an EVEX prefix (4 bytes), the opcode, ModRM, SIB.
inline constexpr std::uint64_t kMaxInstructionHead = 21;

// Decodes the length of the x86 instruction at `p`, in 64-bit mode
// (`kLong`) or 32-bit mode, and where its transformed fields are; false when
// the instruction would not end within `avail` bytes. Only prefixes, opcodes
// and ModRM and SIB bytes are read, at most kMaxInstructionHead of them and
// none at or past `avail`.
template <bool kLong>
inline bool x86_instruction(const std::uint8_t* p, std::uint64_t avail, X86Instruction& out)
{
    std::uint64_t i = 0;
    bool operand16 = false, address_prefix = false;
    while (i < avail && i < 14) {
        const std::uint8_t b = p[i];
        if (b != 0xF0 && b != 0xF2 && b != 0xF3 && b != 0x2E && b != 0x36 && b != 0x3E && b != 0x26 && b != 0x64 &&
            b != 0x65 && b != 0x66 && b != 0x67)
            break;
        operand16 |= b == 0x66;
        address_prefix |= b == 0x67;
        ++i;
    }
    bool rex_w = false;
    if (kLong && i < avail && (p[i] & 0xF0) == 0x40) {
        rex_w = (p[i] & 8) != 0;
        ++i;
    }
    if (i >= avail)
        return false;
    const std::uint8_t op = p[i++];
    bool one_byte = false;
    X86Form form;
    // In 32-bit mode C4, C5 and 62 start a VEX or EVEX prefix only when the
    // next byte would be a ModRM byte with mod 11.
    const bool vex = (op == 0xC4 || op == 0xC5 || op == 0x62) && (kLong || (i < avail && p[i] >= 0xC0));
    if (vex) {  // VEX (C4, C5) or EVEX (62)
        std::uint8_t map = 1;
        const std::uint64_t payload = op == 0xC5 ? 1 : op == 0xC4 ? 2 : 3;
        if (i + payload > avail)
            return false;
        if (op == 0xC4)
            map = p[i] & 0x1F;
        else if (op == 0x62)
            map = p[i] & 0x7;
        i += payload;
        if (i >= avail)
            return false;
        const std::uint8_t vex_op = p[i++];
        form.modrm = !(op != 0x62 && map == 1 && vex_op == 0x77);  // VZEROUPPER and VZEROALL have none
        const bool imm8 = map == 3 || (map == 1 && (vex_op == 0x70 || vex_op == 0x71 || vex_op == 0x72 || vex_op == 0x73 ||
                                                    vex_op == 0xC2 || vex_op == 0xC4 || vex_op == 0xC5 || vex_op == 0xC6));
        form.immediate = imm8 ? kImm8 : kImmNone;
    } else if (op == 0x0F) {
        if (i >= avail)
            return false;
        const std::uint8_t op2 = p[i++];
        if (op2 == 0x38 || op2 == 0x3A) {
            if (i >= avail)
                return false;
            ++i;
            form = {true, op2 == 0x3A ? kImm8 : kImmNone};
        } else {
            form = kTwoByte[op2];
        }
    } else {
        form = kLong ? kOneByte64[op] : kOneByte32[op];
        one_byte = true;
    }
    out = X86Instruction{};
    std::uint64_t reg = 8, displacement = 0;
    if (form.modrm) {
        if (i >= avail)
            return false;
        const std::uint8_t modrm = p[i++];
        const std::uint8_t mod = modrm >> 6, rm = modrm & 7;
        reg = modrm >> 3 & 7;
        if (mod != 3) {
            if (!kLong && address_prefix) {  // 16-bit addressing: no SIB byte
                if ((mod == 0 && rm == 6) || mod == 2)
                    displacement = 2;
                else if (mod == 1)
                    displacement = 1;
            } else {
                if (rm == 4) {
                    if (i >= avail)
                        return false;
                    const std::uint8_t sib = p[i++];
                    if (mod == 0 && (sib & 7) == 5)
                        displacement = 4;
                } else if (mod == 0 && rm == 5) {
                    if (kLong)
                        out.rip = i;
                    displacement = 4;
                }
                if (mod == 1)
                    displacement = 1;
                else if (mod == 2)
                    displacement = 4;
            }
        }
    }
    out.head = i;
    out.displacement = displacement;
    i += displacement;
    std::uint64_t immediate = 0;
    switch (form.immediate) {
        case kImmNone: break;
        case kImm8: immediate = 1; break;
        case kImm16: immediate = 2; break;
        case kImmZ: immediate = operand16 ? 2 : 4; break;
        case kImmV: immediate = rex_w ? 8 : operand16 ? 2 : 4; break;
        case kRel32:
            if (!kLong && operand16) {
                immediate = 2;
                break;
            }
            out.branch = i;
            out.kind = op == 0xE8 ? Branch::kCall : op == 0xE9 ? Branch::kJump : Branch::kConditional;
            immediate = 4;
            break;
        case kMoffs: immediate = kLong ? (address_prefix ? 4 : 8) : (address_prefix ? 2 : 4); break;
        case kEnter: immediate = 3; break;
        case kTestByte: immediate = reg <= 1 ? 1 : 0; break;
        case kTestWord: immediate = reg <= 1 ? (operand16 ? 2 : 4) : 0; break;
        case kFar: immediate = operand16 ? 4 : 6; break;
    }
    out.immediate = immediate;
    out.short_branch = one_byte && immediate == 1 && ((op >= 0x70 && op < 0x80) || (op >= 0xE0 && op < 0xE4) || op == 0xEB);
    i += immediate;
    if (i > avail)
        return false;
    out.length = i;
    return true;
}

inline void x86_64(std::span<std::uint8_t> data, const CodeRegion& r, bool encode)
{
    const std::uint64_t end = r.offset + r.size;
    for (std::uint64_t at = r.offset; at < end;) {
        X86Instruction ins;
        // The bytes after an instruction that does not fit may hold fields of
        // instructions found by stepping on, which differ between the
        // original and the transformed data: the walk ends here.
        if (!x86_instruction<true>(data.data() + at, end - at, ins))
            break;
        const auto next = static_cast<std::uint32_t>(at + ins.length);
        const std::uint64_t call = ins.kind == Branch::kCall ? ins.branch : 0;
        for (const std::uint64_t field : {call, ins.rip}) {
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
// on 4-byte boundaries; empty when `input` is no executable FLZ knows. A table
// keeps the start of its section: one that overlaps the region before is
// left out, an .eh_frame region ends after the last record its transform
// takes, an .ARM.exidx region after its last whole entry, and tables that
// find their entries through others are left out when there are none.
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
    bool frames = false, indexes = false;
    for (CodeRegion r : found) {
        if (is_table(r.kind)) {
            if (r.offset < covered)
                continue;
            if (r.kind == CodeKind::kEhFrame)
                r.size = unwind::walk_eh_frame(input, nullptr, false, r.offset, r.offset + r.size, nullptr) - r.offset;
            else if (r.kind == CodeKind::kEhFrameHeader && !unwind::eh_frame_header_known(input, r.offset, r.size))
                continue;
            else if (r.kind == CodeKind::kArmIndex)
                r.size &= ~std::uint64_t{7};
            if (r.size == 0)
                continue;
            frames = frames || r.kind == CodeKind::kEhFrame;
            indexes = indexes || r.kind == CodeKind::kArmIndex;
            regions.push_back(r);
            covered = r.offset + r.size;
            continue;
        }
        std::uint64_t start = std::max(r.offset, covered), end = r.offset + r.size;
        if (r.kind == CodeKind::kArm64) {
            start = (start + 3) & ~std::uint64_t{3};
            end &= ~std::uint64_t{3};
        }
        if (end <= start)
            continue;
        regions.push_back({start, end - start, r.kind, r.address + (start - r.offset)});
        covered = end;
    }
    std::erase_if(regions, [&](const CodeRegion& r) {
        return ((r.kind == CodeKind::kEhFrameHeader || r.kind == CodeKind::kExceptionTable) && !frames) ||
               (r.kind == CodeKind::kArmTable && !indexes);
    });
    return regions;
}

// Applies (`encode`) or undoes the transforms of `regions` in `data` that
// leave every byte in its place: all but kX86Split (split_branches). The
// tables that read pointers in .eh_frame and .ARM.exidx regions read them
// untransformed: before those are transformed, after they are restored.
inline void filter_code(std::span<std::uint8_t> data, const std::vector<CodeRegion>& regions, bool encode)
{
    std::vector<unwind::Extent> frames, indexes;
    for (const CodeRegion& r : regions) {
        if (r.kind == CodeKind::kEhFrame)
            frames.push_back({r.offset, r.size});
        else if (r.kind == CodeKind::kArmIndex)
            indexes.push_back({r.offset, r.size});
    }
    const auto pointing = [&] {
        for (const CodeRegion& r : regions) {
            if (r.kind == CodeKind::kEhFrameHeader)
                unwind::eh_frame_header(data, r.offset, r.size, frames, encode);
            else if (r.kind == CodeKind::kExceptionTable)
                unwind::exception_table(data, r.offset, r.size, frames, encode);
            else if (r.kind == CodeKind::kArmTable)
                unwind::arm_table(data, r.offset, r.size, indexes, encode);
        }
    };
    if (encode)
        pointing();
    for (const CodeRegion& r : regions) {
        if (r.kind == CodeKind::kArm64)
            code_detail::arm64(data, r, encode);
        else if (r.kind == CodeKind::kX86_64)
            code_detail::x86_64(data, r, encode);
        else if (r.kind == CodeKind::kX86)
            code_detail::x86(data, r, encode);
        else if (r.kind == CodeKind::kEhFrame)
            unwind::eh_frame(data, r.offset, r.size, encode);
        else if (r.kind == CodeKind::kArmIndex)
            unwind::arm_index(data, r.offset, r.size, encode);
    }
    if (!encode)
        pointing();
}

inline bool has_split_regions(const std::vector<CodeRegion>& regions)
{
    return std::any_of(regions.begin(), regions.end(), [](const CodeRegion& r) { return r.kind == CodeKind::kX86Split; });
}

// Takes the displacements of the branches of the kX86Split regions out of
// `data` into `streams` (whose `relative` says, per stream, which form to
// store) and returns the bytes left.
inline std::vector<std::uint8_t> split_branches(std::span<const std::uint8_t> data, const std::vector<CodeRegion>& regions,
                                                BranchStreams& streams)
{
    std::vector<std::uint8_t> rest;
    rest.reserve(data.size());
    std::uint64_t done = 0;  // data before this offset is in `rest` or a stream
    for (const CodeRegion& r : regions) {
        if (r.kind != CodeKind::kX86Split)
            continue;
        const std::uint64_t end = r.offset + r.size;
        for (std::uint64_t at = r.offset; at < end;) {
            code_detail::X86Instruction ins;
            if (!code_detail::x86_instruction<false>(data.data() + at, end - at, ins))
                break;
            if (ins.kind != Branch::kNone) {
                const std::uint64_t field = at + ins.branch;
                rest.insert(rest.end(), data.begin() + static_cast<std::ptrdiff_t>(done), data.begin() + static_cast<std::ptrdiff_t>(field));
                const std::size_t k = branch_stream(ins.kind);
                std::uint32_t v = code_detail::load_le(data.data() + field);
                if (!streams.relative[k])
                    v += static_cast<std::uint32_t>(at + ins.length);
                std::vector<std::uint8_t>& s = streams.data[k];
                s.resize(s.size() + 4);
                code_detail::store_be(s.data() + s.size() - 4, v);
                done = field + 4;
            }
            at += ins.length;
        }
    }
    rest.insert(rest.end(), data.begin() + static_cast<std::ptrdiff_t>(done), data.end());
    return rest;
}

// Undoes split_branches: `data` holds the bytes left in its last `rest_size`
// bytes, and gets the displacements in `streams` back in their places, in
// place. False when the streams do not fit the code: not used up exactly, or
// too short.
inline bool join_branches(std::span<std::uint8_t> data, std::size_t rest_size, const std::vector<CodeRegion>& regions,
                          const std::array<std::span<const std::uint8_t>, kBranchStreams>& streams,
                          const std::array<bool, kBranchStreams>& relative)
{
    // The output grows at `w` from the bytes left, read at `r`. The bytes
    // taken from the streams, at most data.size() - rest_size of them, keep
    // `w` at or before `r`, so nothing is overwritten before it is read.
    std::uint8_t* const d = data.data();
    const std::size_t size = data.size();
    std::size_t w = 0, r = size - rest_size;
    std::array<std::size_t, kBranchStreams> used{};
    const auto copy = [&](std::uint64_t n) {
        if (n > size - r)
            return false;
        std::memmove(d + w, d + r, static_cast<std::size_t>(n));
        w += static_cast<std::size_t>(n);
        r += static_cast<std::size_t>(n);
        return true;
    };
    for (const CodeRegion& region : regions) {
        if (region.kind != CodeKind::kX86Split)
            continue;
        if (!copy(region.offset - w))
            return false;
        const std::uint64_t end = region.offset + region.size;
        while (w < end) {
            // Near the end the instruction is read from a zero-padded copy;
            // in a valid stream the decoder never reads past the bytes left.
            std::array<std::uint8_t, 32> padded{};
            static_assert(padded.size() >= code_detail::kMaxInstructionHead);
            const std::uint8_t* p = d + r;
            if (size - r < padded.size()) {
                std::memcpy(padded.data(), d + r, size - r);
                p = padded.data();
            }
            code_detail::X86Instruction ins;
            if (!code_detail::x86_instruction<false>(p, end - w, ins))
                break;
            const std::size_t at = w;
            if (ins.kind == Branch::kNone) {
                if (!copy(ins.length))
                    return false;
                continue;
            }
            if (!copy(ins.branch))
                return false;
            const std::size_t k = branch_stream(ins.kind);
            if (streams[k].size() - used[k] < 4)
                return false;
            std::uint32_t v = code_detail::load_be(streams[k].data() + used[k]);
            used[k] += 4;
            if (!relative[k])
                v -= static_cast<std::uint32_t>(at + ins.length);
            code_detail::store_le(d + w, v);
            w += 4;
        }
        if (!copy(end - w))
            return false;
    }
    if (!copy(size - w))
        return false;
    for (std::size_t k = 0; k < kBranchStreams; ++k)
        if (used[k] != streams[k].size())
            return false;
    return true;
}

inline bool has_field_regions(const std::vector<CodeRegion>& regions)
{
    return std::any_of(regions.begin(), regions.end(), [](const CodeRegion& r) { return has_fields(r.kind); });
}

namespace code_detail {

// The field streams of an instruction's displacement and immediate.
inline Field displacement_field(const X86Instruction& ins)
{
    if (ins.rip != 0)
        return Field::kAddresses;
    return ins.displacement == 1 ? Field::kSmallDisplacements : Field::kDisplacements;
}

inline Field immediate_field(const X86Instruction& ins)
{
    if (ins.kind == Branch::kCall)
        return Field::kCalls;
    if (ins.kind != Branch::kNone)
        return Field::kJumps;
    if (ins.short_branch)
        return Field::kShortJumps;
    return ins.immediate == 1 ? Field::kSmallImmediates : Field::kImmediates;
}

// Streams whose entries are 4-byte numbers, most significant byte first:
// addresses and calls hold the position of the target (the field plus the
// position of the end of the instruction, modulo 2^32), jumps the field.
inline bool numbered(Field f) { return f == Field::kAddresses || f == Field::kCalls || f == Field::kJumps; }

}  // namespace code_detail

// Takes the displacements and immediates of the instructions of the
// kX86_64Fields and kX86Fields regions (64-bit and 32-bit mode) out of `data`
// into `streams` and returns the bytes left: the heads of those instructions
// and every other byte, in order. The walk through a region ends as for
// kX86_64.
inline std::vector<std::uint8_t> split_fields(std::span<const std::uint8_t> data, const std::vector<CodeRegion>& regions,
                                              FieldStreams& streams)
{
    std::vector<std::uint8_t> rest;
    rest.reserve(data.size());
    std::uint64_t done = 0;  // data before this offset is in `rest` or a stream
    const auto take = [&](std::uint64_t at, std::uint64_t size, Field f, std::uint64_t next) {
        std::vector<std::uint8_t>& s = streams[static_cast<std::size_t>(f)];
        if (code_detail::numbered(f)) {
            std::uint32_t v = code_detail::load_le(data.data() + at);
            if (f != Field::kJumps)
                v += static_cast<std::uint32_t>(next);
            s.resize(s.size() + 4);
            code_detail::store_be(s.data() + s.size() - 4, v);
        } else {
            s.insert(s.end(), data.begin() + static_cast<std::ptrdiff_t>(at), data.begin() + static_cast<std::ptrdiff_t>(at + size));
        }
    };
    for (const CodeRegion& r : regions) {
        if (!has_fields(r.kind))
            continue;
        const bool wide = r.kind == CodeKind::kX86_64Fields;
        const std::uint64_t end = r.offset + r.size;
        for (std::uint64_t at = r.offset; at < end;) {
            code_detail::X86Instruction ins;
            if (!(wide ? code_detail::x86_instruction<true>(data.data() + at, end - at, ins)
                       : code_detail::x86_instruction<false>(data.data() + at, end - at, ins)))
                break;
            const std::uint64_t next = at + ins.length;
            if (ins.head != ins.length) {
                rest.insert(rest.end(), data.begin() + static_cast<std::ptrdiff_t>(done), data.begin() + static_cast<std::ptrdiff_t>(at + ins.head));
                if (ins.displacement != 0)
                    take(at + ins.head, ins.displacement, code_detail::displacement_field(ins), next);
                if (ins.immediate != 0)
                    take(at + ins.head + ins.displacement, ins.immediate, code_detail::immediate_field(ins), next);
                done = next;
            }
            at = next;
        }
    }
    rest.insert(rest.end(), data.begin() + static_cast<std::ptrdiff_t>(done), data.end());
    return rest;
}

// Undoes split_fields: `data` holds the bytes left in its last `rest_size`
// bytes, and gets the fields in `streams` back in their places, in place.
// False when the streams do not fit the code: not used up exactly, or too
// short.
inline bool join_fields(std::span<std::uint8_t> data, std::size_t rest_size, const std::vector<CodeRegion>& regions,
                        const std::array<std::span<const std::uint8_t>, kFieldStreams>& streams)
{
    // As in join_branches, the output grows at `w` from the bytes left, read
    // at `r`, and `w` stays at or before `r`.
    std::uint8_t* const d = data.data();
    const std::size_t size = data.size();
    std::size_t w = 0, r = size - rest_size;
    std::array<std::size_t, kFieldStreams> used{};
    const auto copy = [&](std::uint64_t n) {
        if (n > size - r)
            return false;
        std::memmove(d + w, d + r, static_cast<std::size_t>(n));
        w += static_cast<std::size_t>(n);
        r += static_cast<std::size_t>(n);
        return true;
    };
    const auto put = [&](std::uint64_t n, Field f, std::uint64_t next) {
        const auto k = static_cast<std::size_t>(f);
        if (streams[k].size() - used[k] < n)
            return false;
        if (code_detail::numbered(f)) {
            std::uint32_t v = code_detail::load_be(streams[k].data() + used[k]);
            if (f != Field::kJumps)
                v -= static_cast<std::uint32_t>(next);
            code_detail::store_le(d + w, v);
        } else {
            std::memcpy(d + w, streams[k].data() + used[k], static_cast<std::size_t>(n));
        }
        used[k] += static_cast<std::size_t>(n);
        w += static_cast<std::size_t>(n);
        return true;
    };
    for (const CodeRegion& region : regions) {
        if (!has_fields(region.kind))
            continue;
        const bool wide = region.kind == CodeKind::kX86_64Fields;
        if (!copy(region.offset - w))
            return false;
        const std::uint64_t end = region.offset + region.size;
        while (w < end) {
            // Near the end the instruction is read from a zero-padded copy;
            // in a valid stream the decoder never reads past the bytes left.
            std::array<std::uint8_t, 32> padded{};
            static_assert(padded.size() >= code_detail::kMaxInstructionHead);
            const std::uint8_t* p = d + r;
            if (size - r < padded.size()) {
                std::memcpy(padded.data(), d + r, size - r);
                p = padded.data();
            }
            code_detail::X86Instruction ins;
            if (!(wide ? code_detail::x86_instruction<true>(p, end - w, ins) : code_detail::x86_instruction<false>(p, end - w, ins)))
                break;
            const std::uint64_t next = w + ins.length;
            if (!copy(ins.head))
                return false;
            if (ins.displacement != 0 && !put(ins.displacement, code_detail::displacement_field(ins), next))
                return false;
            if (ins.immediate != 0 && !put(ins.immediate, code_detail::immediate_field(ins), next))
                return false;
        }
        if (!copy(end - w))
            return false;
    }
    if (!copy(size - w))
        return false;
    for (std::size_t k = 0; k < kFieldStreams; ++k)
        if (used[k] != streams[k].size())
            return false;
    return true;
}

// Numbers in region and stream tables: LEB128 varints.
inline void write_varint(std::vector<std::uint8_t>& out, std::uint64_t v)
{
    for (; v >= 0x80; v >>= 7)
        out.push_back(static_cast<std::uint8_t>(v | 0x80));
    out.push_back(static_cast<std::uint8_t>(v));
}

// Reads a varint at `at` and moves `at` past it; false when it is truncated or
// does not fit 64 bits.
inline bool read_varint(std::span<const std::uint8_t> in, std::size_t& at, std::uint64_t& v)
{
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
}

// The region table that follows the header byte: the number of regions, then
// per region its kind (1 byte), its distance from the end of the region
// before (or from the start) and its size, numbers as varints.
inline void write_code_regions(std::vector<std::uint8_t>& out, const std::vector<CodeRegion>& regions)
{
    write_varint(out, regions.size());
    std::uint64_t end = 0;
    for (const CodeRegion& r : regions) {
        out.push_back(static_cast<std::uint8_t>(r.kind));
        write_varint(out, r.offset - end);
        write_varint(out, r.size);
        end = r.offset + r.size;
    }
}

// Reads a region table at `at` for unpacked data of `size` bytes and moves `at`
// past it; false for a table that is truncated or describes impossible regions.
inline bool read_code_regions(std::span<const std::uint8_t> in, std::size_t& at, std::uint64_t size, std::vector<CodeRegion>& regions)
{
    std::uint64_t count = 0;
    if (!read_varint(in, at, count) || count == 0 || count > size)
        return false;
    std::uint64_t end = 0;
    for (std::uint64_t i = 0; i < count; ++i) {
        if (at >= in.size())
            return false;
        const std::uint8_t kind = in[at++];
        std::uint64_t gap = 0, length = 0;
        if (kind < static_cast<std::uint8_t>(CodeKind::kArm64) || kind > static_cast<std::uint8_t>(CodeKind::kTarOrder) ||
            !read_varint(in, at, gap) || !read_varint(in, at, length) || length == 0 || gap > size - end ||
            length > size - end - gap)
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
