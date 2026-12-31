// Programs: what follows from the program itself is left out, and its
// machine code is coded as instructions (instruction_coding.hpp).
//
// A signed Mac program (Mach-O, also inside a universal binary) ends in a
// signature that holds a checksum of every page of the program before it:
// SHA-256, SHA-256 cut to 20 bytes, or SHA-1. Nothing predicts a checksum,
// and all of them can be computed: the pages are there. Where every checksum
// of a list is that of its page, the list is written as zeros, and written
// again when the program is unpacked.
//
// The code sections of programs for 64-bit Arm and for Intel's processors,
// 32-bit and 64-bit (Mach-O, ELF, PE), and for Alpha (the ECOFF files of
// Tru64 UNIX, object_coding.hpp) are written as zeros too, and their
// instructions coded by a model of their own (instruction_coding.hpp,
// x86_coding.hpp), one for an input's code of each machine. The models ask
// what lies around the code (code_hints.hpp, AlphaSection): they run after
// everything else is unpacked.
//
// So are the relocation tables of Windows programs, which are found again
// from the program (relocation_coding.hpp) once all of it is unpacked. And the
// addresses of functions that lie in the data of the programs whose code is
// coded so are coded as the numbers of the functions (address_coding.hpp).
//
// The tables by which a program finds a symbol by its name are left out too,
// where they follow from the names, and where the names lie is written as the
// difference from the place that is expected (name_tables.hpp).
//
// Programs are found by their headers, wherever they lie (program_files.hpp).
//
// Table, after a code region table whose one region, of kind kMachineCode,
// covers the whole input:
//   - a varint with the number of lists of checksums; per list, in order: a
//     varint with the bytes from the end of the list before (or the start)
//     to it; a byte with the way (low 2 bits: 0 SHA-256, 1 SHA-256 cut to 20
//     bytes, 2 SHA-1) and the binary logarithm of the page size (the high 6
//     bits); a varint with the bytes from the start of the first page to the
//     list; a varint with the bytes the pages cover, the last one short where
//     they do not fill it;
//   - for 64-bit Arm, for 32-bit and for 64-bit Intel processors, each: a
//     varint with the number of sections of code; per section, in order: a
//     varint with the bytes from the end of the section before (or the start)
//     to it; a varint with its size, for Arm divided by 4; a varint with the
//     address of its first byte, for Arm divided by 4; then, if there are
//     any, a byte with the binary logarithm of the number of the model's
//     buckets per context, plus 11 (kRanked), plus 64 (kWide) for the wide
//     model, 128 (kSecond) and, in place of the 11, 32 (kLight) for the light
//     version of the models, which takes less memory: it starts from equal
//     weights and follows less, see ArmCoder and X86Coder; and a varint with
//     the size of their code. With neither the 11 nor the 32 the code is of
//     the plain version, which does not weigh the registers against each other
//     (RegisterRanking) and takes half the time. Where the 128 is
//     missing, which is read and not written, the code is of the light
//     version, too, and for Intel processors, unless 32 (kWholeWords) is
//     added, that takes no notice of what fields of 32 bits are expected to
//     be, other than 0;
//   - a varint with the number of Alpha files; per file, in order: a varint
//     with the bytes from the end of the file before (or the start) to it and
//     a varint with its size; then, if there are any, such a byte and size.
//     This byte never has the 32: with the 128 the code is of the full version
//     of the model, without it of the light one, which is written where the
//     memory is not enough for the full one;
//   - a varint with the number of files with relocation tables; per file the
//     same two varints; then, if there are any, a varint with the size of the
//     code of their tables;
//   - where the byte of a machine has the 128 (that of the Alpha files does
//     not count): a varint with the size of the code of the addresses of
//     functions; if it is not 0, what stands in their places, 4 bytes for
//     whole addresses and 4 for distances; then a varint with the number of
//     programs of whose names something follows; per program, in order: a
//     varint with the bytes from the start of the one before (or the input) to
//     it, and a byte with what (NameTables::bits);
//   - the code of the Arm sections, of the 32-bit and of the 64-bit Intel
//     sections, of the Alpha files, of the relocation tables, of the addresses.
// Then the packed stream, with its own byte 0, of the input with all of that
// as zeros, but for the marks in place of the addresses and the differences in
// place of where names lie; it never holds a region of kind kMachineCode,
// kPrograms, kVideo or kZip itself.
//
// The table of a region of kind kPrograms, which is read but not written, has
// neither Intel sections nor relocation tables, and the settings of its models
// are kFirstSettings.
#pragma once

#include <algorithm>
#include <array>
#include <bit>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <future>
#include <memory>
#include <span>
#include <utility>
#include <vector>

#include "address_coding.hpp"
#include "alpha_coding.hpp"
#include "code_filter.hpp"
#include "code_hints.hpp"
#include "instruction_coding.hpp"
#include "instruction_lesson.hpp"
#include "name_tables.hpp"
#include "object_coding.hpp"
#include "program_files.hpp"
#include "ranked_instruction_lesson.hpp"
#include "relocation_coding.hpp"
#include "x86_coding.hpp"
#include "x86_lesson.hpp"
#include "x86_ranked_lesson.hpp"

namespace flz::detail {
namespace program_detail {

// The checksums of FIPS 180-4, of whole messages.
class Checksum {
public:
    enum Way : std::uint8_t { kSha256 = 0, kSha256Short = 1, kSha1 = 2 };
    static constexpr std::size_t bytes(std::uint8_t way) { return way == kSha256 ? 32 : 20; }

    // Writes the checksum of `message` to `to`, bytes(way) bytes.
    static void write(std::uint8_t way, std::span<const std::uint8_t> message, std::uint8_t* to)
    {
        std::array<std::uint32_t, 8> h = way == kSha1 ? std::array<std::uint32_t, 8>{0x67452301, 0xEFCDAB89, 0x98BADCFE, 0x10325476, 0xC3D2E1F0, 0, 0, 0}
                                                      : std::array<std::uint32_t, 8>{0x6a09e667, 0xbb67ae85, 0x3c6ef372, 0xa54ff53a, 0x510e527f, 0x9b05688c, 0x1f83d9ab, 0x5be0cd19};
        const auto block = way == kSha1 ? sha1_block : sha256_block;
        std::size_t at = 0;
        for (; message.size() - at >= 64; at += 64)
            block(h, message.data() + at);
        // The rest, a one bit, zeros and the length in bits.
        std::array<std::uint8_t, 128> last{};
        const std::size_t rest = message.size() - at;
        if (rest != 0)
            std::memcpy(last.data(), message.data() + at, rest);
        last[rest] = 0x80;
        const std::size_t end = rest < 56 ? 64 : 128;
        for (std::size_t i = 0; i < 8; ++i)
            last[end - 1 - i] = static_cast<std::uint8_t>((std::uint64_t{message.size()} * 8) >> (8 * i));
        block(h, last.data());
        if (end == 128)
            block(h, last.data() + 64);
        for (std::size_t i = 0; i < bytes(way); ++i)
            to[i] = static_cast<std::uint8_t>(h[i / 4] >> (24 - 8 * (i % 4)));
    }

private:
    static std::uint32_t big(const std::uint8_t* p)
    {
        return static_cast<std::uint32_t>(p[0]) << 24 | static_cast<std::uint32_t>(p[1]) << 16 | static_cast<std::uint32_t>(p[2]) << 8 | p[3];
    }
    static void sha256_block(std::array<std::uint32_t, 8>& state, const std::uint8_t* p)
    {
        static constexpr std::uint32_t k[64] = {
            0x428a2f98, 0x71374491, 0xb5c0fbcf, 0xe9b5dba5, 0x3956c25b, 0x59f111f1, 0x923f82a4, 0xab1c5ed5, 0xd807aa98, 0x12835b01, 0x243185be,
            0x550c7dc3, 0x72be5d74, 0x80deb1fe, 0x9bdc06a7, 0xc19bf174, 0xe49b69c1, 0xefbe4786, 0x0fc19dc6, 0x240ca1cc, 0x2de92c6f, 0x4a7484aa,
            0x5cb0a9dc, 0x76f988da, 0x983e5152, 0xa831c66d, 0xb00327c8, 0xbf597fc7, 0xc6e00bf3, 0xd5a79147, 0x06ca6351, 0x14292967, 0x27b70a85,
            0x2e1b2138, 0x4d2c6dfc, 0x53380d13, 0x650a7354, 0x766a0abb, 0x81c2c92e, 0x92722c85, 0xa2bfe8a1, 0xa81a664b, 0xc24b8b70, 0xc76c51a3,
            0xd192e819, 0xd6990624, 0xf40e3585, 0x106aa070, 0x19a4c116, 0x1e376c08, 0x2748774c, 0x34b0bcb5, 0x391c0cb3, 0x4ed8aa4a, 0x5b9cca4f,
            0x682e6ff3, 0x748f82ee, 0x78a5636f, 0x84c87814, 0x8cc70208, 0x90befffa, 0xa4506ceb, 0xbef9a3f7, 0xc67178f2};
        std::uint32_t w[64];
        for (std::size_t i = 0; i < 16; ++i)
            w[i] = big(p + 4 * i);
        for (std::size_t i = 16; i < 64; ++i)
            w[i] = w[i - 16] + (std::rotr(w[i - 15], 7) ^ std::rotr(w[i - 15], 18) ^ w[i - 15] >> 3) + w[i - 7] +
                   (std::rotr(w[i - 2], 17) ^ std::rotr(w[i - 2], 19) ^ w[i - 2] >> 10);
        std::uint32_t a = state[0], b = state[1], c = state[2], d = state[3], e = state[4], f = state[5], g = state[6], h = state[7];
        for (std::size_t i = 0; i < 64; ++i) {
            const std::uint32_t t1 = h + (std::rotr(e, 6) ^ std::rotr(e, 11) ^ std::rotr(e, 25)) + ((e & f) ^ (~e & g)) + k[i] + w[i];
            const std::uint32_t t2 = (std::rotr(a, 2) ^ std::rotr(a, 13) ^ std::rotr(a, 22)) + ((a & b) ^ (a & c) ^ (b & c));
            h = g;
            g = f;
            f = e;
            e = d + t1;
            d = c;
            c = b;
            b = a;
            a = t1 + t2;
        }
        const std::uint32_t after[8] = {a, b, c, d, e, f, g, h};
        for (std::size_t i = 0; i < 8; ++i)
            state[i] += after[i];
    }
    static void sha1_block(std::array<std::uint32_t, 8>& state, const std::uint8_t* p)
    {
        std::uint32_t w[80];
        for (std::size_t i = 0; i < 16; ++i)
            w[i] = big(p + 4 * i);
        for (std::size_t i = 16; i < 80; ++i)
            w[i] = std::rotl(w[i - 3] ^ w[i - 8] ^ w[i - 14] ^ w[i - 16], 1);
        std::uint32_t a = state[0], b = state[1], c = state[2], d = state[3], e = state[4];
        for (std::size_t i = 0; i < 80; ++i) {
            const std::uint32_t f = i < 20 ? ((b & c) | (~b & d)) + 0x5A827999 : i < 40 ? (b ^ c ^ d) + 0x6ED9EBA1 : i < 60 ? ((b & c) | (b & d) | (c & d)) + 0x8F1BBCDC : (b ^ c ^ d) + 0xCA62C1D6;
            const std::uint32_t t = std::rotl(a, 5) + f + e + w[i];
            e = d;
            d = c;
            c = std::rotl(b, 30);
            b = a;
            a = t;
        }
        const std::uint32_t after[5] = {a, b, c, d, e};
        for (std::size_t i = 0; i < 5; ++i)
            state[i] += after[i];
    }
};

// A list of checksums of the pages before it.
struct PageSums {
    std::uint64_t offset = 0;  // of the list
    std::uint64_t begin = 0;   // of the first page
    std::uint64_t covered = 0;
    std::uint8_t way = Checksum::kSha256;
    int page_bits = 12;

    std::uint64_t pages() const { return (covered + (std::uint64_t{1} << page_bits) - 1) >> page_bits; }
    std::uint64_t bytes() const { return pages() * Checksum::bytes(way); }
};
inline constexpr int kMinPageBits = 9, kMaxPageBits = 24;
// The pages of all lists of an input cover it at most this many times.
inline constexpr std::uint64_t kMaxCovers = 4;

// Computes the list `s` of `data` into `to`, on up to four threads.
inline void compute_page_sums(std::span<const std::uint8_t> data, const PageSums& s, std::uint8_t* to)
{
    const std::uint64_t pages = s.pages(), page = std::uint64_t{1} << s.page_bits;
    const auto some = [&](std::uint64_t first, std::uint64_t last) {
        for (std::uint64_t k = first; k < last; ++k)
            Checksum::write(s.way, data.subspan(static_cast<std::size_t>(s.begin + k * page), static_cast<std::size_t>(std::min(page, s.covered - k * page))),
                            to + k * Checksum::bytes(s.way));
    };
    constexpr std::uint64_t kThreads = 4, kLeast = std::uint64_t{1} << 18;
    if (s.covered < kLeast) {
        some(0, pages);
        return;
    }
    std::vector<std::future<void>> parts;
    for (std::uint64_t t = 1; t < kThreads; ++t)
        parts.push_back(std::async(std::launch::async, some, pages * t / kThreads, pages * (t + 1) / kThreads));
    some(0, pages / kThreads);
    for (std::future<void>& p : parts)
        p.get();
}

// Adds the lists of checksums in the signature of the Mach-O file `file`,
// which lies at `base` of `input`, that are those of its pages.
inline void find_page_sums(std::span<const std::uint8_t> input, std::uint64_t base, std::uint64_t size, std::vector<PageSums>& out)
{
    const code_detail::Bytes b(input.subspan(static_cast<std::size_t>(base), static_cast<std::size_t>(size)));
    const std::uint64_t magic = b.le(0, 4);
    if ((magic != 0xFEEDFACFu && magic != 0xFEEDFACEu) || !b.has(0, 32))
        return;
    std::uint64_t at = magic == 0xFEEDFACFu ? 32 : 28;
    std::uint64_t place = 0, length = 0;
    const std::uint64_t commands = std::min(b.le(16, 4), code_detail::kMaxCommands);
    for (std::uint64_t i = 0; i < commands && b.has(at, 8); ++i) {
        constexpr std::uint64_t kCodeSignature = 0x1d;
        const std::uint64_t command = b.le(at, 4), command_size = b.le(at + 4, 4);
        if (command_size < 8 || !b.has(at, command_size))
            return;
        if (command == kCodeSignature && command_size >= 16) {
            place = b.le(at + 8, 4);
            length = b.le(at + 12, 4);
        }
        at += command_size;
    }
    constexpr std::uint64_t kSignature = 0xfade0cc0u, kDirectory = 0xfade0c02u;
    if (place == 0 || !b.has(place, 12) || !b.has(place, length) || b.be(place, 4) != kSignature)
        return;
    const std::uint64_t count = std::min<std::uint64_t>(b.be(place + 8, 4), 64);
    for (std::uint64_t i = 0; i < count; ++i) {
        const std::uint64_t d = place + b.be(place + 16 + 8 * i, 4);
        if (!b.has(place + 12 + 8 * i, 8) || !b.has(d, 44) || b.be(d, 4) != kDirectory)
            continue;
        PageSums s;
        const std::uint64_t slots = b.be(d + 28, 4), wide = b.be(d + 8, 4) >= 0x20300 ? b.be(d + 56, 8) : 0, type = b.le(d + 37, 1), bytes = b.le(d + 36, 1);
        s.offset = base + d + b.be(d + 16, 4);
        s.begin = base;
        s.covered = wide != 0 ? wide : b.be(d + 32, 4);
        s.page_bits = static_cast<int>(b.le(d + 39, 1));
        s.way = type == 1 ? Checksum::kSha1 : type == 3 ? Checksum::kSha256Short : Checksum::kSha256;
        if (type < 1 || type > 3 || bytes != Checksum::bytes(s.way) || s.page_bits < kMinPageBits || s.page_bits > kMaxPageBits || s.covered == 0 ||
            s.covered > size || s.pages() != slots || s.offset < base + s.covered || s.offset > base + size || s.bytes() > base + size - s.offset)
            continue;
        std::vector<std::uint8_t> sums(static_cast<std::size_t>(s.bytes()));
        compute_page_sums(input, s, sums.data());
        if (std::memcmp(sums.data(), input.data() + s.offset, sums.size()) == 0)
            out.push_back(s);
    }
}

}  // namespace program_detail

// The machines whose sections of code are found by the headers of programs.
enum class Machine : std::uint8_t { kArm, kX86, kX86_64 };
inline constexpr std::size_t kMachines = 3;

struct CodeSection {
    std::uint64_t offset = 0, size = 0;
    std::uint64_t address = 0;  // of the first byte; for Arm, like the size, a multiple of 4
};
// The sections of an input for one machine, and their code.
struct MachineCode {
    std::vector<CodeSection> sections;
    int bits = 0;                          // the binary logarithm of the model's buckets per context
    bool wide = true;                      // the wide model
    bool light = false;                    // the light version of the model
    bool ranked = true;                    // if not that: the version that weighs candidates, and not the plain one
    bool first = false;                    // only read: coded without kSecond, and unpacked beside the rest
    bool whole_words = true;               // FieldModel::whole_words, for the light version of the one for x86
    std::vector<std::uint8_t> code;        // when packing
    std::span<const std::uint8_t> packed;  // when unpacking

    std::uint64_t bytes() const
    {
        std::uint64_t n = 0;
        for (const CodeSection& s : sections)
            n += s.size;
        return n;
    }
};

struct ProgramTable {
    std::vector<program_detail::PageSums> sums;
    std::array<MachineCode, kMachines> machines;
    std::vector<FileRange> alpha, relocations;
    int alpha_bits = 0;
    bool alpha_wide = true, alpha_light = false;  // the wide model; the light version
    std::vector<std::uint8_t> alpha_code, relocation_code;             // when packing
    std::span<const std::uint8_t> alpha_packed, relocations_packed;  // when unpacking
    AddressTable addresses;                                          // the code when packing
    std::span<const std::uint8_t> addresses_packed;                  // when unpacking
    std::vector<NameTables> names;                                   // when packing also of programs where nothing follows
    bool first = false;  // read from a region of kind kPrograms

    bool empty() const
    {
        return sums.empty() && alpha.empty() && relocations.empty() &&
               std::all_of(machines.begin(), machines.end(), [](const MachineCode& m) { return m.sections.empty(); });
    }
    // Whether the code of a machine asks what lies around it.
    bool asks() const
    {
        return std::any_of(machines.begin(), machines.end(), [](const MachineCode& m) { return !m.sections.empty() && !m.first; });
    }
};

// The lists of checksums in the programs of `input` that can be computed, in order.
inline std::vector<program_detail::PageSums> find_page_sums(std::span<const std::uint8_t> input, const std::vector<ProgramFile>& programs)
{
    std::vector<program_detail::PageSums> found;
    for (const ProgramFile& f : programs)
        if (f.format == ProgramFormat::kMachO)
            program_detail::find_page_sums(input, f.range.begin, f.range.end - f.range.begin, found);
    std::sort(found.begin(), found.end(), [](const auto& x, const auto& y) { return x.offset < y.offset; });
    std::vector<program_detail::PageSums> kept;
    std::uint64_t end = 0, covered = 0;
    for (const program_detail::PageSums& s : found)
        if (s.offset >= end && s.covered <= input.size() * program_detail::kMaxCovers - covered) {
            kept.push_back(s);
            end = s.offset + s.bytes();
            covered += s.covered;
        }
    return kept;
}

// The sections of code of `input` for each machine, in order.
inline std::array<std::vector<CodeSection>, kMachines> find_code_sections(std::span<const std::uint8_t> input, const std::vector<ProgramFile>& programs)
{
    std::array<std::vector<CodeSection>, kMachines> found;
    for (const ProgramFile& f : programs)
        for (const CodeRegion& r : find_code_regions(input.subspan(static_cast<std::size_t>(f.range.begin), static_cast<std::size_t>(f.range.end - f.range.begin)))) {
            const std::uint64_t offset = f.range.begin + r.offset;
            if (r.kind == CodeKind::kArm64)
                found[static_cast<std::size_t>(Machine::kArm)].push_back({offset, r.size, r.address & ~std::uint64_t{3}});
            else if (r.kind == CodeKind::kX86Split)
                found[static_cast<std::size_t>(Machine::kX86)].push_back({offset, r.size, r.address});
            else if (r.kind == CodeKind::kX86_64)
                found[static_cast<std::size_t>(Machine::kX86_64)].push_back({offset, r.size, r.address});
        }
    return found;
}

namespace program_detail {

inline constexpr int kMinTableBits = instruction_detail::kMinTableBits;
// Flags beside the size of the tables: with kSecond, the light version of the
// model, without it FieldModel::whole_words in the one for x86; the wide
// model; and that the code asks what lies around it (ProgramTable::asks). For
// Alpha's code, kSecond alone tells the full version from the light one.
inline constexpr int kLight = 32, kWholeWords = 32, kWide = 64, kSecond = 128;
// What is added to the size of the tables for the version for Arm's and
// Intel's code that weighs candidates: more than any size without it.
inline constexpr int kRanked = instruction_detail::kMaxTableBits - kMinTableBits + 1;
static_assert(instruction_detail::kMaxTableBits + kRanked < kLight);
// The binary logarithm of the number of buckets per context for the code of
// `instructions` instructions of one size, and for `bytes` bytes of Intel's.
constexpr int table_bits(std::uint64_t instructions)
{
    return std::clamp(static_cast<int>(std::bit_width(instructions)) - 2, kMinTableBits, instruction_detail::kMaxTableBits);
}
constexpr int x86_table_bits(std::uint64_t bytes) { return std::clamp(static_cast<int>(std::bit_width(bytes)) - 5, kMinTableBits, 18); }
constexpr int table_bits(Machine machine, std::uint64_t bytes) { return machine == Machine::kArm ? table_bits(bytes / 4) : x86_table_bits(bytes); }
// Where the memory allowed is short, the tables of the model are smaller than
// these. The coders' tables of candidates are then halved as often.
constexpr int halvings(int usual, int bits) { return std::max(usual - bits, 0); }

inline std::uint32_t load_word(const std::uint8_t* p) { return code_detail::load_le(p); }
inline void load_words(std::span<const std::uint8_t> bytes, std::span<std::uint32_t> words)
{
    for (std::size_t i = 0; i < words.size(); ++i)
        words[i] = load_word(bytes.data() + 4 * i);
}
inline void store_words(std::span<const std::uint32_t> words, std::span<std::uint8_t> bytes)
{
    for (std::size_t i = 0; i < words.size(); ++i)
        code_detail::store_le(bytes.data() + 4 * i, words[i]);
}

// The hints of the program that each of the sections of an input lies in, asked for in order.
class HintsInOrder {
public:
    explicit HintsInOrder(const std::vector<CodeHints>& hints) : hints_(hints) {}
    // Moves on to the section `s`.
    void reach(const CodeSection& s)
    {
        while (program_ < hints_.size() && hints_[program_].range.end <= s.offset)
            ++program_;
        const bool inside = program_ < hints_.size() && hints_[program_].range.begin <= s.offset;
        if (const std::size_t open = inside ? program_ : kNone; open != opened_) {
            opened_ = open;
            literals = inside ? LiteralOrder(hints_[program_].literals) : LiteralOrder();
            starts = inside ? std::span<const std::uint32_t>(hints_[program_].starts) : std::span<const std::uint32_t>();
            sites = inside ? CallSites(hints_[program_].sites) : CallSites();
        }
    }
    LiteralOrder literals;
    std::span<const std::uint32_t> starts;
    CallSites sites;

private:
    static constexpr std::size_t kNone = ~std::size_t{0};
    const std::vector<CodeHints>& hints_;
    std::size_t program_ = 0, opened_ = kNone;
};

// Has a model start from what other programs taught, where its settings say so.
template <bool kDecode, field_detail::FieldSettings kSettings> void teach([[maybe_unused]] field_detail::FieldModel<kDecode, kSettings>& model)
{
    if constexpr (kSettings == instruction_detail::kRankedArmSettings)
        model.teach(ranked_instruction_lesson::kSets, ranked_instruction_lesson::kWeights, ranked_instruction_lesson::kLast);
    else if constexpr (kSettings == instruction_detail::kWideRankedArmSettings)
        model.teach(ranked_instruction_lesson::kSets, ranked_instruction_lesson::kWideWeights, ranked_instruction_lesson::kWideLast);
    else if constexpr (kSettings == instruction_detail::kArmSettings)
        model.teach(instruction_lesson::kSets, instruction_lesson::kWeights, instruction_lesson::kLast);
    else if constexpr (kSettings == instruction_detail::kWideArmSettings)
        model.teach(instruction_lesson::kSets, instruction_lesson::kWideWeights, instruction_lesson::kWideLast);
    else if constexpr (kSettings == x86_detail::kRankedX86Settings)
        model.teach(x86_ranked_lesson::kSets, x86_ranked_lesson::kWeights, x86_ranked_lesson::kLast);
    else if constexpr (kSettings == x86_detail::kWideRankedX86Settings)
        model.teach(x86_ranked_lesson::kSets, x86_ranked_lesson::kWideWeights, x86_ranked_lesson::kWideLast);
    else if constexpr (kSettings == x86_detail::kX86Settings)
        model.teach(x86_lesson::kSets, x86_lesson::kWeights, x86_lesson::kLast);
    else if constexpr (kSettings == x86_detail::kWideX86Settings)
        model.teach(x86_lesson::kSets, x86_lesson::kWideWeights, x86_lesson::kWideLast);
}
template <bool kDecode, field_detail::FieldSettings kSettings>
void code_arm(field_detail::FieldModel<kDecode, kSettings>& model, int bits, const std::vector<CodeSection>& sections, std::span<std::uint8_t> bytes, const std::vector<CodeHints>& hints)
{
    std::vector<std::uint32_t> words(bytes.size() / 4);
    if constexpr (!kDecode)
        load_words(bytes, words);
    teach(model);
    const auto coder = std::make_unique<instruction_detail::ArmCoder<kDecode, kSettings>>(model, words.size(), halvings(table_bits(words.size()), bits));
    std::size_t at = 0;
    HintsInOrder now(hints);
    for (const CodeSection& s : sections) {
        now.reach(s);
        const auto n = static_cast<std::size_t>(s.size / 4);
        coder->section(std::span(words).subspan(at, n), s.address, now.literals, now.starts, now.sites);
        at += n;
    }
    if constexpr (kDecode)
        store_words(words, bytes);
}
// Returns the number of instructions.
template <bool kDecode, bool kLong, field_detail::FieldSettings kSettings>
std::uint64_t code_x86(field_detail::FieldModel<kDecode, kSettings>& model, int bits, const std::vector<CodeSection>& sections, std::span<std::uint8_t> bytes, const std::vector<CodeHints>& hints)
{
    teach(model);
    const auto coder = std::make_unique<x86_detail::X86Coder<kDecode, kLong, kSettings>>(model, bytes.size(), halvings(x86_table_bits(bytes.size()), bits));
    std::size_t at = 0;
    HintsInOrder now(hints);
    for (const CodeSection& s : sections) {
        now.reach(s);
        coder->section(bytes.subspan(at, static_cast<std::size_t>(s.size)), s.address, now.literals, now.starts, now.sites);
        at += static_cast<std::size_t>(s.size);
    }
    return coder->instructions();
}
template <bool kDecode, field_detail::FieldSettings kSettings>
void code_alpha(field_detail::FieldModel<kDecode, kSettings>& model, int bits, std::vector<AlphaCode>& sections, std::span<std::uint32_t> words)
{
    const auto coder = std::make_unique<instruction_detail::AlphaCoder<kDecode, kSettings>>(model, words.size(), halvings(table_bits(words.size()), bits));
    std::size_t at = 0;
    for (AlphaCode& s : sections) {
        const auto n = static_cast<std::size_t>(s.size / 4);
        s.section.words = words.subspan(at, n);
        coder->section(s.section);
        at += n;
    }
}
// Calls `run` with the settings of the model for Alpha's code, whose light
// version has those of the one for Arm's, or of the model of `m`, for `machine`.
template <class Run> void with_settings(bool wide, bool light, const Run& run)
{
    if (light)
        wide ? run.template operator()<instruction_detail::kWideSettings>() : run.template operator()<instruction_detail::kInstructionSettings>();
    else
        wide ? run.template operator()<instruction_detail::kWideAlphaSettings>() : run.template operator()<instruction_detail::kAlphaSettings>();
}
template <class Run> void with_settings(Machine machine, const MachineCode& m, const Run& run)
{
    if (m.light && machine == Machine::kArm)
        with_settings(m.wide, true, run);
    else if (m.light)
        m.wide ? run.template operator()<x86_detail::kFirstWideX86Settings>() : run.template operator()<x86_detail::kFirstX86Settings>();
    else if (m.ranked && machine == Machine::kArm)
        m.wide ? run.template operator()<instruction_detail::kWideRankedArmSettings>() : run.template operator()<instruction_detail::kRankedArmSettings>();
    else if (m.ranked)
        m.wide ? run.template operator()<x86_detail::kWideRankedX86Settings>() : run.template operator()<x86_detail::kRankedX86Settings>();
    else if (machine != Machine::kArm)
        m.wide ? run.template operator()<x86_detail::kWideX86Settings>() : run.template operator()<x86_detail::kX86Settings>();
    else
        m.wide ? run.template operator()<instruction_detail::kWideArmSettings>() : run.template operator()<instruction_detail::kArmSettings>();
}
template <field_detail::FieldSettings kSettings>
inline constexpr bool kIsX86 = kSettings == x86_detail::kWideX86Settings || kSettings == x86_detail::kX86Settings || kSettings == x86_detail::kWideRankedX86Settings ||
                               kSettings == x86_detail::kRankedX86Settings || kSettings == x86_detail::kFirstWideX86Settings || kSettings == x86_detail::kFirstX86Settings;
// Codes the sections for `machine` with the model `model`, whose settings are
// for it and whose tables have the size `bits`; `hints`: of the programs.
// Returns the number of instructions.
template <bool kDecode, field_detail::FieldSettings kSettings>
std::uint64_t code_sections(field_detail::FieldModel<kDecode, kSettings>& model, int bits, Machine machine, const std::vector<CodeSection>& sections, std::span<std::uint8_t> bytes,
                   const std::vector<CodeHints>& hints)
{
    if constexpr (!kIsX86<kSettings>) {
        code_arm(model, bits, sections, bytes, hints);
        return bytes.size() / 4;
    } else if (machine == Machine::kX86) {
        return code_x86<kDecode, false>(model, bits, sections, bytes, hints);
    } else {
        return code_x86<kDecode, true>(model, bits, sections, bytes, hints);
    }
}
template <class Sections> std::vector<std::uint32_t> words_of(std::span<const std::uint8_t> input, const Sections& sections)
{
    std::uint64_t n = 0;
    for (const auto& s : sections)
        n += s.size / 4;
    std::vector<std::uint32_t> words(static_cast<std::size_t>(n));
    std::size_t at = 0;
    for (const auto& s : sections) {
        const auto count = static_cast<std::size_t>(s.size / 4);
        load_words(input.subspan(static_cast<std::size_t>(s.offset), count * 4), std::span(words).subspan(at, count));
        at += count;
    }
    return words;
}
template <class Sections> void put_words(const std::vector<std::uint32_t>& words, const Sections& sections, std::span<std::uint8_t> output)
{
    std::size_t at = 0;
    for (const auto& s : sections) {
        const auto count = static_cast<std::size_t>(s.size / 4);
        store_words(std::span(words).subspan(at, count), output.subspan(static_cast<std::size_t>(s.offset), count * 4));
        at += count;
    }
}

}  // namespace program_detail

// The bytes that unpacking `bytes` bytes of the code of `m` takes: the model,
// the lists of the coder and the code itself, which Arm's is twice, once as
// words; and about what the rest of the program says of it (CodeHints).
// `instructions`: how many it has, which matters for Intel's code only; 0: as
// many as programs have at most.
inline std::uint64_t code_memory(Machine machine, const MachineCode& m, std::uint64_t bytes, std::uint64_t instructions = 0)
{
    std::uint64_t all = (std::uint64_t{1} << 19) + bytes / 4;
    const int halvings = program_detail::halvings(program_detail::table_bits(machine, bytes), m.bits);
    program_detail::with_settings(machine, m, [&]<field_detail::FieldSettings kSettings>() {
        all += field_detail::FieldModel<true, kSettings>::bytes(m.bits);
        if constexpr (!program_detail::kIsX86<kSettings>)
            all += instruction_detail::ArmCoder<true, kSettings>::memory(bytes / 4, halvings) + 2 * bytes;
        else
            all += (machine == Machine::kX86 ? x86_detail::X86Coder<true, false, kSettings>::memory(bytes, halvings, instructions)
                                              : x86_detail::X86Coder<true, true, kSettings>::memory(bytes, halvings, instructions)) +
                   bytes;
    });
    return all;
}
// The same for `bytes` bytes of Alpha code.
inline std::uint64_t alpha_memory(std::uint64_t bytes, int bits, bool wide, bool light)
{
    std::uint64_t all = (std::uint64_t{1} << 19) + bytes;
    program_detail::with_settings(wide, light, [&]<field_detail::FieldSettings kSettings>() {
        all += field_detail::FieldModel<true, kSettings>::bytes(bits) +
               instruction_detail::AlphaCoder<true, kSettings>::memory(bytes / 4, program_detail::halvings(program_detail::table_bits(bytes / 4), bits));
    });
    return all;
}

// The code of the sections of `m`, for `machine`, with 2^m.bits buckets per
// context; `bytes` are the bytes of the sections one after the other, and
// `hints` those of the input without_programs. `progress` is told how far the
// coder is, and `instructions` how many there are.
inline std::vector<std::uint8_t> encode_machine_code(Machine machine, const MachineCode& m, std::vector<std::uint8_t> bytes, const std::vector<CodeHints>& hints,
                                                     const Progress& progress = {}, std::uint64_t* instructions = nullptr)
{
    using namespace program_detail;
    std::vector<std::uint8_t> out;
    with_settings(machine, m, [&]<field_detail::FieldSettings kSettings>() {
        const auto model = std::make_unique<field_detail::FieldModel<false, kSettings>>(m.bits, &out, std::span<const std::uint8_t>{});
        model->coded = {.progress = progress, .all = bytes.size()};
        const std::uint64_t n = code_sections(*model, m.bits, machine, m.sections, std::span(bytes), hints);
        if (instructions != nullptr)
            *instructions = n;
        model->finish();
    });
    return out;
}
// The same of the code of the Alpha files.
inline std::vector<std::uint8_t> encode_alpha(std::span<const std::uint8_t> input, const std::vector<FileRange>& files, int bits, bool wide, bool light, const Progress& progress = {})
{
    std::vector<std::uint8_t> out;
    std::vector<AlphaCode> sections = find_alpha_code(input, files, light);
    std::vector<std::uint32_t> words = program_detail::words_of(input, sections);
    program_detail::with_settings(wide, light, [&]<field_detail::FieldSettings kSettings>() {
        const auto model = std::make_unique<field_detail::FieldModel<false, kSettings>>(bits, &out, std::span<const std::uint8_t>{});
        model->coded = {.progress = progress, .all = words.size() * 4};
        program_detail::code_alpha(*model, bits, sections, std::span(words));
        model->finish();
    });
    return out;
}

inline void write_program_table(std::vector<std::uint8_t>& out, const ProgramTable& t)
{
    write_varint(out, t.sums.size());
    std::uint64_t end = 0;
    for (const program_detail::PageSums& s : t.sums) {
        write_varint(out, s.offset - end);
        out.push_back(static_cast<std::uint8_t>(s.page_bits << 2 | s.way));
        write_varint(out, s.offset - s.begin);
        write_varint(out, s.covered);
        end = s.offset + s.bytes();
    }
    for (std::size_t k = 0; k < kMachines; ++k) {
        const MachineCode& m = t.machines[k];
        const std::uint64_t unit = k == static_cast<std::size_t>(Machine::kArm) ? 4 : 1;
        write_varint(out, m.sections.size());
        end = 0;
        for (const CodeSection& s : m.sections) {
            write_varint(out, s.offset - end);
            write_varint(out, s.size / unit);
            write_varint(out, s.address / unit);
            end = s.offset + s.size;
        }
        if (!m.sections.empty()) {
            const int version = m.light ? program_detail::kLight : m.ranked ? program_detail::kRanked : 0;
            out.push_back(static_cast<std::uint8_t>((m.bits + version) | program_detail::kSecond | (m.wide ? program_detail::kWide : 0)));
            write_varint(out, m.code.size());
        }
    }
    const auto write_files = [&](const std::vector<FileRange>& files) {
        write_varint(out, files.size());
        end = 0;
        for (const FileRange& f : files) {
            write_varint(out, f.begin - end);
            write_varint(out, f.end - f.begin);
            end = f.end;
        }
    };
    write_files(t.alpha);
    if (!t.alpha.empty()) {
        out.push_back(static_cast<std::uint8_t>(t.alpha_bits | (t.alpha_light ? 0 : program_detail::kSecond) | (t.alpha_wide ? program_detail::kWide : 0)));
        write_varint(out, t.alpha_code.size());
    }
    write_files(t.relocations);
    if (!t.relocations.empty())
        write_varint(out, t.relocation_code.size());
    if (t.asks()) {
        write_varint(out, t.addresses.code.size());
        if (!t.addresses.empty())
            for (const std::uint32_t mark : t.addresses.marks)
                for (int k = 0; k < 4; ++k)
                    out.push_back(static_cast<std::uint8_t>(mark >> (8 * k)));
        const auto follows = [](const NameTables& n) { return n.bits() != 0; };
        write_varint(out, static_cast<std::uint64_t>(std::count_if(t.names.begin(), t.names.end(), follows)));
        std::uint64_t before = 0;
        for (const NameTables& n : t.names)
            if (follows(n)) {
                write_varint(out, n.begin - before);
                out.push_back(n.bits());
                before = n.begin;
            }
    }
    for (const MachineCode& m : t.machines)
        out.insert(out.end(), m.code.begin(), m.code.end());
    out.insert(out.end(), t.alpha_code.begin(), t.alpha_code.end());
    out.insert(out.end(), t.relocation_code.begin(), t.relocation_code.end());
    out.insert(out.end(), t.addresses.code.begin(), t.addresses.code.end());
}

// Reads a table at `at` for an input of `size` bytes, of a region of kind
// kPrograms (`first`) or kMachineCode, and moves `at` past it; false for one
// that is truncated or impossible.
inline bool read_program_table(std::span<const std::uint8_t> in, std::size_t& at, std::uint64_t size, bool first, ProgramTable& t)
{
    using namespace program_detail;
    t.first = first;
    std::uint64_t count = 0, end = 0, covered = 0;
    if (!read_varint(in, at, count) || count > in.size() - at)
        return false;
    for (std::uint64_t k = 0; k < count; ++k) {
        std::uint64_t gap = 0, back = 0;
        PageSums s;
        if (!read_varint(in, at, gap) || gap > size - end || at >= in.size())
            return false;
        s.offset = end + gap;
        const std::uint8_t kind = in[at++];
        s.way = kind & 3;
        s.page_bits = kind >> 2;
        if (!read_varint(in, at, back) || !read_varint(in, at, s.covered) || s.way > Checksum::kSha1 || s.page_bits < kMinPageBits || s.page_bits > kMaxPageBits ||
            back > s.offset || s.covered == 0 || s.covered > back || s.covered > size * kMaxCovers - covered)
            return false;
        s.begin = s.offset - back;
        if (s.bytes() > size - s.offset)
            return false;
        covered += s.covered;
        end = s.offset + s.bytes();
        t.sums.push_back(s);
    }
    // No model is larger than the encoder makes it for that much code.
    const auto code_size = [&](int most_bits, int& bits, std::uint64_t& bytes, bool& wide, MachineCode* m = nullptr) {
        if (at >= in.size())
            return false;
        bits = in[at++];
        wide = !first && (bits & kWide) != 0;
        if (wide)
            bits &= ~kWide;
        if (m == nullptr && !first)
            bits &= ~kSecond;
        if (m != nullptr) {
            m->first = first || (bits & kSecond) == 0;
            m->light = m->first || (bits & kLight) != 0;
            if (!m->first) {
                bits &= ~(kSecond | kLight);
                m->ranked = !m->light && bits >= kMinTableBits + kRanked;
                if (m->ranked)
                    bits -= kRanked;
            } else if (m != &t.machines[static_cast<std::size_t>(Machine::kArm)]) {
                m->whole_words = (bits & kWholeWords) != 0;
                bits &= ~kWholeWords;
            }
        }
        return bits >= kMinTableBits && bits <= most_bits && read_varint(in, at, bytes);
    };
    std::array<std::uint64_t, kMachines> machine_bytes{};
    for (std::size_t k = 0; k < (first ? 1 : kMachines); ++k) {
        MachineCode& m = t.machines[k];
        const std::uint64_t unit = k == static_cast<std::size_t>(Machine::kArm) ? 4 : 1;
        if (!read_varint(in, at, count) || count > in.size() - at)
            return false;
        end = 0;
        for (std::uint64_t i = 0; i < count; ++i) {
            std::uint64_t gap = 0, units = 0, address = 0;
            if (!read_varint(in, at, gap) || gap > size - end || !read_varint(in, at, units) || units == 0 || units > (size - end - gap) / unit ||
                !read_varint(in, at, address))
                return false;
            m.sections.push_back({end + gap, units * unit, address * unit});
            end += gap + units * unit;
        }
        if (count != 0 && !code_size(table_bits(static_cast<Machine>(k), m.bytes()), m.bits, machine_bytes[k], m.wide, &m))
            return false;
    }
    std::uint64_t in_files = 0;
    const auto read_files = [&](std::vector<FileRange>& files) {
        if (!read_varint(in, at, count) || count > in.size() - at)
            return false;
        end = in_files = 0;
        for (std::uint64_t k = 0; k < count; ++k) {
            std::uint64_t gap = 0, bytes = 0;
            if (!read_varint(in, at, gap) || gap > size - end || !read_varint(in, at, bytes) || bytes == 0 || bytes > size - end - gap)
                return false;
            files.push_back({end + gap, end + gap + bytes});
            end += gap + bytes;
            in_files += bytes;
        }
        return true;
    };
    std::uint64_t alpha_bytes = 0, relocation_bytes = 0, address_bytes = 0;
    if (!read_files(t.alpha))
        return false;
    if (!t.alpha.empty()) {
        t.alpha_light = first || at >= in.size() || (in[at] & kSecond) == 0;
        if (!code_size(table_bits(in_files / 4), t.alpha_bits, alpha_bytes, t.alpha_wide))
            return false;
    }
    if (!first && (!read_files(t.relocations) || (!t.relocations.empty() && !read_varint(in, at, relocation_bytes))))
        return false;
    if (t.asks()) {
        if (!read_varint(in, at, address_bytes) || (address_bytes != 0 && in.size() - at < 4 * t.addresses.marks.size()))
            return false;
        for (std::uint32_t& mark : t.addresses.marks)
            if (address_bytes != 0) {
                mark = load_word(in.data() + at);
                at += 4;
            }
        if (!read_varint(in, at, count) || count > in.size() - at)
            return false;
        std::uint64_t begin = 0;
        for (std::uint64_t k = 0; k < count; ++k) {
            std::uint64_t gap = 0;
            NameTables n;
            if (!read_varint(in, at, gap) || gap >= size - begin || (k != 0 && gap == 0) || at >= in.size() || !n.read(in[at++]))
                return false;
            n.begin = begin += gap;
            t.names.push_back(n);
        }
    }
    const auto take = [&](std::uint64_t bytes, std::span<const std::uint8_t>& code) {
        if (bytes > in.size() - at)
            return false;
        code = in.subspan(at, static_cast<std::size_t>(bytes));
        at += static_cast<std::size_t>(bytes);
        return true;
    };
    for (std::size_t k = 0; k < kMachines; ++k)
        if (!take(machine_bytes[k], t.machines[k].packed))
            return false;
    return take(alpha_bytes, t.alpha_packed) && take(relocation_bytes, t.relocations_packed) && take(address_bytes, t.addresses_packed) && !t.empty();
}

// `input` with zeros in place of what the table holds.
inline std::vector<std::uint8_t> without_programs(std::span<const std::uint8_t> input, const ProgramTable& t)
{
    std::vector<std::uint8_t> out(input.begin(), input.end());
    const auto clear = [&](std::uint64_t offset, std::uint64_t size) {
        std::fill_n(out.begin() + static_cast<std::ptrdiff_t>(offset), static_cast<std::ptrdiff_t>(size), std::uint8_t{0});
    };
    for (const program_detail::PageSums& s : t.sums)
        clear(s.offset, s.bytes());
    for (const MachineCode& m : t.machines)
        for (const CodeSection& s : m.sections)
            clear(s.offset, s.size);
    for (const AlphaCode& s : find_alpha_code(input, t.alpha, t.alpha_light))
        clear(s.offset, s.size / 4 * 4);
    for (const FileRange& f : t.relocations) {
        const FileRange table = relocation_table(input, f);
        clear(table.begin, table.end - table.begin);
    }
    return out;
}

// The bytes of the sections of the table for `machine`, one after the other;
// `hints` as when they were packed.
inline std::vector<std::uint8_t> decode_machine_code(const ProgramTable& t, Machine machine, const std::vector<CodeHints>& hints)
{
    using namespace program_detail;
    const MachineCode& m = t.machines[static_cast<std::size_t>(machine)];
    std::vector<std::uint8_t> bytes(static_cast<std::size_t>(m.bytes()));
    const auto run = [&]<field_detail::FieldSettings kSettings>() {
        const auto model = std::make_unique<field_detail::FieldModel<true, kSettings>>(m.bits, nullptr, m.packed);
        model->whole_words = m.whole_words;
        code_sections(*model, m.bits, machine, m.sections, std::span(bytes), hints);
    };
    if (t.first)
        run.template operator()<instruction_detail::kFirstSettings>();
    else
        with_settings(machine, m, run);
    return bytes;
}

// Writes what the table holds into `output`, the input unpacked but for
// that; `code` per machine as decode_machine_code makes it. False where the
// tables of names or of relocations do not fit.
inline bool restore_programs(const ProgramTable& t, const std::array<std::vector<std::uint8_t>, kMachines>& code, std::span<std::uint8_t> output)
{
    // Before the code, which was left out when they were made.
    if (!restore_name_tables(output, t.names))
        return false;
    for (std::size_t k = 0; k < kMachines; ++k) {
        std::size_t at = 0;
        for (const CodeSection& s : t.machines[k].sections) {
            std::copy_n(code[k].begin() + static_cast<std::ptrdiff_t>(at), static_cast<std::ptrdiff_t>(s.size), output.begin() + static_cast<std::ptrdiff_t>(s.offset));
            at += static_cast<std::size_t>(s.size);
        }
    }
    if (!t.alpha.empty()) {
        std::vector<AlphaCode> sections = find_alpha_code(output, t.alpha, t.alpha_light);
        std::uint64_t n = 0;
        for (const AlphaCode& s : sections)
            n += s.size / 4;
        std::vector<std::uint32_t> words(static_cast<std::size_t>(n));
        const auto run = [&]<field_detail::FieldSettings kSettings>() {
            const auto model = std::make_unique<field_detail::FieldModel<true, kSettings>>(t.alpha_bits, nullptr, t.alpha_packed);
            program_detail::code_alpha(*model, t.alpha_bits, sections, std::span(words));
        };
        if (t.first)
            run.template operator()<instruction_detail::kFirstSettings>();
        else
            program_detail::with_settings(t.alpha_wide, t.alpha_light, run);
        program_detail::put_words(words, sections, output);
    }
    if (!t.relocations.empty() && !decode_relocations(t.relocations_packed, t.relocations, output))
        return false;
    // In order: a list may lie in a page of a later one.
    for (const program_detail::PageSums& s : t.sums)
        program_detail::compute_page_sums(output, s, output.data() + s.offset);
    return true;
}

}  // namespace flz::detail
