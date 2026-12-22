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
// The code sections of programs for 64-bit Arm (Mach-O, ELF, PE) and for
// Alpha (the ECOFF files of Tru64 UNIX, object_coding.hpp) are written as
// zeros too, and their instructions coded by a model of their own, two for an
// input that holds code of both kinds. The Alpha model needs the tables
// around the code: it runs after everything else is unpacked.
//
// Programs are found by their headers, wherever they lie (program_files.hpp).
//
// Table, after a code region table whose one region, of kind kPrograms,
// covers the whole input:
//   - a varint with the number of lists of checksums; per list, in order: a
//     varint with the bytes from the end of the list before (or the start)
//     to it; a byte with the way (low 2 bits: 0 SHA-256, 1 SHA-256 cut to 20
//     bytes, 2 SHA-1) and the binary logarithm of the page size (the high 6
//     bits); a varint with the bytes from the start of the first page to the
//     list; a varint with the bytes the pages cover, the last one short where
//     they do not fill it;
//   - a varint with the number of sections of Arm code; per section, in
//     order: a varint with the bytes from the end of the section before (or
//     the start) to it; a varint with its number of instructions; a varint
//     with the address of the first one, divided by 4; then, if there are
//     any, a byte with the binary logarithm of the number of the model's
//     buckets per context and a varint with the size of their code;
//   - a varint with the number of Alpha files; per file, in order: a varint
//     with the bytes from the end of the file before (or the start) to it and
//     a varint with its size; then, if there are any, the same byte and size;
//   - the code of the Arm sections, that of the Alpha files.
// Then the packed stream, with its own byte 0, of the input with all of that
// as zeros; it never holds a region of kind kPrograms, kVideo or kZip itself.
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

#include "code_filter.hpp"
#include "instruction_coding.hpp"
#include "object_coding.hpp"
#include "program_files.hpp"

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

// A section of code for 64-bit Arm.
struct ArmSection {
    std::uint64_t offset = 0, size = 0;  // multiples of 4 bytes long
    std::uint64_t address = 0;           // of the first instruction, a multiple of 4
};

struct ProgramTable {
    std::vector<program_detail::PageSums> sums;
    std::vector<ArmSection> arm;
    std::vector<FileRange> alpha;
    int arm_bits = 0, alpha_bits = 0;
    std::vector<std::uint8_t> arm_code, alpha_code;        // when packing
    std::span<const std::uint8_t> arm_packed, alpha_packed;  // when unpacking

    bool empty() const { return sums.empty() && arm.empty() && alpha.empty(); }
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

// The sections of 64-bit Arm code of `input`, in order.
inline std::vector<ArmSection> find_arm_sections(std::span<const std::uint8_t> input, const std::vector<ProgramFile>& programs)
{
    std::vector<ArmSection> found;
    for (const ProgramFile& f : programs)
        for (const CodeRegion& r : find_code_regions(input.subspan(static_cast<std::size_t>(f.range.begin), static_cast<std::size_t>(f.range.end - f.range.begin))))
            if (r.kind == CodeKind::kArm64)
                found.push_back({f.range.begin + r.offset, r.size, r.address & ~std::uint64_t{3}});
    return found;
}

namespace program_detail {

// The binary logarithm of the number of buckets per context for the code of
// `instructions` instructions.
constexpr int table_bits(std::uint64_t instructions)
{
    return std::clamp(static_cast<int>(std::bit_width(instructions)) - 2, instruction_detail::kMinTableBits, instruction_detail::kMaxTableBits);
}
// About the bytes that unpacking them takes: the model, and per instruction
// the word, its plain form, its number or name and the lists of places.
constexpr std::uint64_t code_memory(std::uint64_t instructions, int bits)
{
    return instruction_detail::FieldModel<true>::bytes(bits) + instructions * 48 + (std::uint64_t{4} << 20);
}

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

inline std::uint64_t instructions_of(const std::vector<ArmSection>& sections)
{
    std::uint64_t n = 0;
    for (const ArmSection& s : sections)
        n += s.size / 4;
    return n;
}
template <bool kDecode> void code_arm(instruction_detail::FieldModel<kDecode>& model, const std::vector<ArmSection>& sections, std::span<std::uint32_t> words)
{
    const auto coder = std::make_unique<instruction_detail::ArmCoder<kDecode>>(model, words.size());
    std::size_t at = 0;
    for (const ArmSection& s : sections) {
        const auto n = static_cast<std::size_t>(s.size / 4);
        coder->section(words.subspan(at, n), s.address);
        at += n;
    }
}
template <bool kDecode> void code_alpha(instruction_detail::FieldModel<kDecode>& model, std::vector<AlphaCode>& sections, std::span<std::uint32_t> words)
{
    const auto coder = std::make_unique<instruction_detail::AlphaCoder<kDecode>>(model, words.size());
    std::size_t at = 0;
    for (AlphaCode& s : sections) {
        const auto n = static_cast<std::size_t>(s.size / 4);
        s.section.words = words.subspan(at, n);
        coder->section(s.section);
        at += n;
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

// The code of the Arm sections of `input` with 2^bits buckets per context.
inline std::vector<std::uint8_t> encode_arm(std::span<const std::uint8_t> input, const std::vector<ArmSection>& sections, int bits)
{
    std::vector<std::uint8_t> out;
    std::vector<std::uint32_t> words = program_detail::words_of(input, sections);
    const auto model = std::make_unique<instruction_detail::FieldModel<false>>(bits, &out, std::span<const std::uint8_t>{});
    program_detail::code_arm(*model, sections, words);
    model->finish();
    return out;
}
// The same of the code of the Alpha files.
inline std::vector<std::uint8_t> encode_alpha(std::span<const std::uint8_t> input, const std::vector<FileRange>& files, int bits)
{
    std::vector<std::uint8_t> out;
    std::vector<AlphaCode> sections = find_alpha_code(input, files);
    std::vector<std::uint32_t> words = program_detail::words_of(input, sections);
    const auto model = std::make_unique<instruction_detail::FieldModel<false>>(bits, &out, std::span<const std::uint8_t>{});
    program_detail::code_alpha(*model, sections, words);
    model->finish();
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
    write_varint(out, t.arm.size());
    end = 0;
    for (const ArmSection& s : t.arm) {
        write_varint(out, s.offset - end);
        write_varint(out, s.size / 4);
        write_varint(out, s.address / 4);
        end = s.offset + s.size;
    }
    if (!t.arm.empty()) {
        out.push_back(static_cast<std::uint8_t>(t.arm_bits));
        write_varint(out, t.arm_code.size());
    }
    write_varint(out, t.alpha.size());
    end = 0;
    for (const FileRange& f : t.alpha) {
        write_varint(out, f.begin - end);
        write_varint(out, f.end - f.begin);
        end = f.end;
    }
    if (!t.alpha.empty()) {
        out.push_back(static_cast<std::uint8_t>(t.alpha_bits));
        write_varint(out, t.alpha_code.size());
    }
    out.insert(out.end(), t.arm_code.begin(), t.arm_code.end());
    out.insert(out.end(), t.alpha_code.begin(), t.alpha_code.end());
}

// Reads a table at `at` for an input of `size` bytes and moves `at` past it;
// false for one that is truncated or impossible.
inline bool read_program_table(std::span<const std::uint8_t> in, std::size_t& at, std::uint64_t size, ProgramTable& t)
{
    using namespace program_detail;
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
    // No model is larger than the encoder makes it for that many instructions.
    const auto code_size = [&](std::uint64_t instructions, int& bits, std::uint64_t& bytes) {
        if (at >= in.size())
            return false;
        bits = in[at++];
        return bits >= instruction_detail::kMinTableBits && bits <= table_bits(instructions) && read_varint(in, at, bytes);
    };
    std::uint64_t arm_bytes = 0, alpha_bytes = 0;
    if (!read_varint(in, at, count) || count > in.size() - at)
        return false;
    end = 0;
    for (std::uint64_t k = 0; k < count; ++k) {
        std::uint64_t gap = 0, words = 0, address = 0;
        if (!read_varint(in, at, gap) || gap > size - end || !read_varint(in, at, words) || words == 0 || words > (size - end - gap) / 4 || !read_varint(in, at, address))
            return false;
        t.arm.push_back({end + gap, words * 4, address * 4});
        end += gap + words * 4;
    }
    if (count != 0 && !code_size(instructions_of(t.arm), t.arm_bits, arm_bytes))
        return false;
    if (!read_varint(in, at, count) || count > in.size() - at)
        return false;
    end = 0;
    std::uint64_t in_files = 0;
    for (std::uint64_t k = 0; k < count; ++k) {
        std::uint64_t gap = 0, bytes = 0;
        if (!read_varint(in, at, gap) || gap > size - end || !read_varint(in, at, bytes) || bytes == 0 || bytes > size - end - gap)
            return false;
        t.alpha.push_back({end + gap, end + gap + bytes});
        end += gap + bytes;
        in_files += bytes;
    }
    if ((count != 0 && !code_size(in_files / 4, t.alpha_bits, alpha_bytes)) || arm_bytes > in.size() - at || alpha_bytes > in.size() - at - arm_bytes)
        return false;
    t.arm_packed = in.subspan(at, static_cast<std::size_t>(arm_bytes));
    t.alpha_packed = in.subspan(at + static_cast<std::size_t>(arm_bytes), static_cast<std::size_t>(alpha_bytes));
    at += static_cast<std::size_t>(arm_bytes + alpha_bytes);
    return !t.empty();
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
    for (const ArmSection& s : t.arm)
        clear(s.offset, s.size);
    for (const AlphaCode& s : find_alpha_code(input, t.alpha))
        clear(s.offset, s.size / 4 * 4);
    return out;
}

// The words of the Arm sections of the table.
inline std::vector<std::uint32_t> decode_arm(const ProgramTable& t)
{
    std::vector<std::uint32_t> words(static_cast<std::size_t>(program_detail::instructions_of(t.arm)));
    const auto model = std::make_unique<instruction_detail::FieldModel<true>>(t.arm_bits, nullptr, t.arm_packed);
    program_detail::code_arm(*model, t.arm, words);
    return words;
}

// Writes what the table holds into `output`, the input unpacked but for
// that; `arm` as decode_arm makes it.
inline void restore_programs(const ProgramTable& t, const std::vector<std::uint32_t>& arm, std::span<std::uint8_t> output)
{
    program_detail::put_words(arm, t.arm, output);
    if (!t.alpha.empty()) {
        std::vector<AlphaCode> sections = find_alpha_code(output, t.alpha);
        std::uint64_t n = 0;
        for (const AlphaCode& s : sections)
            n += s.size / 4;
        std::vector<std::uint32_t> words(static_cast<std::size_t>(n));
        const auto model = std::make_unique<instruction_detail::FieldModel<true>>(t.alpha_bits, nullptr, t.alpha_packed);
        program_detail::code_alpha(*model, sections, words);
        program_detail::put_words(words, sections, output);
    }
    // In order: a list may lie in a page of a later one.
    for (const program_detail::PageSums& s : t.sums)
        program_detail::compute_page_sums(output, s, output.data() + s.offset);
}

}  // namespace flz::detail
