// Finds the programs and libraries in an input, wherever they lie: at its
// start, in an archive, a disk image or a universal binary.
#pragma once

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

#include "code_filter.hpp"

namespace flz::detail {

// A file inside an input.
struct FileRange {
    std::uint64_t begin = 0, end = 0;
};

enum class ProgramFormat : std::uint8_t { kMachO, kElf, kPe, kEcoff };
struct ProgramFile {
    FileRange range;  // to the end of the last part that its headers name, or of the input
    ProgramFormat format = ProgramFormat::kElf;
};

namespace program_files_detail {

// Whether a Mach-O section of type `type` has no bytes in the file.
constexpr bool zero_fill(std::uint64_t type) { return type == 0x01 || type == 0x0C || type == 0x12; }

// The bytes that the headers of a program at the start of `b` speak for; 0
// when there is none.
inline std::uint64_t mach_o_size(const code_detail::Bytes& b)
{
    const bool wide = b.le(0, 4) == 0xFEEDFACFu;
    if ((!wide && b.le(0, 4) != 0xFEEDFACEu) || !b.has(0, 32))
        return 0;
    const std::uint64_t commands = b.le(16, 4);
    if (commands == 0 || commands > code_detail::kMaxCommands)
        return 0;
    std::uint64_t at = wide ? 32 : 28, end = 0;
    for (std::uint64_t i = 0; i < commands; ++i) {
        const std::uint64_t command = b.le(at, 4), size = b.le(at + 4, 4);
        if (size < 8 || !b.has(at, size))
            return 0;
        const auto reach = [&](std::uint64_t offset, std::uint64_t bytes) { end = std::max(end, std::min(offset, b.size()) + std::min(bytes, b.size())); };
        constexpr std::uint64_t kSegment = 0x1, kSegment64 = 0x19, kCodeSignature = 0x1d;
        if (command == kSegment64 && size >= 72) {
            reach(b.le(at + 40, 8), b.le(at + 48, 8));
            for (std::uint64_t s = at + 72; s + 80 <= at + size; s += 80)
                if (!zero_fill(b.le(s + 64, 1)))
                    reach(b.le(s + 48, 4), b.le(s + 40, 8));
        } else if (command == kSegment && size >= 56) {
            reach(b.le(at + 32, 4), b.le(at + 36, 4));
            for (std::uint64_t s = at + 56; s + 68 <= at + size; s += 68)
                if (!zero_fill(b.le(s + 56, 1)))
                    reach(b.le(s + 40, 4), b.le(s + 36, 4));
        } else if (command == kCodeSignature && size >= 16) {
            reach(b.le(at + 8, 4), b.le(at + 12, 4));
        }
        at += size;
    }
    return std::max(end, at);
}
inline std::uint64_t elf_size(const code_detail::Bytes& b)
{
    const bool wide = b.le(4, 1) == 2;
    if (b.be(0, 4) != 0x7F454C46u || b.le(5, 1) != 1 || (!wide && b.le(4, 1) != 1) || !b.has(0, wide ? 64 : 52))
        return 0;
    std::uint64_t end = wide ? 64 : 52;
    const auto reach = [&](std::uint64_t offset, std::uint64_t size) { end = std::max(end, std::min(offset, b.size()) + std::min(size, b.size())); };
    const std::uint64_t parts = wide ? b.le(0x20, 8) : b.le(0x1C, 4), part = wide ? b.le(0x36, 2) : b.le(0x2A, 2), part_count = wide ? b.le(0x38, 2) : b.le(0x2C, 2);
    for (std::uint64_t i = 0; i < part_count && b.has(parts + i * part, wide ? 56 : 32); ++i) {
        const std::uint64_t p = parts + i * part;
        reach(wide ? b.le(p + 8, 8) : b.le(p + 4, 4), wide ? b.le(p + 32, 8) : b.le(p + 16, 4));
    }
    const std::uint64_t table = wide ? b.le(0x28, 8) : b.le(0x20, 4), entry = wide ? b.le(0x3A, 2) : b.le(0x2E, 2), count = wide ? b.le(0x3C, 2) : b.le(0x30, 2);
    reach(table, entry * count);
    for (std::uint64_t i = 0; i < count && b.has(table + i * entry, wide ? 64 : 40); ++i) {
        const std::uint64_t s = table + i * entry;
        constexpr std::uint64_t kNoBits = 8;
        if (b.le(s + 4, 4) != kNoBits)
            reach(wide ? b.le(s + 0x18, 8) : b.le(s + 0x10, 4), wide ? b.le(s + 0x20, 8) : b.le(s + 0x14, 4));
    }
    return end;
}
inline std::uint64_t pe_size(const code_detail::Bytes& b)
{
    const std::uint64_t header = b.le(0x3C, 4);
    if (b.le(0, 2) != 0x5A4D || !b.has(0, 64) || !b.has(header, 24) || b.be(header, 4) != 0x50450000u)
        return 0;
    const std::uint64_t count = b.le(header + 6, 2), table = header + 24 + b.le(header + 20, 2);
    std::uint64_t end = table + count * 40;
    for (std::uint64_t i = 0; i < count && b.has(table + i * 40, 40); ++i)
        end = std::max(end, b.le(table + i * 40 + 20, 4) + b.le(table + i * 40 + 16, 4));
    return end;
}
inline std::uint64_t ecoff_size(const code_detail::Bytes& b)
{
    constexpr std::uint64_t kAlpha = 0x183, kHeader = 24, kOptional = 80, kSection = 64;
    const std::uint64_t count = b.le(2, 2), layout = b.le(kHeader, 2);
    if (b.le(0, 2) != kAlpha || count == 0 || count > 256 || b.le(20, 2) != kOptional || (layout != 0x107 && layout != 0x108 && layout != 0x10B) ||
        !b.has(kHeader + kOptional, count * kSection))
        return 0;
    std::uint64_t end = kHeader + kOptional + count * kSection;
    for (std::uint64_t i = 0; i < count; ++i) {
        const std::uint64_t s = kHeader + kOptional + i * kSection;
        if (b.le(s, 1) != '.')
            return 0;
        if (const std::uint64_t offset = b.le(s + 32, 8); offset != 0)
            end = std::max(end, std::min(offset, b.size()) + std::min(b.le(s + 24, 8), b.size()));
    }
    return end;
}

}  // namespace program_files_detail

// The programs of `input`, in order, none inside another.
inline std::vector<ProgramFile> find_programs(std::span<const std::uint8_t> input)
{
    using namespace program_files_detail;
    std::vector<ProgramFile> found;
    const std::uint8_t* const p = input.data();
    // The first two bytes of every format; most stretches hold none of them.
    const auto starts = [&](std::size_t i) {
        return static_cast<std::uint8_t>(((p[i] == 0xCF || p[i] == 0xCE) & (p[i + 1] == 0xFA)) | ((p[i] == 0x7F) & (p[i + 1] == 0x45)) |
                                         ((p[i] == 0x4D) & (p[i + 1] == 0x5A)) | ((p[i] == 0x83) & (p[i + 1] == 0x01)));
    };
    constexpr std::size_t kGlance = 64, kLeast = 64;
    for (std::size_t at = 0; input.size() - at > kLeast;) {
        const std::size_t end = std::min(at + kGlance, input.size() - 1);
        std::uint8_t any = 0;
        for (std::size_t i = at; i < end; ++i)
            any |= starts(i);
        std::size_t next = end;
        for (std::size_t i = at; any != 0 && i < end; ++i) {
            if (starts(i) == 0)
                continue;
            const code_detail::Bytes b(input.subspan(i));
            ProgramFormat format = ProgramFormat::kMachO;
            std::uint64_t size = mach_o_size(b);
            const auto otherwise = [&](ProgramFormat f, std::uint64_t (*size_of)(const code_detail::Bytes&)) {
                if (size == 0) {
                    format = f;
                    size = size_of(b);
                }
            };
            otherwise(ProgramFormat::kElf, elf_size);
            otherwise(ProgramFormat::kPe, pe_size);
            otherwise(ProgramFormat::kEcoff, ecoff_size);
            if (size != 0) {
                next = i + static_cast<std::size_t>(std::min<std::uint64_t>(size, input.size() - i));
                found.push_back({{i, next}, format});
                break;
            }
        }
        at = next;
    }
    return found;
}

}  // namespace flz::detail
