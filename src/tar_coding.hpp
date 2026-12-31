#pragma once

// The files of a tar archive in an order that packs smaller. An archive of
// sources holds programs, headers, manuals, web pages, scripts and pictures as
// the folders of its author have them, mixed; a coder that learns as it goes
// does better where files of one kind follow each other, and where kinds that
// share their words are neighbours.
//
// The transform finds the archive by its headers: blocks of 512 bytes, each
// header with the sum of its bytes and the size of the file whose blocks
// follow it. A header that only describes the next file (a long name, a list
// of properties) stays with that file. Files are grouped by the ending of
// their names; a group that is small or has one file only joins the files
// without an ending, and endings that are numbers, as those of manual pages,
// are one. The first group is the one with the most words; after each group
// comes the one that shares the most words with it. Within a group the files
// keep their order.
//
// Unpacking reads the archive in its new order, finds the files by the same
// headers, and puts each back: the table says the group of every file in the
// order of the archive.
//
// The table of the transform, after the region table: a varint with the bytes
// before the first header, a varint with the number of files, a byte with the
// number of groups (2 to kMostGroups), a varint with the size of the code of
// the groups, and the code: for each file, a decision whether its group is
// that of the file before, and if not, the number of the group in six
// decisions, each from what was coded after the same group before. Then the
// packed stream of the archive in its new order, with its own byte 0, which
// may hold any table but that of another archive, of an H.264 video or of ZIP
// members. DESIGN.md describes it, "Files of an archive (kind 37)".

#include <algorithm>
#include <array>
#include <bit>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <optional>
#include <span>
#include <string>
#include <utility>
#include <vector>

#include "code_filter.hpp"
#include "model.hpp"

namespace flz::detail {
namespace tar_detail {

inline constexpr std::size_t kBlock = 512, kLeastFiles = 16, kMostGroups = 64;
inline constexpr std::uint64_t kLeastGroup = 16384;  // bytes of a group of its own
inline constexpr std::size_t kMostHeaders = 8;       // that one file may have
inline constexpr int kGroupBits = 6;

// A number of a header: octal digits after spaces, up to a space or a zero byte; nothing for anything else.
inline std::optional<std::uint64_t> octal(std::span<const std::uint8_t> field)
{
    std::size_t i = 0;
    while (i < field.size() && field[i] == ' ')
        ++i;
    std::uint64_t v = 0;
    std::size_t digits = 0;
    for (; i < field.size() && field[i] >= '0' && field[i] <= '7'; ++i, ++digits)
        v = v * 8 + (field[i] - '0');
    if (digits == 0 || (i < field.size() && field[i] != ' ' && field[i] != 0))
        return std::nullopt;
    return v;
}

struct File {
    std::size_t begin = 0, end = 0;  // with its headers and the padding
    std::size_t data = 0, size = 0;  // of its contents
    std::size_t header = 0;          // the last one, its own
    std::size_t long_name = 0;       // where a header before says the name; 0: nowhere
};

// The file whose first header stands at `at`; nothing where there is none.
inline std::optional<File> file_at(std::span<const std::uint8_t> in, std::size_t at)
{
    File f;
    f.begin = at;
    for (std::size_t n = 0; n < kMostHeaders; ++n) {
        if (at > in.size() || in.size() - at < kBlock)
            return std::nullopt;
        const std::span<const std::uint8_t> h = in.subspan(at, kBlock);
        const auto sum = octal(h.subspan(148, 8)), size = octal(h.subspan(124, 12));
        std::uint64_t is = 8 * std::uint64_t{' '};
        for (std::size_t i = 0; i < kBlock; ++i)
            is += i >= 148 && i < 156 ? 0u : h[i];
        if (!sum || !size || *sum != is || h[0] == 0)
            return std::nullopt;
        const std::uint8_t type = h[156];
        // Links, devices and folders have no contents, whatever the size says.
        const std::uint64_t held = type >= '1' && type <= '6' ? 0 : *size;
        if (held > in.size() - at - kBlock)
            return std::nullopt;
        f.header = at;
        f.data = at + kBlock;
        f.size = static_cast<std::size_t>(held);
        const std::size_t padded = (f.size + kBlock - 1) / kBlock * kBlock;
        if (padded > in.size() - at - kBlock)
            return std::nullopt;
        at = f.end = f.data + padded;
        if (type == 'L')
            f.long_name = f.data;
        if (type != 'L' && type != 'K' && type != 'x' && type != 'g')
            return f;
    }
    return std::nullopt;
}

// The files from `at` on, one after the other, `most` at the most.
inline std::vector<File> files_from(std::span<const std::uint8_t> in, std::size_t at, std::size_t most)
{
    std::vector<File> files;
    while (files.size() < most) {
        const std::optional<File> f = file_at(in, at);
        if (!f)
            break;
        files.push_back(*f);
        at = f->end;
    }
    return files;
}

// What the names of a kind of files end with, in small letters: "#" for a
// number, "/" for a folder, nothing where there is no ending.
inline std::string ending(std::span<const std::uint8_t> in, const File& f)
{
    const std::span<const std::uint8_t> field = f.long_name != 0 ? in.subspan(f.long_name, std::min<std::size_t>(in.size() - f.long_name, 4096)) : in.subspan(f.header, 100);
    std::string name;
    for (const std::uint8_t c : field) {
        if (c == 0)
            break;
        name.push_back(static_cast<char>(c >= 'A' && c <= 'Z' ? c + 32 : c));
    }
    if (name.ends_with('/'))
        return "/";
    if (const std::size_t slash = name.rfind('/'); slash != std::string::npos)
        name.erase(0, slash + 1);
    const std::size_t dot = name.rfind('.');
    if (dot == std::string::npos || dot == 0 || name.size() - dot > 9)
        return "";
    name.erase(0, dot + 1);
    return std::all_of(name.begin(), name.end(), [](char c) { return c >= '0' && c <= '9'; }) ? "#" : name;
}

// The words of a group: a bit for each of them, by its hash, that came twice at least.
class Words {
public:
    void add(std::span<const std::uint8_t> text)
    {
        std::uint32_t h = 0;
        std::size_t length = 0;
        for (const std::uint8_t c : text) {
            if ((c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || c == '_') {
                h = (h + c + 1) * 0x9E3779B1u;
                h ^= h >> 15;
                ++length;
                continue;
            }
            if (length >= 4) {
                const std::size_t k = h * 0xD6E8FEB8u >> (32 - kBits);
                const std::uint64_t bit = std::uint64_t{1} << (k % 64);
                twice_[k / 64] |= once_[k / 64] & bit;
                once_[k / 64] |= bit;
            }
            h = 0;
            length = 0;
        }
    }
    std::uint64_t count() const { return shared(*this); }
    std::uint64_t shared(const Words& other) const
    {
        std::uint64_t n = 0;
        for (std::size_t k = 0; k < twice_.size(); ++k)
            n += static_cast<std::uint64_t>(std::popcount(twice_[k] & other.twice_[k]));
        return n;
    }

private:
    static constexpr int kBits = 16;
    std::array<std::uint64_t, (std::size_t{1} << kBits) / 64> once_{}, twice_{};
};

// A decision that learns how often it is a 1.
struct Learned {
    int p = kProbabilityOne / 2;
    template <class Coder> int code(Coder& coder, int bit)
    {
        bit = coder.bit(bit, std::clamp(p, kProbabilityOne / 64, kProbabilityOne - kProbabilityOne / 64));
        p += ((bit != 0 ? kProbabilityOne : 0) - p) / 8;
        return bit;
    }
};

// The groups of all files, coded or read through `coder`.
template <class Coder> bool code_groups(Coder& coder, std::vector<std::uint8_t>& groups, std::size_t count)
{
    std::array<Learned, kMostGroups> same{};
    std::vector<std::array<Learned, std::size_t{1} << kGroupBits>> other(kMostGroups);
    std::size_t before = 0;
    for (std::uint8_t& g : groups) {
        if (same[before].code(coder, g == before ? 1 : 0) == 0) {
            std::size_t node = 1;
            for (int b = kGroupBits - 1; b >= 0; --b)
                node = node * 2 + static_cast<std::size_t>(other[before][node].code(coder, g >> b & 1));
            before = node - (std::size_t{1} << kGroupBits);
        }
        if (before >= count)
            return false;
        g = static_cast<std::uint8_t>(before);
    }
    return true;
}

}  // namespace tar_detail

struct TarTable {
    std::uint64_t front = 0;           // bytes before the first file
    std::size_t count = 0;             // of groups
    std::vector<std::uint8_t> groups;  // of each file, in the order of the archive
};

struct TarTransform {
    TarTable table;
    std::vector<std::uint8_t> transformed;  // empty where nothing is gained
};

// Finds the archive in `in`, which starts with it or holds a header with the
// mark of the later formats, and sorts its files.
inline TarTransform sort_tar(std::span<const std::uint8_t> in)
{
    using namespace tar_detail;
    TarTransform t;
    std::size_t front = 0;
    std::vector<File> files = files_from(in, 0, in.size());
    if (files.size() < kLeastFiles) {
        constexpr std::string_view kMark = "ustar";
        const auto found = std::search(in.begin(), in.end(), kMark.begin(), kMark.end());
        if (found == in.end() || found - in.begin() < 257)
            return t;
        front = static_cast<std::size_t>(found - in.begin()) - 257;
        files = files_from(in, front, in.size());
        if (files.size() < kLeastFiles)
            return t;
    }
    struct Group {
        std::string name;
        std::uint64_t bytes = 0;
        std::size_t files = 0;
        int rank = -1;
        Words words;
    };
    std::vector<Group> groups(1);  // the first one has the files without an ending
    std::vector<std::size_t> of(files.size());
    for (std::size_t i = 0; i < files.size(); ++i) {
        const std::string name = ending(in, files[i]);
        std::size_t g = 0;
        while (g < groups.size() && groups[g].name != name)
            ++g;
        if (g == groups.size()) {
            groups.emplace_back();
            groups.back().name = name;
        }
        of[i] = g;
        groups[g].bytes += files[i].end - files[i].begin;
        ++groups[g].files;
    }
    // The largest ones stay; all others are one.
    std::vector<std::size_t> by_size(groups.size() - 1);
    for (std::size_t g = 1; g < groups.size(); ++g)
        by_size[g - 1] = g;
    std::stable_sort(by_size.begin(), by_size.end(), [&](std::size_t a, std::size_t b) { return groups[a].bytes > groups[b].bytes; });
    std::vector<std::size_t> left{0};
    for (const std::size_t g : by_size)
        if (left.size() < kMostGroups && groups[g].files > 1 && groups[g].bytes >= kLeastGroup)
            left.push_back(g);
    for (std::size_t i = 0; i < files.size(); ++i) {
        if (std::find(left.begin(), left.end(), of[i]) == left.end())
            of[i] = 0;
        constexpr std::size_t kMostRead = 200000;
        groups[of[i]].words.add(in.subspan(files[i].begin, std::min(files[i].end - files[i].begin, kMostRead)));
    }
    if (left.size() < 2)
        return t;
    // Which comes after the group `before`; the first one shares the most with itself.
    int rank = 0;
    for (const Words* before = nullptr; !left.empty();) {
        std::size_t best = 0;
        std::uint64_t most = 0, of_best = 1;
        for (std::size_t k = 0; k < left.size(); ++k) {
            const Words& w = groups[left[k]].words;
            const std::uint64_t shared = before != nullptr ? w.shared(*before) : w.count(), all = before != nullptr ? std::min(w.count(), before->count()) + 50 : 1;
            if (shared * of_best > most * all) {
                best = k;
                most = shared;
                of_best = all;
            }
        }
        Group& g = groups[left[best]];
        g.rank = rank++;
        before = &g.words;
        left.erase(left.begin() + static_cast<std::ptrdiff_t>(best));
    }
    t.table.front = front;
    t.table.count = static_cast<std::size_t>(rank);
    for (const std::size_t g : of)
        t.table.groups.push_back(static_cast<std::uint8_t>(groups[g].rank));
    if (std::is_sorted(t.table.groups.begin(), t.table.groups.end()))
        return t;
    t.transformed.reserve(in.size());
    const auto copy = [&](std::size_t from, std::size_t to) {
        t.transformed.insert(t.transformed.end(), in.begin() + static_cast<std::ptrdiff_t>(from), in.begin() + static_cast<std::ptrdiff_t>(to));
    };
    copy(0, front);
    for (std::size_t r = 0; r < t.table.count; ++r)
        for (std::size_t i = 0; i < files.size(); ++i)
            if (t.table.groups[i] == r)
                copy(files[i].begin, files[i].end);
    copy(files.back().end, in.size());
    return t;
}

inline void write_tar_table(std::vector<std::uint8_t>& out, const TarTable& t)
{
    write_varint(out, t.front);
    write_varint(out, t.groups.size());
    out.push_back(static_cast<std::uint8_t>(t.count));
    RangeEncoder coder;
    std::vector<std::uint8_t> groups = t.groups;
    tar_detail::code_groups(coder, groups, t.count);
    const std::vector<std::uint8_t> code = coder.finish();
    write_varint(out, code.size());
    out.insert(out.end(), code.begin(), code.end());
}

inline bool read_tar_table(std::span<const std::uint8_t> packed, std::size_t& at, std::uint64_t output_size, TarTable& t)
{
    std::uint64_t files = 0, size = 0;
    if (!read_varint(packed, at, t.front) || t.front > output_size || !read_varint(packed, at, files) || files < 2 || files > (output_size - t.front) / tar_detail::kBlock ||
        at >= packed.size())
        return false;
    t.count = packed[at++];
    if (t.count < 2 || t.count > tar_detail::kMostGroups || !read_varint(packed, at, size) || size > packed.size() - at)
        return false;
    RangeDecoder coder(packed.subspan(at, static_cast<std::size_t>(size)));
    at += static_cast<std::size_t>(size);
    t.groups.assign(static_cast<std::size_t>(files), 0);
    return tar_detail::code_groups(coder, t.groups, t.count) && coder.overrun() == 0;
}

// Puts the files of `sorted` back in the order of the archive; false where they are not those of the table.
inline bool restore_tar(const TarTable& t, std::span<const std::uint8_t> sorted, std::span<std::uint8_t> output)
{
    using namespace tar_detail;
    if (sorted.size() != output.size() || t.front > sorted.size())
        return false;
    const std::vector<File> files = files_from(sorted, static_cast<std::size_t>(t.front), t.groups.size());
    if (files.size() != t.groups.size())
        return false;
    std::vector<std::size_t> next(t.count + 1);  // the first file of each group
    for (const std::uint8_t g : t.groups)
        ++next[g + std::size_t{1}];
    for (std::size_t g = 1; g < next.size(); ++g)
        next[g] += next[g - 1];
    std::size_t to = static_cast<std::size_t>(t.front);
    std::copy_n(sorted.begin(), to, output.begin());
    for (const std::uint8_t g : t.groups) {
        const File& f = files[next[g]++];
        std::copy(sorted.begin() + static_cast<std::ptrdiff_t>(f.begin), sorted.begin() + static_cast<std::ptrdiff_t>(f.end), output.begin() + static_cast<std::ptrdiff_t>(to));
        to += f.end - f.begin;
    }
    std::copy(sorted.begin() + static_cast<std::ptrdiff_t>(to), sorted.end(), output.begin() + static_cast<std::ptrdiff_t>(to));
    return true;
}

}  // namespace flz::detail
