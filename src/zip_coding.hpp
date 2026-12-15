// Lossless coding of the deflate members of ZIP files (zip archives, Java and
// Android packages, Office and OpenDocument files, EPUB books, Python wheels,
// browser extensions and others) and of gzip files. The deflate data of each
// member is replaced in the input by the bytes it decompresses into, and the
// input so transformed is packed like any other: text, source code,
// executables, PDF documents (pdf_coding.hpp) and pictures in it through
// their own coding. Unpacking writes each member's deflate data again byte for
// byte from its decompressed bytes, by the deflate coder of
// deflate_coding.hpp, which keeps what a replay of zlib does not predict.
//
// Members taken: the deflate data after each ZIP local file header (the
// signature "PK\3\4", deflate as the method, no encryption) and after each
// gzip member header (1F 8B 08 with valid flags, extra flags and system),
// wherever they are in the input: a ZIP file joined to a program, inside a
// tar file or inside a ZIP member that is stored. A member's data ends where
// its last deflate block ends, so the sizes in its headers are not needed.
// A member is taken when the deflate coder writes it back exactly and its
// code is small next to its bytes, unless its deflate data is one stored
// block, which holds the bytes as they are. After the deflate data of a gzip
// member, the CRC-32 and the size of the decompressed bytes are written again
// too, when they are those. Members of one file mostly come from the same
// encoder, so the replays that the longest members take are tried first on
// the others. Members inside members (a ZIP file packed inside another, a
// Java package inside an Android library) are taken by the transform of the
// transformed input, which looks for members only inside the members
// decompressed; at most kMaxZipLayers transforms nest.
//
// Table, after a code region table whose one region, of kind kZip, covers the
// whole input: a varint with the size of the transformed input, a varint with
// the number of members taken, then per member in order:
//   - a varint with the number of bytes kept as they are between the end of
//     the previous member (or the start) and the member's deflate data;
//   - a varint with the number of bytes it decompresses into;
//   - a flags byte (kSameReplay: the deflate code names the previous
//     member's replay; kGzipTrailer: the CRC-32 and the size of the
//     decompressed bytes, least significant byte first, follow the deflate
//     data and are written again);
//   - a varint with the size of the deflate code and the code, without its
//     first two bytes (the replay) if kSameReplay.
// Then the packed stream of the transformed input, with its own byte 0; it
// may itself be a stream with such a table, for the members inside members.
#pragma once

#include <algorithm>
#include <array>
#include <cstdint>
#include <cstring>
#include <new>
#include <span>
#include <vector>

#include "code_filter.hpp"
#include "deflate_coding.hpp"
#include "pdf_coding.hpp"
#include "png_coding.hpp"
#include "sensor_coding.hpp"

namespace flz::detail {

namespace zip_detail {

inline constexpr std::uint8_t kSameReplay = 1, kGzipTrailer = 2;
inline constexpr std::uint8_t kKnownFlags = kSameReplay | kGzipTrailer;

// The most bytes one member may decompress into.
inline constexpr std::size_t kMaxMemberBytes = std::size_t{1} << 30;

// The most transforms that nest: the members of a file, the members inside
// those, and the members inside those.
inline constexpr int kMaxZipLayers = 3;

// The window of the deflate data of ZIP and gzip members, whose headers do
// not give one: zlib's largest.
inline constexpr std::uint8_t kWindow = 15;

inline std::uint16_t le16(const std::uint8_t* p) { return static_cast<std::uint16_t>(p[0] | p[1] << 8); }

inline std::uint32_t le32(const std::uint8_t* p)
{
    return std::uint32_t{p[0]} | std::uint32_t{p[1]} << 8 | std::uint32_t{p[2]} << 16 | std::uint32_t{p[3]} << 24;
}

inline void put_le32(std::vector<std::uint8_t>& out, std::uint32_t v)
{
    for (int i = 0; i < 4; ++i)
        out.push_back(static_cast<std::uint8_t>(v >> (8 * i)));
}

// Where the deflate data of a member may start, and the level hint of its
// header (0 fastest to 3 best, as in a zlib header).
struct Start {
    std::size_t at = 0;
    int hint = 2;
    bool gzip = false;
};

// The start of the deflate data after a ZIP local file header at `p`, if the
// header names deflate without encryption.
inline bool zip_start(std::span<const std::uint8_t> d, std::size_t p, Start& s)
{
    if (d.size() - p < 30)
        return false;
    const std::uint16_t flags = le16(&d[p + 6]), method = le16(&d[p + 8]);
    if (method != 8 || (flags & 1) != 0)
        return false;
    const std::size_t data = p + 30 + le16(&d[p + 26]) + le16(&d[p + 28]);
    if (data >= d.size())
        return false;
    // Bits 1 and 2 of the flags: normal, maximum, fast, super fast.
    static constexpr std::array<int, 4> kHint = {2, 3, 1, 0};
    s = {data, kHint[(flags >> 1) & 3], false};
    return true;
}

// The start of the deflate data after a gzip member header at `p`, if the
// header is a valid one.
inline bool gzip_start(std::span<const std::uint8_t> d, std::size_t p, Start& s)
{
    if (d.size() - p < 18)
        return false;
    const std::uint8_t flg = d[p + 3], xfl = d[p + 8], os = d[p + 9];
    if ((flg & 0xE0) != 0 || (xfl != 0 && xfl != 2 && xfl != 4) || (os > 13 && os != 255))
        return false;
    std::size_t q = p + 10;
    if ((flg & 4) != 0) {
        if (d.size() - q < 2)
            return false;
        q += 2 + le16(&d[q]);
    }
    for (const std::uint8_t field : {std::uint8_t{8}, std::uint8_t{16}})  // name, comment
        if ((flg & field) != 0) {
            while (q < d.size() && d[q] != 0)
                ++q;
            ++q;
        }
    if ((flg & 2) != 0)
        q += 2;
    if (q >= d.size())
        return false;
    s = {q, xfl == 2 ? 3 : xfl == 4 ? 0 : 2, true};
    return true;
}

// Where the deflate data of members may start, in order.
inline std::vector<Start> member_starts_of(std::span<const std::uint8_t> d)
{
    std::vector<Start> out;
    if (d.size() < 18)
        return out;
    for (std::size_t p = 0; p + 4 <= d.size(); ++p) {
        const std::uint8_t b = d[p];
        Start s;
        if (b == 'P' && d[p + 1] == 'K' && d[p + 2] == 3 && d[p + 3] == 4) {
            if (zip_start(d, p, s))
                out.push_back(s);
        } else if (b == 0x1F && d[p + 1] == 0x8B && d[p + 2] == 8) {
            if (gzip_start(d, p, s))
                out.push_back(s);
        }
    }
    return out;
}

}  // namespace zip_detail

// A member taken: where its deflate data starts in the input, how many bytes
// it takes there (the deflate data, and the gzip trailer when it is written
// again), how many bytes it decompresses into, and its deflate code.
struct ZipMember {
    std::size_t offset = 0, stored = 0, decoded = 0;
    bool trailer = false;
    std::vector<std::uint8_t> code;
};

// A range of bytes: its start and its end.
struct ZipRange {
    std::size_t start = 0, end = 0;
};

// An input with its deflate members decompressed in place.
struct ZipTransform {
    std::vector<ZipMember> members;
    std::vector<std::uint8_t> transformed;
    std::vector<std::uint64_t> member_starts;  // those of the input, moved into the transformed input
    std::vector<ZipRange> decompressed;        // where the members' decompressed bytes are in the transformed input
};

// The deflate members of ZIP and gzip files in `data` (see the top of this
// file), coded on all threads, and the input with them decompressed in place;
// no members when none is taken. A member is not taken across one of
// `member_starts` (the starts of files joined into `data`, in order). With
// `within` (ranges in order, none overlapping), only members whose deflate
// data lies wholly inside one of the ranges are taken.
inline ZipTransform transform_zip(std::span<const std::uint8_t> data, const std::vector<std::uint64_t>& member_starts,
                                  const std::vector<ZipRange>* within = nullptr)
{
    using namespace zip_detail;
    using deflate_detail::Replay;
    ZipTransform out;
    std::vector<Start> starts = member_starts_of(data);
    // The end of the range that holds each start; starts outside the ranges
    // are dropped.
    std::vector<std::size_t> range_ends;
    if (within) {
        std::vector<Start> inside;
        std::size_t r = 0;
        for (const Start& s : starts) {
            while (r < within->size() && (*within)[r].end <= s.at)
                ++r;
            if (r < within->size() && (*within)[r].start <= s.at) {
                inside.push_back(s);
                range_ends.push_back((*within)[r].end);
            }
        }
        starts = std::move(inside);
    }
    if (starts.empty())
        return out;
    // Where the deflate data of start i must end at the latest: the end of
    // the file joined into `data` that holds it, or of its range.
    const auto end_of = [&](std::size_t i) {
        const std::size_t p = starts[i].at;
        const auto it = std::upper_bound(member_starts.begin(), member_starts.end(), std::uint64_t{p});
        const std::size_t file_end = it == member_starts.end() ? data.size() : static_cast<std::size_t>(*it);
        return within ? std::min(file_end, range_ends[i]) : file_end;
    };
    std::vector<ZipMember> found(starts.size());
    std::vector<std::vector<std::uint8_t>> raws(starts.size());
    // Codes member i, trying the replays in `first` before the others; a
    // member not taken keeps no code.
    const auto code_one = [&](std::size_t i, std::span<const Replay> first) {
        ZipMember& m = found[i];
        const std::size_t p = starts[i].at, end = end_of(i);
        // One stored block (final, type 0) holds the member's bytes as they
        // are: decompressed, they would cost their code and gain nothing.
        if ((data[p] & 7) == 1)
            return;
        std::size_t size = 0;
        std::vector<std::uint8_t> raw, code;
        try {
            code = encode_deflate(data.subspan(p, end - p), kWindow, starts[i].hint, raw, size, kMaxMemberBytes, first);
        } catch (const std::bad_alloc&) {
            return;
        }
        if (code.empty() || raw.empty())
            return;
        // The code and the table entry must be small next to the bytes they
        // stand for, which pack little as they are.
        bool trailer = false;
        if (starts[i].gzip && end - p - size >= 8) {
            const std::uint8_t* t = data.data() + p + size;
            trailer = le32(t) == png_detail::crc32(0, raw) && le32(t + 4) == static_cast<std::uint32_t>(raw.size());
        }
        if ((code.size() + 6) * 8 > size)
            return;
        m.offset = p;
        m.stored = size + (trailer ? 8 : 0);
        m.decoded = raw.size();
        m.trailer = trailer;
        m.code = std::move(code);
        raws[i] = std::move(raw);
    };
    // The longest members, by the distance to the next start, are coded
    // first, side by side, trying every replay; the others try the replays
    // so found first, those that took the most bytes before the others, and
    // are coded side by side, the longest first.
    constexpr std::size_t kProbes = 4;
    std::vector<std::size_t> order(starts.size());
    for (std::size_t i = 0; i < order.size(); ++i)
        order[i] = i;
    const auto span_of = [&](std::size_t i) { return (i + 1 < starts.size() ? starts[i + 1].at : data.size()) - starts[i].at; };
    std::stable_sort(order.begin(), order.end(), [&](std::size_t a, std::size_t b) { return span_of(a) > span_of(b); });
    const std::size_t probes = std::min(kProbes, order.size());
    sensor_detail::for_each_band(probes, [&](std::size_t n) { code_one(order[n], {}); });
    std::vector<std::pair<std::uint64_t, Replay>> used;
    for (std::size_t n = 0; n < probes; ++n) {
        const ZipMember& m = found[order[n]];
        if (m.code.empty())
            continue;
        const Replay r = deflate_replay(m.code);
        const auto same = [&](const auto& u) {
            return u.second.level == r.level && u.second.memory == r.memory && u.second.window == r.window && u.second.strategy == r.strategy;
        };
        const auto it = std::find_if(used.begin(), used.end(), same);
        if (it == used.end())
            used.push_back({m.decoded, r});
        else
            it->first += m.decoded;
    }
    std::stable_sort(used.begin(), used.end(), [](const auto& a, const auto& b) { return a.first > b.first; });
    std::vector<Replay> replays;
    for (const auto& u : used)
        replays.push_back(u.second);
    if (order.size() > probes)
        sensor_detail::for_each_band(order.size() - probes, [&](std::size_t n) { code_one(order[probes + n], replays); });
    // The members in order, none overlapping the one before, as long as the
    // transformed input stays within its limit.
    std::uint64_t transformed = data.size();
    std::size_t end = 0;
    std::vector<std::size_t> kept;
    for (std::size_t i = 0; i < found.size(); ++i) {
        const ZipMember& m = found[i];
        if (m.code.empty() || m.offset < end)
            continue;
        const std::uint64_t grown = transformed - m.stored + m.decoded;
        if (grown > pdf_detail::max_transformed(data.size()))
            continue;
        transformed = grown;
        end = m.offset + m.stored;
        kept.push_back(i);
    }
    if (kept.empty())
        return out;
    out.transformed.reserve(static_cast<std::size_t>(transformed));
    std::size_t at = 0;
    for (const std::size_t i : kept) {
        out.transformed.insert(out.transformed.end(), data.begin() + static_cast<std::ptrdiff_t>(at),
                               data.begin() + static_cast<std::ptrdiff_t>(found[i].offset));
        out.decompressed.push_back({out.transformed.size(), out.transformed.size() + raws[i].size()});
        out.transformed.insert(out.transformed.end(), raws[i].begin(), raws[i].end());
        raws[i] = {};
        at = found[i].offset + found[i].stored;
        out.members.push_back(std::move(found[i]));
    }
    out.transformed.insert(out.transformed.end(), data.begin() + static_cast<std::ptrdiff_t>(at), data.end());
    // A file start moves by how much the members before it grew.
    std::size_t k = 0;
    std::uint64_t grown = 0, shrunk = 0;
    for (const std::uint64_t start : member_starts) {
        for (; k < out.members.size() && out.members[k].offset < start; ++k) {
            grown += out.members[k].decoded;
            shrunk += out.members[k].stored;
        }
        out.member_starts.push_back(start + grown - shrunk);
    }
    return out;
}

// Writes the table of `t` (see the top of this file) after the bytes in `out`.
inline void write_zip_table(std::vector<std::uint8_t>& out, const ZipTransform& t)
{
    using namespace zip_detail;
    write_varint(out, t.transformed.size());
    write_varint(out, t.members.size());
    std::size_t end = 0;
    const ZipMember* previous = nullptr;
    for (const ZipMember& m : t.members) {
        write_varint(out, m.offset - end);
        end = m.offset + m.stored;
        write_varint(out, m.decoded);
        std::uint8_t flags = 0;
        if (previous && std::equal(m.code.begin(), m.code.begin() + 2, previous->code.begin()))
            flags |= kSameReplay;
        if (m.trailer)
            flags |= kGzipTrailer;
        out.push_back(flags);
        const std::size_t skip = (flags & kSameReplay) != 0 ? 2 : 0;
        write_varint(out, m.code.size() - skip);
        out.insert(out.end(), m.code.begin() + static_cast<std::ptrdiff_t>(skip), m.code.end());
        previous = &m;
    }
}

// A member of a table: where its decompressed bytes start in the transformed
// input and how many they are, whether the gzip trailer follows its deflate
// data, and its deflate code, the replay included.
struct ZipEntry {
    std::size_t at = 0, decoded = 0;
    bool trailer = false;
    std::vector<std::uint8_t> code;
};

// Reads a table (see the top of this file) at `at` for an input of
// `output_size` bytes and moves `at` past it: the size of the transformed
// input to `transformed`, the members to `entries`. False for a table that is
// truncated or impossible.
inline bool read_zip_table(std::span<const std::uint8_t> in, std::size_t& at, std::uint64_t output_size, std::uint64_t& transformed,
                           std::vector<ZipEntry>& entries)
{
    using namespace zip_detail;
    std::uint64_t count = 0;
    if (!read_varint(in, at, transformed) || transformed == 0 || transformed > pdf_detail::max_transformed(output_size) ||
        !read_varint(in, at, count) || count == 0 || count > in.size() - at)
        return false;
    entries.clear();
    std::uint64_t t = 0;  // transformed bytes so far
    for (std::uint64_t k = 0; k < count; ++k) {
        ZipEntry e;
        std::uint64_t gap = 0, decoded = 0, code_size = 0;
        if (!read_varint(in, at, gap) || !read_varint(in, at, decoded) || decoded == 0 || gap > transformed - t ||
            decoded > transformed - t - gap || at >= in.size())
            return false;
        e.at = static_cast<std::size_t>(t + gap);
        e.decoded = static_cast<std::size_t>(decoded);
        t = e.at + e.decoded;
        const std::uint8_t flags = in[at++];
        if ((flags & ~kKnownFlags) != 0 || ((flags & kSameReplay) != 0 && entries.empty()))
            return false;
        e.trailer = (flags & kGzipTrailer) != 0;
        if (!read_varint(in, at, code_size) || code_size > in.size() - at)
            return false;
        if ((flags & kSameReplay) != 0)
            e.code.assign(entries.back().code.begin(), entries.back().code.begin() + 2);
        e.code.insert(e.code.end(), in.begin() + static_cast<std::ptrdiff_t>(at), in.begin() + static_cast<std::ptrdiff_t>(at + code_size));
        at += static_cast<std::size_t>(code_size);
        if (e.code.size() < 2)
            return false;
        entries.push_back(std::move(e));
    }
    return true;
}

// Writes into `out` the input whose transformed input is `t` and whose
// members are `entries`, writing the members' deflate data again on all
// threads, the longest first; false when they do not fit.
inline bool restore_zip(const std::vector<ZipEntry>& entries, std::span<const std::uint8_t> t, std::span<std::uint8_t> out)
{
    std::vector<std::vector<std::uint8_t>> deflated(entries.size());
    std::vector<char> written(entries.size(), 0);
    std::vector<std::size_t> order(entries.size());
    for (std::size_t i = 0; i < order.size(); ++i)
        order[i] = i;
    std::stable_sort(order.begin(), order.end(), [&](std::size_t a, std::size_t b) { return entries[a].decoded > entries[b].decoded; });
    sensor_detail::for_each_band(order.size(), [&](std::size_t n) {
        const std::size_t i = order[n];
        const ZipEntry& e = entries[i];
        if (e.at > t.size() || e.decoded > t.size() - e.at)
            return;
        const std::span<const std::uint8_t> raw = t.subspan(e.at, e.decoded);
        std::vector<std::uint8_t> d;
        if (!decode_deflate(e.code, raw, d))
            return;
        if (e.trailer) {
            zip_detail::put_le32(d, png_detail::crc32(0, raw));
            zip_detail::put_le32(d, static_cast<std::uint32_t>(raw.size()));
        }
        deflated[i] = std::move(d);
        written[i] = 1;
    });
    std::size_t from = 0, to = 0;
    for (std::size_t i = 0; i < entries.size(); ++i) {
        const ZipEntry& e = entries[i];
        if (written[i] == 0 || e.at < from)
            return false;
        const std::size_t kept = e.at - from;
        if (out.size() - to < kept || out.size() - to - kept < deflated[i].size())
            return false;
        std::memcpy(out.data() + to, t.data() + from, kept);
        to += kept;
        std::memcpy(out.data() + to, deflated[i].data(), deflated[i].size());
        to += deflated[i].size();
        from = e.at + e.decoded;
        deflated[i] = {};
    }
    if (out.size() - to != t.size() - from)
        return false;
    std::memcpy(out.data() + to, t.data() + from, t.size() - from);
    return true;
}

}  // namespace flz::detail
