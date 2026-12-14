// Lossless coding of the zlib streams of PDF documents. The data of each
// stream compressed with the FlateDecode filter (a zlib header, deflate data,
// an Adler-32 check) is replaced in the input by the bytes it decompresses
// into, and the input so transformed is packed like any other: page content
// and other text, fonts, images, and JPEG images through their own model
// (jpeg_coding.hpp). Unpacking writes each stream's deflate data again byte
// for byte from its decompressed bytes, by the deflate coder of
// deflate_coding.hpp, which keeps what a replay of zlib does not predict.
//
// Streams taken: in an input with "%PDF-" in it, the data after each "stream"
// keyword (not part of "endstream") and its line end that starts with a zlib
// header (deflate, no preset dictionary), that the deflate coder writes back
// exactly, and whose deflate code is small next to its bytes; with a limit on
// how many times its size a stream may decompress into, which spares the time
// of packing data that deflate already packs very well. A stream ends
// with the 4 bytes of its Adler-32 check; what follows (a line end and
// "endstream") stays as it is. Streams of one document mostly come from the
// same encoder, so the replays that the longest streams take are tried first
// on the others.
//
// Table, after a code region table whose one region, of kind kPdf, covers the
// whole input: a varint with the size of the transformed input, a varint with
// the number of streams taken, then per stream in order:
//   - a varint with the number of bytes kept as they are between the end of
//     the previous stream (or the start) and the stream's zlib header;
//   - a varint with the number of bytes the stream decompresses into;
//   - a flags byte (kSameHeader: the zlib header is the previous stream's;
//     kOtherCheck: the Adler-32 check is not that of the decompressed bytes;
//     kSameReplay: the deflate code names the previous stream's replay);
//   - the zlib header's two bytes, unless kSameHeader;
//   - the Adler-32 check's four bytes, most significant first, if
//     kOtherCheck;
//   - a varint with the size of the deflate code and the code, without its
//     first two bytes (the replay) if kSameReplay.
// Then the packed stream of the transformed input, with its own byte 0.
#pragma once

#include <algorithm>
#include <array>
#include <cstdint>
#include <cstring>
#include <new>
#include <span>
#include <string_view>
#include <vector>

#include "code_filter.hpp"
#include "deflate_coding.hpp"
#include "png_coding.hpp"
#include "sensor_coding.hpp"

namespace flz::detail {

namespace pdf_detail {

inline constexpr std::uint8_t kSameHeader = 1, kOtherCheck = 2, kSameReplay = 4;
inline constexpr std::uint8_t kKnownFlags = kSameHeader | kOtherCheck | kSameReplay;

// The most bytes one stream may decompress into.
inline constexpr std::size_t kMaxStreamBytes = std::size_t{1} << 30;

// The fewest bytes a stream needs for its code (a few bytes at least) and its
// table entry to take no more than an eighth of them.
inline constexpr std::size_t kMinStreamBytes = 80;

// The most bytes the transformed input of an input of `size` bytes may hold.
constexpr std::uint64_t max_transformed(std::uint64_t size)
{
    return std::min<std::uint64_t>(0xFFFFFFFFu, 16 * size + (std::uint64_t{64} << 20));
}

// Where the zlib header of each stream may start: after "stream" and its line
// end (a carriage return, a line feed or both), past the first "%PDF-", where
// two bytes make a zlib header of deflate data without a preset dictionary,
// unless "endstream" follows too soon.
inline std::vector<std::size_t> stream_starts(std::span<const std::uint8_t> data)
{
    std::vector<std::size_t> starts;
    const std::string_view text(reinterpret_cast<const char*>(data.data()), data.size());
    const std::size_t pdf = text.find("%PDF-");
    if (pdf == std::string_view::npos)
        return starts;
    for (std::size_t at = text.find("stream", pdf); at != std::string_view::npos; at = text.find("stream", at + 6)) {
        if (at >= 3 && text.compare(at - 3, 3, "end") == 0)
            continue;
        std::size_t p = at + 6;
        if (p < data.size() && data[p] == '\r')
            ++p;
        if (p < data.size() && data[p] == '\n')
            ++p;
        if (p == at + 6 || data.size() - p < 2)
            continue;
        const std::uint8_t cmf = data[p], flg = data[p + 1];
        if ((cmf & 15) != 8 || (cmf >> 4) > 7 || (cmf * 256u + flg) % 31 != 0 || (flg & 32) != 0)
            continue;
        // A stream whose "endstream" comes within kMinStreamBytes is too
        // small for its code to pay.
        const std::size_t end = text.find("endstream", p);
        if (end != std::string_view::npos && end - p < kMinStreamBytes)
            continue;
        starts.push_back(p);
    }
    return starts;
}

}  // namespace pdf_detail

// A zlib stream taken: where its zlib header starts in the input, how many
// bytes it takes there (header, deflate data and check), its zlib header and
// check as stored, whether that check is the Adler-32 of the bytes it
// decompresses into, how many bytes those are, and its deflate code.
struct PdfStream {
    std::size_t offset = 0, stored = 0, decoded = 0;
    std::array<std::uint8_t, 2> header{};
    std::uint32_t check = 0;
    bool own_check = true;
    std::vector<std::uint8_t> code;
};

// An input with its zlib streams decompressed in place.
struct PdfTransform {
    std::vector<PdfStream> streams;
    std::vector<std::uint8_t> transformed;
    std::vector<std::uint64_t> member_starts;  // those of the input, moved into the transformed input
};

// The zlib streams of the PDF documents in `data` (see the top of this file),
// coded on all threads, and the input with them decompressed in place; no
// streams when none is taken. A stream is not taken across one of
// `member_starts` (the starts of files joined into `data`, in order), nor
// when it decompresses into `max_ratio` times its size or more.
inline PdfTransform transform_pdf(std::span<const std::uint8_t> data, const std::vector<std::uint64_t>& member_starts, std::size_t max_ratio)
{
    using namespace pdf_detail;
    using deflate_detail::Replay;
    PdfTransform out;
    const std::vector<std::size_t> starts = stream_starts(data);
    if (starts.empty())
        return out;
    std::vector<PdfStream> found(starts.size());
    std::vector<std::vector<std::uint8_t>> raws(starts.size());
    // Codes stream i, trying the replays in `first` before the others; a
    // stream not taken keeps no code.
    const auto code_one = [&](std::size_t i, std::span<const Replay> first) {
        PdfStream& s = found[i];
        const std::size_t p = starts[i];
        std::size_t size = 0;
        std::vector<std::uint8_t> raw, code;
        try {
            code = encode_deflate(data.subspan(p + 2), static_cast<std::uint8_t>((data[p] >> 4) + 8), data[p + 1] >> 6, raw, size,
                                  kMaxStreamBytes, first);
        } catch (const std::bad_alloc&) {
            return;
        }
        if (code.empty() || raw.empty() || data.size() - p - 2 - size < 4)
            return;
        // The code and the table entry must be small next to the bytes they
        // stand for, which pack little as they are.
        const std::size_t stored = 2 + size + 4;
        if ((code.size() + 6) * 8 > stored || raw.size() / stored >= max_ratio)
            return;
        s.offset = p;
        s.stored = stored;
        s.decoded = raw.size();
        s.header = {data[p], data[p + 1]};
        s.check = png_detail::be32(data.data() + p + 2 + size);
        s.own_check = s.check == png_detail::adler32(raw);
        s.code = std::move(code);
        raws[i] = std::move(raw);
    };
    // The longest streams of each window, by the distance to the next start,
    // are coded first, side by side, trying every replay; the others try the
    // replays so found first, those that took the most bytes before the
    // others, and are coded side by side, the longest first.
    constexpr std::size_t kProbes = 4;
    std::vector<std::size_t> order(starts.size());
    for (std::size_t i = 0; i < order.size(); ++i)
        order[i] = i;
    const auto span_of = [&](std::size_t i) { return (i + 1 < starts.size() ? starts[i + 1] : data.size()) - starts[i]; };
    std::stable_sort(order.begin(), order.end(), [&](std::size_t a, std::size_t b) { return span_of(a) > span_of(b); });
    std::array<std::size_t, 8> probed{};
    std::vector<std::size_t> probes, rest;
    for (const std::size_t i : order) {
        std::size_t& n = probed[data[starts[i]] >> 4];
        (n < kProbes ? probes : rest).push_back(i);
        ++n;
    }
    sensor_detail::for_each_band(probes.size(), [&](std::size_t n) { code_one(probes[n], {}); });
    std::vector<std::pair<std::uint64_t, Replay>> used;
    for (const std::size_t i : probes) {
        if (found[i].code.empty())
            continue;
        const Replay r = deflate_replay(found[i].code);
        const auto same = [&](const auto& u) {
            return u.second.level == r.level && u.second.memory == r.memory && u.second.window == r.window && u.second.strategy == r.strategy;
        };
        const auto it = std::find_if(used.begin(), used.end(), same);
        if (it == used.end())
            used.push_back({found[i].decoded, r});
        else
            it->first += found[i].decoded;
    }
    std::stable_sort(used.begin(), used.end(), [](const auto& a, const auto& b) { return a.first > b.first; });
    std::vector<Replay> replays;
    for (const auto& u : used)
        replays.push_back(u.second);
    if (!rest.empty())
        sensor_detail::for_each_band(rest.size(), [&](std::size_t n) { code_one(rest[n], replays); });
    // The streams in order, none overlapping the one before or a file start,
    // as long as the transformed input stays within its limit.
    std::uint64_t transformed = data.size();
    std::size_t end = 0, member = 0;
    std::vector<std::size_t> kept;
    for (std::size_t i = 0; i < found.size(); ++i) {
        const PdfStream& s = found[i];
        if (s.code.empty())
            continue;
        while (member < member_starts.size() && member_starts[member] <= s.offset)
            ++member;
        if (s.offset < end || (member < member_starts.size() && member_starts[member] < s.offset + s.stored))
            continue;
        const std::uint64_t grown = transformed - s.stored + s.decoded;
        if (grown > max_transformed(data.size()))
            continue;
        transformed = grown;
        end = s.offset + s.stored;
        kept.push_back(i);
    }
    if (kept.empty())
        return out;
    out.transformed.reserve(static_cast<std::size_t>(transformed));
    std::size_t at = 0;
    for (const std::size_t i : kept) {
        out.transformed.insert(out.transformed.end(), data.begin() + static_cast<std::ptrdiff_t>(at),
                               data.begin() + static_cast<std::ptrdiff_t>(found[i].offset));
        out.transformed.insert(out.transformed.end(), raws[i].begin(), raws[i].end());
        raws[i] = {};
        at = found[i].offset + found[i].stored;
        out.streams.push_back(std::move(found[i]));
    }
    out.transformed.insert(out.transformed.end(), data.begin() + static_cast<std::ptrdiff_t>(at), data.end());
    // A file start moves by how much the streams before it grew.
    std::size_t k = 0;
    std::uint64_t grown = 0, shrunk = 0;
    for (const std::uint64_t start : member_starts) {
        for (; k < out.streams.size() && out.streams[k].offset < start; ++k) {
            grown += out.streams[k].decoded;
            shrunk += out.streams[k].stored;
        }
        out.member_starts.push_back(start + grown - shrunk);
    }
    return out;
}

// Writes the table of `t` (see the top of this file) after the bytes in `out`.
inline void write_pdf_table(std::vector<std::uint8_t>& out, const PdfTransform& t)
{
    using namespace pdf_detail;
    write_varint(out, t.transformed.size());
    write_varint(out, t.streams.size());
    std::size_t end = 0;
    const PdfStream* previous = nullptr;
    for (const PdfStream& s : t.streams) {
        write_varint(out, s.offset - end);
        end = s.offset + s.stored;
        write_varint(out, s.decoded);
        std::uint8_t flags = 0;
        if (previous && s.header == previous->header)
            flags |= kSameHeader;
        if (previous && std::equal(s.code.begin(), s.code.begin() + 2, previous->code.begin()))
            flags |= kSameReplay;
        if (!s.own_check)
            flags |= kOtherCheck;
        out.push_back(flags);
        if ((flags & kSameHeader) == 0)
            out.insert(out.end(), s.header.begin(), s.header.end());
        if (!s.own_check)
            png_detail::put_be32(out, s.check);
        const std::size_t skip = (flags & kSameReplay) != 0 ? 2 : 0;
        write_varint(out, s.code.size() - skip);
        out.insert(out.end(), s.code.begin() + static_cast<std::ptrdiff_t>(skip), s.code.end());
        previous = &s;
    }
}

// A stream of a table: where its decompressed bytes start in the transformed
// input and how many they are, its zlib header, its check when that is not
// the Adler-32 of its bytes, and its deflate code, the replay included.
struct PdfEntry {
    std::size_t at = 0, decoded = 0;
    std::array<std::uint8_t, 2> header{};
    bool own_check = true;
    std::uint32_t check = 0;
    std::vector<std::uint8_t> code;
};

// Reads a table (see the top of this file) at `at` for an input of
// `output_size` bytes and moves `at` past it: the size of the transformed
// input to `transformed`, the streams to `entries`. False for a table that is
// truncated or impossible.
inline bool read_pdf_table(std::span<const std::uint8_t> in, std::size_t& at, std::uint64_t output_size, std::uint64_t& transformed,
                           std::vector<PdfEntry>& entries)
{
    using namespace pdf_detail;
    std::uint64_t count = 0;
    if (!read_varint(in, at, transformed) || transformed == 0 || transformed > max_transformed(output_size) ||
        !read_varint(in, at, count) || count == 0 || count > in.size() - at)
        return false;
    entries.clear();
    std::uint64_t t = 0;  // transformed bytes so far
    for (std::uint64_t k = 0; k < count; ++k) {
        PdfEntry e;
        std::uint64_t gap = 0, decoded = 0, code_size = 0;
        if (!read_varint(in, at, gap) || !read_varint(in, at, decoded) || decoded == 0 || gap > transformed - t ||
            decoded > transformed - t - gap || at >= in.size())
            return false;
        e.at = static_cast<std::size_t>(t + gap);
        e.decoded = static_cast<std::size_t>(decoded);
        t = e.at + e.decoded;
        const std::uint8_t flags = in[at++];
        if ((flags & ~kKnownFlags) != 0 || ((flags & (kSameHeader | kSameReplay)) != 0 && entries.empty()))
            return false;
        if ((flags & kSameHeader) != 0) {
            e.header = entries.back().header;
        } else {
            if (in.size() - at < 2)
                return false;
            e.header = {in[at], in[at + 1]};
            at += 2;
        }
        if ((flags & kOtherCheck) != 0) {
            if (in.size() - at < 4)
                return false;
            e.own_check = false;
            e.check = png_detail::be32(in.data() + at);
            at += 4;
        }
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
// streams are `entries`, writing the streams' deflate data again on all
// threads, the longest first; false when they do not fit.
inline bool restore_pdf(const std::vector<PdfEntry>& entries, std::span<const std::uint8_t> t, std::span<std::uint8_t> out)
{
    std::vector<std::vector<std::uint8_t>> deflated(entries.size());
    std::vector<char> written(entries.size(), 0);
    std::vector<std::size_t> order(entries.size());
    for (std::size_t i = 0; i < order.size(); ++i)
        order[i] = i;
    std::stable_sort(order.begin(), order.end(), [&](std::size_t a, std::size_t b) { return entries[a].decoded > entries[b].decoded; });
    sensor_detail::for_each_band(order.size(), [&](std::size_t n) {
        const std::size_t i = order[n];
        const PdfEntry& e = entries[i];
        if (e.at > t.size() || e.decoded > t.size() - e.at)
            return;
        const std::span<const std::uint8_t> raw = t.subspan(e.at, e.decoded);
        std::vector<std::uint8_t> d;
        if (!decode_deflate(e.code, raw, d))
            return;
        png_detail::put_be32(d, e.own_check ? png_detail::adler32(raw) : e.check);
        deflated[i] = std::move(d);
        written[i] = 1;
    });
    std::size_t from = 0, to = 0;
    for (std::size_t i = 0; i < entries.size(); ++i) {
        const PdfEntry& e = entries[i];
        if (written[i] == 0 || e.at < from)
            return false;
        const std::size_t kept = e.at - from;
        if (out.size() - to < kept || out.size() - to - kept < 2 + deflated[i].size())
            return false;
        std::memcpy(out.data() + to, t.data() + from, kept);
        to += kept;
        out[to++] = e.header[0];
        out[to++] = e.header[1];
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
