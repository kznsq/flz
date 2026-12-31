// Inputs that hold text and other data side by side, such as archives of
// programs with their documents and disk images: the text is packed apart, as
// the words of all its parts say more of each other than the data between
// them does.
//
// The input is looked at in blocks. A stretch of text begins where nearly
// all of a block is text, and goes on while most of the next one is; short
// stretches of either kind join what is around them. The stretches of text,
// one after the other, are a stream of their own; in the other stream, zeros
// stand in their place, which cost next to nothing there and leave everything
// else where it was, as the coders of tables that point at other places need.
//
// Table, after a code region table whose one region, of kind kTextApart,
// covers the whole input: a varint with the number of stretches of text (one
// or more); per stretch, in order, a varint with the blocks from the end of
// the one before (or the start) to it and a varint with its number of blocks
// (the last block of the input may be short); a varint with the size of the
// packed stream of the text. Then that stream, and that of the input with
// zeros in place of the text; neither holds a region of kind kTextApart or of
// any kind whose coding goes before this one.
#pragma once

#include <algorithm>
#include <bit>
#include <cstddef>
#include <cstdint>
#include <iterator>
#include <span>
#include <vector>

#include "code_filter.hpp"
#include "sample_coding.hpp"

namespace flz::detail {

inline constexpr std::size_t kTextBlock = 512;

// The stretches of text of `input`; `text_bytes(block)` is the number of
// bytes of a block that are text.
template <class TextBytes> std::vector<SampleRange> find_text_stretches(std::span<const std::uint8_t> input, const TextBytes& text_bytes)
{
    // Shorter stretches of text stay where they are, and shorter ones of other data stay in the text.
    constexpr std::size_t kMinText = 8 * kTextBlock, kMinOther = 2 * kTextBlock;
    constexpr std::uint64_t kBegins = 95, kGoesOn = 80;  // the least part of a block that is text, in hundredths
    std::vector<SampleRange> found;
    bool in_text = false;
    for (std::size_t at = 0; at < input.size(); at += kTextBlock) {
        const std::size_t size = std::min(kTextBlock, input.size() - at);
        in_text = std::uint64_t{text_bytes(input.subspan(at, size))} * 100 >= size * (in_text ? kGoesOn : kBegins);
        if (!in_text)
            continue;
        if (!found.empty() && at - found.back().end < kMinOther)
            found.back().end = at + size;
        else
            found.push_back({at, at + size});
    }
    std::erase_if(found, [](const SampleRange& r) { return r.end - r.begin < kMinText; });
    return found;
}

// Draws the ends of the stretches back from the places in `whole` that lie
// partly in them, such as pictures, which have coders of their own and can
// only be coded whole. `whole` is in order, and no two places of it overlap.
inline void keep_apart(std::vector<SampleRange>& stretches, const std::vector<SampleRange>& whole)
{
    for (SampleRange& r : stretches) {
        const auto first = std::partition_point(whole.begin(), whole.end(), [&](const SampleRange& w) { return w.end <= r.begin; });
        if (first != whole.end() && first->begin < r.begin)
            r.begin = (first->end + kTextBlock - 1) / kTextBlock * kTextBlock;
        const auto after = std::partition_point(whole.begin(), whole.end(), [&](const SampleRange& w) { return w.begin < r.end; });
        if (after != whole.begin() && std::prev(after)->end > r.end)
            r.end = std::prev(after)->begin / kTextBlock * kTextBlock;
    }
    std::erase_if(stretches, [](const SampleRange& r) { return r.end <= r.begin; });
}

inline std::vector<std::uint8_t> text_of(std::span<const std::uint8_t> input, const std::vector<SampleRange>& stretches)
{
    std::vector<std::uint8_t> text;
    for (const SampleRange& r : stretches)
        text.insert(text.end(), input.begin() + static_cast<std::ptrdiff_t>(r.begin), input.begin() + static_cast<std::ptrdiff_t>(r.end));
    return text;
}
inline std::vector<std::uint8_t> without_text(std::span<const std::uint8_t> input, const std::vector<SampleRange>& stretches)
{
    std::vector<std::uint8_t> other(input.begin(), input.end());
    for (const SampleRange& r : stretches)
        std::fill(other.begin() + static_cast<std::ptrdiff_t>(r.begin), other.begin() + static_cast<std::ptrdiff_t>(r.end), std::uint8_t{0});
    return other;
}
// About how many different strings of 16 bytes of `other`, those of one byte
// left out, stand in `text` too: what a coder of `other` by itself can no
// longer copy. Counted from the strings of every 16th value of a hash.
inline std::size_t repeats_of_text(std::span<const std::uint8_t> text, std::span<const std::uint8_t> other)
{
    constexpr std::size_t kLength = 16, kSample = 16;
    const auto strings = [&](std::span<const std::uint8_t> data) {
        std::vector<std::uint64_t> hashes;
        hashes.reserve(data.size() / kSample + data.size() / 64);
        std::size_t same = 0;  // the bytes before that are like the last one
        for (std::size_t i = 0; i < data.size(); ++i) {
            same = i > 0 && data[i] == data[i - 1] ? same + 1 : 0;
            if (i + 1 < kLength || same + 1 >= kLength)
                continue;
            std::uint64_t h = 0;
            for (std::size_t k = kLength; k > 0; k -= 4)
                h = (h ^ code_detail::load_le(&data[i + 1 - k])) * 0x9E3779B97F4A7C15ULL, h ^= h >> 29;
            if (h % kSample == 0)
                hashes.push_back(h);
        }
        std::sort(hashes.begin(), hashes.end());
        hashes.erase(std::unique(hashes.begin(), hashes.end()), hashes.end());
        return hashes;
    };
    const std::vector<std::uint64_t> in_text = strings(text), in_other = strings(other);
    std::size_t repeats = 0;
    for (std::size_t i = 0, k = 0; i < in_other.size() && k < in_text.size();) {
        repeats += in_other[i] == in_text[k];
        in_other[i] < in_text[k] ? ++i : ++k;
    }
    return repeats * kSample;
}

// Puts the text of `stretches` into its places in `output`.
inline void put_text(std::span<const std::uint8_t> text, const std::vector<SampleRange>& stretches, std::span<std::uint8_t> output)
{
    std::size_t at = 0;
    for (const SampleRange& r : stretches) {
        std::copy_n(text.begin() + static_cast<std::ptrdiff_t>(at), r.end - r.begin, output.begin() + static_cast<std::ptrdiff_t>(r.begin));
        at += r.end - r.begin;
    }
}

inline void write_text_table(std::vector<std::uint8_t>& out, const std::vector<SampleRange>& stretches, std::size_t packed_text)
{
    write_varint(out, stretches.size());
    std::size_t end = 0;
    for (const SampleRange& r : stretches) {
        write_varint(out, (r.begin - end) / kTextBlock);
        write_varint(out, (r.end - r.begin + kTextBlock - 1) / kTextBlock);
        end = r.end;
    }
    write_varint(out, packed_text);
}

struct TextTable {
    std::vector<SampleRange> stretches;
    std::size_t text = 0;           // the bytes of all of them
    std::uint64_t packed_text = 0;  // the size of its packed stream
};
// Reads a table at `at` for an input of `size` bytes and moves `at` past it;
// false for one that is truncated or impossible.
inline bool read_text_table(std::span<const std::uint8_t> in, std::size_t& at, std::size_t size, TextTable& t)
{
    std::uint64_t count = 0;
    if (!read_varint(in, at, count) || count == 0 || count > in.size() - at)
        return false;
    const std::uint64_t blocks = (std::uint64_t{size} + kTextBlock - 1) / kTextBlock;
    std::uint64_t end = 0;
    for (std::uint64_t k = 0; k < count; ++k) {
        std::uint64_t gap = 0, length = 0;
        if (!read_varint(in, at, gap) || gap > blocks - end || !read_varint(in, at, length) || length == 0 || length > blocks - end - gap)
            return false;
        end += gap + length;
        const SampleRange r{static_cast<std::size_t>((end - length) * kTextBlock), static_cast<std::size_t>(std::min<std::uint64_t>(end * kTextBlock, size))};
        t.stretches.push_back(r);
        t.text += r.end - r.begin;
    }
    return read_varint(in, at, t.packed_text) && t.packed_text != 0 && t.packed_text < in.size() - at;
}

}  // namespace flz::detail
