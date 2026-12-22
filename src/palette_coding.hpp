// Pictures of palette indices, such as those of GIF files (gif_coding.hpp),
// coded pixel by pixel from the pixels around.
//
// Such pictures are flat: drawings, letters, patterns, dithered shades. Nearly
// every pixel is the one that followed the last time that the pixels around
// were the same, so that is asked first, as one decision: the place is looked
// up by the 20 nearest pixels before it, else by 12 of them, else by 4, else
// the pixel to the left is taken. Only where the answer is no, the index
// itself is coded. Both go through a FieldModel (field_model.hpp), whose
// contexts are up to 20 of the pixels around.
//
// The pictures of one input are coded one after the other; what the model
// learns in one serves the next. The model computes in whole numbers only.
#pragma once

#include <algorithm>
#include <array>
#include <bit>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <span>
#include <vector>

#include "field_model.hpp"

namespace flz::detail {

// The pixels of a picture, rows of `width`; the last one may be short.
struct PalettePicture {
    std::span<std::uint8_t> pixels;
    std::size_t width = 0;
};

namespace palette_detail {

using field_detail::FieldModel;
using field_detail::FieldSettings;
using word_detail::hash;

inline constexpr int kMinTableBits = 10, kMaxTableBits = 18;
inline constexpr int kGuessBits = 20;  // of the tables of the pixels that followed last

inline constexpr FieldSettings kPaletteSettings{.contexts = 16, .last_pace = 24, .node_fields = 1, .refiner_bits = 16};
template <bool kDecode> using PaletteModel = FieldModel<kDecode, kPaletteSettings>;

// The binary logarithm of the number of buckets per context for `pixels` pixels.
constexpr int table_bits(std::uint64_t pixels) { return std::clamp(static_cast<int>(std::bit_width(pixels)) - 4, kMinTableBits, kMaxTableBits); }
// About the bytes that unpacking takes beside the pixels.
constexpr std::uint64_t memory(int bits) { return PaletteModel<true>::bytes(bits) + (std::uint64_t{6} << kGuessBits); }

template <bool kDecode> void code_pictures(PaletteModel<kDecode>& model, std::span<const PalettePicture> pictures)
{
    // The pixel that followed last, plus one, by the pixels around.
    std::vector<std::uint16_t> by20(std::size_t{1} << kGuessBits), by12(by20.size()), by4(by20.size());
    const auto place = [](std::uint64_t h) { return static_cast<std::size_t>(h >> (64 - kGuessBits)); };
    std::uint64_t number = 0;
    for (const PalettePicture& p : pictures) {
        ++number;
        const std::size_t w = p.width, size = p.pixels.size();
        std::uint8_t* const pixels = p.pixels.data();
        std::uint32_t hits = 0;  // the last decisions, the latest lowest
        for (std::size_t i = 0; i < size; ++i) {
            const std::size_t x = i % w, y = i / w;
            // The pixel `right` columns to the right (left when below 0) and `up` rows up.
            const auto at = [&](int right, std::size_t up) -> std::uint64_t {
                const std::ptrdiff_t c = static_cast<std::ptrdiff_t>(x) + right;
                return c < 0 || c >= static_cast<std::ptrdiff_t>(w) || up > y ? 0u : pixels[(y - up) * w + static_cast<std::size_t>(c)];
            };
            const std::uint64_t l = at(-1, 0), l2 = at(-2, 0), l3 = at(-3, 0), l4 = at(-4, 0), u = at(0, 1), ul = at(-1, 1), ur = at(1, 1), u2 = at(0, 2), ur2 = at(2, 1);
            const std::uint64_t four = l | u << 8 | ul << 16 | ur << 24, six = four | l2 << 32 | u2 << 40;
            const std::uint64_t further = ur2 | at(-2, 1) << 8 | at(1, 2) << 16 | at(-1, 2) << 24 | l3 << 32 | at(0, 3) << 40;
            const std::uint64_t furthest = l4 | at(-5, 0) << 8 | at(3, 1) << 16 | at(-3, 1) << 24 | at(2, 2) << 32 | at(-2, 2) << 40 | at(1, 3) << 48 | at(-1, 3) << 56;
            const std::uint64_t h6 = hash(six, 1), h12 = hash(six, further), h20 = hash(h12, furthest);
            std::uint16_t &g20 = by20[place(h20)], &g12 = by12[place(h12)], &g4 = by4[place(hash(four, 2))];
            const std::size_t source = g20 != 0 ? 3 : g12 != 0 ? 2 : g4 != 0 ? 1 : 0;
            const std::uint32_t guess = g20 != 0 ? g20 - 1u : g12 != 0 ? g12 - 1u : g4 != 0 ? g4 - 1u : static_cast<std::uint32_t>(l);
            std::size_t k = 0;
            const auto add = [&](std::uint64_t h) {
                model.context[k] = hash(k + 1, h);
                ++k;
            };
            add(four);
            add(l);
            add(u);
            add(l | u << 8);
            add(l | u << 8 | ul << 16);
            add(l | u << 8 | ur << 16);
            add(l | l2 << 8 | u << 16);
            add(h6);
            add(h12);
            add(h20);
            add(hash(number, l | u << 8));
            add(hash(number, four));
            add(u | ur << 8 | ur2 << 16 | u2 << 24);
            add(l | l2 << 8 | l3 << 16 | l4 << 24);
            add(number);
            add(hash(hits & 255, source, guess));
            const std::size_t alike = (l == u ? 1u : 0u) + (u == ur ? 2u : 0u) + (l == ul ? 4u : 0u) + (u == u2 ? 8u : 0u) + (l == l2 ? 16u : 0u);
            const int trust = static_cast<int>(alike);
            model.kind = alike + (source == 3 ? 32 : 0);
            model.expected = {};
            const std::uint32_t pixel = kDecode ? 0u : pixels[i];
            const std::uint32_t hit = model.code(source, 1, pixel == guess ? 1 : 0);
            std::uint32_t v = guess;
            if (hit == 0) {
                model.expected[0] = {static_cast<std::uint32_t>(l), trust};
                model.expected[1] = {static_cast<std::uint32_t>(u), trust};
                if (g4 != 0 && g4 - 1u != guess)
                    model.expected[2] = {g4 - 1u, 0};
                if (g12 != 0 && g12 - 1u != guess)
                    model.expected[3] = {g12 - 1u, 0};
                model.expected[4] = {static_cast<std::uint32_t>(ur), trust};
                model.expected[5] = {static_cast<std::uint32_t>(ul), trust};
                v = model.code(4 + source, 8, pixel);
            }
            hits = hits << 1 | hit;
            g20 = g12 = g4 = static_cast<std::uint16_t>(v + 1);
            if constexpr (kDecode)
                pixels[i] = static_cast<std::uint8_t>(v);
        }
    }
}

}  // namespace palette_detail

// The code of `pictures` with 2^bits buckets per context.
inline std::vector<std::uint8_t> encode_palette_pictures(std::span<const PalettePicture> pictures, int bits)
{
    std::vector<std::uint8_t> out;
    const auto model = std::make_unique<palette_detail::PaletteModel<false>>(bits, &out, std::span<const std::uint8_t>{});
    palette_detail::code_pictures<false>(*model, pictures);
    model->finish();
    return out;
}

// Writes the pixels of `pictures` from that code.
inline void decode_palette_pictures(std::span<const std::uint8_t> code, std::span<const PalettePicture> pictures, int bits)
{
    const auto model = std::make_unique<palette_detail::PaletteModel<true>>(bits, nullptr, code);
    palette_detail::code_pictures<true>(*model, pictures);
}

}  // namespace flz::detail
