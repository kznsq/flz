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
// learns in one serves the next. Pictures of one kind have the same colours
// under other indices, as each has a palette of its own, so where the palettes
// are known, the pixels are coded as colours (code_colours): a colour is a
// number of 16 bits, its brightness highest, so that near numbers are near
// colours, and bits that no colour of the palette has are not coded. Then the
// pixel that followed last the same pixels is one of the contexts, too. The
// other way, by the indices alone, takes half of the time.
//
// Most guesses are all but certain: in the middle of a plain area, in a pattern
// that repeats. So before the model is asked, a small one tells how likely the
// guess is right (Certain). Where that is as good as sure, its word is enough,
// which takes a fraction of the time. Earlier formats ask the model for every
// pixel (`kCertain` false); they only unpack.
// The models compute in whole numbers only.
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
    std::span<const std::uint8_t> palette{};  // red, green and blue of every index; those past its end are black
    std::size_t indices = 256;                // all pixels are below this
};

namespace palette_detail {

using field_detail::FieldModel;
using field_detail::FieldSettings;
using word_detail::hash;

inline constexpr int kMinTableBits = 10, kMaxTableBits = 18;
inline constexpr int kGuessBits = 20;  // of the tables of the pixels that followed last

inline constexpr FieldSettings kPaletteSettings{.contexts = 16, .last_pace = 24, .node_fields = 1, .refiner_bits = 16};
inline constexpr FieldSettings kColourSettings{
    .contexts = 32, .last_pace = 6, .node_fields = 1, .by_choice = true, .refiner_bits = 16, .fine = true, .first_weight = 800};
// The model of indices beside Certain.
inline constexpr FieldSettings kFinePaletteSettings{.contexts = 16, .last_pace = 24, .node_fields = 1, .fine = true, .first_weight = 1700};
template <bool kDecode, bool kCertain> using PaletteModel = FieldModel<kDecode, kCertain ? kFinePaletteSettings : kPaletteSettings>;
template <bool kDecode> using ColourModel = FieldModel<kDecode, kColourSettings>;

// How likely the guess of a pixel is right: mixed from how often it was, the
// last times by its source and the right guesses in a row before it, and what
// eight contexts of the pixel saw. That takes about a tenth of the model's time.
class Certain {
public:
    static constexpr std::size_t kContexts = 8;
    // The right guesses in a row at the end of `hits`, in steps of four.
    static std::size_t row_of(std::uint32_t hits) { return static_cast<std::size_t>(std::min(std::countr_one(hits), 28)) / 4; }

    Certain() : by_row_(kSources * kRows), by_context_(kContexts << kBits) { weights_.set_up(kInputs, kSources * kRows, 2000); }
    static constexpr std::uint64_t bytes() { return std::uint64_t{kContexts * sizeof(std::uint32_t)} << kBits; }

    // Of 65536, that a guess from `source` is right.
    FLZ_ALWAYS_INLINE int chance(std::size_t source, std::uint32_t hits, const std::array<std::uint64_t, kContexts>& context)
    {
        const std::size_t row = source * kRows + row_of(hits);
        in_row_ = &by_row_[row];
        for (std::size_t c = 0; c < kContexts; ++c) {
            seen_[c] = &by_context_[c << kBits | static_cast<std::size_t>(context[c] * 0x9E3779B97F4A7C15ULL >> (64 - kBits))];
            x_[c] = static_cast<std::int16_t>(word_detail::slot_vote(*seen_[c]));
        }
        x_[kContexts] = static_cast<std::int16_t>(word_detail::slot_vote(*in_row_));
        const int said = weights_.mix<kInputs, true>(x_.data(), row);
        return std::clamp(word_detail::squash22(said) >> 6, word_detail::kFineLeast, 65535 - word_detail::kFineLeast);
    }
    FLZ_ALWAYS_INLINE void learn(bool right)
    {
        turn_ = static_cast<std::uint16_t>(turn_ + 0x9E37);
        weights_.learn<kInputs, true>(x_.data(), right ? 4096 : 0, turn_);
        word_detail::slot_update(*in_row_, right, 255);
        for (std::uint32_t* s : seen_)
            word_detail::slot_update(*s, right);
    }

private:
    static constexpr std::size_t kSources = 4, kRows = 8, kInputs = 16;
    static constexpr int kBits = 16;

    std::vector<std::uint32_t> by_row_, by_context_;  // slots (word_detail::slot_update)
    field_detail::PacedWeights<24, 200> weights_;
    alignas(16) std::array<std::int16_t, kInputs> x_{0, 0, 0, 0, 0, 0, 0, 0, 0, 256};
    std::array<std::uint32_t*, kContexts> seen_{};
    std::uint32_t* in_row_ = nullptr;
    std::uint16_t turn_ = 0;
};
inline constexpr int kDoubt = 200;  // a guess this likely to be wrong, of 65536, is left to the model

// Whether the guess is right (`hit`), coded by the chance that Certain gave it,
// or by the model after `set` has set its contexts.
template <bool kCertain, class Model, class Set> FLZ_ALWAYS_INLINE std::uint32_t code_hit(Model& model, Certain& certain, std::size_t source, std::uint32_t hits, std::uint32_t hit, int chance, const Set& set)
{
    if constexpr (kCertain) {
        if (chance >= 65536 - kDoubt) {
            hit = model.code_by(chance, hit);
            if (hit == 0)
                set();
        } else {
            set();
            model.expected = {};
            model.expected[0] = {1, static_cast<int>(source * 8 + Certain::row_of(hits))};
            hit = model.code(source, 1, hit);
        }
        certain.learn(hit != 0);
    } else {
        set();
        model.expected = {};
        hit = model.code(source, 1, hit);
    }
    model.expected = {};
    return hit;
}

// The last four rows of a picture, with what stands for the pixels outside of
// it beside them.
template <class T> class LastRows {
public:
    LastRows(std::size_t width, T outside) : stride_(width + kLeft + kRight), outside_(outside), pixels_(stride_ * 4, outside) {}
    // Starts row `y`: at(0) is in it, at(1) in the one above, and so on.
    void start(std::size_t y)
    {
        for (std::size_t up = 0; up < 4; ++up)
            rows_[up] = pixels_.data() + ((y + 4 - up) & 3) * stride_ + kLeft;
        std::fill_n(rows_[0] - kLeft, stride_, outside_);
    }
    T* row(std::size_t up) const { return rows_[up]; }

private:
    static constexpr std::size_t kLeft = 5, kRight = 3;  // as far as the contexts look
    std::size_t stride_;
    T outside_;
    std::vector<T> pixels_;
    std::array<T*, 4> rows_{};
};

// The binary logarithm of the number of buckets per context for `pixels` pixels.
constexpr int table_bits(std::uint64_t pixels) { return std::clamp(static_cast<int>(std::bit_width(pixels)) - 4, kMinTableBits, kMaxTableBits); }
// About the bytes that unpacking takes beside the pixels.
constexpr std::uint64_t memory(int bits, bool colours)
{
    return Certain::bytes() +
           (colours ? ColourModel<true>::bytes(bits) + (std::uint64_t{12} << kGuessBits) : PaletteModel<true, true>::bytes(bits) + (std::uint64_t{6} << kGuessBits));
}

template <bool kDecode, bool kCertain> void code_pictures(PaletteModel<kDecode, kCertain>& model, std::span<const PalettePicture> pictures)
{
    Certain certain;
    // The pixel that followed last, plus one, by the pixels around.
    std::vector<std::uint16_t> by20(std::size_t{1} << kGuessBits), by12(by20.size()), by4(by20.size());
    const auto place = [](std::uint64_t h) { return static_cast<std::size_t>(h >> (64 - kGuessBits)); };
    std::uint64_t number = 0;
    for (const PalettePicture& p : pictures) {
        ++number;
        const std::size_t w = p.width, size = p.pixels.size();
        std::uint8_t* const pixels = p.pixels.data();
        LastRows<std::uint8_t> last(w, 0);
        std::uint32_t hits = 0;  // the last decisions, the latest lowest
        for (std::size_t i = 0; i < size; ++i) {
            const std::size_t x = i % w;
            if (x == 0)
                last.start(i / w);
            // The pixel `right` columns to the right (left when below 0) and `up` rows up.
            const std::array<const std::uint8_t*, 4> here{last.row(0) + x, last.row(1) + x, last.row(2) + x, last.row(3) + x};
            const auto at = [&](std::ptrdiff_t right, std::size_t up) -> std::uint64_t { return here[up][right]; };
            const std::uint64_t l = at(-1, 0), l2 = at(-2, 0), l3 = at(-3, 0), l4 = at(-4, 0), u = at(0, 1), ul = at(-1, 1), ur = at(1, 1), u2 = at(0, 2), ur2 = at(2, 1);
            const std::uint64_t four = l | u << 8 | ul << 16 | ur << 24, six = four | l2 << 32 | u2 << 40;
            const std::uint64_t further = ur2 | at(-2, 1) << 8 | at(1, 2) << 16 | at(-1, 2) << 24 | l3 << 32 | at(0, 3) << 40;
            const std::uint64_t furthest = l4 | at(-5, 0) << 8 | at(3, 1) << 16 | at(-3, 1) << 24 | at(2, 2) << 32 | at(-2, 2) << 40 | at(1, 3) << 48 | at(-1, 3) << 56;
            const std::uint64_t h6 = hash(six, 1), h12 = hash(six, further), h20 = hash(h12, furthest);
            std::uint16_t &g20 = by20[place(h20)], &g12 = by12[place(h12)], &g4 = by4[place(hash(four, 2))];
            const std::size_t source = g20 != 0 ? 3 : g12 != 0 ? 2 : g4 != 0 ? 1 : 0;
            const std::uint32_t guess = g20 != 0 ? g20 - 1u : g12 != 0 ? g12 - 1u : g4 != 0 ? g4 - 1u : static_cast<std::uint32_t>(l);
            const std::size_t alike = (l == u ? 1u : 0u) + (u == ur ? 2u : 0u) + (l == ul ? 4u : 0u) + (u == u2 ? 8u : 0u) + (l == l2 ? 16u : 0u);
            const auto set = [&] {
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
                model.kind = alike + (source == 3 ? 32 : 0);
            };
            int chance = 0;
            if constexpr (kCertain)
                chance = certain.chance(source, hits, {l | u << 8, l | u << 8 | ur << 16, h6, h12, h20, hash(number, l | u << 8), hash(number, four), hash(hits & 255, source, guess)});
            const std::uint32_t pixel = kDecode ? 0u : pixels[i];
            const std::uint32_t hit = code_hit<kCertain>(model, certain, source, hits, pixel == guess ? 1 : 0, chance, set);
            std::uint32_t v = guess;
            if (hit == 0) {
                const int trust = static_cast<int>(alike);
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
            last.row(0)[x] = static_cast<std::uint8_t>(v);
            if constexpr (kDecode)
                pixels[i] = static_cast<std::uint8_t>(v);
        }
    }
}

inline constexpr std::uint16_t kOutside = 0xFFFF;  // in place of a colour: a pixel outside of the picture

// The colours of a palette as numbers: the brightness in the high 8 bits, then
// red less green and blue less green in 4 bits each. Of colours that would be
// the same number, the later ones take the next that are free.
class Colours {
public:
    Colours() : index_of_(65536, kNone), may_follow_(65536) {}

    void set(std::span<const std::uint8_t> palette, std::size_t count)
    {
        for (std::size_t i = 0; i < count_; ++i) {
            index_of_[number_[i]] = kNone;
            walk(number_[i], [&](std::uint32_t node, std::uint32_t) { may_follow_[node] = 0; });
        }
        count_ = count;
        for (std::size_t i = 0; i < count; ++i) {
            std::array<int, 3> c{};
            for (std::size_t k = 0; k < 3; ++k)
                c[k] = i * 3 + k < palette.size() ? palette[i * 3 + k] : 0;
            const auto [red, green, blue] = c;
            const auto less_green = [&](int v) { return static_cast<std::uint32_t>(std::clamp((v - green + 136) >> 4, 0, 15)); };
            std::uint32_t n = static_cast<std::uint32_t>((red * 5 + green * 9 + blue * 2) >> 4) << 8 | less_green(red) << 4 | less_green(blue);
            while (n == kOutside || index_of_[n] != kNone)
                n = (n + 1) & 0xFFFF;
            index_of_[n] = static_cast<std::uint16_t>(i);
            number_[i] = n;
            walk(n, [&](std::uint32_t node, std::uint32_t bit) { may_follow_[node] |= static_cast<std::uint8_t>(1u << bit); });
        }
    }
    std::uint32_t number(std::size_t index) const { return number_[index]; }
    bool holds(std::uint32_t number) const { return index_of_[number] != kNone; }
    std::uint8_t index(std::uint32_t number) const { return static_cast<std::uint8_t>(index_of_[number]); }
    const std::uint8_t* may_follow() const { return may_follow_.data(); }  // for FieldModel::may_follow

private:
    static constexpr std::uint16_t kNone = 0xFFFF;
    // Calls `run` with every bit of `n`, the highest first, and the bits before it from a leading 1.
    template <class Run> static void walk(std::uint32_t n, const Run& run)
    {
        for (std::uint32_t node = 1, left = 16; left-- > 0;) {
            const std::uint32_t bit = n >> left & 1;
            run(node, bit);
            node = node * 2 + bit;
        }
    }

    std::vector<std::uint16_t> index_of_;
    std::vector<std::uint8_t> may_follow_;
    std::array<std::uint32_t, 256> number_{};
    std::size_t count_ = 0;
};

template <bool kDecode, bool kCertain> void code_colours(ColourModel<kDecode>& model, std::span<const PalettePicture> pictures)
{
    // The colours that followed last and before that, plus one, by the pixels around.
    struct Followers {
        std::uint16_t last = 0, other = 0;
        void learn(std::uint32_t v)
        {
            if (last != v + 1) {
                other = last;
                last = static_cast<std::uint16_t>(v + 1);
            }
        }
    };
    std::vector<Followers> by20(std::size_t{1} << kGuessBits), by12(by20.size()), by4(by20.size());
    const auto place = [](std::uint64_t h) { return static_cast<std::size_t>(h >> (64 - kGuessBits)); };
    Colours colours;
    Certain certain;
    std::uint64_t number = 0;
    for (const PalettePicture& p : pictures) {
        ++number;
        colours.set(p.palette, p.indices);
        const std::size_t w = p.width, size = p.pixels.size();
        LastRows<std::uint16_t> last(w, kOutside);
        std::uint32_t hits = 0;  // the last decisions, the latest lowest
        for (std::size_t i = 0; i < size; ++i) {
            const std::size_t x = i % w;
            if (x == 0)
                last.start(i / w);
            // The pixel `right` columns to the right (left when below 0) and `up` rows up.
            const std::array<const std::uint16_t*, 4> here{last.row(0) + x, last.row(1) + x, last.row(2) + x, last.row(3) + x};
            const auto at = [&](std::ptrdiff_t right, std::size_t up) -> std::uint64_t { return here[up][right]; };
            const std::uint64_t l = at(-1, 0), l2 = at(-2, 0), l3 = at(-3, 0), l4 = at(-4, 0), u = at(0, 1), ul = at(-1, 1), ur = at(1, 1), u2 = at(0, 2), u3 = at(0, 3), ur2 = at(2, 1),
                                ul2 = at(-2, 1), u2r = at(1, 2), u2l = at(-1, 2);
            const std::uint64_t four = l | u << 16 | ul << 32 | ur << 48, six = hash(four, l2 | u2 << 16);
            const std::uint64_t further = hash(ur2 | ul2 << 16 | u2r << 32 | u2l << 48, l3 | u3 << 16);
            const std::uint64_t furthest = hash(l4 | at(-5, 0) << 16 | at(3, 1) << 32 | at(-3, 1) << 48, at(2, 2) | at(-2, 2) << 16 | at(1, 3) << 32 | at(-1, 3) << 48);
            const std::uint64_t h6 = hash(six, 1), h12 = hash(six, further), h20 = hash(h12, furthest);
            const std::array<Followers*, 3> follow{&by4[place(hash(four, 2))], &by12[place(h12)], &by20[place(h20)]};
            // The guess: the colour that followed the most of the same pixels
            // around and is in the palette, else the pixel to the left.
            std::size_t source = 3;
            while (source != 0 && (follow[source - 1]->last == 0 || !colours.holds(follow[source - 1]->last - 1u)))
                --source;
            const std::uint32_t guess = source != 0 ? follow[source - 1]->last - 1u : l != kOutside ? static_cast<std::uint32_t>(l) : colours.number(0);
            const std::uint64_t other = source != 0 ? follow[source - 1]->other : 0u;
            // The brightness of a colour, which is all its number says without the low bits.
            const auto light = [](std::uint64_t c) { return static_cast<int>(c >> 8); };
            const auto lights = [](int shift, auto... c) {
                std::uint64_t v = 0;
                ((v = v << 8 | c >> (8 + shift)), ...);
                return v;
            };
            const std::size_t alike = (l == u ? 1u : 0u) + (u == ur ? 2u : 0u) + (l == ul ? 4u : 0u) + (u == u2 ? 8u : 0u) + (l == l2 ? 16u : 0u);
            const auto set = [&] {
                std::size_t k = 0;
                const auto add = [&](std::uint64_t h) {
                    model.context[k] = hash(k + 1, h);
                    ++k;
                };
                add(four);
                add(l);
                add(u);
                add(l | u << 16);
                add(l | u << 16 | ul << 32);
                add(l | u << 16 | ur << 32);
                add(l | l2 << 16 | u << 32);
                add(h6);
                add(h12);
                add(h20);
                add(hash(number, l | u << 16));
                add(hash(number, four));
                add(u | ur << 16 | ur2 << 32 | u2 << 48);
                add(l | l2 << 16 | l3 << 32 | l4 << 48);
                add(number);
                add(hash(hits & 255, source, guess));
                add(static_cast<std::uint64_t>(std::clamp(light(l) + light(u) - light(ul), -1, 256) + 1));
                add(hash(static_cast<std::uint64_t>((light(l) + light(ur)) >> 1), static_cast<std::uint64_t>(std::abs(light(l) - light(ur)) >> 4)));
                add(lights(5, u2, l2, ur, ul, u, l));
                add(hash(lights(4, ur, ul, u, l), 5));
                add(hash(x, u));
                add(hash(lights(6, u2, l2, ur, ul, u, l), lights(6, u2r, u2l, ur2, ul2, l3)));
                add(hash(u, u2, u3));
                add(hash(static_cast<std::uint64_t>(light(l) * 3 + light(u) * 3 - light(ul) * 2 + 2048) >> 3, static_cast<std::uint64_t>(light(l) - light(l2) + 256) >> 3));
                add(hash(guess, source, other));
                add(hash(guess, four));
                add(hash(guess, h6));
                add(hash(guess, l, u));
                add(hash(follow[0]->last, follow[1]->last, source));
                add(hash(guess, l));
                add(hash(guess, u, ur));
                add(hash(guess, other, l, u));
                model.kind = alike + (source == 3 ? 32 : 0);
                model.choice = hits & 31;
            };
            int chance = 0;
            if constexpr (kCertain)
                chance = certain.chance(source, hits, {l | u << 16, l | u << 16 | ur << 32, h6, h12, h20, hash(number, l | u << 16), hash(guess, source, other), hash(hits & 255, source, guess)});
            const std::uint32_t pixel = kDecode ? 0u : colours.number(p.pixels[i]);
            const std::uint32_t hit = code_hit<kCertain>(model, certain, source, hits, pixel == guess ? 1 : 0, chance, set);
            std::uint32_t v = guess;
            if (hit == 0) {
                const auto expect = [&](std::size_t e, std::uint64_t colour, std::size_t trust) {
                    if (colour != kOutside && colour != guess && colours.holds(static_cast<std::uint32_t>(colour)))
                        model.expected[e] = {static_cast<std::uint32_t>(colour), static_cast<int>(trust)};
                };
                expect(0, l, alike);
                expect(1, u, alike);
                for (std::size_t f = 0; f < 2; ++f)
                    if (follow[f]->last != 0)
                        expect(2 + f, follow[f]->last - 1u, 0);
                expect(4, ur, alike);
                expect(5, ul, alike);
                model.may_follow = colours.may_follow();
                v = model.code(4 + source, 16, pixel);
                model.may_follow = nullptr;
            }
            hits = hits << 1 | hit;
            for (Followers* f : follow)
                f->learn(v);
            last.row(0)[x] = static_cast<std::uint16_t>(v);
            if constexpr (kDecode)
                p.pixels[i] = colours.index(v);
        }
    }
}

}  // namespace palette_detail

// The code of `pictures`, as colours or by the indices alone, with 2^bits buckets per context.
inline std::vector<std::uint8_t> encode_palette_pictures(std::span<const PalettePicture> pictures, int bits, bool colours)
{
    using namespace palette_detail;
    std::vector<std::uint8_t> out;
    const auto run = [&](auto model, const auto& code) {
        code(*model, pictures);
        model->finish();
    };
    constexpr std::span<const std::uint8_t> none;
    if (colours)
        run(std::make_unique<ColourModel<false>>(bits, &out, none), code_colours<false, true>);
    else
        run(std::make_unique<PaletteModel<false, true>>(bits, &out, none), code_pictures<false, true>);
    return out;
}

// Writes the pixels of `pictures` from that code, or from that of the earlier
// format, which asks the model for every pixel (`certain` false).
inline void decode_palette_pictures(std::span<const std::uint8_t> code, std::span<const PalettePicture> pictures, int bits, bool colours, bool certain)
{
    using namespace palette_detail;
    const auto run = [&]<bool kCertain>() {
        if (colours)
            code_colours<true, kCertain>(*std::make_unique<ColourModel<true>>(bits, nullptr, code), pictures);
        else
            code_pictures<true, kCertain>(*std::make_unique<PaletteModel<true, kCertain>>(bits, nullptr, code), pictures);
    };
    certain ? run.template operator()<true>() : run.template operator()<false>();
}

}  // namespace flz::detail
