#include <algorithm>
#include <array>
#include <cstring>
#include <string>

#include "code_filter.hpp"
#include "flz/flz.hpp"
#include "format.hpp"
#include "model.hpp"
#include "table_coding.hpp"

namespace flz {
namespace {

using namespace detail;

[[noreturn]] void corrupt(const char* what)
{
    throw Error(std::string("corrupt FLZ stream: ") + what);
}

// Most-significant-bit-first reader that refuses to read past its input.
class BitReader {
public:
    explicit BitReader(std::span<const std::uint8_t> data) : data_(data) {}

    std::uint32_t bit() { return bits(1); }

    // n <= 32
    std::uint32_t bits(int n)
    {
        if (n == 0)
            return 0;
        if (count_ < n) {
            refill();
            if (count_ < n)
                corrupt("unexpected end of data");
        }
        const auto value = static_cast<std::uint32_t>(buffer_ >> (64 - n));
        buffer_ <<= n;
        count_ -= n;
        return value;
    }

    // Exponent of `exponent_bits` bits, then the mantissa below its implicit leading one.
    std::uint32_t value(int exponent_bits)
    {
        const std::uint32_t width = bits(exponent_bits);
        if (width == 0)
            return 0;
        if (width > 32)
            corrupt("value wider than 32 bits");
        return (std::uint32_t{1} << (width - 1)) | bits(static_cast<int>(width) - 1);
    }

private:
    void refill()
    {
        while (count_ <= 56 && position_ < data_.size()) {
            buffer_ |= static_cast<std::uint64_t>(data_[position_++]) << (56 - count_);
            count_ += 8;
        }
    }

    std::span<const std::uint8_t> data_;
    std::size_t position_ = 0;
    std::uint64_t buffer_ = 0;
    int count_ = 0;
};

// Modelled stream (kModelled): the range-coded stream that follows the
// header byte, decoded with the models the encoder used.
template <LiteralContexts kContexts>
void decode_modelled(std::span<const std::uint8_t> stream, std::span<std::uint8_t> output)
{
    const ContextFields f = kModelledFields;
    RangeDecoder in(stream);
    StreamModels m(output.size());
    LiteralModel<kContexts> literals(output.size());
    std::uint8_t* const out = output.data();
    const std::size_t size = output.size();
    std::size_t pos = 0;
    std::uint64_t base_band = 0;      // offset of the previous match divided by 64
    std::size_t recent_distance = 0;  // distance of the most recent match, 1 after a run
    std::array<std::uint32_t, kRecentDistances> recent{};  // recent match distances, 0 until set
    SymbolKind previous = kKindLiteral;

    const auto value = [](std::uint32_t v) {
        if (v == ValueModel::kInvalid)
            corrupt("value wider than its field");
        return std::uint64_t{v};
    };

    while (pos < size) {
        // A valid stream is read exactly to its end, never beyond.
        if (in.overrun() > 0)
            corrupt("modelled stream ends early");
        m.flags.set_context(pos ? out[pos - 1] : 0);
        if (in.flag(m.flags) == kFlagLiteral) {
            LiteralContext c;
            c.history = byte_history(out, pos);
            c.expected = recent_distance ? out[pos - recent_distance] : -1;
            c.after_match = previous != kKindLiteral;
            c.word_position = static_cast<std::uint32_t>(pos & 3);
            literals.prepare(out, pos, c);
            out[pos++] = literals.code(in, c);
            previous = kKindLiteral;
            continue;
        }

        bool split = false;
        std::uint64_t code = value(m.codes.code(in, StreamModels::code_selector(previous), f.offset_bits, 0, &split));
        if (!is_repeat_code(code) && code != kBaseOffset && code != kRun && code < kFirstOffset)
            corrupt("code unused in modelled streams");
        const std::uint64_t length_field =
            value(m.lengths.code(in, StreamModels::length_selector(static_cast<std::uint32_t>(code), pos), f.length_bits));
        if (split) {
            // The two low bits of the offset follow from those of the distance:
            // offset = distance - length + kFirstOffset.
            const std::uint64_t distance_low = m.distance_low.code(in, recent[0]);
            code |= (distance_low - (length_field + kMinMatchLength) + kFirstOffset) & 3;
        }
        if (code == kRun) {
            const std::uint64_t length = length_field + kMinRunLength;
            if (pos == 0)
                corrupt("run before the first byte");
            if (length > size - pos)
                corrupt("run past the end of output");
            std::memset(out + pos, out[pos - 1], static_cast<std::size_t>(length));
            pos += static_cast<std::size_t>(length);
            recent_distance = 1;
            previous = kKindRun;
            continue;
        }

        const std::uint64_t length = length_field + kMinMatchLength;
        const bool repeated = is_repeat_code(code);
        if (repeated) {
            const std::uint64_t d = recent[repeat_index(code)];
            if (d < length)
                corrupt("repeated distance shorter than the match");
            use_recent(recent, repeat_index(code));
            code = d - length + kFirstOffset;
        } else if (code == kBaseOffset) {
            code = value(m.indexes.code(in, 0, kBaseIndexBits)) + (base_band << kBaseIndexBits);
            if (code < kFirstOffset)
                corrupt("match offset collides with a reserved code");
        }
        base_band = code >> kBaseIndexBits;
        // distance >= length, so source and destination never overlap.
        const std::uint64_t distance = code - kFirstOffset + length;
        if (distance > pos)
            corrupt("match reaches before the start of output");
        if (length > size - pos)
            corrupt("match past the end of output");
        std::memcpy(out + pos, out + pos - distance, static_cast<std::size_t>(length));
        pos += static_cast<std::size_t>(length);
        recent_distance = static_cast<std::size_t>(distance);
        if (!repeated)
            push_recent(recent, static_cast<std::uint32_t>(distance));
        previous = kKindMatch;
    }
    if (in.overrun() > 0)
        corrupt("modelled stream ends early");
}

// Byte codes (kByteCodes): blocks of Huffman-coded sequences and literals
// (table_coding.hpp).
void decode_byte_coded(std::span<const std::uint8_t> stream, std::span<std::uint8_t> output)
{
    LsbReader in(stream);
    std::vector<std::uint16_t> literal_tables(kMaxLiteralTables * kTableEntries);
    std::vector<std::uint16_t> literal_count_table(kTableEntries), length_table(kTableEntries), distance_table(kTableEntries);
    std::array<std::uint16_t, std::size_t{1} << kMaxLengthCodeLength> length_code{};
    std::array<std::size_t, kLiteralContexts> literal_table_of{};  // offset of the table of each context
    std::vector<std::uint8_t> lengths;

    std::uint8_t* const out = output.data();
    const std::size_t size = output.size();
    std::size_t pos = 0;
    std::array<std::uint32_t, kRecentDistances> recent{};  // 0 until set

    const auto symbol = [&](const std::uint16_t* table) {
        const std::uint16_t e = table[in.peek(kMaxCodeLength)];
        in.skip(e & 15);
        return static_cast<std::uint32_t>(e >> 4);
    };
    const auto value = [&](const std::uint16_t* table) {
        in.refill();
        const std::uint32_t s = symbol(table);
        if (s >= kValueSymbols)
            corrupt("bad value code");
        return bucket_base(s) + in.bits(bucket_extra_bits(s));
    };
    // Reads the code lengths of one table of `symbols` symbols and builds it.
    const auto read_table = [&](std::size_t symbols, std::uint16_t* table) {
        lengths.assign(symbols, 0);
        for (std::size_t i = 0; i < symbols;) {
            in.refill();
            const std::uint16_t e = length_code[in.peek(kMaxLengthCodeLength)];
            in.skip(e & 15);
            const std::uint32_t t = e >> 4;
            if (t <= static_cast<std::uint32_t>(kMaxCodeLength)) {
                lengths[i++] = static_cast<std::uint8_t>(t);
                continue;
            }
            std::size_t n;
            std::uint8_t l = 0;
            if (t == 12) {
                if (i == 0)
                    corrupt("length repeat at the start of a table");
                l = lengths[i - 1];
                n = 3 + in.bits(2);
            } else if (t == 13) {
                n = 3 + in.bits(3);
            } else {
                n = 11 + in.bits(7);
            }
            if (n > symbols - i)
                corrupt("code lengths overrun their table");
            std::fill_n(lengths.begin() + static_cast<std::ptrdiff_t>(i), n, l);
            i += n;
        }
        return build_decode_table(lengths, table);
    };

    while (pos < size) {
        in.refill();
        const std::size_t block_bytes = in.bits(32);
        in.refill();
        const std::size_t sequences = in.bits(32);
        if (block_bytes == 0 || block_bytes > size - pos)
            corrupt("bad block size");
        const std::uint32_t mode = in.bits(2);
        const std::size_t tables = std::size_t{in.bits(8)} + 1;
        if (tables > kMaxLiteralTables)
            corrupt("too many literal tables");
        if (tables > 1) {
            const int width = static_cast<int>(std::bit_width(tables - 1));
            const std::size_t step = kLiteralContexts / context_map_entries(mode);
            for (std::size_t c = 0; c < kLiteralContexts; c += step) {
                in.refill();
                const std::size_t g = in.bits(width);
                if (g >= tables)
                    corrupt("bad literal table number");
                std::fill_n(literal_table_of.begin() + static_cast<std::ptrdiff_t>(c), step, g * kTableEntries);
            }
        } else {
            literal_table_of.fill(0);
        }
        std::array<std::uint8_t, kLengthCodeSymbols> length_code_lengths{};
        for (auto& l : length_code_lengths) {
            in.refill();
            l = static_cast<std::uint8_t>(in.bits(3));
        }
        if (!build_decode_table(length_code_lengths, length_code.data(), kMaxLengthCodeLength))
            corrupt("bad length code");
        // A literal table may be empty if its contexts never occur; reading
        // from it then yields zero bytes, which only damaged input asks for.
        for (std::size_t g = 0; g < tables; ++g)
            if (!read_table(256, literal_tables.data() + g * kTableEntries) &&
                std::any_of(lengths.begin(), lengths.end(), [](std::uint8_t l) { return l != 0; }))
                corrupt("bad literal table");
        const bool counts_ok = read_table(kValueSymbols, literal_count_table.data());
        const bool lengths_ok = read_table(kValueSymbols, length_table.data());
        const bool distances_ok = read_table(kDistanceSymbols, distance_table.data());
        if (sequences > 0 && !(counts_ok && lengths_ok && distances_ok))
            corrupt("bad sequence table");

        const std::size_t block_end = pos + block_bytes;
        const auto literals = [&](std::size_t n) {
            if (n > block_end - pos)
                corrupt("literals past the end of the block");
            for (std::size_t k = 0; k < n; ++k) {
                if (in.available() < kMaxCodeLength)
                    in.refill();
                const std::uint8_t previous = pos >= 1 ? out[pos - 1] : 0;
                const std::uint8_t before = pos >= 2 ? out[pos - 2] : 0;
                const std::size_t context = literal_context(previous, before, pos, mode);
                out[pos] = static_cast<std::uint8_t>(symbol(literal_tables.data() + literal_table_of[context]));
                ++pos;
            }
        };
        for (std::size_t i = 0; i < sequences; ++i) {
            literals(value(literal_count_table.data()));
            in.refill();
            const std::uint32_t d = symbol(distance_table.data());
            std::uint64_t distance;
            if (d < kRecentDistances) {
                distance = recent[d];
                use_recent(recent, d);
            } else if (d == kDistanceRun) {
                distance = 1;
            } else {
                if (d - kFirstDistanceBucket >= kValueSymbols)
                    corrupt("bad distance code");
                distance = std::uint64_t{bucket_base(d - kFirstDistanceBucket)} + in.bits(bucket_extra_bits(d - kFirstDistanceBucket)) + 1;
                if (distance > size)
                    corrupt("match reaches before the start of output");
                push_recent(recent, static_cast<std::uint32_t>(distance));
            }
            const std::uint64_t length = std::uint64_t{value(length_table.data())} + 1;
            if (distance == 0 || distance > pos)
                corrupt("match reaches before the start of output");
            if (length > block_end - pos)
                corrupt("match past the end of the block");
            const std::uint8_t* from = out + pos - distance;
            if (distance >= length) {
                std::memcpy(out + pos, from, static_cast<std::size_t>(length));
            } else {
                for (std::size_t k = 0; k < length; ++k)
                    out[pos + k] = from[k];
            }
            pos += static_cast<std::size_t>(length);
        }
        literals(block_end - pos);
        if (in.consumed_beyond_end())
            corrupt("byte-coded stream ends early");
    }
}

}  // namespace

void decode_stream(std::span<const std::uint8_t> packed, std::span<std::uint8_t> output)
{
    if (output.empty())
        return;
    if (packed.empty())
        corrupt("missing header");

    std::uint8_t header_flags = packed[0];
    if (header_flags & ~kKnownHeaderFlags)
        corrupt("unknown header flags");
    if (header_flags & (kByteCodes | kModelled)) {
        // The code region table, when present, sits between byte 0 and the stream.
        std::size_t start = 1;
        std::vector<CodeRegion> regions;
        if (header_flags & kCodeRegions) {
            if (!read_code_regions(packed, start, output.size(), regions))
                corrupt("bad code region table");
            header_flags &= static_cast<std::uint8_t>(~kCodeRegions);
        }
        const std::span<const std::uint8_t> stream = packed.subspan(start);
        if (header_flags & kByteCodes) {
            if (header_flags != kByteCodes)
                corrupt("byte-coded stream with other header flags");
            decode_byte_coded(stream, output);
        } else {
            const std::uint8_t literal_flags = header_flags & kLiteralContextFlags;
            if ((header_flags & ~literal_flags) != kModelled || (literal_flags & (literal_flags - 1)) != 0)
                corrupt("modelled stream with other header flags");
            if (literal_flags == kWordContexts)
                decode_modelled<LiteralContexts::kWords>(stream, output);
            else if (literal_flags == kTextContexts)
                decode_modelled<LiteralContexts::kText>(stream, output);
            else if (literal_flags == kRichTextContexts)
                decode_modelled<LiteralContexts::kRichText>(stream, output);
            else
                decode_modelled<LiteralContexts::kPlain>(stream, output);
        }
        filter_code(output, regions, false);
        return;
    }
    if (header_flags & kLiteralContextFlags)
        corrupt("literal contexts without a modelled stream");

    std::span<const std::uint8_t> bit_stream = packed.subspan(1);
    std::span<const std::uint8_t> alphabet;
    if (header_flags & kHasAlphabet) {
        if (packed.size() < 5)
            corrupt("truncated header");
        // The stored offset is relative to byte 1.
        const std::size_t alphabet_at = std::size_t{1} + load_le32(packed.data() + 1);
        if (alphabet_at < 5 || alphabet_at >= packed.size())
            corrupt("alphabet offset out of range");
        const std::size_t alphabet_size = std::size_t{packed[alphabet_at]} + 1;
        if (alphabet_size > packed.size() - alphabet_at - 1)
            corrupt("truncated alphabet");
        alphabet = packed.subspan(alphabet_at + 1, alphabet_size);
        bit_stream = packed.subspan(5, alphabet_at - 5);
    }

    std::array<int, kNumContexts> offset_exponent{};
    std::array<int, kNumContexts> length_exponent{};
    for (std::size_t c = 0; c < kNumContexts; ++c) {
        const ContextFields fields = context_fields(c + 1, header_flags);
        offset_exponent[c] = exponent_width(fields.offset_bits);
        length_exponent[c] = exponent_width(fields.length_bits);
    }

    BitReader in(bit_stream);
    std::uint8_t* const out = output.data();
    const std::size_t size = output.size();
    std::size_t pos = 0;

    std::size_t context = 0;
    int literal_bits = 8;
    std::uint32_t literal_base = 0;
    std::uint64_t base_band = 0;     // offset of the previous match divided by 64
    std::uint32_t flagless_left = 0; // symbols left in the current block

    while (pos < size) {
        if (flagless_left > 0) {
            --flagless_left;
        } else if (in.bit() == kFlagLiteral) {
            const std::uint64_t index = std::uint64_t{in.bits(literal_bits)} + literal_base;
            if (!alphabet.empty()) {
                if (index >= alphabet.size())
                    corrupt("literal outside the alphabet");
                out[pos++] = alphabet[index];
            } else {
                if (index > 0xFF)
                    corrupt("literal out of range");
                out[pos++] = static_cast<std::uint8_t>(index);
            }
            continue;
        }

        std::uint64_t code = in.value(offset_exponent[context]);
        if (code >= kContext1 && code <= kContext3) {
            context = static_cast<std::size_t>(code - kContext1);
            continue;
        }
        if (code == kLiteralSwitch) {
            const std::uint32_t v = in.value(exponent_width(kLiteralSwitchBits));
            literal_base = v / 9;
            literal_bits = static_cast<int>(v % 9);
            continue;
        }

        const std::uint64_t length_field = in.value(length_exponent[context]);
        if (code == kRun) {
            const std::uint64_t length = length_field + kMinRunLength;
            if (pos == 0)
                corrupt("run before the first byte");
            if (length > size - pos)
                corrupt("run past the end of output");
            std::memset(out + pos, out[pos - 1], static_cast<std::size_t>(length));
            pos += static_cast<std::size_t>(length);
            continue;
        }
        if (code == kBlock) {
            flagless_left = static_cast<std::uint32_t>(length_field + kMinBlockLength);
            continue;
        }
        if (code == kBaseOffset)
            code = in.value(exponent_width(kBaseIndexBits)) + (base_band << kBaseIndexBits);

        base_band = code >> kBaseIndexBits;
        const std::uint64_t length = length_field + kMinMatchLength;
        if (code < kFirstOffset)
            corrupt("match offset collides with a reserved code");
        // distance >= length, so source and destination never overlap.
        const std::uint64_t distance = code - kFirstOffset + length;
        if (distance > pos)
            corrupt("match reaches before the start of output");
        if (length > size - pos)
            corrupt("match past the end of output");
        std::memcpy(out + pos, out + pos - distance, static_cast<std::size_t>(length));
        pos += static_cast<std::size_t>(length);
    }
}

}  // namespace flz
