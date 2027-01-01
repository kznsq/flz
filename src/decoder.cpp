#include <algorithm>
#include <array>
#include <atomic>
#include <cstring>
#include <future>
#include <optional>
#include <string>

#include "code_filter.hpp"
#include "jpeg_coding.hpp"
#include "pdf_coding.hpp"
#include "pdf_text_coding.hpp"
#include "database_coding.hpp"
#include "generated_coding.hpp"
#include "tar_coding.hpp"
#include "gif_coding.hpp"
#include "number_coding.hpp"
#include "number_table_coding.hpp"
#include "object_coding.hpp"
#include "program_coding.hpp"
#include "record_coding.hpp"
#include "word_coding.hpp"
#include "bitmap_coding.hpp"
#include "sample_coding.hpp"
#include "video_coding.hpp"
#include "zip_coding.hpp"
#include "png_coding.hpp"
#include "raw_filter.hpp"
#include "source_filter.hpp"
#include "text_split.hpp"
#include "xml_filter.hpp"
#include "flz/flz.hpp"
#include "format.hpp"
#include "model.hpp"
#include "molecule_coding.hpp"
#include "page_memory.hpp"
#include "rule_coding.hpp"
#include "table_coding.hpp"
#include "token_coding.hpp"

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
// header byte, decoded with the models the encoder used and the fields `f`;
// `head_sources` when the header has kHeadSources.
template <LiteralContexts kContexts>
void decode_modelled(std::span<const std::uint8_t> stream, std::span<std::uint8_t> output, const ContextFields f,
                     bool head_sources)
{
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
    // The context of the literal model for byte `at` of the output.
    const auto literal_context = [&](std::size_t at, bool after_match) {
        LiteralContext c;
        c.history = byte_history(out, at);
        c.expected = recent_distance ? out[at - recent_distance] : -1;
        c.after_match = after_match;
        c.word_position = static_cast<std::uint32_t>(at & 3);
        literals.prepare(out, at, c);
        return c;
    };
    // Head-named sources: the places of each two-byte string, in order, for
    // the places before `indexed` (made when the first kHeadMatch comes);
    // places more than kHeadWindow bytes back are dropped now and then.
    PagePool pool;
    std::vector<PoolVector<std::uint32_t>> places;
    std::size_t indexed = 0, pruned = 0;
    const auto index_places = [&](std::size_t end) {
        if (places.empty())
            places.resize(std::size_t{1} << 16, PoolVector<std::uint32_t>(PoolAllocator<std::uint32_t>(pool)));
        for (; indexed < end; ++indexed)
            places[std::size_t{out[indexed]} << 8 | out[indexed + 1]].push_back(static_cast<std::uint32_t>(indexed));
        if (indexed - pruned >= kHeadWindow) {
            const std::size_t oldest = indexed - kHeadWindow;
            for (auto& list : places)
                list.erase(list.begin(), std::lower_bound(list.begin(), list.end(), oldest));
            pruned = indexed;
        }
    };

    while (pos < size) {
        // A valid stream is read exactly to its end, never beyond.
        if (in.overrun() > 0)
            corrupt("modelled stream ends early");
        m.flags.set_context(pos ? out[pos - 1] : 0);
        if (in.flag(m.flags) == kFlagLiteral) {
            const LiteralContext c = literal_context(pos, previous != kKindLiteral);
            out[pos++] = literals.code(in, c);
            previous = kKindLiteral;
            continue;
        }

        bool split = false;
        std::uint64_t code = value(m.codes.code(in, StreamModels::code_selector(previous), f.offset_bits, 0, &split));
        if (!is_repeat_code(code) && code != kBaseOffset && code != kRun && code < kFirstOffset &&
            !(head_sources && code == kHeadMatch))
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
        const bool head_named = code == kHeadMatch;
        if (head_named) {
            // The head as literals, then the rank of the source among the
            // earlier places that start with it.
            if (length > size - pos)
                corrupt("match past the end of output");
            for (std::size_t k = 0; k < kHeadBytes; ++k) {
                const LiteralContext c = literal_context(pos + k, k == 0 && previous != kKindLiteral);
                out[pos + k] = literals.code(in, c);
            }
            index_places(pos);
            const std::uint64_t rank = value(m.ranks.code(in, StreamModels::rank_selector(length), f.offset_bits));
            const auto& list = places[std::size_t{out[pos]} << 8 | out[pos + 1]];
            if (rank >= list.size())
                corrupt("head-named source beyond the places of its head");
            const std::uint64_t d = pos - list[list.size() - 1 - static_cast<std::size_t>(rank)];
            if (d < length)
                corrupt("head-named source overlaps its match");
            if (d > kHeadWindow)
                corrupt("head-named source beyond the window of heads");
            code = d - length + kFirstOffset;
        }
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
        if (head_sources && !repeated && !head_named) {
            // The literal model learns the head, as the encoder's did.
            for (std::size_t k = 0; k < kHeadBytes; ++k) {
                LearningCoder learn;
                literals.code(learn, literal_context(pos + k, k == 0 && previous != kKindLiteral), out[pos + k]);
            }
        }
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
// Reads one symbol of a table of kTableEntries entries; at least kMaxCodeLength bits must be there.
FLZ_ALWAYS_INLINE std::uint32_t read_symbol(LsbReader& in, const std::uint16_t* table)
{
    const std::uint16_t e = table[in.peek(kMaxCodeLength)];
    in.skip(e & 15);
    return static_cast<std::uint32_t>(e >> 4);
}

// Reads an escaped count or length: its bucket's symbol and the bits after it.
FLZ_ALWAYS_INLINE std::uint32_t read_value(LsbReader& in, const std::uint16_t* table)
{
    in.refill();
    const std::uint32_t s = read_symbol(in, table);
    if (s >= kValueSymbols)
        corrupt("bad value code");
    return bucket_base(s) + in.bits(bucket_extra_bits(s));
}

// Copies `length` bytes to `to` from `distance` before it, where `room` bytes
// of output are left: most copies are short, so they go in whole steps of
// kStep bytes when that many are left after the copy, and the bytes written
// past its end are written again by what comes next.
FLZ_ALWAYS_INLINE void copy_match(std::uint8_t* to, std::size_t distance, std::size_t length, std::size_t room)
{
    constexpr std::size_t kStep = 16;
    const std::uint8_t* from = to - distance;
    if (distance >= kStep && room - length >= kStep) {
        std::uint8_t* const end = to + length;
        do {
            std::memcpy(to, from, kStep);
            to += kStep;
            from += kStep;
        } while (to < end);
    } else if (distance >= length) {
        std::memcpy(to, from, length);
    } else {
        for (std::size_t k = 0; k < length; ++k)
            to[k] = from[k];
    }
}

// What the header of a byte-coded block states, for decode_block.
struct ByteBlock {
    const std::uint16_t *literal_tables, *command_tables, *distance_tables, *count_table, *length_table;
    const std::size_t* literal_table_of;  // offset of the table of each context
    bool command_by_position;             // command tables by position modulo 4
    bool distance_by_length;              // distance tables by class of match length
    Record record;
    std::size_t sequences;
    std::size_t end;   // where the block ends in the output
    std::size_t size;  // of the whole output
};

// Decodes the sequences of one block, with a loop of its own for each context
// mode and for literals coded as bytes or as differences, so that a literal
// pays only for what its context looks at. The reader, the position and the
// recent distances are copied into local variables: the compiler keeps those
// in registers, while it would store and load anything the output's bytes
// might overlap.
template <std::uint32_t kMode, bool kDifferences>
void decode_block(const ByteBlock& block, std::uint8_t* const out, LsbReader& reader, std::size_t& position,
                  std::array<std::uint32_t, kRecentDistances>& recent_distances)
{
    constexpr bool kAbove = kDifferences || kMode == kContextAbove || kMode == kContextClasses;
    LsbReader in = reader;
    std::size_t pos = position;
    std::array<std::uint32_t, kRecentDistances> recent = recent_distances;
    const std::uint16_t *const literal_tables = block.literal_tables, *const command_tables = block.command_tables;
    const std::size_t* const literal_table_of = block.literal_table_of;
    const Record record = block.record;
    const std::size_t end = block.end, sequences = block.sequences, size = block.size;
    const std::size_t command_mask = block.command_by_position ? kCommandContexts - 1 : 0;

    // After the last sequence come the literals up to the end of the block.
    for (std::size_t i = 0; i <= sequences; ++i) {
        Command cmd{};
        std::size_t literals = end - pos;
        if (i < sequences) {
            in.refill();
            const std::uint32_t c = read_symbol(in, command_tables + (pos & command_mask) * kTableEntries);
            if (c >= kCommandSymbols)
                corrupt("bad command code");
            cmd = split_command(c);
            literals = cmd.count < kCountEscape ? cmd.count : std::size_t{read_value(in, block.count_table)} + kMinEscapedCount;
            if (literals > end - pos)
                corrupt("literals past the end of the block");
        }
        if (literals > 0) {
            // The four bytes before a literal, the latest lowest.
            std::uint32_t history = 0;
            if (pos >= 4)
                history = static_cast<std::uint32_t>(out[pos - 4]) << 24 | static_cast<std::uint32_t>(out[pos - 3]) << 16 |
                          static_cast<std::uint32_t>(out[pos - 2]) << 8 | out[pos - 1];
            else
                for (std::size_t k = pos; k > 0; --k)
                    history = history << 8 | out[pos - k];
            const std::uint32_t distance = recent[0];
            for (std::size_t k = 0; k < literals; ++k) {
                if (in.available() < kMaxCodeLength)
                    in.refill();
                std::uint8_t above = 0;
                if constexpr (kAbove)
                    above = distance != 0 && distance <= pos ? out[pos - distance] : std::uint8_t{0};
                const std::size_t context = literal_context({pos, static_cast<std::uint8_t>(history), static_cast<std::uint8_t>(history >> 8),
                                                             static_cast<std::uint8_t>(history >> 24), above, k},
                                                            kMode, record);
                const std::uint32_t code = read_symbol(in, literal_tables + literal_table_of[context]);
                const auto byte = static_cast<std::uint8_t>(code + (kDifferences ? above : 0));
                out[pos++] = byte;
                history = history << 8 | byte;
            }
        }
        if (i == sequences)
            break;
        const std::uint64_t length = cmd.length < kLengthEscape ? std::uint64_t{cmd.length} + 1 : std::uint64_t{read_value(in, block.length_table)} + kMinEscapedLength;
        std::uint64_t distance;
        if (cmd.kind < kRecentDistances) {
            distance = recent[cmd.kind];
            use_recent(recent, cmd.kind);
        } else if (cmd.kind == kDistanceRun) {
            distance = 1;
        } else {
            in.refill();
            const std::uint32_t d = read_symbol(in, block.distance_tables + (block.distance_by_length ? distance_class(length) : 0) * kTableEntries);
            if (d >= kDistanceSymbols)
                corrupt("bad distance code");
            if (d >= kNearDistanceSymbol) {
                distance = near_distance(d, recent);
                if (distance == 0)
                    corrupt("near repeat of a missing distance");
            } else {
                distance = std::uint64_t{distance_base(d)} + (std::uint64_t{in.bits(distance_extra_bits(d))} << 2) + 1;
            }
            if (distance > size)
                corrupt("match reaches before the start of output");
            push_recent(recent, static_cast<std::uint32_t>(distance));
        }
        if (distance == 0 || distance > pos)
            corrupt("match reaches before the start of output");
        if (length > end - pos)
            corrupt("match past the end of the block");
        copy_match(out + pos, static_cast<std::size_t>(distance), static_cast<std::size_t>(length), size - pos);
        pos += static_cast<std::size_t>(length);
    }
    reader = in;
    position = pos;
    recent_distances = recent;
}

// Calls `f` with `mode` as a constant.
template <class F>
void for_mode(std::uint32_t mode, F&& f)
{
    switch (mode) {
    case kContextPosition: return f(std::integral_constant<std::uint32_t, kContextPosition>{});
    case kContextTextClass: return f(std::integral_constant<std::uint32_t, kContextTextClass>{});
    case kContextHighBits: return f(std::integral_constant<std::uint32_t, kContextHighBits>{});
    case kContextWord: return f(std::integral_constant<std::uint32_t, kContextWord>{});
    case kContextRecord: return f(std::integral_constant<std::uint32_t, kContextRecord>{});
    case kContextAbove: return f(std::integral_constant<std::uint32_t, kContextAbove>{});
    case kContextClasses: return f(std::integral_constant<std::uint32_t, kContextClasses>{});
    default: return f(std::integral_constant<std::uint32_t, kContextPrevious>{});
    }
}

void decode_byte_coded(std::span<const std::uint8_t> stream, std::span<std::uint8_t> output)
{
    LsbReader in(stream);
    std::vector<std::uint16_t> literal_tables(kMaxLiteralTables * kTableEntries);
    std::vector<std::uint16_t> command_tables(kCommandContexts * kTableEntries), distance_tables(kDistanceClasses * kTableEntries);
    std::vector<std::uint16_t> count_table(kTableEntries), length_table(kTableEntries);
    std::array<std::uint16_t, std::size_t{1} << kMaxLengthCodeLength> length_code{};
    std::array<std::size_t, kLiteralContexts> literal_table_of{};  // offset of the table of each context
    std::vector<std::uint8_t> lengths;

    std::uint8_t* const out = output.data();
    const std::size_t size = output.size();
    std::size_t pos = 0;
    std::array<std::uint32_t, kRecentDistances> recent{};  // 0 until set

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
        const std::uint32_t mode = in.bits(3);
        if (mode >= kContextModes)
            corrupt("bad literal context mode");
        Record record;
        if (mode == kContextRecord) {
            const std::uint32_t length = in.bits(8) + 1;
            if (length < kMinRecord)
                corrupt("bad record length");
            record = Record(length);
        }
        const std::size_t tables = std::size_t{in.bits(8)} + 1;
        if (tables > kMaxLiteralTables)
            corrupt("too many literal tables");
        if (tables > 1) {
            const int width = static_cast<int>(std::bit_width(tables - 1));
            const std::size_t step = context_map_step(mode), contexts = context_map_end(mode, record);
            for (std::size_t c = 0; c < contexts; c += step) {
                in.refill();
                const std::size_t g = in.bits(width);
                if (g >= tables)
                    corrupt("bad literal table number");
                std::fill_n(literal_table_of.begin() + static_cast<std::ptrdiff_t>(c), step, g * kTableEntries);
            }
        } else {
            literal_table_of.fill(0);
        }
        in.refill();
        const std::uint32_t command_mode = in.bits(1);   // command tables by position modulo 4
        const std::uint32_t distance_mode = in.bits(1);  // distance tables by class of match length
        const std::uint32_t difference_mode = in.bits(1);  // literals as differences from the byte at the latest distance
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
        // Any table but the literal tables may be empty when no sequence
        // uses it (a command table by position, an escape or distance table);
        // an empty table reads as symbol 0 without taking bits, which only
        // damaged input asks for.
        const auto read_optional = [&](std::size_t symbols, std::uint16_t* table) {
            if (!read_table(symbols, table) && std::any_of(lengths.begin(), lengths.end(), [](std::uint8_t l) { return l != 0; }))
                corrupt("bad sequence table");
        };
        for (std::size_t t = 0; t < (command_mode ? kCommandContexts : 1); ++t)
            read_optional(kCommandSymbols, command_tables.data() + t * kTableEntries);
        read_optional(kValueSymbols, count_table.data());
        read_optional(kValueSymbols, length_table.data());
        for (std::size_t t = 0; t < (distance_mode ? kDistanceClasses : 1); ++t)
            read_optional(kDistanceSymbols, distance_tables.data() + t * kTableEntries);

        const std::size_t block_end = pos + block_bytes;
        const ByteBlock block{literal_tables.data(), command_tables.data(), distance_tables.data(), count_table.data(), length_table.data(),
                              literal_table_of.data(), command_mode != 0, distance_mode != 0, record, sequences, block_end, size};
        const auto decode = [&](auto context_mode) {
            if (difference_mode)
                decode_block<decltype(context_mode)::value, true>(block, out, in, pos, recent);
            else
                decode_block<decltype(context_mode)::value, false>(block, out, in, pos, recent);
        };
        for_mode(mode, decode);
        if (in.consumed_beyond_end())
            corrupt("byte-coded stream ends early");
    }
}

// Token cells (kTokenCells): the model version and the limits, then blocks of coded events, decoded
// with the models the encoder used (token_coding.hpp).
void decode_token_cells(std::span<const std::uint8_t> stream, std::span<std::uint8_t> output)
{
    if (stream.size() < 5)
        corrupt("token cell stream without its limits");
    if (stream[0] != kTokenModelVersion)
        corrupt("token cell stream of an unknown model version");
    const TokenLimits limits{stream[2], stream[3], stream[4], stream[1]};
    if (!valid_limits(limits, output.size()))
        corrupt("token cell limits out of range");
    TokenModel model(limits, output.size());
    TokenDecoder in;
    std::size_t at = 5, pos = 0;
    while (pos < output.size()) {
        std::uint64_t size = 0;
        if (!read_varint(stream, at, size) || size > stream.size() - at)
            corrupt("token cell block larger than the data");
        if (!in.start(stream.subspan(at, static_cast<std::size_t>(size))))
            corrupt("bad token cell block");
        at += static_cast<std::size_t>(size);
        while (pos < output.size() && in.steps() < kBlockSteps) {
            const std::size_t covered = model.code(in, output.data(), pos, 0, 0, 0, 0);
            if (covered == 0)
                corrupt("bad token");
            pos += covered;
        }
        if (!in.finished())
            corrupt("token cell block does not end with its events");
    }
    if (at != stream.size())
        corrupt("data after the last token cell block");
}

// Decodes `stream`, the part after byte 0 of a stream with context models or
// byte codes and without a code region table, whose byte 0 was `header_flags`.
void decode_coded(std::uint8_t header_flags, std::span<const std::uint8_t> stream, std::span<std::uint8_t> output)
{
    if (header_flags & kByteCodes) {
        if (header_flags != kByteCodes)
            corrupt("byte-coded stream with other header flags");
        decode_byte_coded(stream, output);
        return;
    }
    const std::uint8_t literal_flags = header_flags & kLiteralContextFlags;
    const std::uint8_t wide = header_flags & kWideDistances;
    const std::uint8_t heads = header_flags & kHeadSources;
    if ((header_flags & ~literal_flags & ~wide & ~heads) != kModelled || (literal_flags & (literal_flags - 1)) != 0)
        corrupt("modelled stream with other header flags");
    const ContextFields f = wide ? kWideModelledFields : kModelledFields;
    if (literal_flags == kWordContexts)
        decode_modelled<LiteralContexts::kWords>(stream, output, f, heads != 0);
    else if (literal_flags == kTextContexts)
        decode_modelled<LiteralContexts::kText>(stream, output, f, heads != 0);
    else if (literal_flags == kRichTextContexts)
        decode_modelled<LiteralContexts::kRichText>(stream, output, f, heads != 0);
    else
        decode_modelled<LiteralContexts::kPlain>(stream, output, f, heads != 0);
}

// Whether the region table at `at` is that of a transformed source text:
// one region, of kind kSource.
bool is_source_table(std::span<const std::uint8_t> packed, std::size_t at)
{
    return packed.size() - at >= 2 && packed[at] == 1 && packed[at + 1] == static_cast<std::uint8_t>(CodeKind::kSource);
}

// Reads the table of a transformed source text at `at` (its one region must
// cover the whole output) and moves `at` past it; returns the size of the
// transformed text, which holds at most one byte more per line than the
// output.
std::size_t source_text_size(std::span<const std::uint8_t> packed, std::size_t& at, std::size_t output_size)
{
    std::vector<CodeRegion> regions;
    std::uint64_t size = 0;
    if (!read_code_regions(packed, at, output_size, regions) || regions.size() != 1 || regions[0].kind != CodeKind::kSource ||
        regions[0].offset != 0 || regions[0].size != output_size || !read_varint(packed, at, size) || size == 0 ||
        size > 2 * static_cast<std::uint64_t>(output_size) + 1)
        corrupt("bad source text table");
    return static_cast<std::size_t>(size);
}

// Whether the region table at `at` is that of the zlib streams of PDF
// documents: one region, of kind kPdf.
bool is_pdf_table(std::span<const std::uint8_t> packed, std::size_t at)
{
    return packed.size() - at >= 2 && packed[at] == 1 && packed[at + 1] == static_cast<std::uint8_t>(CodeKind::kPdf);
}

// Whether the region table at `at` is that of the deflate members of ZIP and
// gzip files: one region, of kind kZip.
bool is_zip_table(std::span<const std::uint8_t> packed, std::size_t at)
{
    return packed.size() - at >= 2 && packed[at] == 1 && packed[at + 1] == static_cast<std::uint8_t>(CodeKind::kZip);
}

// Whether the region table at `at` is that of an H.264 video: one region, of
// kind kVideo.
bool is_video_table(std::span<const std::uint8_t> packed, std::size_t at)
{
    return packed.size() - at >= 2 && packed[at] == 1 && packed[at + 1] == static_cast<std::uint8_t>(CodeKind::kVideo);
}

// Whether the region table at `at` is that of an input whose numerals are
// coded as numbers: one region, of kind kNumbers.
bool is_number_table(std::span<const std::uint8_t> packed, std::size_t at)
{
    return packed.size() - at >= 2 && packed[at] == 1 && packed[at + 1] == static_cast<std::uint8_t>(CodeKind::kNumbers);
}

// Whether the region table at `at` is that of an input whose arrays of
// binary samples are coded as samples: one region, of kind kSamples.
bool is_sample_table(std::span<const std::uint8_t> packed, std::size_t at)
{
    return packed.size() - at >= 2 && packed[at] == 1 && packed[at + 1] == static_cast<std::uint8_t>(CodeKind::kSamples);
}

// Whether the region table at `at` is that of an input whose PDF text was
// taken out of its drawing operators: one region, of kind kPdfText.
bool is_pdf_text_table(std::span<const std::uint8_t> packed, std::size_t at)
{
    return packed.size() - at >= 2 && packed[at] == 1 && packed[at + 1] == static_cast<std::uint8_t>(CodeKind::kPdfText);
}

// Whether the region table at `at` is that of an input whose GIF pictures'
// LZW data was decompressed in place: one region, of kind kGif.
bool is_gif_table(std::span<const std::uint8_t> packed, std::size_t at)
{
    return packed.size() - at >= 2 && packed[at] == 1 && packed[at + 1] == static_cast<std::uint8_t>(CodeKind::kGif);
}

// Whether the region table at `at` is that of an input whose SQLite databases
// were opened: one region, of kind kDatabases.
bool is_database_table(std::span<const std::uint8_t> packed, std::size_t at)
{
    return packed.size() - at >= 2 && packed[at] == 1 && packed[at + 1] == static_cast<std::uint8_t>(CodeKind::kDatabases);
}

// Whether the region table at `at` is that of an input whose machine code is
// coded as instructions or whose page checksums or relocation tables are left
// out: one region, of kind kMachineCode or kPrograms.
bool is_program_table(std::span<const std::uint8_t> packed, std::size_t at)
{
    return packed.size() - at >= 2 && packed[at] == 1 &&
           (packed[at + 1] == static_cast<std::uint8_t>(CodeKind::kMachineCode) || packed[at + 1] == static_cast<std::uint8_t>(CodeKind::kPrograms));
}

// Whether the region table at `at` is that of an input whose Alpha files
// have their sections sorted by kind: one region, of kind kObjects.
bool is_object_table(std::span<const std::uint8_t> packed, std::size_t at)
{
    return packed.size() - at >= 2 && packed[at] == 1 && packed[at + 1] == static_cast<std::uint8_t>(CodeKind::kObjects);
}

// Whether the region table at `at` is that of an archive whose files are
// sorted by kind: one region, of kind kTarOrder.
bool is_tar_table(std::span<const std::uint8_t> packed, std::size_t at)
{
    return packed.size() - at >= 2 && packed[at] == 1 && packed[at + 1] == static_cast<std::uint8_t>(CodeKind::kTarOrder);
}

// Whether `inner`, the packed stream inside a transform, opens with the table
// of a transform that only a ZIP table may stand before, that of an archive's
// files, or no other: of an H.264 video, of ZIP members, of an archive's files
// or of programs.
bool holds_outer(std::span<const std::uint8_t> inner)
{
    return inner.size() >= 3 && inner[0] == (kByteCodes | kCodeRegions) && (is_video_table(inner, 1) || is_zip_table(inner, 1) || is_tar_table(inner, 1) || is_program_table(inner, 1));
}

// Whether `inner` opens with the table of sections sorted by kind.
bool holds_objects(std::span<const std::uint8_t> inner)
{
    return inner.size() >= 3 && inner[0] == (kByteCodes | kCodeRegions) && is_object_table(inner, 1);
}

// Whether `inner`, the packed stream inside a transform, opens with the table
// of SQLite databases opened.
bool holds_databases(std::span<const std::uint8_t> inner)
{
    return inner.size() >= 3 && inner[0] == (kByteCodes | kCodeRegions) && is_database_table(inner, 1);
}

// Whether `inner`, the packed stream inside a transform, opens with the table
// of GIF pictures decompressed in place.
bool holds_gifs(std::span<const std::uint8_t> inner)
{
    return inner.size() >= 3 && inner[0] == (kByteCodes | kCodeRegions) && is_gif_table(inner, 1);
}

// Whether `inner`, the packed stream inside a transform, opens with the table
// of PDF text taken out of its drawing operators.
bool holds_pdf_text(std::span<const std::uint8_t> inner)
{
    return inner.size() >= 3 && inner[0] == (kByteCodes | kCodeRegions) && is_pdf_text_table(inner, 1);
}

// Whether `inner`, the packed stream inside a transform, opens with the table
// of a transform itself: of PDF documents, of an H.264 video, of ZIP members,
// of programs, of sections sorted by kind or of databases.
bool holds_transform(std::span<const std::uint8_t> inner)
{
    return holds_outer(inner) || holds_objects(inner) || holds_databases(inner) || (inner.size() >= 3 && inner[0] == (kByteCodes | kCodeRegions) && is_pdf_table(inner, 1));
}

// Whether `inner`, the packed stream inside a transform, opens with the table
// of numerals coded as numbers.
bool holds_numbers(std::span<const std::uint8_t> inner)
{
    return inner.size() >= 3 && inner[0] == (kByteCodes | kCodeRegions) && is_number_table(inner, 1);
}

// Whether `inner`, the packed stream inside a transform, opens with the table
// of arrays of samples coded as samples.
bool holds_samples(std::span<const std::uint8_t> inner)
{
    return inner.size() >= 3 && inner[0] == (kByteCodes | kCodeRegions) && is_sample_table(inner, 1);
}

// Whether the region table at `at` is that of a text coded as words: one
// region, of kind kWords.
bool is_word_table(std::span<const std::uint8_t> packed, std::size_t at)
{
    return packed.size() - at >= 2 && packed[at] == 1 && packed[at + 1] == static_cast<std::uint8_t>(CodeKind::kWords);
}

// Unpacks into `output` a text coded as words (word_coding.hpp): the region
// table at `at` (its one region must cover the whole output), then the word
// code to the end.
void decode_word_text(std::span<const std::uint8_t> packed, std::size_t at, std::span<std::uint8_t> output)
{
    std::vector<CodeRegion> regions;
    if (!read_code_regions(packed, at, output.size(), regions) || regions.size() != 1 || regions[0].kind != CodeKind::kWords ||
        regions[0].offset != 0 || regions[0].size != output.size() || output.size() > kMaxWordInput)
        corrupt("bad word table");
    if (!decode_words(packed.subspan(at), output))
        corrupt("word code does not fit the text");
}

// Whether the region table at `at` is that of an input whose text is packed
// apart: one region, of kind kTextApart.
bool is_mixed_table(std::span<const std::uint8_t> packed, std::size_t at)
{
    return packed.size() - at >= 2 && packed[at] == 1 && packed[at + 1] == static_cast<std::uint8_t>(CodeKind::kTextApart);
}
bool holds_text_apart(std::span<const std::uint8_t> inner)
{
    return inner.size() >= 3 && inner[0] == (kByteCodes | kCodeRegions) && is_mixed_table(inner, 1);
}

// Whether the region table at `at` is that of an input whose tables of
// molecules are taken out: one region, of kind kMolecules.
bool is_molecule_table(std::span<const std::uint8_t> packed, std::size_t at)
{
    return packed.size() - at >= 2 && packed[at] == 1 && packed[at + 1] == static_cast<std::uint8_t>(CodeKind::kMolecules);
}
bool holds_molecules(std::span<const std::uint8_t> inner)
{
    return inner.size() >= 3 && inner[0] == (kByteCodes | kCodeRegions) && is_molecule_table(inner, 1);
}

// Whether the region table at `at` is that of an input whose tables hold
// numbers that a rule makes short: one region, of kind kRules.
bool is_rule_table(std::span<const std::uint8_t> packed, std::size_t at)
{
    return packed.size() - at >= 2 && packed[at] == 1 && packed[at + 1] == static_cast<std::uint8_t>(CodeKind::kRules);
}
bool holds_rules(std::span<const std::uint8_t> inner)
{
    return inner.size() >= 3 && inner[0] == (kByteCodes | kCodeRegions) && is_rule_table(inner, 1);
}

// Whether the region table at `at` is that of an input whose black-and-white
// pictures are taken out: one region, of kind kBitmaps.
bool is_bitmap_table(std::span<const std::uint8_t> packed, std::size_t at)
{
    return packed.size() - at >= 2 && packed[at] == 1 && packed[at + 1] == static_cast<std::uint8_t>(CodeKind::kBitmaps);
}
bool holds_bitmaps(std::span<const std::uint8_t> inner)
{
    return inner.size() >= 3 && inner[0] == (kByteCodes | kCodeRegions) && is_bitmap_table(inner, 1);
}

// Whether the region table at `at` is that of an input whose strings made by
// a generator are replaced by their seeds: one region, of kind kGenerated.
bool is_generated_table(std::span<const std::uint8_t> packed, std::size_t at)
{
    return packed.size() - at >= 2 && packed[at] == 1 && packed[at + 1] == static_cast<std::uint8_t>(CodeKind::kGenerated);
}
bool holds_generated(std::span<const std::uint8_t> inner)
{
    return inner.size() >= 3 && inner[0] == (kByteCodes | kCodeRegions) && is_generated_table(inner, 1);
}

// Unpacks into `output` an input whose tables hold numbers that a rule makes
// short (rule_coding.hpp): the region table at `at` (its one region must cover
// the whole output), the tables with their rules, then the packed stream of
// the rest, side by side with the lists.
void decode_rules(std::span<const std::uint8_t> packed, std::size_t at, std::span<std::uint8_t> output)
{
    std::vector<CodeRegion> regions;
    RuleTable table;
    if (!read_code_regions(packed, at, output.size(), regions) || regions.size() != 1 || regions[0].kind != CodeKind::kRules || regions[0].offset != 0 ||
        regions[0].size != output.size() || !read_rule_table(packed, at, output.size(), table))
        corrupt("bad rule table");
    const std::span<const std::uint8_t> inner = packed.subspan(at);
    if (holds_transform(inner) || holds_pdf_text(inner) || holds_gifs(inner) || holds_molecules(inner) || holds_rules(inner) || holds_bitmaps(inner) || holds_generated(inner))
        corrupt("bad rule table");
    std::vector<std::uint8_t> rest(static_cast<std::size_t>(table.rest_size));
    std::vector<std::vector<std::uint32_t>> lists;
    auto beside = std::async(std::launch::async, [&] { return decode_lists(table, lists); });
    decode_stream(inner, rest);
    if (!beside.get() || !put_rules(table, lists, rest, output))
        corrupt("numbers of a rule do not fit the input");
}

// Unpacks into `output` an input whose strings made by a generator are
// replaced by their seeds (generated_coding.hpp): the region table at `at`
// (its one region must cover the whole output), the table with the seeds,
// then the packed stream of the rest, which has the size of the output and is
// unpacked into it, side by side with the seeds.
void decode_generated(std::span<const std::uint8_t> packed, std::size_t at, std::span<std::uint8_t> output)
{
    std::vector<CodeRegion> regions;
    GeneratedTable table;
    if (!read_code_regions(packed, at, output.size(), regions) || regions.size() != 1 || regions[0].kind != CodeKind::kGenerated || regions[0].offset != 0 ||
        regions[0].size != output.size() || !read_generated_table(packed, at, output.size(), table))
        corrupt("bad table of generated strings");
    const std::span<const std::uint8_t> inner = packed.subspan(at);
    if (holds_transform(inner) || holds_pdf_text(inner) || holds_gifs(inner) || holds_molecules(inner) || holds_bitmaps(inner) || holds_generated(inner))
        corrupt("bad table of generated strings");
    std::vector<std::uint32_t> seeds;
    auto beside = std::async(std::launch::async, [&] { return generated_seeds(table, seeds); });
    decode_stream(inner, output);
    if (!beside.get() || !put_generated(table, seeds, output))
        corrupt("generated strings do not fit the input");
}

// Unpacks into `output` an input whose tables of molecules were taken out
// (molecule_coding.hpp): the region table at `at` (its one region must cover
// the whole output), the table with the molecules' code, then the packed
// stream of the rest, side by side with them; it may hold the table of
// numerals coded as numbers but never that of another transform.
void decode_molecule_text(std::span<const std::uint8_t> packed, std::size_t at, std::span<std::uint8_t> output)
{
    std::vector<CodeRegion> regions;
    MoleculeTable table;
    if (!read_code_regions(packed, at, output.size(), regions) || regions.size() != 1 || regions[0].kind != CodeKind::kMolecules ||
        regions[0].offset != 0 || regions[0].size != output.size() || !read_molecule_table(packed, at, output.size(), table))
        corrupt("bad molecule table");
    const std::span<const std::uint8_t> inner = packed.subspan(at);
    if (holds_transform(inner) || holds_samples(inner) || holds_pdf_text(inner) || holds_gifs(inner) || holds_text_apart(inner) || holds_molecules(inner) || holds_rules(inner) || holds_bitmaps(inner) || holds_generated(inner))
        corrupt("bad molecule table");
    std::vector<std::uint8_t> rest(static_cast<std::size_t>(table.rest_size));
    MoleculeText molecules;
    auto beside = std::async(std::launch::async, [&] { return decode_molecules(table, output.size(), molecules); });
    decode_stream(inner, rest);
    if (!beside.get() || !put_molecules(molecules, rest, output))
        corrupt("molecules do not fit the input");
}

// Unpacks into `output` an input whose text is packed apart (text_split.hpp):
// the region table at `at` (its one region must cover the whole output), the
// table of the stretches of text, then the packed streams of the text and of
// the rest, side by side, which may hold the table of numerals coded as
// numbers but never that of another transform.
void decode_mixed(std::span<const std::uint8_t> packed, std::size_t at, std::span<std::uint8_t> output)
{
    std::vector<CodeRegion> regions;
    TextTable table;
    if (!read_code_regions(packed, at, output.size(), regions) || regions.size() != 1 || regions[0].kind != CodeKind::kTextApart ||
        regions[0].offset != 0 || regions[0].size != output.size() || !read_text_table(packed, at, output.size(), table))
        corrupt("bad text table");
    const std::span<const std::uint8_t> text_stream = packed.subspan(at, static_cast<std::size_t>(table.packed_text));
    const std::span<const std::uint8_t> other_stream = packed.subspan(at + static_cast<std::size_t>(table.packed_text));
    for (const auto& inner : {text_stream, other_stream})
        if (holds_transform(inner) || holds_samples(inner) || holds_pdf_text(inner) || holds_gifs(inner) || holds_text_apart(inner) || holds_molecules(inner) || holds_rules(inner) || holds_bitmaps(inner) || holds_generated(inner))
            corrupt("bad text table");
    std::vector<std::uint8_t> text(table.text);
    auto beside = std::async(std::launch::async, [&] { decode_stream(text_stream, text); });
    decode_stream(other_stream, output);
    beside.get();
    put_text(text, table.stretches, output);
}

// Whether the region table at `at` is that of data coded by its place in
// records: one region, of kind kRecords.
bool is_record_table(std::span<const std::uint8_t> packed, std::size_t at)
{
    return packed.size() - at >= 2 && packed[at] == 1 && packed[at + 1] == static_cast<std::uint8_t>(CodeKind::kRecords);
}

// Unpacks into `output` data coded by its place in records
// (record_coding.hpp): the region table at `at` (its one region must cover the
// whole output), then the record code to the end.
void decode_record_data(std::span<const std::uint8_t> packed, std::size_t at, std::span<std::uint8_t> output)
{
    std::vector<CodeRegion> regions;
    if (!read_code_regions(packed, at, output.size(), regions) || regions.size() != 1 || regions[0].kind != CodeKind::kRecords ||
        regions[0].offset != 0 || regions[0].size != output.size())
        corrupt("bad record table");
    if (!decode_records(packed.subspan(at), output))
        corrupt("bad record table");
}

// Whether the region table at `at` is that of tables of numbers coded by
// their layouts and by earlier tables: one region, of kind kNumberTables.
bool is_layout_table(std::span<const std::uint8_t> packed, std::size_t at)
{
    return packed.size() - at >= 2 && packed[at] == 1 && packed[at + 1] == static_cast<std::uint8_t>(CodeKind::kNumberTables);
}

// Unpacks into `output` tables of numbers (number_table_coding.hpp): the
// region table at `at` (its one region must cover the whole output), then
// their code to the end.
void decode_layouts(std::span<const std::uint8_t> packed, std::size_t at, std::span<std::uint8_t> output)
{
    std::vector<CodeRegion> regions;
    if (!read_code_regions(packed, at, output.size(), regions) || regions.size() != 1 || regions[0].kind != CodeKind::kNumberTables ||
        regions[0].offset != 0 || regions[0].size != output.size())
        corrupt("bad table of layouts");
    if (!decode_number_tables(packed.subspan(at), output))
        corrupt("bad table of layouts");
}

// Unpacks into `output` an input whose arrays of binary samples were taken
// out and coded as samples (sample_coding.hpp): the region table at `at` (its
// one region must cover the whole output), the table with the stretches and
// their code, then, unless nothing is left of the input, the packed stream
// of the input without the arrays, which may hold the table of numerals coded
// as numbers but never that of another transform.
void decode_samples(std::span<const std::uint8_t> packed, std::size_t at, std::span<std::uint8_t> output)
{
    std::vector<CodeRegion> regions;
    SampleTable table;
    if (!read_code_regions(packed, at, output.size(), regions) || regions.size() != 1 || regions[0].kind != CodeKind::kSamples ||
        regions[0].offset != 0 || regions[0].size != output.size() || !read_sample_table(packed, at, output.size(), table))
        corrupt("bad sample table");
    const std::span<const std::uint8_t> inner = packed.subspan(at);
    if (table.rest_size == 0 ? !inner.empty() : holds_transform(inner) || holds_samples(inner) || holds_pdf_text(inner) || holds_gifs(inner) || holds_molecules(inner) || holds_rules(inner) || holds_bitmaps(inner) || holds_generated(inner))
        corrupt("bad sample table");
    std::vector<std::uint8_t> rest(static_cast<std::size_t>(table.rest_size));
    if (!rest.empty())
        decode_stream(inner, rest);
    if (!restore_samples(table, rest, output))
        corrupt("samples do not fit the input");
}

// Unpacks into `output` an input whose black-and-white pictures were taken out
// and coded pixel by pixel (bitmap_coding.hpp): the region table at `at` (its
// one region must cover the whole output), the table with the pictures and
// their codes, then, unless nothing is left of the input, the packed stream of
// the rest, which may hold the tables of PDF text, molecules, generated strings,
// rules, samples or numbers but never that of another transform. The pictures
// unpack beside the rest.
void decode_bitmaps(std::span<const std::uint8_t> packed, std::size_t at, std::span<std::uint8_t> output)
{
    std::vector<CodeRegion> regions;
    BitmapTable table;
    if (!read_code_regions(packed, at, output.size(), regions) || regions.size() != 1 || regions[0].kind != CodeKind::kBitmaps ||
        regions[0].offset != 0 || regions[0].size != output.size() || !read_bitmap_table(packed, at, output.size(), table))
        corrupt("bad table of pictures");
    const std::span<const std::uint8_t> inner = packed.subspan(at);
    if (table.rest_size == 0 ? !inner.empty() : holds_transform(inner) || holds_gifs(inner) || holds_bitmaps(inner))
        corrupt("bad table of pictures");
    std::vector<std::uint8_t> rest(static_cast<std::size_t>(table.rest_size));
    auto pictures = std::async(std::launch::async, [&] { return put_bitmaps(table, output); });
    if (!rest.empty())
        decode_stream(inner, rest);
    if (!pictures.get() || !put_around_bitmaps(table, rest, output))
        corrupt("pictures do not fit the input");
}

// Unpacks into `output` an input whose numerals were taken out and coded as
// numbers (number_coding.hpp): the region table at `at` (its one region must
// cover the whole output), the table with the code of the numerals, then the
// packed stream of the input without them, which never holds the table of a
// transform itself.
void decode_numbers(std::span<const std::uint8_t> packed, std::size_t at, std::span<std::uint8_t> output)
{
    std::vector<CodeRegion> regions;
    NumberTable table;
    if (!read_code_regions(packed, at, output.size(), regions) || regions.size() != 1 || regions[0].kind != CodeKind::kNumbers ||
        regions[0].offset != 0 || regions[0].size != output.size() || !read_number_table(packed, at, output.size(), table))
        corrupt("bad number table");
    const std::span<const std::uint8_t> inner = packed.subspan(at);
    if (holds_transform(inner) || holds_samples(inner) || holds_numbers(inner) || holds_pdf_text(inner) || holds_gifs(inner) || holds_text_apart(inner) || holds_molecules(inner) || holds_rules(inner) || holds_bitmaps(inner) || holds_generated(inner))
        corrupt("bad number table");
    std::vector<std::uint8_t> skeleton(static_cast<std::size_t>(table.skeleton_size));
    decode_stream(inner, skeleton);
    if (!restore_numbers(table, skeleton, output))
        corrupt("numbers do not fit the input");
}

// Unpacks into `output` an input whose GIF pictures' LZW data was
// decompressed in place (gif_coding.hpp): the region table at `at` (its one
// region must cover the whole output), the table of the pictures, with the
// code of the pixels that are coded apart, then the packed stream of the rest
// of the transformed input, which may hold any table but that of GIF
// pictures, of databases, of sections sorted by kind, of programs, of an H.264
// video or of ZIP members.
void decode_gifs(std::span<const std::uint8_t> packed, std::size_t at, std::span<std::uint8_t> output)
{
    std::vector<CodeRegion> regions;
    GifTable table;
    if (!read_code_regions(packed, at, output.size(), regions) || regions.size() != 1 || regions[0].kind != CodeKind::kGif ||
        regions[0].offset != 0 || regions[0].size != output.size() || !read_gif_table(packed, at, output.size(), table))
        corrupt("bad GIF table");
    const std::span<const std::uint8_t> inner = packed.subspan(at);
    if (holds_gifs(inner) || holds_outer(inner) || holds_objects(inner) || holds_databases(inner))
        corrupt("bad GIF table");
    std::vector<std::uint8_t> t(static_cast<std::size_t>(table.transformed));
    const std::span<std::uint8_t> rest = std::span(t).subspan(static_cast<std::size_t>(table.apart));
    std::future<std::vector<std::uint8_t>> pixels;
    if (table.apart != 0 && !table.colours)
        pixels = std::async(std::launch::async, [&] { return decode_apart(table, {}); });
    decode_stream(inner, rest);
    if (table.apart != 0)
        put_apart(table, pixels.valid() ? pixels.get() : decode_apart(table, rest), t);
    if (!restore_gifs(table.entries, t, output))
        corrupt("GIF pictures do not fit the input");
}

// Unpacks into `output` an input whose SQLite databases were opened
// (database_coding.hpp): the region table at `at` (its one region must cover
// the whole output), the table of the databases, then the packed stream of
// the transformed input, which may hold any table but that of databases, of
// sections sorted by kind, of programs, of an H.264 video or of ZIP members.
void decode_databases(std::span<const std::uint8_t> packed, std::size_t at, std::span<std::uint8_t> output)
{
    std::vector<CodeRegion> regions;
    std::vector<DatabaseEntry> entries;
    std::uint64_t transformed = 0;
    if (!read_code_regions(packed, at, output.size(), regions) || regions.size() != 1 || regions[0].kind != CodeKind::kDatabases ||
        regions[0].offset != 0 || regions[0].size != output.size() || !read_database_table(packed, at, output.size(), transformed, entries))
        corrupt("bad table of databases");
    const std::span<const std::uint8_t> inner = packed.subspan(at);
    if (holds_databases(inner) || holds_outer(inner) || holds_objects(inner))
        corrupt("bad table of databases");
    std::vector<std::uint8_t> t(static_cast<std::size_t>(transformed));
    decode_stream(inner, t);
    if (!restore_databases(entries, t, output))
        corrupt("databases do not fit the input");
}

// Unpacks into `output` an input whose PDF text was taken out of its drawing
// operators (pdf_text_coding.hpp): the region table at `at` (its one region
// must cover the whole output), the table with the code of the numbers and
// that of the places taken out of the rest, if there is one, then
// the packed streams of the rest and of the text, side by side, or that of
// both in one, which may hold the tables of samples, numbers or words but
// never that of a transform of the whole input.
void decode_pdf_text(std::span<const std::uint8_t> packed, std::size_t at, std::span<std::uint8_t> output)
{
    std::vector<CodeRegion> regions;
    PdfTextTable table;
    std::uint64_t rest_packed = 0;
    if (!read_code_regions(packed, at, output.size(), regions) || regions.size() != 1 || regions[0].kind != CodeKind::kPdfText ||
        regions[0].offset != 0 || regions[0].size != output.size() || !read_pdf_text_table(packed, at, output.size(), table) ||
        !read_varint(packed, at, rest_packed) || rest_packed == 0 || rest_packed > packed.size() - at ||
        ((table.flags & kPdfTextJoined) != 0) != (rest_packed == packed.size() - at))
        corrupt("bad PDF text table");
    const std::span<const std::uint8_t> rest_stream = packed.subspan(at, static_cast<std::size_t>(rest_packed));
    const std::span<const std::uint8_t> text_stream = packed.subspan(at + static_cast<std::size_t>(rest_packed));
    for (const auto& inner : {rest_stream, text_stream})
        if (holds_transform(inner) || holds_pdf_text(inner) || holds_gifs(inner) || holds_bitmaps(inner) || holds_generated(inner))
            corrupt("bad PDF text table");
    const auto put_back = [&](std::span<const std::uint8_t> rest, std::span<const std::uint8_t> text) {
        std::vector<std::uint8_t> whole;
        if ((table.flags & kPdfTextMoves) != 0) {
            if (!put_back_pdf_moves(table.moves, rest, table.mark, text, static_cast<std::size_t>(table.rest_size), whole))
                corrupt("PDF text does not fit the input");
            rest = whole;
        }
        if (!restore_pdf_text(table, rest, text, output))
            corrupt("PDF text does not fit the input");
    };
    if ((table.flags & kPdfTextJoined) != 0) {
        std::vector<std::uint8_t> both(static_cast<std::size_t>(table.packed_rest + table.text_size));
        decode_stream(rest_stream, both);
        const std::span<const std::uint8_t> all(both);
        put_back(all.first(static_cast<std::size_t>(table.packed_rest)), all.subspan(static_cast<std::size_t>(table.packed_rest)));
        return;
    }
    std::vector<std::uint8_t> rest(static_cast<std::size_t>(table.packed_rest)), text(static_cast<std::size_t>(table.text_size));
    auto side = std::async(std::launch::async, [&] { decode_stream(text_stream, text); });
    decode_stream(rest_stream, rest);
    side.get();
    put_back(rest, text);
}

// Unpacks into `output` an input whose PDF zlib streams were decompressed in
// place (pdf_coding.hpp): the region table at `at` (its one region must cover
// the whole output), the table of the streams, then the packed stream of the
// transformed input, which may hold the table of arrays coded as samples or
// that of numerals coded as numbers, but never that of PDF documents, of an
// H.264 video or of ZIP members.
void decode_pdf(std::span<const std::uint8_t> packed, std::size_t at, std::span<std::uint8_t> output)
{
    std::vector<CodeRegion> regions;
    std::uint64_t transformed = 0;
    std::vector<PdfEntry> entries;
    if (!read_code_regions(packed, at, output.size(), regions) || regions.size() != 1 || regions[0].kind != CodeKind::kPdf ||
        regions[0].offset != 0 || regions[0].size != output.size() || !read_pdf_table(packed, at, output.size(), transformed, entries))
        corrupt("bad PDF table");
    const std::span<const std::uint8_t> inner = packed.subspan(at);
    if (holds_transform(inner) || holds_gifs(inner))
        corrupt("bad PDF table");
    std::vector<std::uint8_t> t(static_cast<std::size_t>(transformed));
    decode_stream(inner, t);
    if (!restore_pdf(entries, t, output))
        corrupt("PDF streams do not fit the input");
}

// Unpacks into `output` an input whose H.264 slice data was coded by a model
// (video_coding.hpp): the region table at `at` (its one region must cover the
// whole output), the video table with the codes of the segments, then the
// packed stream of the reduced input, which never holds the table of a
// transform itself, nor that of arrays coded as samples or of numerals coded
// as numbers.
void decode_video(std::span<const std::uint8_t> packed, std::size_t at, std::span<std::uint8_t> output)
{
    std::vector<CodeRegion> regions;
    VideoTable table;
    if (!read_code_regions(packed, at, output.size(), regions) || regions.size() != 1 || regions[0].kind != CodeKind::kVideo ||
        regions[0].offset != 0 || regions[0].size != output.size() || !read_video_table(packed, at, output.size(), table))
        corrupt("bad video table");
    const std::span<const std::uint8_t> inner = packed.subspan(at);
    if (holds_transform(inner) || holds_samples(inner) || holds_numbers(inner) || holds_pdf_text(inner) || holds_gifs(inner) || holds_text_apart(inner) || holds_molecules(inner) || holds_rules(inner) || holds_bitmaps(inner) || holds_generated(inner))
        corrupt("bad video table");
    std::vector<std::uint8_t> reduced(static_cast<std::size_t>(table.reduced_size));
    decode_stream(inner, reduced);
    if (!restore_video(table, reduced, output))
        corrupt("video slices do not fit the input");
}

// Unpacks into `output` an input whose Alpha ECOFF files have their sections
// sorted by kind (object_coding.hpp): the region table at `at` (its one
// region must cover the whole output), the sizes of the streams, then the
// packed streams, as many side by side as the table allows, which never hold
// the table of an H.264 video, of ZIP members, of programs or of sections.
void decode_objects(std::span<const std::uint8_t> packed, std::size_t at, std::span<std::uint8_t> output)
{
    std::vector<CodeRegion> regions;
    if (!read_code_regions(packed, at, output.size(), regions) || regions.size() != 1 || regions[0].kind != CodeKind::kObjects ||
        regions[0].offset != 0 || regions[0].size != output.size() || at >= packed.size())
        corrupt("bad section table");
    const std::size_t threads = packed[at] & (kTableStreams - 1), all = (packed[at] & kTableStreams) != 0 ? kObjectStreams : kPlainObjectStreams;
    ++at;
    if (threads < 1 || threads > kMaxObjectThreads)
        corrupt("bad section table");
    ObjectStreams streams;
    std::array<std::span<const std::uint8_t>, kPackedObjectStreams> inner;
    std::array<std::uint64_t, kObjectStreams> sizes{};
    std::uint64_t total = 0;
    for (std::size_t k = 0; k < all; ++k) {
        std::uint64_t size = 0;
        if (!read_varint(packed, at, size) || size > max_object_stream(k, output.size()) || size > max_object_streams(output.size()) - total ||
            (size != 0 && k < kPackedObjectStreams && !read_varint(packed, at, sizes[k])))
            corrupt("bad section table");
        if (k >= kPackedObjectStreams)
            sizes[k] = size;
        total += size;
        streams[k].resize(static_cast<std::size_t>(size));
    }
    for (std::size_t k = 0; k < all; ++k) {
        if (sizes[k] > packed.size() - at)
            corrupt("bad section table");
        const std::span<const std::uint8_t> stream = packed.subspan(at, static_cast<std::size_t>(sizes[k]));
        at += static_cast<std::size_t>(sizes[k]);
        if (k >= kPackedObjectStreams) {
            std::copy(stream.begin(), stream.end(), streams[k].begin());
            continue;
        }
        inner[k] = stream;
        if (holds_outer(inner[k]) || holds_objects(inner[k]))
            corrupt("bad section table");
    }
    if (at != packed.size())
        corrupt("bad section table");
    std::atomic<std::size_t> next{0};
    const auto work = [&] {
        for (std::size_t n; (n = next++) < kPackedObjectStreams;)
            if (const std::size_t k = object_detail::kStreamOrder[n]; k < all)
                decode_stream(inner[k], streams[k]);
    };
    std::vector<std::future<void>> others;
    for (std::size_t t = 1; t < threads; ++t)
        others.push_back(std::async(std::launch::async, work));
    work();
    for (std::future<void>& f : others)
        f.get();
    if (!join_objects(streams, output, threads))
        corrupt("sections do not fit the input");
}

// Unpacks into `output` an input whose machine code was coded as instructions
// and whose page checksums and relocation tables were left out
// (program_coding.hpp): the region table at `at` (its one region must cover
// the whole output), the table with the code of the instructions, then the
// packed stream of the input without them, which never holds the table of an
// H.264 video, of ZIP members or of programs. The code is unpacked after that
// stream, as what lies around it says what to expect, with the addresses of
// functions that were taken out of it. Code that does not ask (MachineCode::first)
// is unpacked beside it.
void decode_programs(std::span<const std::uint8_t> packed, std::size_t at, std::span<std::uint8_t> output)
{
    std::vector<CodeRegion> regions;
    ProgramTable table;
    if (!read_code_regions(packed, at, output.size(), regions) || regions.size() != 1 ||
        (regions[0].kind != CodeKind::kMachineCode && regions[0].kind != CodeKind::kPrograms) || regions[0].offset != 0 || regions[0].size != output.size() ||
        !read_program_table(packed, at, output.size(), regions[0].kind == CodeKind::kPrograms, table))
        corrupt("bad program table");
    const std::span<const std::uint8_t> inner = packed.subspan(at);
    if (holds_outer(inner))
        corrupt("bad program table");
    const std::vector<CodeHints> none;
    std::vector<CodeHints> hints;
    std::array<std::future<std::vector<std::uint8_t>>, kMachines> unpacked;
    const auto is_of = [&](std::size_t k, bool first) { return !table.machines[k].sections.empty() && table.machines[k].first == first; };
    const auto start = [&](bool first, const std::vector<CodeHints>& known) {
        for (std::size_t k = 0; k < kMachines; ++k)
            if (is_of(k, first))
                unpacked[k] = std::async(std::launch::async, [&table, &known, k] { return decode_machine_code(table, static_cast<Machine>(k), known); });
    };
    start(true, none);
    decode_stream(inner, output);
    if (!restore_name_places(output, table.names))
        corrupt("names do not fit the input");
    if (table.asks())
        hints = find_code_hints(output);
    if (!table.addresses_packed.empty() && !restore_addresses(table.addresses_packed, table.addresses.marks, hints, output))
        corrupt("addresses do not fit the input");
    start(false, hints);
    std::array<std::vector<std::uint8_t>, kMachines> code;
    for (std::size_t k = 0; k < kMachines; ++k)
        if (unpacked[k].valid())
            code[k] = unpacked[k].get();
    if (!restore_programs(table, code, output))
        corrupt("tables do not fit the input");
}

// Unpacks into `output` a tar archive whose files were sorted by kind
// (tar_coding.hpp): the region table at `at` (its one region must cover the
// whole output), the table of the groups, then the packed stream of the
// archive in its new order, which never holds the table of an H.264 video, of
// ZIP members or of another archive.
void decode_tar(std::span<const std::uint8_t> packed, std::size_t at, std::span<std::uint8_t> output)
{
    std::vector<CodeRegion> regions;
    TarTable table;
    if (!read_code_regions(packed, at, output.size(), regions) || regions.size() != 1 || regions[0].kind != CodeKind::kTarOrder || regions[0].offset != 0 ||
        regions[0].size != output.size() || !read_tar_table(packed, at, output.size(), table))
        corrupt("bad table of an archive");
    const std::span<const std::uint8_t> inner = packed.subspan(at);
    if (inner.size() >= 3 && inner[0] == (kByteCodes | kCodeRegions) && (is_video_table(inner, 1) || is_zip_table(inner, 1) || is_tar_table(inner, 1)))
        corrupt("bad table of an archive");
    std::vector<std::uint8_t> sorted(output.size());
    decode_stream(inner, sorted);
    if (!restore_tar(table, sorted, output))
        corrupt("the files do not fit the archive");
}

// Unpacks into `output` an input whose ZIP and gzip deflate members were
// decompressed in place (zip_coding.hpp): the region table at `at` (its one
// region must cover the whole output), the table of the members, then the
// packed stream of the transformed input, which may hold the table of PDF
// documents, that of arrays coded as samples, that of numerals coded as
// numbers, or that of members again
// while fewer than kMaxZipLayers transforms nest (`layer` of them do around
// this one), but never that of an H.264 video.
void decode_zip(std::span<const std::uint8_t> packed, std::size_t at, std::span<std::uint8_t> output, int layer)
{
    std::vector<CodeRegion> regions;
    std::uint64_t transformed = 0;
    std::vector<ZipEntry> entries;
    if (!read_code_regions(packed, at, output.size(), regions) || regions.size() != 1 || regions[0].kind != CodeKind::kZip ||
        regions[0].offset != 0 || regions[0].size != output.size() || !read_zip_table(packed, at, output.size(), transformed, entries))
        corrupt("bad ZIP table");
    const std::span<const std::uint8_t> inner = packed.subspan(at);
    std::vector<std::uint8_t> t(static_cast<std::size_t>(transformed));
    const bool tables = inner.size() >= 3 && inner[0] == (kByteCodes | kCodeRegions);
    if (tables && is_video_table(inner, 1))
        corrupt("bad ZIP table");
    if (tables && is_zip_table(inner, 1)) {
        if (layer + 1 >= zip_detail::kMaxZipLayers)
            corrupt("bad ZIP table");
        decode_zip(inner, 1, t, layer + 1);
    } else {
        decode_stream(inner, t);
    }
    if (!restore_zip(entries, t, output))
        corrupt("ZIP members do not fit the input");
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
    if ((header_flags & kTokenCells) == kTokenCells) {
        if (header_flags == (kTokenCells | kCodeRegions)) {
            // Source text with its indents transformed: the table, then the
            // token cell stream of the transformed text.
            std::size_t start = 1;
            std::vector<std::uint8_t> text(source_text_size(packed, start, output.size()));
            decode_token_cells(packed.subspan(start), text);
            if (!restore_source(text, output))
                corrupt("source text does not fit its size");
            return;
        }
        if (header_flags != kTokenCells)
            corrupt("token cell stream with other header flags");
        decode_token_cells(packed.subspan(1), output);
        return;
    }
    if (header_flags & (kByteCodes | kModelled)) {
        // The code region table, when present, sits between byte 0 and the
        // stream, followed by the branch streams when a region is split.
        std::size_t start = 1;
        std::vector<CodeRegion> regions;
        std::size_t rest_size = output.size();
        std::array<std::span<const std::uint8_t>, kBranchStreams> packed_branches;
        std::array<std::vector<std::uint8_t>, kBranchStreams> branches;
        std::array<bool, kBranchStreams> relative{};
        std::array<std::span<const std::uint8_t>, kFieldStreams> packed_fields;
        std::array<std::vector<std::uint8_t>, kFieldStreams> fields;
        bool split_fields = false;
        // An XML document: per container its size and whether it shares a
        // stream; the streams are the containers' own ones in order, then the
        // shared one, the other containers one after the other.
        bool xml = false;
        std::vector<std::pair<std::uint64_t, bool>> xml_containers;
        std::vector<std::span<const std::uint8_t>> packed_xml;
        std::vector<std::vector<std::uint8_t>> xml_streams;
        // A raw photograph or a file with JPEG images: per sensor region its
        // layout, the code of its samples and, for Fujifilm's compressed data
        // and data packed or compressed otherwise, what encodes them; per JPEG
        // region its code; per stored region its bytes.
        bool raw = false;
        std::vector<SensorLayout> sensor_layouts;
        std::vector<std::optional<FujiData>> sensor_fuji;
        std::vector<std::optional<CodecParams>> sensor_codecs;
        std::vector<std::span<const std::uint8_t>> sensor_codes;
        std::vector<std::span<std::uint8_t>> sensor;
        if (header_flags & kCodeRegions) {
            if (is_zip_table(packed, start)) {
                if (header_flags != (kByteCodes | kCodeRegions))
                    corrupt("bad ZIP table");
                decode_zip(packed, start, output, 0);
                return;
            }
            if (is_tar_table(packed, start)) {
                if (header_flags != (kByteCodes | kCodeRegions))
                    corrupt("bad table of an archive");
                decode_tar(packed, start, output);
                return;
            }
            if (is_video_table(packed, start)) {
                if (header_flags != (kByteCodes | kCodeRegions))
                    corrupt("bad video table");
                decode_video(packed, start, output);
                return;
            }
            if (is_pdf_table(packed, start)) {
                if (header_flags != (kByteCodes | kCodeRegions))
                    corrupt("bad PDF table");
                decode_pdf(packed, start, output);
                return;
            }
            if (is_program_table(packed, start)) {
                if (header_flags != (kByteCodes | kCodeRegions))
                    corrupt("bad program table");
                decode_programs(packed, start, output);
                return;
            }
            if (is_object_table(packed, start)) {
                if (header_flags != (kByteCodes | kCodeRegions))
                    corrupt("bad section table");
                decode_objects(packed, start, output);
                return;
            }
            if (is_sample_table(packed, start)) {
                if (header_flags != (kByteCodes | kCodeRegions))
                    corrupt("bad sample table");
                decode_samples(packed, start, output);
                return;
            }
            if (is_bitmap_table(packed, start)) {
                if (header_flags != (kByteCodes | kCodeRegions))
                    corrupt("bad table of pictures");
                decode_bitmaps(packed, start, output);
                return;
            }
            if (is_database_table(packed, start)) {
                if (header_flags != (kByteCodes | kCodeRegions))
                    corrupt("bad table of databases");
                decode_databases(packed, start, output);
                return;
            }
            if (is_gif_table(packed, start)) {
                if (header_flags != (kByteCodes | kCodeRegions))
                    corrupt("bad GIF table");
                decode_gifs(packed, start, output);
                return;
            }
            if (is_pdf_text_table(packed, start)) {
                if (header_flags != (kByteCodes | kCodeRegions))
                    corrupt("bad PDF text table");
                decode_pdf_text(packed, start, output);
                return;
            }
            if (is_word_table(packed, start)) {
                if (header_flags != (kByteCodes | kCodeRegions))
                    corrupt("bad word table");
                decode_word_text(packed, start, output);
                return;
            }
            if (is_mixed_table(packed, start)) {
                if (header_flags != (kByteCodes | kCodeRegions))
                    corrupt("bad text table");
                decode_mixed(packed, start, output);
                return;
            }
            if (is_rule_table(packed, start)) {
                if (header_flags != (kByteCodes | kCodeRegions))
                    corrupt("bad rule table");
                decode_rules(packed, start, output);
                return;
            }
            if (is_generated_table(packed, start)) {
                if (header_flags != (kByteCodes | kCodeRegions))
                    corrupt("bad table of generated strings");
                decode_generated(packed, start, output);
                return;
            }
            if (is_molecule_table(packed, start)) {
                if (header_flags != (kByteCodes | kCodeRegions))
                    corrupt("bad molecule table");
                decode_molecule_text(packed, start, output);
                return;
            }
            if (is_record_table(packed, start)) {
                if (header_flags != (kByteCodes | kCodeRegions))
                    corrupt("bad record table");
                decode_record_data(packed, start, output);
                return;
            }
            if (is_layout_table(packed, start)) {
                if (header_flags != (kByteCodes | kCodeRegions))
                    corrupt("bad table of layouts");
                decode_layouts(packed, start, output);
                return;
            }
            if (is_number_table(packed, start)) {
                if (header_flags != (kByteCodes | kCodeRegions))
                    corrupt("bad number table");
                decode_numbers(packed, start, output);
                return;
            }
            if (is_source_table(packed, start)) {
                std::vector<std::uint8_t> text(source_text_size(packed, start, output.size()));
                decode_coded(static_cast<std::uint8_t>(header_flags & ~kCodeRegions), packed.subspan(start), text);
                if (!restore_source(text, output))
                    corrupt("source text does not fit its size");
                return;
            }
            if (!read_code_regions(packed, start, output.size(), regions) ||
                std::any_of(regions.begin(), regions.end(),
                            [](const CodeRegion& r) {
                                return r.kind == CodeKind::kSource || r.kind == CodeKind::kPdf || r.kind == CodeKind::kVideo ||
                                       r.kind == CodeKind::kZip || r.kind == CodeKind::kNumbers || r.kind == CodeKind::kSamples ||
                                       r.kind == CodeKind::kWords || r.kind >= CodeKind::kPdfText;
                            }))
                corrupt("bad code region table");
            header_flags &= static_cast<std::uint8_t>(~kCodeRegions);
            split_fields = has_field_regions(regions);
            if (split_fields && has_split_regions(regions))
                corrupt("branch streams and field streams together");
            const auto photo = [](const CodeRegion& r) { return is_photo(r.kind); };
            raw = std::any_of(regions.begin(), regions.end(), photo);
            if (raw) {
                if (!std::all_of(regions.begin(), regions.end(), photo))
                    corrupt("sensor data or JPEG or PNG images with other regions");
                for (const CodeRegion& r : regions) {
                    std::uint64_t width = 0, size = 0;
                    if (r.kind == CodeKind::kJpeg || r.kind == CodeKind::kStored || r.kind == CodeKind::kPng) {
                        if (!read_varint(packed, start, size) || size > packed.size() - start ||
                            (r.kind == CodeKind::kStored && size != r.size))
                            corrupt(r.kind == CodeKind::kJpeg ? "bad JPEG region" : r.kind == CodeKind::kPng ? "bad PNG region" : "bad stored region");
                        sensor_fuji.emplace_back();
                        sensor_codecs.emplace_back();
                        sensor_layouts.emplace_back();
                        sensor_codes.push_back(packed.subspan(start, static_cast<std::size_t>(size)));
                        start += static_cast<std::size_t>(size);
                        sensor.push_back(output.subspan(static_cast<std::size_t>(r.offset), static_cast<std::size_t>(r.size)));
                        rest_size -= static_cast<std::size_t>(r.size);
                        continue;
                    }
                    if (!read_varint(packed, start, width) || width == 0 || start >= packed.size())
                        corrupt("bad sensor region");
                    const std::uint8_t bits = packed[start++];
                    const bool fuji = (bits & kSensorFuji) != 0, codec = (bits & kSensorCodec) != 0;
                    const bool plain = !fuji && !codec;
                    if ((bits & ~(kSensorBigEndian | kSensorGreenDiagonal | kSensorPattern | kSensorFuji | kSensorCodec | kSensorQuick |
                                  kSensorNetworks)) != 0 ||
                        ((bits & kSensorQuick) != 0 && (bits & kSensorPattern) == 0 && width % 2 != 0) ||
                        ((bits & kSensorNetworks) != 0 && (bits & kSensorQuick) != 0) ||
                        (bits & (kSensorGreenDiagonal | kSensorPattern)) == (kSensorGreenDiagonal | kSensorPattern) ||
                        (fuji && codec) || (!plain && (bits & kSensorBigEndian) != 0) ||
                        (plain && (width > r.size / 2 || r.size % (2 * width) != 0)))
                        corrupt("bad sensor region");
                    SensorLayout layout{width, plain ? r.size / 2 / width : 0, (bits & kSensorBigEndian) != 0,
                                        (bits & kSensorGreenDiagonal) != 0};
                    layout.quick = (bits & kSensorQuick) != 0;
                    layout.networks = (bits & kSensorNetworks) != 0;
                    if ((bits & kSensorPattern) != 0) {
                        layout.pattern = true;
                        layout.period = start < packed.size() ? packed[start++] : 0;
                        if (layout.period < kMinPeriod || layout.period > kMaxPeriod ||
                            layout.period * layout.period > packed.size() - start || (layout.quick && layout.period != 6))
                            corrupt("bad sensor pattern");
                        for (std::uint32_t k = 0; k < layout.period * layout.period; ++k) {
                            layout.colours[k] = packed[start++];
                            if (layout.colours[k] > 2)
                                corrupt("bad sensor pattern");
                        }
                    }
                    std::optional<FujiData> fuji_data;
                    if (fuji) {
                        FujiData d;
                        constexpr std::size_t kHeader = fuji_detail::kHeaderBytes;
                        if (packed.size() - start < kHeader || !read_fuji_header(packed.subspan(start, kHeader), d.header))
                            corrupt("bad sensor region");
                        start += kHeader;
                        if (d.colour_count() > packed.size() - start)
                            corrupt("bad sensor pattern");
                        for (std::size_t k = 0; k < d.colour_count(); ++k) {
                            d.colours[k] = packed[start++];
                            if (d.colours[k] > 2)
                                corrupt("bad sensor pattern");
                        }
                        // Every sample takes at least a bit of the data.
                        const FujiHeader& h = d.header;
                        if ((width != h.width && width != h.rounded_width) ||
                            static_cast<std::uint64_t>(h.rounded_width) * h.height > 8 * r.size)
                            corrupt("bad sensor region");
                        layout.height = h.height;
                        fuji_data = d;
                    }
                    std::optional<CodecParams> codec_params;
                    if (codec) {
                        std::uint64_t params_size = 0;
                        if (start >= packed.size())
                            corrupt("bad sensor region");
                        const auto kind = static_cast<SensorCodec>(packed[start++]);
                        CodecParams p;
                        if (!read_varint(packed, start, params_size) || params_size > packed.size() - start ||
                            !read_codec_params(packed.subspan(start, static_cast<std::size_t>(params_size)), kind, r.size, p) ||
                            p.grid.width != width)
                            corrupt("bad sensor region");
                        start += static_cast<std::size_t>(params_size);
                        layout.height = p.grid.height;
                        codec_params = std::move(p);
                    }
                    if (!read_varint(packed, start, size) || size > packed.size() - start)
                        corrupt("bad sensor region");
                    sensor_fuji.push_back(fuji_data);
                    sensor_codecs.push_back(std::move(codec_params));
                    sensor_layouts.push_back(layout);
                    sensor_codes.push_back(packed.subspan(start, static_cast<std::size_t>(size)));
                    start += static_cast<std::size_t>(size);
                    sensor.push_back(output.subspan(static_cast<std::size_t>(r.offset), static_cast<std::size_t>(r.size)));
                    rest_size -= static_cast<std::size_t>(r.size);
                }
            }
            xml = std::any_of(regions.begin(), regions.end(), [](const CodeRegion& r) { return r.kind == CodeKind::kXml; });
            if (xml) {
                if (regions.size() != 1 || regions[0].offset != 0 || regions[0].size != output.size())
                    corrupt("bad XML region");
                std::uint64_t structure = 0, count = 0, shared = 0, total = 0;
                if (!read_varint(packed, start, structure) || structure > output.size() || !read_varint(packed, start, count) ||
                    count > kXmlContainers)
                    corrupt("bad XML stream table");
                rest_size = static_cast<std::size_t>(structure);
                // Values hold document bytes and one 00 each: at most twice the document.
                for (std::uint64_t k = 0; k < count; ++k) {
                    std::uint64_t entry = 0;
                    if (!read_varint(packed, start, entry) || (entry >> 1) == 0 ||
                        (entry >> 1) > 2 * static_cast<std::uint64_t>(output.size()) - total)
                        corrupt("bad XML stream table");
                    total += entry >> 1;
                    xml_containers.emplace_back(entry >> 1, (entry & 1) != 0);
                    if ((entry & 1) != 0)
                        shared += entry >> 1;
                    else
                        xml_streams.emplace_back(static_cast<std::size_t>(entry >> 1));
                }
                if (shared != 0)
                    xml_streams.emplace_back(static_cast<std::size_t>(shared));
                for (std::size_t k = 0; k < xml_streams.size(); ++k) {
                    std::uint64_t size = 0;
                    if (!read_varint(packed, start, size) || size > packed.size() - start)
                        corrupt("bad XML stream table");
                    packed_xml.push_back(packed.subspan(start, static_cast<std::size_t>(size)));
                    start += static_cast<std::size_t>(size);
                }
            }
            for (std::size_t k = 0; split_fields && k < kFieldStreams; ++k) {
                std::uint64_t count = 0, size = 0;
                if (!read_varint(packed, start, count))
                    corrupt("bad field stream table");
                if (count == 0)
                    continue;
                if (count > rest_size || !read_varint(packed, start, size) || size > packed.size() - start)
                    corrupt("bad field stream table");
                rest_size -= static_cast<std::size_t>(count);
                fields[k].resize(static_cast<std::size_t>(count));
                packed_fields[k] = packed.subspan(start, static_cast<std::size_t>(size));
                start += static_cast<std::size_t>(size);
            }
            if (has_split_regions(regions)) {
                for (std::size_t k = 0; k < kBranchStreams; ++k) {
                    std::uint64_t entry = 0, size = 0;
                    if (!read_varint(packed, start, entry))
                        corrupt("bad branch stream table");
                    relative[k] = (entry & 1) != 0;
                    const std::uint64_t count = entry >> 1;
                    if (count == 0)
                        continue;
                    if (count > rest_size / 4 || !read_varint(packed, start, size) || size > packed.size() - start)
                        corrupt("bad branch stream table");
                    rest_size -= static_cast<std::size_t>(count * 4);
                    branches[k].resize(static_cast<std::size_t>(count * 4));
                    packed_branches[k] = packed.subspan(start, static_cast<std::size_t>(size));
                    start += static_cast<std::size_t>(size);
                }
            }
        }
        // The branch or field streams are decoded on a thread of their own
        // while the bytes left are decoded on this one, into the end of
        // `output`. Sensor data is decoded straight into its place, the bytes
        // around it into a buffer of their own.
        const auto decode_side = [](std::span<const std::uint8_t> s, std::vector<std::uint8_t>& out) {
            if (s.empty() || (s[0] & kCodeRegions) != 0 || (s[0] & (kByteCodes | kModelled)) == 0)
                corrupt("bad side stream");
            decode_coded(s[0], s.subspan(1), out);
        };
        std::future<void> side;
        if (rest_size != output.size() || !xml_streams.empty())
            side = std::async(std::launch::async, [&] {
                for (std::size_t k = 0; k < kBranchStreams; ++k)
                    if (!branches[k].empty())
                        decode_side(packed_branches[k], branches[k]);
                for (std::size_t k = 0; k < kFieldStreams; ++k)
                    if (!fields[k].empty())
                        decode_side(packed_fields[k], fields[k]);
                for (std::size_t k = 0; k < xml_streams.size(); ++k)
                    decode_side(packed_xml[k], xml_streams[k]);
                // The regions are decoded side by side, the largest first.
                std::vector<std::size_t> order;
                for (std::size_t k = 0; k < sensor.size(); ++k)
                    order.push_back(k);
                std::stable_sort(order.begin(), order.end(),
                                 [&](std::size_t a, std::size_t b) { return regions[a].size > regions[b].size; });
                // A region that does not decode notes why; the first such
                // reason is reported once all are done.
                std::vector<const char*> failed(sensor.size(), nullptr);
                if (!order.empty())
                    sensor_detail::for_each_band(order.size(), [&](std::size_t n) {
                        const std::size_t k = order[n];
                        if (regions[k].kind == CodeKind::kJpeg) {
                            if (!decode_jpeg(sensor_codes[k], sensor[k]))
                                failed[k] = "bad JPEG image stream";
                            return;
                        }
                        if (regions[k].kind == CodeKind::kPng) {
                            try {
                                if (!decode_png(sensor_codes[k], sensor[k]))
                                    failed[k] = "bad PNG image stream";
                            } catch (const std::bad_alloc&) {
                                failed[k] = "bad PNG image stream";
                            }
                            return;
                        }
                        if (regions[k].kind == CodeKind::kStored) {
                            std::copy(sensor_codes[k].begin(), sensor_codes[k].end(), sensor[k].begin());
                            return;
                        }
                        if (sensor_codecs[k]) {
                            std::vector<std::uint16_t> samples;
                            if (!decode_samples(sensor_codes[k], sensor_layouts[k], samples))
                                failed[k] = "bad sensor data stream";
                            else if (!codec_restore(samples, *sensor_codecs[k], sensor[k]))
                                failed[k] = "sensor data does not fit its packed or compressed form";
                            return;
                        }
                        if (!sensor_fuji[k]) {
                            if (!decode_sensor(sensor_codes[k], sensor_layouts[k], sensor[k]))
                                failed[k] = "bad sensor data stream";
                            return;
                        }
                        // Room for the rounded width, so that fuji_restore widens the samples in place.
                        const FujiHeader& h = sensor_fuji[k]->header;
                        std::vector<std::uint16_t> samples;
                        samples.reserve(static_cast<std::size_t>(h.rounded_width) * h.height);
                        if (!decode_samples(sensor_codes[k], sensor_layouts[k], samples))
                            failed[k] = "bad sensor data stream";
                        else if (!fuji_restore(samples, sensor_layouts[k].width, *sensor_fuji[k], sensor[k]))
                            failed[k] = "sensor data does not fit its compressed form";
                    });
                for (const char* why : failed)
                    if (why != nullptr)
                        corrupt(why);
            });
        std::vector<std::uint8_t> rest;
        if (raw) {
            rest.resize(rest_size);
            decode_coded(header_flags, packed.subspan(start), rest);
        } else {
            decode_coded(header_flags, packed.subspan(start), output.last(rest_size));
        }
        if (xml) {
            if (side.valid())
                side.get();
            std::vector<std::span<const std::uint8_t>> spans;
            std::size_t own = 0, shared_at = 0;
            for (const auto& [size, in_shared] : xml_containers) {
                if (in_shared) {
                    spans.push_back(std::span<const std::uint8_t>(xml_streams.back()).subspan(shared_at, static_cast<std::size_t>(size)));
                    shared_at += static_cast<std::size_t>(size);
                } else {
                    spans.push_back(xml_streams[own++]);
                }
            }
            std::vector<std::span<const std::uint8_t>*> containers;
            for (std::span<const std::uint8_t>& s : spans)
                containers.push_back(&s);
            if (!join_xml(output, rest_size, containers))
                corrupt("XML streams do not fit the document");
        } else if (side.valid()) {
            side.get();
            if (raw) {
                if (!place_rest(output, rest, regions))
                    corrupt("sensor data or JPEG images do not fit the file");
            } else if (split_fields) {
                std::array<std::span<const std::uint8_t>, kFieldStreams> f;
                for (std::size_t k = 0; k < kFieldStreams; ++k)
                    f[k] = fields[k];
                if (!join_fields(output, rest_size, regions, f))
                    corrupt("field streams do not fit the code");
            } else if (!join_branches(output, rest_size, regions, {branches[0], branches[1], branches[2]}, relative)) {
                corrupt("branch streams do not fit the code");
            }
        } else if (split_fields && !join_fields(output, rest_size, regions, {})) {
            corrupt("field streams do not fit the code");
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

namespace {

using namespace detail;

const char* kind_name(CodeKind k)
{
    switch (k) {
    case CodeKind::kArm64: return "Arm64 code";
    case CodeKind::kX86: return "x86 code";
    case CodeKind::kX86_64: return "x86-64 code";
    case CodeKind::kX86Split: return "x86-64 code, branches apart";
    case CodeKind::kEhFrame: case CodeKind::kEhFrameHeader: case CodeKind::kExceptionTable: case CodeKind::kArmIndex: case CodeKind::kArmTable:
        return "unwind tables";
    case CodeKind::kX86_64Fields: case CodeKind::kX86Fields: return "x86 code, fields apart";
    case CodeKind::kXml: return "XML";
    case CodeKind::kSource: return "source text";
    case CodeKind::kSensor: return "raw sensor data";
    case CodeKind::kJpeg: return "JPEG images";
    case CodeKind::kStored: return "camera data kept as it is";
    case CodeKind::kPng: return "PNG images";
    case CodeKind::kPdf: return "PDF streams";
    case CodeKind::kVideo: return "H.264 video";
    case CodeKind::kZip: return "ZIP members";
    case CodeKind::kNumbers: return "numbers";
    case CodeKind::kSamples: return "samples";
    case CodeKind::kWords: return "words";
    case CodeKind::kPdfText: return "PDF text";
    case CodeKind::kGif: return "GIF pictures";
    case CodeKind::kDatabases: return "SQLite databases";
    case CodeKind::kPrograms: case CodeKind::kMachineCode: return "programs";
    case CodeKind::kObjects: return "Alpha sections";
    case CodeKind::kRecords: return "records";
    case CodeKind::kTextApart: return "text apart";
    case CodeKind::kMolecules: return "molecules";
    case CodeKind::kRules: return "numbers by rules";
    case CodeKind::kBitmaps: return "black-and-white pictures";
    case CodeKind::kGenerated: return "generated strings";
    case CodeKind::kTarOrder: return "files sorted";
    case CodeKind::kNumberTables: return "tables of numbers";
    }
    return "regions";
}

std::string coding_name(std::uint8_t flags)
{
    if (flags == kTokenCells)
        return "token cells";
    if (flags & kModelled) {
        std::string s = "context models";
        if (flags & kRichTextContexts)
            s += ", rich text contexts";
        else if (flags & kTextContexts)
            s += ", text contexts";
        else if (flags & kWordContexts)
            s += ", word contexts";
        return s;
    }
    if (flags & kByteCodes)
        return "byte codes";
    return "classic";
}

std::string with_count(const char* name, std::uint64_t count)
{
    return std::string(name) + " (" + std::to_string(count) + ")";
}

// The description of a packed stream of `size` unpacked bytes; `depth`
// bounds the transforms inside one another.
std::string describe_stream(std::span<const std::uint8_t> s, std::uint64_t size, int depth)
{
    if (size == 0 || s.empty())
        return "empty";
    if (depth > 8)
        return "?";
    const std::uint8_t flags = s[0];
    const bool regions_follow = (flags & kCodeRegions) != 0 && (flags & (kModelled | kByteCodes)) != 0 && flags != kTokenCells;
    if (!regions_follow)
        return coding_name(flags);
    std::size_t at = 1;
    std::vector<CodeRegion> regions;
    if (!read_code_regions(s, at, size, regions) || regions.empty())
        return coding_name(flags) + ", ?";
    const auto inner = [&](std::uint64_t inner_size) { return describe_stream(s.subspan(std::min(at, s.size())), inner_size, depth + 1); };
    if (regions.size() == 1 && regions[0].offset == 0 && regions[0].size == size) {
        const CodeKind k = regions[0].kind;
        std::uint64_t transformed = 0;
        switch (k) {
        case CodeKind::kPdf: {
            std::vector<PdfEntry> entries;
            if (read_pdf_table(s, at, size, transformed, entries))
                return with_count(kind_name(k), entries.size()) + " > " + inner(transformed);
            break;
        }
        case CodeKind::kZip: {
            std::vector<ZipEntry> entries;
            if (read_zip_table(s, at, size, transformed, entries))
                return with_count(kind_name(k), entries.size()) + " > " + inner(transformed);
            break;
        }
        case CodeKind::kTarOrder: {
            TarTable t;
            if (read_tar_table(s, at, size, t))
                return with_count(kind_name(k), t.groups.size()) + " in " + std::to_string(t.count) + " groups > " + inner(size);
            break;
        }
        case CodeKind::kDatabases: {
            std::vector<DatabaseEntry> entries;
            if (read_database_table(s, at, size, transformed, entries))
                return with_count(kind_name(k), entries.size()) + " > " + inner(transformed);
            break;
        }
        case CodeKind::kGif: {
            GifTable t;
            if (read_gif_table(s, at, size, t))
                return with_count(kind_name(k), t.entries.size()) + (t.apart == 0 ? "" : t.colours ? ", by the model of pictures, as colours" : ", by the model of pictures") + " > " + inner(t.transformed - t.apart);
            break;
        }
        case CodeKind::kPrograms:
        case CodeKind::kMachineCode: {
            ProgramTable t;
            if (read_program_table(s, at, size, k == CodeKind::kPrograms, t)) {
                std::string what;
                const auto sections = [&](Machine m) { return t.machines[static_cast<std::size_t>(m)].sections.size(); };
                for (const auto& [name, count] : {std::pair{"Arm code", sections(Machine::kArm)}, std::pair{"x86 code as instructions", sections(Machine::kX86)},
                                                  std::pair{"x86-64 code as instructions", sections(Machine::kX86_64)}, std::pair{"Alpha code", t.alpha.size()},
                                                  std::pair{"relocation tables", t.relocations.size()}, std::pair{"page checksums", t.sums.size()}})
                    if (count != 0)
                        what += (what.empty() ? "" : ", ") + with_count(name, count);
                if (!t.addresses_packed.empty())
                    what += ", function addresses";
                if (!t.names.empty())
                    what += ", " + with_count("tables of names", t.names.size());
                return what + " > " + inner(size);
            }
            break;
        }
        case CodeKind::kObjects:
            return kind_name(k);
        case CodeKind::kVideo: {
            VideoTable t;
            if (read_video_table(s, at, size, t))
                return with_count(kind_name(k), t.entries.size()) + " > " + inner(t.reduced_size);
            break;
        }
        case CodeKind::kNumbers: {
            NumberTable t;
            if (read_number_table(s, at, static_cast<std::size_t>(size), t))
                return with_count(kind_name(k), t.numerals) + " > " + inner(t.skeleton_size);
            break;
        }
        case CodeKind::kSamples: {
            SampleTable t;
            if (read_sample_table(s, at, static_cast<std::size_t>(size), t)) {
                const auto trained = std::count_if(t.stretches.begin(), t.stretches.end(), [](const auto& x) { return x.trained; });
                return with_count(kind_name(k), t.stretches.size()) + (trained != 0 ? ", " + with_count("with trained filters", static_cast<std::size_t>(trained)) : "") +
                       (t.rest_size != 0 ? " > " + inner(t.rest_size) : std::string{});
            }
            break;
        }
        case CodeKind::kPdfText: {
            PdfTextTable t;
            std::uint64_t rest_packed = 0;
            if (read_pdf_text_table(s, at, static_cast<std::size_t>(size), t) && read_varint(s, at, rest_packed) && rest_packed <= s.size() - at) {
                const bool joined = (t.flags & kPdfTextJoined) != 0;
                const std::string head = with_count(kind_name(k), t.literals) + ((t.flags & kPdfTextFollowed) != 0 ? ", letter spacing followed" : "") + ((t.flags & kPdfTextMoves) != 0 ? ", places followed" : "");
                const std::string rest = describe_stream(s.subspan(at, static_cast<std::size_t>(rest_packed)), t.packed_rest + (joined ? t.text_size : 0), depth + 1);
                if (joined)
                    return head + " > rest and text: " + rest;
                const std::string text = describe_stream(s.subspan(at + static_cast<std::size_t>(rest_packed)), t.text_size, depth + 1);
                return head + " > rest: " + rest + "; text: " + text;
            }
            break;
        }
        case CodeKind::kWords:
            return at < s.size() ? "words, version " + std::to_string(s[at]) + (s[at] == word_detail::kTableVersion || s[at] == word_detail::kReadTableVersion || s[at] == word_detail::kMemoryTableVersion ? ", with the books table" : "") + (s[at] == word_detail::kMemoryVersion || s[at] == word_detail::kMemoryTableVersion ? ", with the memory" : "") : "words";
        case CodeKind::kTextApart: {
            TextTable t;
            if (read_text_table(s, at, static_cast<std::size_t>(size), t)) {
                const std::string text = describe_stream(s.subspan(at, static_cast<std::size_t>(t.packed_text)), t.text, depth + 1);
                const std::string rest = describe_stream(s.subspan(at + static_cast<std::size_t>(t.packed_text)), size, depth + 1);
                return with_count(kind_name(k), t.stretches.size()) + " > text: " + text + "; rest: " + rest;
            }
            break;
        }
        case CodeKind::kBitmaps: {
            BitmapTable t;
            if (read_bitmap_table(s, at, size, t))
                return with_count(kind_name(k), t.pictures.size()) +
                       (std::any_of(t.pictures.begin(), t.pictures.end(), [](const auto& p) { return p.fax_bytes != 0; }) ? ", fax code opened" : "") + (t.rest_size != 0 ? " > " + inner(t.rest_size) : std::string{});
            break;
        }
        case CodeKind::kRules: {
            RuleTable t;
            if (read_rule_table(s, at, size, t))
                return with_count(kind_name(k), static_cast<std::size_t>(t.numbers)) + " > " + describe_stream(s.subspan(at), t.rest_size, depth + 1);
            break;
        }
        case CodeKind::kGenerated: {
            GeneratedTable t;
            if (read_generated_table(s, at, size, t))
                return with_count(kind_name(k), static_cast<std::size_t>(t.count)) + " > " + describe_stream(s.subspan(at), size, depth + 1);
            break;
        }
        case CodeKind::kMolecules: {
            MoleculeTable t;
            if (read_molecule_table(s, at, static_cast<std::size_t>(size), t))
                return with_count(kind_name(k), t.count) + " > " + describe_stream(s.subspan(at), t.rest_size, depth + 1);
            break;
        }
        case CodeKind::kRecords:
            return at < s.size() ? describe_records(s.subspan(at)) : "records";
        case CodeKind::kNumberTables:
            return kind_name(k);
        case CodeKind::kXml:
        case CodeKind::kSource:
            return coding_name(static_cast<std::uint8_t>(flags & ~kCodeRegions)) + "; " + kind_name(k);
        default:
            break;
        }
        if (k >= CodeKind::kPdf)
            return std::string(kind_name(k)) + ", ?";
    }
    // Regions within the stream: how many of each kind.
    std::vector<std::pair<std::string, std::size_t>> counts;
    for (const CodeRegion& r : regions) {
        const std::string name = kind_name(r.kind);
        auto it = std::find_if(counts.begin(), counts.end(), [&](const auto& c) { return c.first == name; });
        if (it == counts.end())
            counts.emplace_back(name, 1);
        else
            ++it->second;
    }
    std::string out = coding_name(static_cast<std::uint8_t>(flags & ~kCodeRegions)) + "; ";
    for (std::size_t i = 0; i < counts.size(); ++i)
        out += (i ? ", " : "") + with_count(counts[i].first.c_str(), counts[i].second);
    return out;
}

}  // namespace

std::string describe(std::span<const std::uint8_t> container)
{
    if (container.size() < 8)
        return container.size() >= 4 && detail::load_le32(container.data()) == 0 ? "empty" : "?";
    const std::uint32_t size = detail::load_le32(container.data());
    const std::uint32_t packed = detail::load_le32(container.data() + 4);
    if (packed > container.size() - 8)
        return "?";
    try {
        return describe_stream(container.subspan(8, packed), size, 0);
    } catch (...) {
        return "?";
    }
}

}  // namespace flz
