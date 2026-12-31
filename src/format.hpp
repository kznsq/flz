// Packed stream layout shared by the encoder and the decoder.
//
// Byte 0 holds header flags. When kHasAlphabet is set, bytes 1..4 hold a
// little-endian offset, relative to byte 1, of the literal alphabet that
// follows the bit stream. The bit stream starts after the header and is read
// most significant bit first.
//
// Every symbol starts with a flag bit: kFlagLiteral or kFlagMatch. A literal
// carries `literal_bits` bits; `literal_base` is added and, when an alphabet is
// present, the sum indexes the alphabet. A match-class symbol carries a code
// (see Code) followed, for most codes, by a length.
//
// Numbers are written as an exponent of fixed width followed by the mantissa
// without its leading one bit: the exponent is the bit width of the value
// (0 for the value 0). The exponent width depends on the largest value the
// field may hold (`exponent_width`).
//
// When byte 0 is kTokenCells (kModelled and kByteCodes together, nothing
// else), the rest is a token cell stream (token_coding.hpp) and nothing below
// applies. With kCodeRegions added, the table of a source text (below) comes
// first and the token cell stream unpacks to the transformed text.
//
// When kModelled is set, no other flag is except at most one of kWordContexts,
// kTextContexts and kRichTextContexts and, optionally, kWideDistances and
// kHeadSources, and
// everything after byte 0 is one range-coded stream
// (model.hpp). It holds the
// same kinds of symbol in the same order, with these differences: there is a
// single context, with the fields kModelledFields; there are no blocks,
// literal switches or context switches; codes 0, 2 and 3 are matches at the
// recent distances (kRepeat, kRepeatSecond, kRepeatThird); a literal is a
// whole byte; the two lowest bits of an offset of at least 64 follow its
// length, coded as the two lowest bits of the distance. Every flag, byte,
// code, length and index is coded through adaptive models. kWordContexts
// selects literal contexts made for data in 4-byte words, kTextContexts
// literal contexts made for text, and kRichTextContexts more of them for text:
// smaller output, slower decoding. kWideDistances widens the offset field from
// 24 to 31 bits (kWideModelledFields); every value of up to 24 bits is coded
// as in the narrow field.
//
// kHeadSources (the bit of kLongLengths1) lets a match of a modelled stream
// name its source by what the source starts with: code kHeadMatch, then the
// length, then the match's first two bytes (its head) coded as literals, then
// the rank of the source among the earlier places that start with the same
// two bytes, 0 for the nearest, through its own value model. The source is
// that place, at most kHeadWindow bytes before the match; the match copies
// from it as one with an offset. With
// kHeadSources the literal model also learns the head of every match whose
// offset is not a recent distance (an offset code or kBaseOffset), right after
// the match is copied, so that encoder and decoder keep the same model however
// each match is coded.
//
// With kModelled or kByteCodes, kCodeRegions (the bit of kHasAlphabet) says
// that a table of regions (machine code and unwind tables) follows byte 0 and
// the stream follows the table: the unpacked data holds those regions
// transformed, and the
// decoder undoes the transforms (code_filter.hpp). When a region has kind
// kX86Split, three branch streams sit between the table and the stream: for
// calls, jumps and conditional jumps, a varint of twice the number of 4-byte
// entries (plus 1 when they are displacements rather than target positions)
// and, when there are entries, a varint of the packed size and the packed
// stream (a header byte with kModelled or kByteCodes, never kCodeRegions). The
// main stream then unpacks to the unpacked size less four bytes per entry.
// When a region has kind kX86_64Fields or kX86Fields (never together with
// kX86Split), kFieldStreams field streams sit there instead, each a varint of
// its number of bytes and, when not zero, a varint of the packed size and the
// packed stream; the main stream unpacks to the unpacked size less their bytes.
// A region of kind kXml (an XML document, xml_filter.hpp) is the only region;
// its stream table follows: the size of the main stream, the number of
// containers, per container twice its size plus 1 when it shares the shared
// stream, and the packed streams (own ones in order, the shared one last).
// A region of kind kSource (a source text, source_filter.hpp) is the only
// region; the size of the transformed text follows, and the stream unpacks
// to it. Regions of kinds kSensor (the sensor data of a raw photograph,
// raw_filter.hpp) and kJpeg (a JPEG image, jpeg_coding.hpp) come only with
// each other; per region follow, for kSensor, a varint of its width in
// samples, a layout byte (kSensorBigEndian, kSensorGreenDiagonal,
// kSensorPattern, kSensorFuji, kSensorCodec, kSensorNetworks; with
// kSensorPattern the period n and n * n colours follow; with kSensorFuji the
// 16 bytes of the header of Fujifilm's compressed data and the 36 or 4
// colours that place its samples, fuji_coding.hpp) and a varint of the size of its code with the code
// (sensor_coding.hpp); for kJpeg, a varint of the size of its code with the
// code (jpeg_coding.hpp). The main stream unpacks to the unpacked size less
// the regions' bytes. A region of kind kPdf (an input whose PDF zlib streams
// are decompressed in place, pdf_coding.hpp) is the only region and covers
// the whole unpacked data, under byte 0 = kByteCodes | kCodeRegions whatever
// the coding; the table of the streams follows, then a whole packed stream,
// with its own byte 0, of the transformed input, which never holds such a
// region itself, nor one of kind kVideo or kZip. A region of kind kVideo (an
// input whose H.264 slice data is coded by a model, video_coding.hpp) is the
// only region and covers the whole unpacked data, under byte 0 = kByteCodes |
// kCodeRegions whatever the coding; the video table with the codes of its
// segments follows, then a whole packed stream, with its own byte 0, of the
// input without the slice data, which never holds a region of kind kPdf,
// kVideo or kZip itself. A region of kind kZip (an input whose ZIP and gzip
// deflate members are decompressed in place, zip_coding.hpp) is the same: the
// only region, covering the whole unpacked data, under byte 0 = kByteCodes |
// kCodeRegions; the table of the members follows, then a whole packed stream
// of the transformed input, which may hold a kPdf region, or a kZip region
// again as long as at most kMaxZipLayers kZip regions nest, but never a
// kVideo region. A region of kind kNumbers (an input whose numerals are taken
// out and coded as numbers, number_coding.hpp) is again the only region,
// covering the whole unpacked data, under byte 0 = kByteCodes | kCodeRegions;
// the table with the code of the numerals follows, then a whole packed
// stream of the input without them, which never holds a region of kind kPdf,
// kVideo, kZip, kNumbers or kSamples itself. A region of kind kSamples (an
// input whose arrays of binary samples are taken out and coded as samples,
// sample_coding.hpp) is again the only region, covering the whole unpacked
// data, under byte 0 = kByteCodes | kCodeRegions; the table with the
// stretches and their code follows, then, unless nothing is left of the
// input, a whole packed stream of the input without the arrays, which may
// hold a kNumbers region but never one of kind kPdf, kVideo, kZip or kSamples
// itself. A region of kind kWords (a text coded as words with classes the
// encoder chooses, word_coding.hpp) is again the only region, covering the
// whole unpacked data, under byte 0 = kByteCodes | kCodeRegions; the word
// code follows to the end, and holds no other stream. Only the context
// models at the highest level write it, on a whole input or on a stream
// inside a region of another kind. The packed stream
// inside a kPdf or kZip region may hold a kSamples, a kNumbers or a kPdfText
// region; the one inside a kVideo region never does. A region of kind
// kPdfText (an input whose PDF text operands are taken out into a text of
// their own, pdf_text_coding.hpp) is again the only region, covering the
// whole unpacked data, under byte 0 = kByteCodes | kCodeRegions; the table
// with the code of the numbers between the strings follows, then a varint
// of the size of the packed stream of the rest, that stream, and the packed
// stream of the text, which never hold a region of kind kPdf, kVideo, kZip or
// kPdfText themselves but may hold one of kind kNumbers, kSamples, kWords,
// kRecords or kTextApart.
// A region of kind kGif (an input whose GIF pictures' LZW data is
// decompressed in place, gif_coding.hpp) is again the only region, covering
// the whole unpacked data, under byte 0 = kByteCodes | kCodeRegions; the
// table of the pictures follows, then a whole packed stream of the
// transformed input, which may hold any region but one of kind kGif,
// kDatabases, kObjects, kMachineCode, kPrograms, kVideo or kZip. It stands in
// a stream inside a region of one of these kinds but kGif and kVideo, or in
// none.
// A region of kind kMachineCode (an input whose machine code is coded as
// instructions and whose page checksums and relocation tables are left out,
// program_coding.hpp) is again the only region, covering the whole unpacked
// data, under byte 0 = kByteCodes | kCodeRegions; the table with the code of
// the instructions follows, then a whole packed stream of the input with zeros
// in their place, which may hold any region but one of kind kMachineCode,
// kPrograms, kVideo or kZip. A region of kind kPrograms is the same without
// the machines and tables added since; it is read, not written.
// A region of kind kObjects (an input whose Alpha ECOFF files have their
// sections sorted by kind, object_coding.hpp) is again the only region,
// covering the whole unpacked data, under byte 0 = kByteCodes | kCodeRegions;
// the sizes of the streams follow, then the packed streams and the code of
// tables that is no stream of its own (object_tables.hpp). The streams may hold
// any region but one of kind kObjects, kMachineCode, kPrograms, kVideo or
// kZip. The packed stream inside a kZip region may hold any of the three, any
// other none.
// A region of kind kTextApart (an input whose text and other data are packed
// apart, text_split.hpp) is again the only region, covering the whole unpacked
// data, under byte 0 = kByteCodes | kCodeRegions; the table of the stretches
// of text follows, then the packed streams of the text and of the input with
// zeros in its place, which may hold a region of kind kNumbers, kWords or
// kRecords but none of any other of these kinds. It stands in a stream inside
// a region of kind kZip, kMachineCode, kObjects, kGif, kPdf, kPdfText or
// kSamples, or in none.
// A region of kind kRecords (binary data coded byte by byte by its place in
// records, record_coding.hpp) is again the only region, covering the whole
// unpacked data, under byte 0 = kByteCodes | kCodeRegions; the record code
// follows to the end, and holds no other stream. It stands where a region of
// kind kWords may.
// A region of kind kMolecules (an input whose tables of molecules are taken
// out and coded, molecule_coding.hpp) is again the only region, covering the
// whole unpacked data, under byte 0 = kByteCodes | kCodeRegions; the table
// with the molecules' code follows, then the packed stream of the rest of the
// text, which may hold a region of kind kNumbers or kWords but none of any
// other of these kinds. It stands where a region of kind kTextApart may, but
// not inside one of kind kSamples.
// A region of kind kRules (an input whose tables hold numbers that a rule
// makes short, rule_coding.hpp) is again the only region, covering the whole
// unpacked data, under byte 0 = kByteCodes | kCodeRegions; the tables with
// their rules and the code of the lists follow, then the packed stream of the
// rest, which may hold a region of kind kSamples, kNumbers, kWords, kRecords
// or kTextApart but none of any other of these kinds. It stands where a region
// of kind kMolecules may, and in the stream inside a region of kind kGenerated.
// A region of kind kBitmaps (an input whose black-and-white pictures are taken
// out and coded pixel by pixel, bitmap_coding.hpp) is again the only region,
// covering the whole unpacked data, under byte 0 = kByteCodes | kCodeRegions;
// the table of the pictures and their codes follow, then, unless nothing is
// left of the input, the packed stream of the rest, which may hold a region of
// kind kPdfText, kMolecules, kGenerated, kRules, kSamples, kNumbers, kWords,
// kRecords or kTextApart but none of any other of these kinds. It stands in a stream inside
// a region of kind kZip, kMachineCode, kObjects, kDatabases, kGif or kPdf, or in
// none.
// A region of kind kDatabases (an input whose SQLite databases are opened into
// the columns of their tables, database_coding.hpp) is again the only region,
// covering the whole unpacked data, under byte 0 = kByteCodes | kCodeRegions;
// the table of the databases follows, then a whole packed stream of the
// transformed input, which may hold any region but one of kind kDatabases,
// kObjects, kMachineCode, kPrograms, kVideo or kZip. It stands in a stream
// inside a region of kind kZip, kObjects or kMachineCode, or in none.
// A region of kind kGenerated (an input whose strings made by a generator of
// random numbers are replaced by their seeds, generated_coding.hpp) is again
// the only region, covering the whole unpacked data, under byte 0 =
// kByteCodes | kCodeRegions; the table with the generator, its characters, the
// filler and the seeds follows, then a whole packed stream of the rest, which
// has the size of the unpacked data and may hold a region of kind kRules,
// kSamples, kNumbers, kWords, kRecords or kTextApart but none of any other of
// these kinds. It stands in a stream inside a region of kind kZip,
// kMachineCode, kObjects, kDatabases, kGif, kPdf or kBitmaps, or in none.
// A region of kind kNumberTables (tables of numbers, each stretch of the input
// coded by its own layout and by earlier tables, number_table_coding.hpp) is
// again the only region, covering the whole unpacked data, under byte 0 =
// kByteCodes | kCodeRegions; the code follows to the end, and holds no other
// stream. It stands where a region of kind kRecords may.
// A region of kind kTarOrder (a tar archive whose files are sorted by kind,
// tar_coding.hpp) is again the only region, covering the whole unpacked data,
// under byte 0 = kByteCodes | kCodeRegions; the table with the group of every
// file follows, then a whole packed stream of the archive in its new order,
// which may hold any region but one of kind kTarOrder, kVideo or kZip. It
// stands in a stream inside a region of kind kZip, or in none.
#pragma once

#include <array>
#include <bit>
#include <cstddef>
#include <cstdint>

namespace flz::detail {

// The densest classic symbol, a 32770-byte copy, takes 25 bits, so a classic
// stream never expands by more than about 10500 times. A container that claims
// more than kMaxExpansion times its packed size is refused as corrupt before
// the output is allocated; the other codings can pack tighter, and compress()
// uses the classic one where they do.
inline constexpr std::uint64_t kMaxExpansion = 16384;

inline constexpr std::uint8_t kFlagMatch = 0;
inline constexpr std::uint8_t kFlagLiteral = 1;

// Header flag bits.
inline constexpr std::uint8_t kHasAlphabet = 1;     // literals index a frequency-sorted alphabet
inline constexpr std::uint8_t kWideOffsets2 = 2;    // context 2 offsets take 24 bits instead of 15
inline constexpr std::uint8_t kLongLengths1 = 4;    // context 1 lengths take 7 bits instead of 3
inline constexpr std::uint8_t kModelled = 8;       // the rest is a range-coded stream (model.hpp)
inline constexpr std::uint8_t kByteCodes = 16;     // the rest is a stream of Huffman-coded blocks (table_coding.hpp)
inline constexpr std::uint8_t kWordContexts = 32;  // with kModelled: literal contexts of 4-byte words (model.hpp)
inline constexpr std::uint8_t kTextContexts = 64;  // with kModelled: literal contexts of text words (model.hpp)
inline constexpr std::uint8_t kRichTextContexts = 128;  // with kModelled: more literal contexts for text (model.hpp)
inline constexpr std::uint8_t kLiteralContextFlags = kWordContexts | kTextContexts | kRichTextContexts;
inline constexpr std::uint8_t kCodeRegions = 1;  // with kModelled or kByteCodes: a code region table follows byte 0
inline constexpr std::uint8_t kWideDistances = 2;  // with kModelled: offsets take 31 bits (kWideModelledFields)
inline constexpr std::uint8_t kHeadSources = 4;    // with kModelled: matches may name their source by its first bytes (kHeadMatch)
inline constexpr std::uint8_t kTokenCells = kModelled | kByteCodes;  // the whole byte: the rest is a token cell stream (token_coding.hpp)
inline constexpr std::uint8_t kKnownHeaderFlags =
    kHasAlphabet | kWideOffsets2 | kLongLengths1 | kModelled | kByteCodes | kLiteralContextFlags;

// Codes of match-class symbols. Codes from kFirstOffset up are match offsets.
enum Code : std::uint32_t {
    kLiteralSwitch = 0,  // followed by a 15-bit value: base * 9 + bit count for literals
    kBaseOffset = 1,     // followed by a length and a 6-bit index into the previous match's 64-wide offset band
    kContext1 = 2,       // kContext1 + n - 1 switches to context n; no length follows
    kContext2 = 3,
    kContext3 = 4,
    kBlock = 5,          // followed by a length: the next length + kMinBlockLength symbols omit their flag bit
    kRun = 6,            // followed by a length: repeat the previous byte length + kMinRunLength times
    kFirstOffset = 7,
};

// In modelled streams codes 0, 2 and 3 are matches at the most recent, second
// and third most recent distinct match distances (runs excluded), followed by a
// length; code 4 is a match that names its source by its head (with
// kHeadSources only, else invalid); code 5 is invalid.
inline constexpr std::uint32_t kRepeat = 0;
inline constexpr std::uint32_t kRepeatSecond = 2;
inline constexpr std::uint32_t kRepeatThird = 3;
inline constexpr std::uint32_t kHeadMatch = 4;
inline constexpr std::size_t kHeadBytes = 2;  // bytes of a head (kHeadMatch)
inline constexpr std::uint32_t kHeadWindow = std::uint32_t{1} << 24;  // farthest a head-named source lies back

// Code of the recent distance k (0..2) in modelled streams, and back.
constexpr std::uint32_t repeat_code(std::size_t k) { return k == 0 ? kRepeat : static_cast<std::uint32_t>(k + 1); }
constexpr bool is_repeat_code(std::uint64_t code) { return code == kRepeat || code == kRepeatSecond || code == kRepeatThird; }
constexpr std::size_t repeat_index(std::uint64_t code) { return code == kRepeat ? 0 : static_cast<std::size_t>(code - 1); }

// Recent distances: the one used moves to the front; a new distance enters at
// the front and the oldest drops out. 0 marks one not yet set.
inline constexpr std::size_t kRecentDistances = 3;

// Moves recent[k] to the front.
inline void use_recent(std::array<std::uint32_t, kRecentDistances>& recent, std::size_t k)
{
    const std::uint32_t d = recent[k];
    for (; k > 0; --k)
        recent[k] = recent[k - 1];
    recent[0] = d;
}

// Puts an explicit distance at the front.
inline void push_recent(std::array<std::uint32_t, kRecentDistances>& recent, std::uint32_t d)
{
    for (std::size_t k = kRecentDistances - 1; k > 0; --k)
        recent[k] = recent[k - 1];
    recent[0] = d;
}

inline constexpr int kMinMatchLength = 3;
inline constexpr int kMinRunLength = 1;
inline constexpr int kMinBlockLength = 11;
inline constexpr int kBaseIndexBits = 6;       // width of the index in a kBaseOffset symbol
inline constexpr int kLiteralSwitchBits = 15;  // width of the value in a kLiteralSwitch symbol
inline constexpr std::size_t kNumContexts = 3;

// A match with distance d and length l is stored as offset d - l + kFirstOffset
// and length l - kMinMatchLength. Matches never overlap the bytes they produce,
// so d >= l and the offset never collides with the reserved codes.
constexpr std::uint32_t offset_code(std::uint32_t distance, std::uint32_t length)
{
    return distance - length + kFirstOffset;
}

// Largest value width each context allows for offsets and lengths.
struct ContextFields {
    int offset_bits;
    int length_bits;
};

constexpr int bit_width(std::uint32_t value) { return static_cast<int>(std::bit_width(value)); }

// Width of the exponent for a field holding values of up to `max_value_bits` bits.
constexpr int exponent_width(int max_value_bits) { return bit_width(static_cast<std::uint32_t>(max_value_bits)); }

// Bits used by `value` in a field of up to `max_value_bits` bits.
constexpr int value_cost(std::uint32_t value, int max_value_bits)
{
    const int mantissa = bit_width(value);
    return exponent_width(max_value_bits) + (mantissa > 0 ? mantissa - 1 : 0);
}

// The single context of modelled streams, and its offsets widened by kWideDistances.
inline constexpr ContextFields kModelledFields{24, 15};
inline constexpr ContextFields kWideModelledFields{31, 15};

constexpr ContextFields context_fields(std::size_t context, std::uint8_t header_flags)
{
    switch (context) {
        case 1: return {15, (header_flags & kLongLengths1) ? 7 : 3};
        case 2: return {(header_flags & kWideOffsets2) ? 24 : 15, 7};
        default: return {24, 15};
    }
}

inline void store_le32(std::uint8_t* p, std::uint32_t v)
{
    p[0] = static_cast<std::uint8_t>(v);
    p[1] = static_cast<std::uint8_t>(v >> 8);
    p[2] = static_cast<std::uint8_t>(v >> 16);
    p[3] = static_cast<std::uint8_t>(v >> 24);
}

inline std::uint32_t load_le32(const std::uint8_t* p)
{
    return static_cast<std::uint32_t>(p[0]) | static_cast<std::uint32_t>(p[1]) << 8 |
           static_cast<std::uint32_t>(p[2]) << 16 | static_cast<std::uint32_t>(p[3]) << 24;
}

}  // namespace flz::detail
