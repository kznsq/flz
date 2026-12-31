// How long unpacking takes, estimated from what is packed: what the coding
// that unpacks no slower than xz (CompressOptions::xz_speed) goes by. Nothing
// is timed, so an input always packs to the same bytes.
//
// The times are nanoseconds of one performance core of an Apple M3 Pro,
// measured on files of every kind; only their proportions matter, and they
// are much the same on other machines. xz 5.8 unpacks on one core, about
// 28 ns for every packed byte and 1.6 ns for every unpacked one; data that it
// stores as it is, such as JPEG images, it only copies. FLZ's coders work on
// several cores where what they unpack lies in several parts; kCores are
// counted on.
#pragma once

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <span>

namespace flz::detail::unpack_time {

inline constexpr std::int64_t kCores = 4;

// Of xz, per byte, in hundredths.
inline constexpr std::int64_t kXzPacked = 2810, kXzUnpacked = 156, kXzStored = 150;
// Of byte codes, per byte, in hundredths.
inline constexpr std::int64_t kCodesPacked = 500, kCodesUnpacked = 100;
// Of the other coders, on one core.
inline constexpr std::int64_t kLaneSample = 90;      // an array's sample (sample_coding.hpp)
inline constexpr std::int64_t kFloatSample = 105;    // one of its floats
inline constexpr std::int64_t kQuickSample = 13;     // a quick picture's sample (quick_picture.hpp)
inline constexpr std::int64_t kTrainedSample = 1050; // a sample of a picture with trained filters (trained_picture.hpp), a noisy one's
inline constexpr std::int64_t kRuleNumber = 120;      // a number made by a rule (rule_coding.hpp)
inline constexpr std::int64_t kMoleculeByte = 50;     // a byte of a molecule's table (molecule_coding.hpp)
inline constexpr std::int64_t kNumeral = 350;        // a numeral of a text (number_coding.hpp)
inline constexpr std::int64_t kMosaicExtra = 3;       // and a raw photograph's beyond that
inline constexpr std::int64_t kSensorSample = 190;   // a raw photograph's sample by its own model (sensor_coding.hpp)
// Such a sample compressed again as the camera did, as a region takes on all
// cores: Fujifilm's way, then the codecs of raw_codecs.hpp by number.
inline constexpr std::int64_t kCameraSample[8] = {12, 4, 8, 14, 13, 8, 10, 12};
inline constexpr std::int64_t kJpegByte = 210;       // a byte of a JPEG image (jpeg_coding.hpp)
inline constexpr std::int64_t kVideoByte = 570;      // a byte of slice data (video_coding.hpp)
inline constexpr std::int64_t kPngByte = 3;          // a byte of a PNG file's rows, for its filters and checks
inline constexpr std::int64_t kPdfText = 82;         // a byte of the text of a PDF document taken out, put back with byte codes (pdf_text_coding.hpp)
inline constexpr std::int64_t kPdfTextFollowed = 145;  // the same where the numbers follow from the lines (pdf_spacing.hpp)
inline constexpr std::int64_t kPdfMove = 1000;       // a place that a string is moved to (pdf_moves.hpp)
inline constexpr std::int64_t kDatabaseByte = 2;      // a byte of a database put together again (database_coding.hpp)
inline constexpr std::int64_t kDatabaseValue = 20;    // and a value or a row of its tables,
inline constexpr std::int64_t kSortedValue = 120;     // or of an index sorted again
inline constexpr std::int64_t kGeneratedField = 150;  // a string made by a generator: its seed from a list, its characters (generated_coding.hpp)
inline constexpr std::int64_t kGifPixel = 6;         // a GIF picture's pixel, its LZW data written again (gif_coding.hpp)
inline constexpr std::int64_t kPalettePixel = 330;    // and by the model of pictures (palette_coding.hpp), by its index
inline constexpr std::int64_t kColourPixel = 460;     // or as a colour
inline constexpr std::int64_t kBitmapPixel = 750;     // a pixel of a black-and-white picture (bitmap_coding.hpp) that is a decision of its own
inline constexpr std::int64_t kFaxByte = 60;          // a byte of a fax code (fax_coding.hpp) that is written again
inline constexpr std::int64_t kRecordByte = 2300;     // a byte of binary data by the record coder (record_coding.hpp)
inline constexpr std::int64_t kWideRecordByte = 3500; // the same by the wide model
inline constexpr std::int64_t kNumberTableByte = 4000; // and as tables of numbers (number_table_coding.hpp)
// Machine code by the narrow and by the wide model, its tables far larger than
// the caches: an instruction for Arm (instruction_coding.hpp), one for Alpha
// (alpha_coding.hpp), and a byte for Intel (x86_coding.hpp).
struct CodeTimes {
    std::int64_t narrow = 0, wide = 0;
};
inline constexpr CodeTimes kArmInstruction{14000, 20000}, kAlphaInstruction{10000, 11500}, kX86Byte{4200, 6000};
inline constexpr CodeTimes kPlainInstruction{7000, 11500}, kPlainX86Byte{2300, 4000};  // the same by the plain and the light versions
inline constexpr std::int64_t kSearchedByte = 1;      // a byte of a Windows program searched for the places in its relocation table (relocation_coding.hpp)
inline constexpr std::int64_t kRelocation = 200;      // and a place in that table
inline constexpr std::int64_t kSummedByte = 4;        // a byte of the pages of a signed program, for their checksums, on one core (program_coding.hpp)
// Coders that code a whole stream, on one core, beyond byte codes: per byte
// that byte codes pack the stream to, and per byte of the stream. Their
// times vary by a third and more with the data; these are the slow ends.
inline constexpr std::int64_t kTokenPacked = 80, kTokenUnpacked = 45;     // token cells (token_coding.hpp)
inline constexpr std::int64_t kModelPacked = 700;                         // context models (model.hpp)
// The word code (word_coding.hpp), per byte of the stream alone: its time
// follows the text, not what byte codes make of it. Prose is the slow end.
// The renamed repeat (word_coding.hpp) adds about 70 to the first and the third.
inline constexpr std::int64_t kWordByte = 1290, kPlainWordByte = 930;  // with its recall of the words before, without
inline constexpr std::int64_t kMixedWordByte = 5870;                    // beside the coder of the tokens' bytes (text_mixing.hpp)
// The address of a function in the data of a program (address_coding.hpp).
inline constexpr std::int64_t kAddress = 4000;
// A symbol of a program, whose name says what follows (name_tables.hpp).
inline constexpr std::int64_t kSymbol = 100;
// The tables of Alpha programs by coders of their own (object_tables.hpp): a
// byte of the names; a function, with its record; a byte of the symbols and
// addresses; a byte of the data; a relocation.
inline constexpr std::int64_t kTableNameByte = 1800, kTableFunction = 18'000, kTableSymbolByte = 250, kTableDataByte = 110, kTableRelocation = 500;
// The primer that a short text may be coded after (word_primer.hpp), once.
inline constexpr std::int64_t kPrimer = 170'000'000;
// The list of words that is asked after it (word_list.hpp), once.
inline constexpr std::int64_t kWordList = 50'000'000;
// The table of the word code (word_table.hpp): reading it, once, and what
// it adds to the mixed word code per byte of the text, prose the slow end.
inline constexpr std::int64_t kWordTable = 420'000'000;
inline constexpr std::int64_t kTableWordByte = 300;
// Deflate data written again, per decompressed byte, by the level of the
// replay (deflate_coding.hpp).
inline constexpr std::int64_t kReplayed[10] = {4, 5, 6, 8, 18, 25, 35, 60, 120, 160};

// Work of `total` on one core, whose largest part that stays on one core is
// `largest`, spread over the cores.
constexpr std::int64_t spread(std::int64_t total, std::int64_t largest) { return std::max(total / kCores, largest); }

constexpr std::int64_t byte_codes(std::uint64_t packed, std::uint64_t unpacked)
{
    return (static_cast<std::int64_t>(packed) * kCodesPacked + static_cast<std::int64_t>(unpacked) * kCodesUnpacked) / 100;
}

constexpr std::int64_t token_cells(std::uint64_t packed, std::uint64_t unpacked)
{
    return static_cast<std::int64_t>(packed) * kTokenPacked + static_cast<std::int64_t>(unpacked) * kTokenUnpacked;
}
constexpr std::int64_t context_models(std::uint64_t packed) { return static_cast<std::int64_t>(packed) * kModelPacked; }
constexpr std::int64_t word_code(std::uint64_t unpacked, bool recall)
{
    return static_cast<std::int64_t>(unpacked) * (recall ? kWordByte : kPlainWordByte);
}

// xz's time for an input of `size` bytes, `stored` of them in blocks that
// look random, that byte codes pack to `packed` bytes: xz packs about as well.
constexpr std::int64_t xz(std::uint64_t size, std::uint64_t packed, std::uint64_t stored)
{
    const std::uint64_t coded = packed > stored ? packed - stored : 0;
    return (static_cast<std::int64_t>(coded) * kXzPacked + static_cast<std::int64_t>(size - stored) * kXzUnpacked + static_cast<std::int64_t>(stored) * kXzStored) / 100;
}

}  // namespace flz::detail::unpack_time
