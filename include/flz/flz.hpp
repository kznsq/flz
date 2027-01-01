// FLZ - a lossless LZ77-family compressor.
// Copyright (c) 2003-2026 Andrii Frolov aka kznsq. MIT license, see LICENSE.
//
// Two layers are exposed:
//   * the packed stream (`encode_stream` / `decode_stream`): the compressed bit
//     stream alone; the caller stores the unpacked size elsewhere;
//   * the .flz container (`compress` / `decompress`): the packed stream behind
//     an 8-byte header holding the unpacked and packed sizes. This is the format
//     the command-line tool reads and writes.
#pragma once

#include <cstddef>
#include <cstdint>
#include <functional>
#include <span>
#include <string>
#include <stdexcept>
#include <vector>

namespace flz {

inline constexpr int kMinLevel = 0;      // fastest, single context, no literal alphabet
inline constexpr int kMaxLevel = 4;      // slowest, widest match search
inline constexpr int kDefaultLevel = 3;
// CompressOptions::time_allowed without a limit: the smallest output.
inline constexpr std::uint32_t kNoTimeLimit = 0xFFFFFFFF;

// Inputs larger than this cannot be described by the container's 32-bit sizes.
inline constexpr std::size_t kMaxInputSize = 0xFFFFFFFFu;

struct CompressOptions {
    int level = kDefaultLevel;  // kMinLevel..kMaxLevel
    // Code every symbol through adaptive context models and a range coder
    // instead of fixed-width fields: smaller output, slower compression and
    // much slower decompression. FLZ 1.0 cannot read such streams (header flag 8).
    bool context_model = false;
    // Code literals as whole bytes with Huffman tables chosen by the previous
    // byte, and matches as Huffman-coded sequences: decompression at hundreds
    // of megabytes per second, slower compression. FLZ 1.0 cannot read such
    // streams (header flag 16).
    bool byte_codes = false;
    // Code text as tokens (words and the runs between them), each picked from
    // a table of the tokens that followed the same tokens before: output
    // close to that of context_model, decompression slower than with
    // byte_codes but faster than with context_model, and quicker to compress
    // than either. Used for input of at least 256 KiB that looks like text
    // and whose tokens mostly repeat; other input is coded as with
    // byte_codes. Level 4 takes more contexts, and codes text of 4 KiB and
    // more both ways and keeps the smaller; lower levels code XML documents
    // both ways. The command-line tool uses this coding when no other is
    // asked for. Takes precedence over context_model and byte_codes. FLZ 1.0
    // cannot read such streams (header flags 8 and 16 together).
    bool token_cells = false;
    // Code the input as small as it gets while unpacking no slower than xz
    // unpacks the same input, on a computer with four cores or more: byte
    // codes for all that is coded as bytes, and in the time they leave over
    // the coders that save the most for theirs - a quick one for uncompressed
    // pictures, those for sound and other arrays, for the sensor data of raw
    // photographs, for numbers in text, for JPEG and PNG images, PDF, ZIP and
    // gzip files and videos where they fit. How long unpacking takes is
    // estimated, never timed: an input always packs to the same bytes. Takes
    // precedence over the three codings above.
    bool xz_speed = false;
    // With xz_speed: how long unpacking may take, in hundredths of the time
    // xz would take; 100 is xz's own. More time lets more of the coders above
    // in and then, from about 600, slower coders for whole streams: token
    // cells for text, then context models, then for text the word code, as
    // far as the time reaches. Values from 100 to 10,000,000, or
    // kNoTimeLimit: every coder, and each stream coded as with context_model
    // at kMaxLevel too, on a thread of its own, the smaller kept; never
    // larger than either. With memory_allowed, only the first. With
    // context_model at kMaxLevel (and no xz_speed), kNoTimeLimit lets the word
    // code take its slowest form, which recalls the separators before as well
    // as the words.
    std::uint32_t time_allowed = 100;
    // With xz_speed: how much memory unpacking may take beyond the packed and
    // the unpacked data, in bytes; 0 for no limit. Coders that would take more
    // are left out, and the word code and token cells take smaller tables,
    // as far as they must. Byte codes take about 4 MiB and are always left.
    std::uint64_t memory_allowed = 0;
    // With xz_speed, for inputs that are unpacked one after the other: the
    // time those before left over, in the estimate's nanoseconds. This input
    // may use it too, and leaves here what is left then.
    std::int64_t* spare_time = nullptr;
    // With spare_time: no input after this one takes the time it leaves
    // over, as for the last input of an archive. Under a limit on the time,
    // the word code's books table is tried only for such an input (or one
    // without spare_time), and only where it is coded whole: the time the
    // table takes is then time nothing else would have used.
    bool last_input = false;
    // With xz_speed: raw photographs unpack as fast as their sizes allow. Their
    // sensor data is always coded, whatever time is left, by the quick coder
    // (Bayer and X-Trans), what the camera compressed decompressed first and
    // compressed again when unpacking; the rest of the input as with
    // xz_speed alone.
    bool raw_speed = false;
    // For an input made of several files joined together: the offset at which
    // each file starts, in increasing order. With context_model or
    // byte_codes, the machine code of an executable is recognized at each of
    // these offsets (by its headers, as at the start of the input), so a
    // file of executables joined end to end gets each one's code transformed.
    // Executables for 64-bit Arm need a start at a multiple of 4. Raw
    // photographs are recognized the same way, each one's sensor data coded
    // by its own model; a stream holding sensor data codes no machine code.
    // Empty: the input is one file.
    std::vector<std::uint64_t> member_starts;
    // Called with the completed fraction in [0, 1], which never goes down, by
    // one thread at a time: the calling one or one of the library's own. An
    // estimate: how much of the time each part of the work takes differs from
    // file to file.
    std::function<void(double)> progress;
    // With xz_speed and kNoTimeLimit: text is coded with two memories of it
    // that learn as it is coded (the word code's versions 16 and 17): on the
    // Silesia corpus 0.6% smaller, texts 0.3% to 2.1%, in about twice the time
    // to pack and three quarters more to unpack.
    bool text_memory = false;
};

// Whether `input` is an executable whose machine code the context models and
// byte codes transform (64-bit Mach-O, universal binaries, ELF and PE).
bool is_executable(std::span<const std::uint8_t> input);

// Whether at least three quarters of `input` are printable ASCII, tabs, line
// ends or whole UTF-8 characters: what token cells code as text.
bool is_text(std::span<const std::uint8_t> input);

// Whether `input` is a raw photograph whose sensor data the context models and
// byte codes code with a model of their own: uncompressed mosaic data in a
// TIFF-based file (Sony ARW, uncompressed DNG and the like) or a Fujifilm RAF,
// uncompressed or in Fujifilm's lossless compressed form.
bool is_raw_photograph(std::span<const std::uint8_t> input);

// Thrown for unusable arguments and for packed data that is truncated or corrupt.
class Error : public std::runtime_error {
public:
    using std::runtime_error::runtime_error;
};

// Packed stream. An empty input produces an empty stream.
std::vector<std::uint8_t> encode_stream(std::span<const std::uint8_t> input,
                                        const CompressOptions& options = {});

// Fills `output` completely; `output.size()` must be the unpacked size.
void decode_stream(std::span<const std::uint8_t> packed, std::span<std::uint8_t> output);

// .flz container: [unpacked size: u32 LE][packed size: u32 LE][packed stream].
std::vector<std::uint8_t> compress(std::span<const std::uint8_t> input,
                                   const CompressOptions& options = {});
std::vector<std::uint8_t> decompress(std::span<const std::uint8_t> container);

// How a container was coded, in words, without unpacking it: the coding
// and, where the input was transformed, each transform with what it took
// ("byte codes; GIF pictures (92) > PDF streams (2) > words"). A container
// that is damaged or of no known coding gets what could be read of it.
std::string describe(std::span<const std::uint8_t> container);

}  // namespace flz
