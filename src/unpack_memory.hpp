// How much memory unpacking takes, beyond the packed and the unpacked data,
// estimated from what is packed: what CompressOptions::memory_allowed goes
// by. Nothing is measured while packing, so an input always packs to the
// same bytes.
//
// The figures are bytes, at the high end of what the coders were measured
// to take on files of every kind; the word code's tables are counted exactly
// (word_coding.hpp).
#pragma once

#include <algorithm>
#include <bit>
#include <cstddef>
#include <cstdint>

namespace flz::detail::unpack_memory {

inline constexpr std::uint64_t kMiB = std::uint64_t{1} << 20;

// Byte codes: their tables and the program itself.
inline constexpr std::uint64_t kByteCodes = 4 * kMiB;
// The table of the word code (word_table.hpp), read once for all the texts
// that use it, at the peak of reading it (about 35 MiB stay); and the voice
// of a text that uses it: its class estimates, and per type of the text a
// few bytes, a quarter of the text at most.
inline constexpr std::uint64_t kWordTable = 100 * kMiB;
inline constexpr std::uint64_t kTableVoice = 8 * kMiB;
constexpr std::uint64_t table_voice(std::uint64_t text) { return kTableVoice + text / 4; }
// The video model: its frames and tables.
inline constexpr std::uint64_t kVideo = 160 * kMiB;

// Byte codes beside `held` bytes that unpacking keeps whole until the end:
// the bytes around picture regions, which unpack into a buffer of their
// own; a transformed source text; the branch or field streams of machine
// code (at most the size of its regions).
constexpr std::uint64_t byte_codes_with(std::uint64_t held) { return kByteCodes + held; }

// What the system may keep of the memory that unpacking one stream after the
// other gives back (object_coding.hpp). The costs of the larger coders hold
// room for it, so it counts where less than kLittle is left.
inline constexpr std::uint64_t kGivenBack = std::uint64_t{8} << 20, kLittle = std::uint64_t{32} << 20;

// Token cells (token_coding.hpp): slots of 64 bytes per context, the ring of
// the latest tokens, and for the tokens' places a few bytes for each byte.
constexpr std::uint64_t token_cells(int contexts, int slot_bits, int window_bits, std::uint64_t size)
{
    const std::uint64_t ring = std::min(std::uint64_t{1} << window_bits, std::bit_ceil(std::max<std::uint64_t>(size, 1)));
    return (static_cast<std::uint64_t>(contexts) << slot_bits) * 64 + ring * 4 + size * 2 + 4 * kMiB;
}
// The context models (model.hpp) of a stream of `size` bytes.
constexpr std::uint64_t context_models(std::uint64_t size) { return 104 * kMiB + size * 25 / 4; }
// Numbers taken out of a text (number_coding.hpp).
constexpr std::uint64_t numbers(std::uint64_t numerals) { return 64 * kMiB + numerals * 12; }
// Arrays of samples by the coders that fit a time (sample_coding.hpp, quick_picture.hpp).
constexpr std::uint64_t samples(std::uint64_t bytes) { return 8 * kMiB + bytes; }
// A picture with trained filters (trained_picture.hpp), whose bands of
// `samples` samples are decoded side by side, on 16 cores at most counted on:
// each band's samples twice, and the tables of its channels.
constexpr std::uint64_t trained(std::uint64_t bands, std::uint64_t samples, std::uint64_t channels)
{
    return std::min<std::uint64_t>(bands, 16) * (samples * 4 + channels * 24 * kMiB);
}
// The sensor data of a raw photograph, `bytes` bytes of samples: the samples,
// decoded whole, and the state of the coder.
constexpr std::uint64_t sensor(std::uint64_t bytes) { return 16 * kMiB + bytes + bytes / 16; }
// Sensor data the camera packed or compressed (raw_codecs.hpp,
// fuji_coding.hpp), written again from `samples` decoded samples into
// `bytes` bytes. Some ways hold copies of the decoded samples while they
// write (lossless JPEG a frame, Nikon's way the differences), and the
// camera's data is held several times over: in the pieces or bands it is
// written in, joined, and grown as it is written. By the way, numbered as
// unpack_time::kCameraSample numbers them (0, Fujifilm's; 2, lossless JPEG
// in pieces large enough to be written in bands): the copies of the samples,
// and the camera's data in quarters of its size. Measured on 60 raw
// photographs of every way but Phase One's (7, taken as Panasonic's): at
// the high end, with the state of the coder.
inline constexpr std::uint64_t kCameraSampleCopies[8] = {1, 1, 2, 3, 1, 1, 1, 1};
inline constexpr std::uint64_t kCameraByteQuarters[8] = {20, 12, 16, 13, 12, 6, 12, 12};
// Lossless JPEG in small pieces (the tiles of DNG files), each written whole.
inline constexpr std::uint64_t kTileSampleCopies = 1, kTileByteQuarters = 4;
constexpr std::uint64_t camera_sensor(std::size_t way, bool tiles, std::uint64_t samples, std::uint64_t bytes)
{
    const std::uint64_t copies = tiles ? kTileSampleCopies : kCameraSampleCopies[way];
    const std::uint64_t quarters = tiles ? kTileByteQuarters : kCameraByteQuarters[way];
    return 16 * kMiB + samples * 2 * copies + bytes * quarters / 4;
}
// A JPEG image of `bytes` bytes through the coefficients of its `blocks` 8x8
// blocks (jpeg_coding.hpp): a window of bands of them, as many as two per
// core, which on a machine of many cores is all of them, and the image's data
// written again. Measured on the images in 60 raw photographs and on JPEG
// files: at the high end.
constexpr std::uint64_t jpeg(std::uint64_t blocks, std::uint64_t bytes) { return 8 * kMiB + blocks * 128 + bytes; }
// A PNG image through its pixels, of `raw` bytes of rows (png_coding.hpp).
constexpr std::uint64_t png(std::uint64_t raw) { return 16 * kMiB + raw * 2; }
// Text taken out of the drawing operators of PDF documents
// (pdf_text_coding.hpp): the text and the rest, held whole, and the model
// of the literals' numbers, sized after the text as the model sizes itself;
// where the numbers follow from the lines, another table of its counters, and
// the fonts and kerns of one document.
constexpr std::uint64_t pdf_text(std::uint64_t text, std::uint64_t rest, bool followed)
{
    int bits = 12;
    while (bits < 22 && (std::uint64_t{1} << bits) < text * 2)
        ++bits;
    return text + rest + (std::uint64_t{4} << bits) + (std::uint64_t{16} << std::clamp(bits - 4, 12, 18)) + (followed ? (std::uint64_t{4} << bits) + 2 * kMiB : 0);
}
// Where places are taken out of the rest (pdf_moves.hpp), so many bytes of it
// are held with them and without, beside the model of the places and what one
// block of text holds.
constexpr std::uint64_t pdf_moves(std::uint64_t literals, std::uint64_t rest)
{
    int bits = 14;
    while (bits < 21 && (std::uint64_t{1} << bits) < literals * 16)
        ++bits;
    return rest + (std::uint64_t{4} << bits) + 16 * kMiB;
}
// ZIP and gzip members, PDF streams and GIF pictures opened to `opened`
// bytes: the opened data, held whole while the files are written again,
// and the state of writing their compressed data again (zip_coding.hpp,
// pdf_coding.hpp, gif_coding.hpp). Measured: 2.2 times the opened ZIP
// members of a program archive, 97 MB for 5.8 MB of members of another.
constexpr std::uint64_t zip(std::uint64_t opened) { return 96 * kMiB + opened * 5 / 4; }
constexpr std::uint64_t pdf(std::uint64_t opened) { return 8 * kMiB + opened * 7 / 4; }
constexpr std::uint64_t gif(std::uint64_t opened) { return 8 * kMiB + opened * 2; }
// An input whose SQLite databases are opened to `opened` bytes in all
// (database_coding.hpp): the opened data, held whole while it is unpacked,
// and once it is, the `held` bytes that putting the largest database together
// takes, as the encoder counts them. Measured on 90 databases: 55% to 104% of
// that count for all of more than a megabyte.
constexpr std::uint64_t opened_databases(std::uint64_t opened) { return 8 * kMiB + opened; }
constexpr std::uint64_t databases(std::uint64_t opened, std::uint64_t held) { return opened_databases(opened) + held; }
// The seeds of `fields` strings made by a generator, and what reading them
// from a list takes (generated_coding.hpp); the rest is unpacked in place.
constexpr std::uint64_t generated(std::uint64_t fields) { return 32 * fields; }

}  // namespace flz::detail::unpack_memory
