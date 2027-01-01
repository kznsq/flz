// Archives of directory trees (.flza).
//
// The files of a directory are sorted into six kinds (machine code, text,
// large binary data such as network weights, compressed media, raw
// photographs, and small binary data) and the files of each kind are packed
// together as one stream, with the coding that suits the kind; repeats
// between files of a kind are found as within one file. The machine code of
// each executable is transformed, and the sensor data of each raw photograph
// coded by its own model, at the file's own start
// (CompressOptions::member_starts). JPEG images among the compressed media
// are coded through their coefficients, PNG files through their pixels. A raw
// photograph or a compressed file
// starts a new piece when it would not fit whole in the current one. A file of
// 32-bit network weights whose 16-bit twin is in the archive is rewritten so
// that it repeats the twin (float_twins.hpp), and the twin is placed just
// before it. Folders, symbolic links, permissions and modification times are
// kept; owners and extended attributes are not. On Windows they are kept as
// far as Windows keeps them (files.hpp).
//
// Layout (numbers little-endian, varints of 7 bits per byte, low first):
//   "FLZA", version byte 1, three zero bytes;
//   the pieces of the streams, in catalog order: each the .flz container of
//     up to kPieceSize (kSlowPieceSize) bytes of its stream, or those bytes as
//     they are; unpacking decodes several pieces at once;
//   the catalog, as a .flz container (below);
//   the catalog's offset (u64), the checksum of its container (u64), "FLZA".
// Catalog: varint version 1; varint entry count, and per entry: type byte
// (0 directory, 1 file, 2 symbolic link), path (varint length, UTF-8 bytes,
// '/' between names, empty for the top directory), varint permission bits,
// zigzag varint seconds and varint nanoseconds of the modification time, and
// for a file its varint size, for a link its target (varint length, bytes).
// Then a varint stream count and per stream: kind byte (0 machine code, 1
// text, 2 small binary data, 3 compressed media, 4 large binary data, 5 raw
// photographs), coding byte (1
// context models, 2 byte codes, 4 token cells), level byte, alignment byte
// (files start at multiples of 2^alignment in the stream, zero bytes
// between), varint file count and the varint entry index of each file in
// order, varint piece count and per piece the varint unpacked size, a byte 1
// when it is stored as it is (else 0), the varint stored size and the
// checksum of the unpacked bytes (u64). Then a
// varint count of rewritten weight files and per file: varint entry index,
// varint run count and per run the varint gap from the end of the previous
// run and the varint word count, varint exception count and per exception
// the varint gap in words from the previous one (from -1) and its u32 bits.
#pragma once

#include <cstdint>
#include <filesystem>
#include <functional>
#include <span>
#include <string>

namespace flz_archive {

inline constexpr std::uint64_t kPieceSize = std::uint64_t{512} << 20;
// Context models and token cells decode at a few to a few tens of megabytes a
// second, so text and small binary data coded with them are cut finer, and the
// pieces decode in parallel (text loses under 2% of its packing to the cuts).
// Machine code keeps whole pieces: cut finer, it loses the repeats between
// executables and packs over a quarter larger.
inline constexpr std::uint64_t kSlowPieceSize = std::uint64_t{64} << 20;

// The checksum of pieces and of the catalog: a 64-bit multiply-and-shift hash
// of the bytes taken as little-endian 64-bit words; it catches damage, not
// tampering.
std::uint64_t checksum(std::span<const std::uint8_t> data);

// How far the packing or unpacking of an archive is: the bytes and the files
// (directories and links not counted) that are done, of all of them.
struct Position {
    std::uint64_t bytes = 0, all_bytes = 0;
    std::uint64_t files = 0, all_files = 0;
};

struct PackOptions {
    int level = 3;
    // Context models for code, text and small binary data: smaller, much
    // slower to unpack. Otherwise byte codes, and token cells for text.
    bool smallest = false;
    // Every kind packed to unpack no slower than xz would unpack it (CompressOptions::xz_speed).
    bool xz_speed = false;
    // With xz_speed, raw photographs as fast as their sizes allow (CompressOptions::raw_speed).
    bool raw_speed = false;
    // With xz_speed, how long unpacking may take (CompressOptions::time_allowed).
    std::uint32_t time_allowed = 100;
    // With xz_speed, the memory unpacking may take (CompressOptions::memory_allowed).
    std::uint64_t memory_allowed = 0;
    // With xz_speed and no limit on the time, memories of the text (CompressOptions::text_memory).
    bool text_memory = false;
    std::uint64_t piece_size = kPieceSize;           // byte-coded streams
    std::uint64_t slow_piece_size = kSlowPieceSize;  // text and small binary data with context models or token cells
    std::function<void(const std::string&)> report;  // progress lines, or none
    // Told how far the packing is, by one thread at a time, or none.
    std::function<void(const Position&)> position;
};

// Packs the directory `dir` into the archive `archive`, written through a
// temporary file. Returns what was packed. Throws flz::Error on failure.
Position pack_directory(const std::filesystem::path& dir, const std::filesystem::path& archive, const PackOptions& options);

// Unpacked bytes decoded ahead by default (see UnpackOptions::decode_ahead).
inline constexpr std::uint64_t kDecodeAhead = std::uint64_t{1} << 30;

struct UnpackOptions {
    // How many unpacked bytes of later pieces are decoded, on threads of their
    // own, while the files of a piece are written. Memory grows with it: about
    // twice the largest piece plus this. 0 decodes one piece at a time, in the
    // least memory and about twice the time.
    std::uint64_t decode_ahead = kDecodeAhead;
    std::function<void(const std::string&)> report;  // progress lines, or none
    std::function<void(const Position&)> position;   // told how far the unpacking is, or none
};

// Unpacks `archive` into the directory `into`, which must not exist yet.
// With `into` empty, decodes and checks everything without writing. Returns
// what was unpacked.
Position unpack_archive(const std::filesystem::path& archive, const std::filesystem::path& into,
                    const UnpackOptions& options = {});

}  // namespace flz_archive
