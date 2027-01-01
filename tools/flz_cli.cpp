// flz: command-line front end for the FLZ compressor.
#include <cctype>
#include <chrono>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <optional>
#include <string>
#include <string_view>
#include <system_error>
#include <vector>

#include "archive.hpp"
#include "console.hpp"
#include "files.hpp"
#include "flz/flz.hpp"

namespace fs = std::filesystem;
using flz_files::text;

namespace {

constexpr std::string_view kExtension = ".flz";
constexpr std::string_view kArchiveExtension = ".flza";

// The version of the program; the same as the project's in CMakeLists.txt.
constexpr const char* kVersion = "2.3";

void usage()
{
    std::fprintf(stderr, "FLZ %s  Copyright (c) 2003-2026 Andrii Frolov aka kznsq\n\n", kVersion);
    std::fputs(
        "Usage: flz [options] <input> [output]\n"
        "  Compresses <input> to <input>.flz, or decompresses <input>.flz to <input>.\n"
        "  Unless -y, -x, -s or -1 asks for another coding, each input gets the coding that\n"
        "  packs it best for the time it takes: text of 256 KiB or more as whole\n"
        "  words, through tables of what followed the same words before; all else\n"
        "  with byte codes, whole bytes through Huffman tables; XML documents both\n"
        "  ways, keeping the smaller.\n"
        "  A directory <input> is packed into the archive <input>.flza, and\n"
        "  <input>.flza unpacks to the directory <input>, which must not exist:\n"
        "  its files are sorted into machine code, text, large and small binary\n"
        "  data, compressed media and raw photographs, and each kind is packed as\n"
        "  one stream (byte codes, words for text; with -x, context models for\n"
        "  code, text and small files; the sensor model for the sensor data of raw\n"
        "  photographs). 32-bit network weights whose 16-bit copy is in the\n"
        "  directory are packed against that copy. Folders, links, permissions\n"
        "  and times are kept.\n"
        "  In a terminal a bar shows how far the work is, and a line at the end the\n"
        "  number of files, their size before and after, and the time spent.\n"
        "\n"
        "Options:\n"
        "  -m0 .. -m4  compression level: 0 fastest .. 4 best (default 3)\n"
        "  -y          byte codes for all input, text included: text decompresses\n"
        "              7 to 16 times as fast as in the automatic coding, but packs a\n"
        "              tenth to a half larger and up to four times as slowly\n"
        "  -x          code every symbol through context models: smallest, slower\n"
        "              to compress, much slower to decompress; with -m4, text is\n"
        "              smaller still and decompresses over twice as slowly\n"
        "  -s          unpacks no slower than xz does, on four cores or more, and\n"
        "              packs as small as that allows: byte codes, with quick or\n"
        "              slower coders for pictures, sound, raw photographs, numbers,\n"
        "              JPEG and PNG images, PDF and ZIP files and videos as far as\n"
        "              the time reaches that xz would need\n"
        "  -sN         as -s, but unpacking may take N times as long as xz's\n"
        "              (N from 1 to 100000, such as -s4 or -s2.5): more of the\n"
        "              coders above, then for whole streams token cells for text\n"
        "              (from about -s6), context models (about -s20) and the word\n"
        "              code for text (about -s100), as far as the time reaches\n"
        "  -smax       the smallest output, however long unpacking takes: as -sN\n"
        "              without a limit, and each stream coded as with -x -m4 too,\n"
        "              the smaller kept (packs both at once: twice the memory and\n"
        "              more than twice the processor time of -x -m4)\n"
        "  -n          with -smax: text is coded with two memories of it that learn\n"
        "              as it is coded, one votes where the word coder is unsure, the\n"
        "              other on every byte: text 0.3% to 2.1% smaller, in about twice\n"
        "              the time to pack and three quarters more to unpack\n"
        "  -MN         with -s, -sN or -smax: unpacking takes at most N MiB of memory\n"
        "              besides the packed and the unpacked data (such as -M64):\n"
        "              coders that would take more are left out, and the word\n"
        "              code and token cells take smaller tables (byte codes take\n"
        "              about 4 MiB and are always left)\n"
        "  -r          as -s, but raw photographs unpack as fast as their sizes\n"
        "              allow: their sensor data always by the quick coder, what\n"
        "              the camera compressed undone and done again when unpacking\n"
        "  -1          write the FLZ 1.0 format, which FLZ 1.0 can read: fastest\n"
        "              to decompress, but far larger, slower to compress and in\n"
        "              much more memory; not for archives\n"
        "  -z          the automatic coding (the default)\n"
        "              (in every coding but -1, the machine code and the unwind\n"
        "              tables of an executable are transformed first: calls to one\n"
        "              function look alike, and table pointers become short\n"
        "              distances; in XML documents coded with byte codes or context\n"
        "              models, closing tags shrink and attribute values move to\n"
        "              streams of their own; in source text, indents are predicted\n"
        "              from the brackets around each line; the sensor data of raw\n"
        "              photographs is coded by a model of its own, also when the\n"
        "              camera packed or compressed it (Canon CR2, DNG, Fujifilm,\n"
        "              Nikon, Olympus, Panasonic, Phase One, Sony), and camera data\n"
        "              no model takes that hardly shrinks (Canon CR3 among it) is\n"
        "              kept as it is; JPEG images, sequential and progressive, the\n"
        "              previews of raw files among them, are coded through their\n"
        "              coefficients; PNG images through their pixels, their\n"
        "              compressed data written again byte for byte; the compressed\n"
        "              streams of PDF documents are decompressed in place and\n"
        "              written again byte for byte too, without those that\n"
        "              decompress into 8 times their size or more, which only -x\n"
        "              takes; and so are the compressed members of ZIP files (zip,\n"
        "              jar, docx, xlsx, apk, whl, epub and the like) and of gzip\n"
        "              files, all of them; in H.264 videos (MP4, QuickTime and plain\n"
        "              streams), the decisions of the arithmetic coder of every\n"
        "              CABAC slice are coded by a model and written back byte for\n"
        "              byte; in text of which a tenth or more is digits (tables,\n"
        "              logs, colour tables), the numbers are taken out and each\n"
        "              is coded by how far it is from what the numbers around it\n"
        "              predict, when that packs smaller; uncompressed sound and\n"
        "              pictures and other arrays of binary numbers of 1 to 4 bytes\n"
        "              and of 32-bit floats (WAV, AIFF, BMP, TIFF, PPM and the\n"
        "              like) are found in any file and coded number by number, by\n"
        "              how far each is from what its neighbours predict, pictures\n"
        "              of 8 and 16 bits as those of PNG files are, where that\n"
        "              packs smaller)\n"
        "  -d          decompress (the default when <input> ends with .flz)\n"
        "  -c          compress (the default otherwise)\n"
        "  -t          test: decompress <input> and report, without writing a file\n"
        "  -l          unpack or test an archive in less memory, one piece at a time:\n"
        "              about half the memory and twice the time\n"
        "  -f          overwrite an existing output file\n"
        "  -v          print sizes, timings, the files of an archive and how\n"
        "              each file or piece was coded\n"
        "  --version   print the version\n",
        stderr);
}

// Reads a whole file into one buffer of its exact size.
std::vector<std::uint8_t> read_file(const fs::path& path)
{
    std::ifstream in(flz_files::openable(path), std::ios::binary | std::ios::ate);
    if (!in)
        throw flz::Error("cannot open " + text(path));
    const std::streamoff size = in.tellg();
    if (size < 0 || !in.seekg(0))
        throw flz::Error("cannot read " + text(path));
    std::vector<std::uint8_t> data(static_cast<std::size_t>(size));
    if (size > 0 && !in.read(reinterpret_cast<char*>(data.data()), static_cast<std::streamsize>(size)))
        throw flz::Error("cannot read " + text(path));
    return data;
}

// Writes through a temporary file so a failure never leaves a partial output.
void write_file(const fs::path& path, const std::vector<std::uint8_t>& data)
{
    fs::path temp = path;
    temp += ".part";
    {
        std::ofstream out(flz_files::openable(temp), std::ios::binary | std::ios::trunc);
        if (!out)
            throw flz::Error("cannot create " + text(temp));
        out.write(reinterpret_cast<const char*>(data.data()), static_cast<std::streamsize>(data.size()));
        out.close();
        if (!out) {
            std::error_code ignored;
            fs::remove(temp, ignored);
            throw flz::Error("cannot write " + text(temp));
        }
    }
    fs::rename(temp, path);
}

double seconds_since(std::chrono::steady_clock::time_point t)
{
    return std::chrono::duration<double>(std::chrono::steady_clock::now() - t).count();
}

bool has_extension(const fs::path& p, std::string_view wanted)
{
    std::string ext = text(p.extension());
    for (char& c : ext)
        c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
    return ext == wanted;
}

bool has_flz_extension(const fs::path& p) { return has_extension(p, kExtension); }

// A directory path without the trailing separators that would make
// "<input>.flza" land inside it.
fs::path without_trailing_separator(const fs::path& p)
{
    fs::path::string_type s = p.native();
#if defined(_WIN32)
    // "C:\" keeps its separator: "C:" names the drive's current directory.
    while (s.size() > 1 && (s.back() == L'/' || s.back() == L'\\') && !(s.size() == 3 && s[1] == L':'))
        s.pop_back();
#else
    while (s.size() > 1 && s.back() == '/')
        s.pop_back();
#endif
    return s;
}

enum class ArchiveTask { kPack, kTest, kUnpack };

int run_archive(ArchiveTask task, const fs::path& input, std::optional<fs::path> output, int level, bool smallest, bool xz_speed,
                bool raw_speed, std::uint32_t time_allowed, std::uint64_t memory_allowed, bool text_memory, bool force, bool verbose, bool low_memory)
{
    const auto start = std::chrono::steady_clock::now();
    std::optional<flz_console::ProgressBar> bar;
    const auto report = [&](const std::string& line) {
        if (verbose)
            bar->aside([&] {
                std::printf("%s\n", line.c_str());
                std::fflush(stdout);
            });
    };
    const auto position = [&](const flz_archive::Position& p) {
        bar->files(p.files, p.all_files);
        bar->at(p.all_bytes != 0 ? static_cast<double>(p.bytes) / static_cast<double>(p.all_bytes) : 1.0);
    };
    // The line at the end: with -v among the others, else for who sees it.
    const auto finish = [&](const std::string& names, const std::string& summary) {
        if (verbose)
            std::printf("%s\n%s\n", names.c_str(), summary.c_str());
        else if (flz_console::in_terminal())
            std::fprintf(stderr, "%s\n", summary.c_str());
    };
    if (task == ArchiveTask::kPack) {
        const fs::path dir = without_trailing_separator(input);
        if (!output) {
            output = dir;
            *output += kArchiveExtension;
        }
        if (!force && fs::exists(*output)) {
            std::fprintf(stderr, "flz: %s exists; use -f to overwrite\n", text(*output).c_str());
            return 1;
        }
        flz_archive::PackOptions options;
        options.level = level;
        options.smallest = smallest;
        options.xz_speed = xz_speed;
        options.raw_speed = raw_speed;
        options.time_allowed = time_allowed;
        options.memory_allowed = memory_allowed;
        options.text_memory = text_memory;
        options.report = report;
        options.position = position;
        bar.emplace("Packing");
        const flz_archive::Position packed = flz_archive::pack_directory(dir, *output, options);
        bar.reset();
        finish(text(dir) + " -> " + text(*output),
               flz_console::summary("Packed", packed.files, packed.bytes, fs::file_size(flz_files::openable(*output)), true, seconds_since(start)));
        return 0;
    }
    flz_archive::UnpackOptions unpacking;
    unpacking.report = report;
    unpacking.position = position;
    if (low_memory)
        unpacking.decode_ahead = 0;
    if (task == ArchiveTask::kTest) {
        bar.emplace("Testing");
        flz_archive::unpack_archive(input, {}, unpacking);
        bar.reset();
        std::printf("%s: OK, %.1f s\n", text(input).c_str(), seconds_since(start));
        return 0;
    }
    if (!output) {
        output = input;
        output->replace_extension();
    }
    if (fs::exists(fs::symlink_status(*output))) {
        std::fprintf(stderr, "flz: %s exists; an archive unpacks only into a new directory\n", text(*output).c_str());
        return 1;
    }
    bar.emplace("Unpacking");
    const flz_archive::Position unpacked = flz_archive::unpack_archive(input, *output, unpacking);
    bar.reset();
    finish(text(input) + " -> " + text(*output),
           flz_console::summary("Unpacked", unpacked.files, fs::file_size(flz_files::openable(input)), unpacked.bytes, false, seconds_since(start)));
    return 0;
}

}  // namespace

int main(int argc, char* argv[])
{
    // The arguments as UTF-8: on Windows read again from the system (files.hpp).
    std::vector<std::string> arguments;
    try {
        arguments = flz_files::utf8_arguments(argc, argv);
    } catch (const std::exception& e) {
        std::fprintf(stderr, "flz: %s\n", e.what());
        return 1;
    }
    std::vector<char*> pointers;
    for (std::string& a : arguments)
        pointers.push_back(a.data());
    pointers.push_back(nullptr);
    argc = static_cast<int>(arguments.size());
    argv = pointers.data();
    // Names print as UTF-8 in a Windows console too, until the program ends.
    struct TerminalText {
        unsigned previous = flz_files::prepare_terminal_text();
        ~TerminalText() { flz_files::restore_terminal_text(previous); }
    } terminal_text;

    enum class Mode { Auto, Compress, Decompress, Test } mode = Mode::Auto;
    int level = flz::kDefaultLevel;
    // How a file is compressed: automatically (words for long text, byte
    // codes for everything else) unless an option asks for one coding; the
    // last such option counts.
    enum class Coding { Automatic, ContextModel, ByteCodes, XzSpeed, RawSpeed, Classic } coding = Coding::Automatic;
    std::uint32_t time_allowed = 100;  // with -s: hundredths of xz's unpacking time
    std::uint64_t memory_allowed = 0;  // with -s: bytes of memory beyond the data, 0 for no limit
    bool force = false;
    bool verbose = false;
    bool low_memory = false;
    bool text_memory = false;  // -n
    std::optional<fs::path> input, output;

    for (int i = 1; i < argc; ++i) {
        const std::string_view a = argv[i];
        if (a.size() == 3 && a[0] == '-' && a[1] == 'm' && a[2] >= '0' && a[2] <= '4')
            level = a[2] - '0';
        else if (a == "-x")
            coding = Coding::ContextModel;
        else if (a == "-y")
            coding = Coding::ByteCodes;
        else if (a == "-s")
            coding = Coding::XzSpeed, time_allowed = 100;
        else if (a == "-smax")
            coding = Coding::XzSpeed, time_allowed = flz::kNoTimeLimit;
        else if (a.size() > 2 && a[0] == '-' && a[1] == 's') {
            // -sN: N times xz's time, with up to two decimals.
            std::uint64_t whole = 0, hundredths = 0;
            int decimals = -1;
            bool ok = true;
            for (const char ch : a.substr(2)) {
                if (ch == '.' && decimals < 0) {
                    decimals = 0;
                } else if (ch >= '0' && ch <= '9' && decimals < 2 && whole <= 100000) {
                    if (decimals < 0)
                        whole = whole * 10 + static_cast<std::uint64_t>(ch - '0');
                    else
                        hundredths += static_cast<std::uint64_t>(ch - '0') * (decimals++ == 0 ? 10 : 1);
                } else {
                    ok = false;
                }
            }
            const std::uint64_t value = whole * 100 + hundredths;
            if (!ok || value < 100 || value > 10'000'000) {
                std::fprintf(stderr, "flz: %s: -s takes a number of times xz's unpacking time, from 1 to 100000\n", argv[i]);
                return 2;
            }
            coding = Coding::XzSpeed;
            time_allowed = static_cast<std::uint32_t>(value);
        }
        else if (a == "-r")
            coding = Coding::RawSpeed;
        else if (a.size() > 2 && a[0] == '-' && a[1] == 'M') {
            // -MN: N MiB, a whole number.
            std::uint64_t mib = 0;
            bool ok = true;
            for (const char ch : a.substr(2)) {
                ok = ok && ch >= '0' && ch <= '9' && mib <= (std::uint64_t{1} << 20);
                mib = mib * 10 + static_cast<std::uint64_t>(ch - '0');
            }
            if (!ok || mib == 0 || mib > (std::uint64_t{1} << 20)) {
                std::fprintf(stderr, "flz: %s: -M takes a number of MiB, from 1 to 1048576\n", argv[i]);
                return 2;
            }
            memory_allowed = mib << 20;
        } else if (a == "-z")
            coding = Coding::Automatic;
        else if (a == "-1")
            coding = Coding::Classic;
        else if (a == "-d")
            mode = Mode::Decompress;
        else if (a == "-c")
            mode = Mode::Compress;
        else if (a == "-t")
            mode = Mode::Test;
        else if (a == "-f")
            force = true;
        else if (a == "-l")
            low_memory = true;
        else if (a == "-n")
            text_memory = true;
        else if (a == "-v" || a == "-debug")
            verbose = true;
        else if (a == "-h" || a == "--help") {
            usage();
            return 0;
        } else if (a == "--version") {
            std::printf("FLZ %s\n", kVersion);
            return 0;
        } else if (a.size() > 1 && a[0] == '-') {
            std::fprintf(stderr, "flz: unknown option %s\n", argv[i]);
            return 2;
        } else if (!input)
            input = flz_files::path_of(argv[i]);
        else if (!output)
            output = flz_files::path_of(argv[i]);
        else {
            std::fprintf(stderr, "flz: unexpected argument %s\n", argv[i]);
            return 2;
        }
    }
    if (!input) {
        usage();
        return 2;
    }
    if (memory_allowed != 0 && coding != Coding::XzSpeed && coding != Coding::RawSpeed) {
        std::fprintf(stderr, "flz: -M goes with -s, -sN, -smax or -r\n");
        return 2;
    }
    try {
        const bool archive = has_extension(*input, kArchiveExtension);
        std::error_code ec;
        const bool directory = fs::is_directory(*input, ec);
        if (archive || directory) {
            if (mode == Mode::Auto)
                mode = archive ? Mode::Decompress : Mode::Compress;
            if (low_memory && mode == Mode::Compress) {
                std::fprintf(stderr, "flz: -l applies to unpacking or testing an archive\n");
                return 2;
            }
            if (coding == Coding::Classic && mode == Mode::Compress) {
                std::fprintf(stderr, "flz: -1 applies to single files; FLZ 1.0 cannot read archives\n");
                return 2;
            }
            if ((mode == Mode::Compress) != directory) {
                std::fprintf(stderr, "flz: %s\n", directory ? "a directory can only be compressed"
                                                            : "an archive can only be decompressed or tested");
                return 2;
            }
            return run_archive(mode == Mode::Compress ? ArchiveTask::kPack : mode == Mode::Test ? ArchiveTask::kTest : ArchiveTask::kUnpack, *input, output, level,
                               coding == Coding::ContextModel, coding == Coding::XzSpeed || coding == Coding::RawSpeed, coding == Coding::RawSpeed,
                               coding == Coding::XzSpeed ? time_allowed : 100, memory_allowed, text_memory, force,
                               verbose, low_memory);
        }
    } catch (const std::exception& e) {
        std::fprintf(stderr, "flz: %s\n", e.what());
        return 1;
    }
    if (low_memory) {
        std::fprintf(stderr, "flz: -l applies to unpacking or testing an archive\n");
        return 2;
    }
    if (mode == Mode::Auto)
        mode = has_flz_extension(*input) ? Mode::Decompress : Mode::Compress;

    try {
        const auto start = std::chrono::steady_clock::now();
        const std::vector<std::uint8_t> in = read_file(*input);

        if (!output) {
            output = *input;
            if (mode == Mode::Compress)
                *output += kExtension;
            else if (has_flz_extension(*input))
                output->replace_extension();
            else
                *output += ".out";
        }
        if (mode != Mode::Test && !force && fs::exists(*output)) {
            std::fprintf(stderr, "flz: %s exists; use -f to overwrite\n", text(*output).c_str());
            return 1;
        }

        std::optional<flz_console::ProgressBar> bar;
        bar.emplace(mode == Mode::Compress ? "Packing" : mode == Mode::Test ? "Testing" : "Unpacking");
        std::vector<std::uint8_t> result;
        if (mode == Mode::Compress) {
            flz::CompressOptions options;
            options.level = level;
            options.context_model = coding == Coding::ContextModel;
            options.byte_codes = coding == Coding::ByteCodes;
            options.token_cells = coding == Coding::Automatic;
            options.xz_speed = coding == Coding::XzSpeed || coding == Coding::RawSpeed;
            options.raw_speed = coding == Coding::RawSpeed;
            options.time_allowed = coding == Coding::XzSpeed ? time_allowed : 100;
            options.memory_allowed = memory_allowed;
            options.text_memory = text_memory;
            if (flz_console::in_terminal())
                options.progress = [&](double fraction) { bar->at(fraction); };
            result = flz::compress(in, options);
        } else {
            result = flz::decompress(in);
        }
        const double elapsed = seconds_since(start);

        if (mode == Mode::Test) {
            bar.reset();
            std::printf("%s: OK, %zu bytes\n", text(*input).c_str(), result.size());
            return 0;
        }

        write_file(*output, result);
        bar.reset();

        if (verbose) {
            const std::size_t original = mode == Mode::Compress ? in.size() : result.size();
            const std::size_t packed = mode == Mode::Compress ? result.size() : in.size();
            std::printf("%s -> %s\n", text(*input).c_str(), text(*output).c_str());
            std::printf("%zu -> %zu bytes (%.2f%%), %.3f s, %.1f MB/s\n", in.size(), result.size(),
                        original ? 100.0 * static_cast<double>(packed) / static_cast<double>(original) : 0.0, elapsed,
                        elapsed > 0 ? static_cast<double>(original) / elapsed / 1e6 : 0.0);
            std::printf("coding: %s\n", flz::describe(mode == Mode::Compress ? std::span<const std::uint8_t>(result) : std::span<const std::uint8_t>(in)).c_str());
        } else if (flz_console::in_terminal()) {
            const bool packing = mode == Mode::Compress;
            std::fprintf(stderr, "%s\n",
                         flz_console::summary(packing ? "Packed" : "Unpacked", 1, in.size(), result.size(), packing, seconds_since(start)).c_str());
        }
        return 0;
    } catch (const std::exception& e) {
        std::fprintf(stderr, "flz: %s\n", e.what());
        return 1;
    }
}
