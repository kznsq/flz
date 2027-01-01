// FLZ tests. Usage: flz_tests <directory with the golden files> [test name]
//
// The .flz files in tests/data are fixed reference archives of the samples
// there; they must keep decoding, whatever the encoder produces today.
//
// Generated test data must come out the same on every compiler and standard
// library, since some of it is compared with those archives. So no
// expression depends on the order of its random draws: each draws at most one
// random number, unless C++ fixes the order (the condition of ?: before its
// branches, the right side of an assignment before the left) or the order
// cannot change the result (a sum of draws). No distribution of <random> is
// used either: their output differs between standard libraries.
#if defined(_WIN32)
#include <process.h>
#else
#include <unistd.h>
#endif

#include <algorithm>
#include <array>
#include <atomic>
#include <bit>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <filesystem>
#include <fstream>
#include <functional>
#include <future>
#include <iterator>
#include <limits>
#include <optional>
#include <random>
#include <string>
#include <string_view>
#include <tuple>
#include <unordered_set>
#include <utility>
#include <vector>

#include "archive.hpp"
#include "bitmap_coding.hpp"
#include "code_filter.hpp"
#include "files.hpp"
#include "float_twins.hpp"
#include "flz/flz.hpp"
#include "fuji_coding.hpp"
#include "deflate_coding.hpp"
#include "jpeg_coding.hpp"
#include "pdf_coding.hpp"
#include "pdf_text_coding.hpp"
#include "database_coding.hpp"
#include "generated_coding.hpp"
#include "gif_coding.hpp"
#include "field_model.hpp"
#include "instruction_coding.hpp"
#include "molecule_coding.hpp"
#include "name_tables.hpp"
#include "number_coding.hpp"
#include "object_coding.hpp"
#include "page_memory.hpp"
#include "palette_coding.hpp"
#include "program_coding.hpp"
#include "program_files.hpp"
#include "number_table_coding.hpp"
#include "record_coding.hpp"
#include "table_finder.hpp"
#include "relocation_coding.hpp"
#include "rule_coding.hpp"
#include "sample_coding.hpp"
#include "soft_double.hpp"
#include "zip_coding.hpp"
#include "png_coding.hpp"
#include "raw_filter.hpp"
#include "sensor_coding.hpp"
#include "source_filter.hpp"
#include "xml_filter.hpp"
#include "table_coding.hpp"
#include "text_split.hpp"
#include "token_coding.hpp"
#include "tree_search.hpp"
#include "trained_picture.hpp"
#include "unpack_memory.hpp"
#include "video_coding.hpp"
#include "word_coding.hpp"
#include "x86_coding.hpp"

namespace fs = std::filesystem;
using Bytes = std::vector<std::uint8_t>;

namespace {

int g_failures = 0;

#define CHECK(cond)                                                                    \
    do {                                                                               \
        if (!(cond)) {                                                                 \
            std::fprintf(stderr, "%s:%d: CHECK failed: %s\n", __FILE__, __LINE__, #cond); \
            ++g_failures;                                                              \
        }                                                                              \
    } while (0)

Bytes read_file(const fs::path& p)
{
    std::ifstream in(p, std::ios::binary);
    if (!in) {
        std::fprintf(stderr, "cannot open %s\n", p.string().c_str());
        std::exit(2);
    }
    return Bytes((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
}

// The id of this process, to name its temporary directories.
long process_id()
{
#if defined(_WIN32)
    return static_cast<long>(_getpid());
#else
    return static_cast<long>(::getpid());
#endif
}

// Codings: 0 classic, 1 context model, 2 byte codes, 3 token cells.
constexpr std::array<const char*, 4> kCodings{"", " context model", " byte codes", " token cells"};

Bytes round_trip(const Bytes& data, int level, int coding = 0)
{
    flz::CompressOptions options;
    options.level = level;
    options.context_model = coding == 1;
    options.byte_codes = coding == 2;
    options.token_cells = coding == 3;
    return flz::decompress(flz::compress(data, options));
}

// Inputs that stress different parts of the encoder.
std::vector<std::pair<std::string, Bytes>> generated_inputs(std::size_t size, std::uint32_t seed)
{
    std::mt19937 rng(seed);
    std::vector<std::pair<std::string, Bytes>> out;
    Bytes b(size);

    for (auto& x : b)
        x = static_cast<std::uint8_t>(rng());
    out.emplace_back("random", b);

    std::fill(b.begin(), b.end(), std::uint8_t{0});
    out.emplace_back("zeros", b);

    for (std::size_t i = 0; i < size; ++i)
        b[i] = static_cast<std::uint8_t>(i);
    out.emplace_back("ramp", b);

    for (std::size_t i = 0; i < size; ++i)
        b[i] = static_cast<std::uint8_t>("abcab"[i % 5]);
    out.emplace_back("period5", b);

    for (auto& x : b)
        x = static_cast<std::uint8_t>('a' + rng() % 3);
    out.emplace_back("three_letters", b);

    // Twelve-byte records: a field from a few templates, then a random one, so
    // matches keep the same distance with literals between them.
    for (std::size_t r = 0; r < size; r += 12)
        for (std::size_t k = 0; k < 12 && r + k < size; ++k)
            b[r + k] = k < 8 ? static_cast<std::uint8_t>("templateTEMPLATEtempLATE"[(r / 12 % 3) * 8 + k]) : static_cast<std::uint8_t>(rng());
    out.emplace_back("records", b);

    // Runs, copies and noise mixed together.
    std::size_t i = 0;
    while (i < size) {
        const std::size_t n = std::min<std::size_t>(size - i, 1 + rng() % 300);
        switch (rng() % 3) {
            case 0: std::fill_n(b.begin() + static_cast<std::ptrdiff_t>(i), n, static_cast<std::uint8_t>(rng())); break;
            case 1:
                for (std::size_t k = 0; k < n; ++k)
                    b[i + k] = i > 0 ? b[(i + k) % i] : std::uint8_t{7};
                break;
            default:
                for (std::size_t k = 0; k < n; ++k)
                    b[i + k] = static_cast<std::uint8_t>(rng() % 8);
        }
        i += n;
    }
    out.emplace_back("mixed", b);
    return out;
}

void test_small_sizes()
{
    for (std::size_t size = 0; size <= 130; ++size)
        for (const auto& [name, data] : generated_inputs(size, static_cast<std::uint32_t>(size)))
            for (int level = flz::kMinLevel; level <= flz::kMaxLevel; ++level)
                for (int coding = 0; coding < 3; ++coding)
                    if (round_trip(data, level, coding) != data) {
                        std::fprintf(stderr, "round trip failed: %s size %zu level %d%s\n", name.c_str(), size, level,
                                     kCodings[static_cast<std::size_t>(coding)]);
                        ++g_failures;
                    }
}

void test_large_inputs()
{
    for (const auto& [name, data] : generated_inputs(300000, 42))
        for (int level = flz::kMinLevel; level <= flz::kMaxLevel; ++level)
            for (int coding = 0; coding < 3; ++coding)
                if (round_trip(data, level, coding) != data) {
                    std::fprintf(stderr, "round trip failed: %s level %d%s\n", name.c_str(), level,
                                 kCodings[static_cast<std::size_t>(coding)]);
                    ++g_failures;
                }
}

// The context model must pay on text and on binary data, be deterministic,
// and leave the classic output unchanged.
void test_context_model(const fs::path& dir)
{
    flz::CompressOptions classic, modelled;
    modelled.context_model = true;
    for (const char* name : {"sample.txt", "sample.bin"}) {
        const Bytes data = read_file(dir / name);
        const Bytes packed = flz::compress(data, modelled);
        CHECK(packed.size() < flz::compress(data, classic).size());
        CHECK(flz::compress(data, modelled) == packed);
    }
    CHECK(flz::compress(read_file(dir / "sample.txt"), classic) == read_file(dir / "sample_txt_m3.flz"));
}

// Byte codes must pay on text and on binary data and be deterministic.
void test_byte_codes(const fs::path& dir)
{
    flz::CompressOptions classic, coded;
    coded.byte_codes = true;
    for (const char* name : {"sample.txt", "sample.bin"}) {
        const Bytes data = read_file(dir / name);
        const Bytes packed = flz::compress(data, coded);
        CHECK(packed.size() < flz::compress(data, classic).size());
        CHECK(flz::compress(data, coded) == packed);
    }
}

// Text of a few hundred words with numbers that count up, punctuation, words
// of more than one token, characters of several bytes, runs of one character
// and passages that come again: what token cells are made for.
Bytes generated_text(std::size_t size, std::uint32_t seed)
{
    std::mt19937 rng(seed);
    std::vector<std::string> words;
    for (int k = 0; k < 300; ++k) {
        std::string w;
        for (std::uint32_t n = 1 + rng() % 12; n > 0; --n)
            w += static_cast<char>('a' + rng() % 26);
        words.push_back(w);
    }
    constexpr std::array<const char*, 6> kBetween{" ", " ", ", ", ". ", "\n", " ("};
    Bytes b;
    std::uint32_t counter = 1000;
    while (b.size() < size) {
        const std::uint32_t what = rng() % 1000;
        std::string piece;
        if (what < 30 && b.size() > 100) {
            // A passage from before, sometimes one that overlaps itself.
            const std::size_t from = rng() % b.size(), n = 20 + rng() % 2000;
            for (std::size_t k = 0; k < n; ++k)
                b.push_back(b[from + k]);
            continue;
        }
        if (what < 80) {
            piece = std::to_string(counter++);
        } else if (what < 90) {
            const std::size_t length = 40 + rng() % 60;
            piece = std::string(length, static_cast<char>('A' + rng() % 26));
        } else if (what < 95) {
            const std::size_t length = 100 + rng() % 5000;
            piece = std::string(length, "=-* "[rng() % 4]);
        } else if (what < 110) {
            piece = "\xC3\xA9t\xC3\xA9";
        } else {
            const std::size_t word = rng() % words.size();
            piece = words[word % (1 + rng() % words.size())];
        }
        piece += kBetween[rng() % kBetween.size()];
        b.insert(b.end(), piece.begin(), piece.end());
    }
    b.resize(size);
    return b;
}

// Prose from a small grammar: sentences of articles, adjectives, nouns,
// verbs and the like, each word class used in its places, names with
// capitals, now and then a word in capitals or one never seen before;
// paragraphs broken at a width of 72 with CR LF line ends when `crlf`.
Bytes generated_prose(std::size_t size, std::uint32_t seed, bool crlf)
{
    std::mt19937 rng(seed);
    const std::array<std::vector<std::string>, 7> words{{
        {"the", "a", "this", "that", "every", "no", "her", "his", "our"},
        {"old", "small", "quiet", "bright", "heavy", "early", "strange", "gentle", "broken", "distant", "warm", "pale"},
        {"house", "river", "letter", "garden", "window", "morning", "road", "friend", "voice", "table", "city", "door", "child", "storm", "picture"},
        {"opened", "watched", "carried", "followed", "remembered", "found", "kept", "left", "crossed", "painted", "heard", "wanted"},
        {"slowly", "again", "carefully", "at once", "together", "alone", "later", "quickly"},
        {"in", "near", "behind", "under", "across", "beside", "towards", "beyond"},
        {"Anna", "Peter", "London", "Kyiv", "Martha", "Thomas", "Vienna", "Oliver"},
    }};
    const auto pick = [&](std::size_t role) { return words[role][rng() % words[role].size()]; };
    std::string text, line;
    std::uint32_t made = 0;
    const std::string end_of_line = crlf ? "\r\n" : "\n";
    const auto put = [&](const std::string& w) {
        if (!line.empty() && line.size() + 1 + w.size() > 72) {
            text += line + end_of_line;
            line.clear();
        }
        line += line.empty() ? w : " " + w;
    };
    while (text.size() < size) {
        std::vector<std::string> sentence;
        if (rng() % 3 == 0)
            sentence.push_back(pick(6));
        else {
            sentence.push_back(pick(0));
            if (rng() % 2 == 0)
                sentence.push_back(pick(1));
            sentence.push_back(pick(2));
        }
        sentence.push_back(pick(3));
        sentence.push_back(pick(0));
        if (rng() % 3 == 0)
            sentence.push_back(pick(1));
        sentence.push_back(pick(2));
        if (rng() % 2 == 0) {
            sentence.push_back(pick(5));
            sentence.push_back(pick(0));
            sentence.push_back(pick(2));
        }
        if (rng() % 3 == 0)
            sentence.push_back(pick(4));
        const std::uint32_t odd = rng() % 40;
        if (odd == 0) {
            std::string w = "w" + std::to_string(made++);
            for (std::uint32_t n = 2 + rng() % 6; n > 0; --n)
                w += static_cast<char>('a' + rng() % 26);
            sentence.push_back(w);
        } else if (odd == 1) {
            sentence[sentence.size() - 1] = "NOTE";
        }
        sentence[0][0] = static_cast<char>(std::toupper(static_cast<unsigned char>(sentence[0][0])));
        sentence.back() += rng() % 5 == 0 ? "," : ".";
        for (const std::string& w : sentence)
            put(w);
        if (rng() % 8 == 0) {
            text += line + end_of_line + end_of_line;
            line.clear();
        }
    }
    text += line + end_of_line;
    text.resize(size);
    return Bytes(text.begin(), text.end());
}

// Matches of modelled streams name sources by their heads (kHeadSources):
// the header says so; the stream depends on it (the literal model learns the
// heads, and the head code is valid only with the flag); archives made
// before the flag decode as they did (golden files).
void test_head_sources(const fs::path& dir)
{
    namespace d = flz::detail;
    flz::CompressOptions modelled;
    modelled.context_model = true;
    for (const Bytes& data : {generated_text(300000, 61), read_file(dir / "sample.txt")}) {
        const Bytes packed = flz::compress(data, modelled);
        CHECK(packed.size() > 8 && (packed[8] & d::kModelled) != 0 && (packed[8] & d::kHeadSources) != 0);
        CHECK(flz::decompress(packed) == data);
        if (packed.size() <= 8 || (packed[8] & d::kCodeRegions) != 0)
            continue;
        Bytes without = packed;
        without[8] = static_cast<std::uint8_t>(without[8] & ~d::kHeadSources);
        bool differs = true;
        try {
            differs = flz::decompress(without) != data;
        } catch (const flz::Error&) {
        }
        CHECK(differs);
    }
    // Where heads do not pay, the stream is written without them.
    {
        std::mt19937 rng(62);
        Bytes noise(300000);
        for (auto& b : noise)
            b = static_cast<std::uint8_t>(rng() >> 24);
        for (std::size_t k = 0; k + 64 < noise.size(); k += 997)
            std::copy_n(noise.begin() + static_cast<std::ptrdiff_t>(k / 2), 64, noise.begin() + static_cast<std::ptrdiff_t>(k));
        const Bytes packed = flz::compress(noise, modelled);
        CHECK(packed.size() > 8 && (packed[8] & d::kModelled) != 0 && (packed[8] & d::kHeadSources) == 0);
        CHECK(flz::decompress(packed) == noise);
    }
    // The archives of the golden files in this format.
    CHECK(flz::decompress(read_file(dir / "sample_txt_m3xh.flz")) == read_file(dir / "sample.txt"));
    CHECK(flz::decompress(read_file(dir / "sample_bin_m3xh.flz")) == read_file(dir / "sample.bin"));
}

// Packs `data` as a token cell stream with the given limits and unpacks it.
bool token_stream_round_trip(const Bytes& data, int level, const flz::detail::TokenLimits& limits)
{
    const Bytes packed = flz::detail::encode_token_cells(data, level, limits);
    Bytes out(data.size(), 0xA5);
    flz::decode_stream(packed, out);
    return out == data;
}

// Token cells must round trip with every limit, pay on text, be deterministic
// and leave other input to byte codes.
void test_token_cells(const fs::path& dir)
{
    using flz::detail::TokenLimits;
    // The stream itself, at every small size; the smallest limits leave tokens
    // without numbers and repeats without reach.
    for (std::size_t size = 0; size <= 130; ++size)
        for (const auto& [name, data] : generated_inputs(size, static_cast<std::uint32_t>(size)))
            for (int level = flz::kMinLevel; level <= flz::kMaxLevel; ++level)
                for (const TokenLimits& limits : {TokenLimits{8, 4, 4}, TokenLimits{8, 22, 22}})
                    if (!token_stream_round_trip(data, level, limits)) {
                        std::fprintf(stderr, "token stream round trip failed: %s size %zu level %d\n", name.c_str(), size, level);
                        ++g_failures;
                    }
    for (std::size_t size : {std::size_t{1}, std::size_t{31}, std::size_t{32}, std::size_t{33}, std::size_t{1000}, std::size_t{70000}})
        for (int level = flz::kMinLevel; level <= flz::kMaxLevel; ++level) {
            CHECK(token_stream_round_trip(generated_text(size, 5), level, {8, 5, 5}));
            CHECK(token_stream_round_trip(Bytes(size, 'x'), level, {8, 22, 22}));
        }
    // Larger inputs of every kind, in several blocks, with limits small enough
    // to be reached and with the largest.
    std::vector<std::pair<std::string, Bytes>> inputs = generated_inputs(300000, 42);
    inputs.emplace_back("text", generated_text(1500000, 3));
    inputs.emplace_back("long run", Bytes(3000000, 'x'));
    for (const auto& [name, data] : inputs)
        for (int level = flz::kMinLevel; level <= flz::kMaxLevel; ++level)
            for (const TokenLimits& limits : {TokenLimits{8, 6, 6}, TokenLimits{12, 10, 12, 5}, TokenLimits{14, 22, 24}, TokenLimits{12, 22, 22, 1}})
                if (!token_stream_round_trip(data, level, limits)) {
                    std::fprintf(stderr, "token stream round trip failed: %s level %d slot bits %d\n", name.c_str(), level, limits.slot_bits);
                    ++g_failures;
                }

    // Through the container: long text is coded as token cells,
    // deterministically; the highest level keeps the smaller of token cells
    // and byte codes, also for short text.
    flz::CompressOptions coded, tokens;
    coded.byte_codes = true;
    tokens.token_cells = true;
    const Bytes sample = read_file(dir / "sample.txt");
    const Bytes text = generated_text(1500000, 4);
    for (int level = flz::kMinLevel; level <= flz::kMaxLevel; ++level) {
        tokens.level = coded.level = level;
        const Bytes packed = flz::compress(text, tokens);
        const std::size_t byte_coded = flz::compress(text, coded).size();
        CHECK(packed.size() > 8 && (packed[8] == flz::detail::kTokenCells || (level == flz::kMaxLevel && packed.size() == byte_coded)));
        CHECK(level < flz::kMaxLevel || packed.size() <= byte_coded);
        CHECK(flz::compress(text, tokens) == packed);
        CHECK(flz::decompress(packed) == text);
    }
    tokens.level = coded.level = flz::kMaxLevel;
    {
        // sample.txt is C++ source: token cells of its transformed text.
        const Bytes packed = flz::compress(sample, tokens);
        CHECK(packed.size() > 10 && packed[8] == (flz::detail::kTokenCells | flz::detail::kCodeRegions) &&
              packed[10] == static_cast<std::uint8_t>(flz::detail::CodeKind::kSource));
        CHECK(packed.size() < flz::compress(sample, coded).size());
        CHECK(flz::decompress(packed) == sample);
    }
    tokens.level = coded.level = flz::kDefaultLevel;
    // Input that is not text, is short or spells most of its tokens is coded
    // with byte codes.
    Bytes letters(400000);
    std::mt19937 rng(9);
    for (auto& x : letters)
        x = static_cast<std::uint8_t>('a' + rng() % 26);
    for (const Bytes& data : {read_file(dir / "sample.bin"), sample, generated_text(200000, 6), letters, Bytes{}}) {
        const Bytes packed = flz::compress(data, tokens);
        CHECK(packed == flz::compress(data, coded));
        CHECK(flz::decompress(packed) == data);
    }
    for (std::size_t size : {std::size_t{0}, std::size_t{1}, std::size_t{33}, std::size_t{5000}})
        for (const auto& [name, data] : generated_inputs(size, 11))
            CHECK(round_trip(data, flz::kDefaultLevel, 3) == data);

    // Limits that no stream may carry; 15 slot bits are too many for the sample's size.
    for (const TokenLimits& limits : {TokenLimits{7, 22, 22}, TokenLimits{19, 22, 22}, TokenLimits{15, 22, 22}, TokenLimits{8, 3, 22}, TokenLimits{8, 23, 22}, TokenLimits{8, 22, 3}, TokenLimits{8, 22, 25}, TokenLimits{8, 22, 22, 0}, TokenLimits{8, 22, 22, 9}}) {
        bool threw = false;
        try {
            (void)flz::detail::encode_token_cells(sample, flz::kDefaultLevel, limits);
        } catch (const flz::Error&) {
            threw = true;
        }
        CHECK(threw);
    }
}

// Repeats further back than the match finder's window: context models and
// byte codes must find them, and context models must widen their distance
// field (header flag 2) once a distance needs more than 24 bits.
void test_far_matches()
{
    std::mt19937 rng(21);
    const auto random_bytes = [&](std::size_t n) {
        Bytes b(n);
        for (auto& x : b)
            x = static_cast<std::uint8_t>(rng());
        return b;
    };
    const auto join = [](std::initializer_list<const Bytes*> parts) {
        Bytes out;
        for (const Bytes* part : parts)
            out.insert(out.end(), part->begin(), part->end());
        return out;
    };
    const Bytes block = random_bytes(200000), tail = random_bytes(3000);
    const Bytes near_gap = random_bytes(9 << 20), far_gap(17 << 20, 0);
    // 9 MiB back: beyond the window of levels up to 3, within 24-bit distances.
    const Bytes near_input = join({&block, &near_gap, &block, &tail});
    // 17 MiB back: beyond every window and every 24-bit distance.
    const Bytes far_input = join({&block, &far_gap, &block, &tail});
    for (const Bytes* input : {&near_input, &far_input})
        for (int coding = 1; coding <= 2; ++coding) {
            flz::CompressOptions options;
            options.level = 1;
            options.context_model = coding == 1;
            options.byte_codes = coding == 2;
            const Bytes packed = flz::compress(*input, options);
            CHECK(flz::decompress(packed) == *input);
            // The second copy of the block costs next to nothing.
            const std::size_t unique = input == &near_input ? block.size() + near_gap.size() + tail.size() : block.size() + tail.size();
            CHECK(packed.size() < unique + unique / 50 + 1000);
            if (coding == 1)
                CHECK(packed.size() > 8 && ((packed[8] & 2) != 0) == (input == &far_input));
        }

    // Damaged copies of a stream with wide distances are refused or decode to some bytes.
    flz::CompressOptions options;
    options.level = 1;
    options.context_model = true;
    const Bytes good = flz::compress(far_input, options);
    std::size_t rejected = 0;
    for (int trial = 0; trial < 60; ++trial) {
        Bytes bad = good;
        if (trial % 3 == 0)
            bad.resize(9 + rng() % (bad.size() - 9));
        else
            for (int k = 0; k < 1 + trial % 3; ++k)
                bad[9 + rng() % (bad.size() - 9)] ^= static_cast<std::uint8_t>(1u << (rng() % 8));
        try {
            (void)flz::decompress(bad);
        } catch (const flz::Error&) {
            ++rejected;
        }
    }
    CHECK(rejected > 0);
}

// Model weights in an input of 1 MiB or more, where short matches save next
// to nothing, so the encoder looks for long repeats only: a repeat of the
// weights within the match window still costs next to nothing, and text
// after the weights is still searched for matches.
void test_long_only()
{
    std::mt19937 rng(23);
    // 16-bit floating point numbers, little-endian: random sign and
    // mantissa, an exponent near 15 that halves in frequency at each step down.
    Bytes weights;
    for (int i = 0; i < 700000; ++i) {
        const std::uint32_t r = rng();
        std::uint32_t exponent = 15;
        for (int bit = 0; bit < 7 && (r >> bit & 1) == 0; ++bit)
            --exponent;
        const std::uint32_t half = (r >> 31) << 15 | exponent << 10 | (rng() & 0x3FF);
        weights.push_back(static_cast<std::uint8_t>(half));
        weights.push_back(static_cast<std::uint8_t>(half >> 8));
    }
    constexpr std::size_t kRepeat = 300000;
    Bytes repeated = weights;
    repeated.insert(repeated.end(), weights.begin() + 100000, weights.begin() + 100000 + kRepeat);
    const Bytes text = generated_text(std::size_t{1} << 20, 9);
    Bytes mixed = weights;
    mixed.insert(mixed.end(), text.begin(), text.end());
    for (int coding = 1; coding <= 2; ++coding) {
        flz::CompressOptions options;
        options.level = coding == 1 ? 1 : 3;
        options.context_model = coding == 1;
        options.byte_codes = coding == 2;
        const auto packed_size = [&](const Bytes& input) {
            const Bytes packed = flz::compress(input, options);
            CHECK(flz::decompress(packed) == input);
            return packed.size();
        };
        const std::size_t alone = packed_size(weights);
        CHECK(alone < weights.size() - weights.size() / 20);  // the exponents still pack
        CHECK(packed_size(repeated) < alone + kRepeat / 50 + 1000);
        // Without its matches, this text would take about half its size.
        CHECK(packed_size(mixed) < alone + text.size() / 10);
    }
}

// A byte-coded block that takes command tables by position modulo 4 and
// leaves three of them empty, as the encoder does when no sequence starts at
// those positions: 4 literals and a copy from distance 4, then six copies
// from the same distance, every sequence starting at a multiple of 4. The
// decoder must accept the empty tables.
void test_empty_command_table()
{
    using namespace flz::detail;
    constexpr std::uint32_t kExplicit = 4;  // the distance kind of an explicit distance
    std::vector<std::vector<std::uint8_t>> tables;
    std::vector<std::uint8_t> literal(256, 0);
    for (int c = 'a'; c <= 'd'; ++c)
        literal[static_cast<std::size_t>(c)] = 2;
    tables.push_back(literal);
    const std::uint32_t first = command_symbol(4, kExplicit, 4), repeat = command_symbol(0, 0, 4);
    std::vector<std::uint8_t> commands(kCommandSymbols, 0);
    commands[first] = 1;
    commands[repeat] = 1;
    tables.push_back(commands);
    for (int t = 1; t < 4; ++t)
        tables.emplace_back(kCommandSymbols, 0);
    tables.emplace_back(kValueSymbols, 0);  // count escapes
    tables.emplace_back(kValueSymbols, 0);  // length escapes
    std::vector<std::uint8_t> distances(kDistanceSymbols, 0);
    distances[distance_code(3).symbol] = 1;  // a lone symbol: no bits
    tables.push_back(distances);

    LsbWriter w;
    w.put(32, 32);  // output bytes
    w.put(7, 32);   // sequences
    w.put(0, 3);    // literal context mode
    w.put(0, 8);    // one literal table
    w.put(1, 1);    // command tables by position
    w.put(0, 1);    // one distance table
    w.put(0, 1);    // literals as bytes
    std::vector<LengthToken> tokens;
    for (const auto& t : tables)
        append_length_tokens(t, tokens);
    std::array<std::uint32_t, kLengthCodeSymbols> frequency{};
    for (const LengthToken& t : tokens)
        ++frequency[t.symbol];
    const std::vector<std::uint8_t> length_code = huffman_lengths(frequency, kMaxLengthCodeLength);
    for (std::uint8_t l : length_code)
        w.put(l, 3);
    const EncodeTable code(length_code);
    for (const LengthToken& t : tokens) {
        code.put(w, t.symbol);
        w.put(t.extra, kLengthTokenExtraBits[t.symbol]);
    }
    const EncodeTable literals(tables[0]), command_table(tables[1]);
    command_table.put(w, first);
    for (int c = 'a'; c <= 'd'; ++c)
        literals.put(w, static_cast<std::uint32_t>(c));
    for (int i = 0; i < 6; ++i)
        command_table.put(w, repeat);
    const Bytes bits = w.finish();

    Bytes container(8, 0);
    container[0] = 32;
    container[4] = static_cast<std::uint8_t>(bits.size() + 1);
    container.push_back(kByteCodes);
    container.insert(container.end(), bits.begin(), bits.end());
    Bytes expected;
    for (int i = 0; i < 8; ++i)
        for (int c = 'a'; c <= 'd'; ++c)
            expected.push_back(static_cast<std::uint8_t>(c));
    try {
        CHECK(flz::decompress(container) == expected);
    } catch (const flz::Error& e) {
        std::fprintf(stderr, "  %s\n", e.what());
        CHECK(false);
    }
}

// Small executables in the formats whose machine code FLZ transforms: a
// 64-bit Arm Mach-O, an x86-64 ELF, an x86-64 PE, a 64-bit Arm ELF, a
// universal Mach-O with an x86-64 and a 64-bit Arm image, an x86-64 ELF of
// whole instructions, a 32-bit x86 PE and a 32-bit x86 ELF of whole
// instructions. Their code calls a few functions from many places, which the
// transforms make alike.
void put(Bytes& b, std::size_t at, std::uint64_t v, int bytes)
{
    if (b.size() < at + static_cast<std::size_t>(bytes))
        b.resize(at + static_cast<std::size_t>(bytes));
    for (int i = 0; i < bytes; ++i)
        b[at + static_cast<std::size_t>(i)] = static_cast<std::uint8_t>(v >> (8 * i));
}

void put_be(Bytes& b, std::size_t at, std::uint32_t v)
{
    for (int i = 0; i < 4; ++i)
        put(b, at + static_cast<std::size_t>(i), v >> (8 * (3 - i)) & 0xFF, 1);
}

// 64-bit Arm code of `words` words at file offset `at`: calls (BL) to a few
// functions, page addresses (ADRP), returns and other instructions.
void arm64_code(Bytes& b, std::size_t at, std::size_t words, std::mt19937& rng)
{
    for (std::size_t i = 0; i < words; ++i) {
        const std::uint32_t index = static_cast<std::uint32_t>(at / 4 + i);
        std::uint32_t w;
        switch (rng() % 8) {
            case 0:
            case 1:
            case 2: w = 0x94000000u | ((static_cast<std::uint32_t>(at / 4) + 64 * (rng() % 12) - index) & 0x03FFFFFFu); break;
            case 3: {
                const std::uint32_t page = (static_cast<std::uint32_t>(at >> 12) + 2 + rng() % 4 - index / 1024) & 0x1FFFFFu;
                w = 0x90000000u | (page & 3u) << 29 | (page >> 2) << 5 | (rng() % 8);
                break;
            }
            case 4: w = 0xD65F03C0u; break;
            default: {
                const std::uint32_t source = rng() % 4;
                w = 0xAA0003E0u | source << 16 | (rng() % 8);
                break;
            }
        }
        put(b, at + 4 * i, w, 4);
    }
}

// x86 code of `size` bytes at file offset `at`: calls and jumps (E8, E9) to a
// few functions among short instructions.
void x86_code(Bytes& b, std::size_t at, std::size_t size, std::mt19937& rng)
{
    for (std::size_t i = 0; i < size;) {
        if (rng() % 4 == 0 && i + 5 <= size) {
            const auto target = static_cast<std::uint32_t>(at + 128 * (rng() % 12));
            put(b, at + i, rng() % 5 == 0 ? 0xE9 : 0xE8, 1);
            put(b, at + i + 1, target - static_cast<std::uint32_t>(at + i + 5), 4);
            i += 5;
        } else {
            static constexpr std::uint8_t kShort[] = {0x48, 0x89, 0xC7, 0x31, 0xC0, 0x5D, 0xC3, 0x90};
            put(b, at + i, kShort[rng() % 8], 1);
            ++i;
        }
    }
}

// A thin 64-bit Mach-O image at `base`: one segment with a code section of
// `code` bytes at base + 4096 and a data section after it.
void mach_o(Bytes& b, std::size_t base, bool arm, std::size_t code, std::mt19937& rng)
{
    put(b, base, 0xFEEDFACFu, 4);
    put(b, base + 4, arm ? 0x0100000Cu : 0x01000007u, 4);
    put(b, base + 12, 2, 4);
    put(b, base + 16, 1, 4);
    put(b, base + 20, 72 + 2 * 80, 4);
    const std::size_t seg = base + 32;
    put(b, seg, 0x19, 4);
    put(b, seg + 4, 72 + 2 * 80, 4);
    put(b, seg + 64, 2, 4);
    const std::size_t text = seg + 72, data = text + 80;
    put(b, text + 40, code, 8);
    put(b, text + 48, 4096, 4);
    put(b, text + 64, 0x80000400u, 4);
    put(b, data + 40, 1024, 8);
    put(b, data + 48, 4096 + code, 4);
    put(b, data + 64, 0x2, 4);
    if (arm)
        arm64_code(b, base + 4096, code / 4, rng);
    else
        x86_code(b, base + 4096, code, rng);
    for (std::size_t i = 0; i < 1024; ++i)
        put(b, base + 4096 + code + i, static_cast<std::uint64_t>("data"[i % 4]), 1);
}

void append(Bytes& v, std::uint64_t x, int bytes)
{
    for (int i = 0; i < bytes; ++i)
        v.push_back(static_cast<std::uint8_t>(x >> (8 * i)));
}

void append_leb(Bytes& v, std::uint64_t x)
{
    for (; x >= 0x80; x >>= 7)
        v.push_back(static_cast<std::uint8_t>(x | 0x80));
    v.push_back(static_cast<std::uint8_t>(x));
}

// An LSDA (language-specific data area) for a function of `size` bytes, as C++
// compilers write it: landing pads relative to the function, LEB128 call
// sites, an action table and, unless `types` is FF, a type table entry of
// pointer encoding `types`; padded to a multiple of 4 bytes.
Bytes lsda(std::uint64_t size, std::uint8_t types, std::mt19937& rng)
{
    Bytes sites;
    std::uint64_t start = 4 * (rng() % 3);
    bool actions = false;
    const std::size_t count = 1 + rng() % 6;
    for (std::size_t k = 0; k < count && start + 8 < size; ++k) {
        const std::uint64_t length = 4 + 4 * (rng() % 12);
        const bool action = rng() % 4 == 0;
        append_leb(sites, start);
        append_leb(sites, length);
        append_leb(sites, rng() % 3 == 0 ? 0 : size - 4 * (1 + rng() % 6));
        append_leb(sites, action ? 1 : 0);
        actions = actions || action;
        start += length + (rng() % 3 == 0 ? 4 * (rng() % 30) : 0);
    }
    Bytes body{0x01};
    append_leb(body, sites.size());
    body.insert(body.end(), sites.begin(), sites.end());
    if (actions)
        body.insert(body.end(), {1, 0});
    if (types != 0xFF)
        append(body, 0x40000 + 8 * (rng() % 4), 4);
    Bytes out{0xFF, types};
    if (types != 0xFF)
        append_leb(out, body.size());
    out.insert(out.end(), body.begin(), body.end());
    while (out.size() % 4 != 0)
        out.push_back(0);
    return out;
}

// An ELF file with the unwind and exception tables that C++ compilers and
// linkers write for its functions, in order: x86-64 with .eh_frame,
// .eh_frame_hdr and .gcc_except_table, or (`arm`) 32-bit Arm with .ARM.exidx
// and .ARM.extab. A third of the functions have an LSDA.
Bytes unwind_elf(bool arm, std::uint32_t seed)
{
    std::mt19937 rng(seed);
    constexpr std::size_t kFunctions = 300, kNames = 0x100, kHeaders = 0x200, kText = 0x1000;
    std::vector<std::uint64_t> functions, sizes;
    std::size_t end = kText;
    for (std::size_t i = 0; i < kFunctions; ++i) {
        functions.push_back(end);
        sizes.push_back(16 * (2 + rng() % 24));
        end += sizes.back();
    }
    Bytes b;
    if (arm) {
        static constexpr std::uint32_t kWords[] = {0xE92D4800u, 0xE8BD8800u, 0xE1A00000u, 0xE59F0010u, 0xE3A00000u, 0xEB000000u};
        for (std::size_t at = kText; at < end; at += 4) {
            const std::uint32_t word = kWords[rng() % 6];
            put(b, at, word | (rng() % 2) << 12, 4);
        }
    } else {
        x86_code(b, kText, end - kText, rng);
    }
    struct Section {
        const char* name;
        std::uint64_t type, flags, offset, size;
    };
    std::vector<Section> sections{{".text", 1, 6, kText, end - kText}};
    std::vector<bool> has_lsda(kFunctions);
    for (std::size_t i = 0; i < kFunctions; ++i)
        has_lsda[i] = rng() % 3 == 0;
    if (!arm) {
        // .eh_frame_hdr, then .eh_frame: a CIE without and a CIE with an LSDA
        // pointer, then an FDE per function; then .gcc_except_table.
        const std::size_t header = (end + 7) & ~std::size_t{7}, header_size = 12 + 8 * kFunctions, frame_at = header + header_size;
        Bytes frame{20, 0, 0, 0, 0, 0, 0, 0, 1, 'z', 'R', 0, 1, 0x78, 0x10, 1, 0x1B, 0x0C, 0x07, 0x08, 0x90, 0x01, 0, 0};
        const std::size_t with_lsda = frame.size();
        frame.insert(frame.end(), {28, 0, 0, 0, 0, 0, 0, 0, 1, 'z', 'P', 'L', 'R', 0, 1, 0x78, 0x10, 7, 0x9B});
        append(frame, 0x40000 - (frame_at + frame.size()), 4);
        frame.insert(frame.end(), {0x1B, 0x1B, 0x0C, 0x07, 0x08, 0x90, 0x01, 0, 0});
        std::vector<std::size_t> fdes, lsda_fields;
        for (std::size_t i = 0; i < kFunctions; ++i) {
            Bytes fde;
            append(fde, frame.size() + 4 - (has_lsda[i] ? with_lsda : 0), 4);
            append(fde, functions[i] - (frame_at + frame.size() + 8), 4);
            append(fde, sizes[i], 4);
            fde.push_back(has_lsda[i] ? 4 : 0);
            if (has_lsda[i]) {
                lsda_fields.push_back(frame.size() + 4 + fde.size());
                append(fde, 0, 4);
            }
            fde.insert(fde.end(), {static_cast<std::uint8_t>(0x41 + rng() % 4), 0x0E, 0x10, 0x86, 0x02, 0x43, 0x0D, 0x06});
            if (rng() % 2 != 0)
                fde.insert(fde.end(), {static_cast<std::uint8_t>(0x40 + rng() % 64), 0x0C, 0x07, 0x08});
            while (fde.size() % 4 != 0)
                fde.push_back(0);
            fdes.push_back(frame.size());
            append(frame, fde.size(), 4);
            frame.insert(frame.end(), fde.begin(), fde.end());
        }
        append(frame, 0, 4);
        const std::size_t table_at = frame_at + frame.size();
        Bytes table;
        for (std::size_t i = 0, k = 0; i < kFunctions; ++i) {
            if (!has_lsda[i])
                continue;
            const std::size_t field = lsda_fields[k++];
            put(frame, field, table_at + table.size() - (frame_at + field), 4);
            const Bytes l = lsda(sizes[i], rng() % 3 == 0 ? 0x9B : 0xFF, rng);
            table.insert(table.end(), l.begin(), l.end());
        }
        put(b, header, 0x3B031B01u, 4);  // version 1, then the encodings of the .eh_frame pointer, the count and the table
        put(b, header + 4, frame_at - (header + 4), 4);
        put(b, header + 8, kFunctions, 4);
        for (std::size_t i = 0; i < kFunctions; ++i) {
            put(b, header + 12 + 8 * i, functions[i] - header, 4);
            put(b, header + 16 + 8 * i, frame_at + fdes[i] - header, 4);
        }
        for (std::size_t i = 0; i < frame.size(); ++i)
            put(b, frame_at + i, frame[i], 1);
        for (std::size_t i = 0; i < table.size(); ++i)
            put(b, table_at + i, table[i], 1);
        sections.push_back({".eh_frame_hdr", 1, 2, header, header_size});
        sections.push_back({".eh_frame", 1, 2, frame_at, frame.size()});
        sections.push_back({".gcc_except_table", 1, 2, table_at, table.size()});
    } else {
        // .ARM.extab: an entry with a personality routine and an LSDA for
        // each function that has one, a compact entry for every fifth
        // function; then .ARM.exidx, an entry per function.
        const std::size_t table_at = (end + 3) & ~std::size_t{3};
        Bytes table;
        std::vector<std::size_t> entries(kFunctions, 0);
        for (std::size_t i = 0; i < kFunctions; ++i) {
            if (has_lsda[i]) {
                entries[i] = table_at + table.size();
                append(table, (kText - entries[i]) & 0x7FFFFFFFu, 4);
                const std::uint32_t extra = rng() % 2;
                append(table, extra << 24 | 0xB0B0A8u, 4);
                for (std::uint32_t k = 0; k < extra; ++k)
                    append(table, 0xB0B0B0B0u, 4);
                const Bytes l = lsda(sizes[i], rng() % 3 == 0 ? 0x00 : 0xFF, rng);
                table.insert(table.end(), l.begin(), l.end());
            } else if (i % 5 == 0) {
                entries[i] = table_at + table.size();
                append(table, 0x8100B0B0u, 4);
                append(table, 0, 4);
            }
        }
        const std::size_t index_at = table_at + table.size();
        for (std::size_t i = 0; i < kFunctions; ++i) {
            const std::size_t at = index_at + 8 * i;
            put(b, at, (functions[i] - at) & 0x7FFFFFFFu, 4);
            put(b, at + 4, entries[i] != 0 ? (entries[i] - (at + 4)) & 0x7FFFFFFFu : i % 2 != 0 ? 1 : 0x80A8B0B0u, 4);
        }
        for (std::size_t i = 0; i < table.size(); ++i)
            put(b, table_at + i, table[i], 1);
        sections.push_back({".ARM.extab", 1, 2, table_at, table.size()});
        sections.push_back({".ARM.exidx", 0x70000001u, 0x82, index_at, 8 * kFunctions});
    }
    // Headers: the section names at kNames, the section headers at kHeaders.
    Bytes names{0};
    sections.push_back({".shstrtab", 3, 0, kNames, 0});
    const std::size_t entry = arm ? 40 : 64;
    for (std::size_t i = 0; i < sections.size(); ++i) {
        const Section& s = sections[i];
        const std::size_t h = kHeaders + entry * (i + 1);
        put(b, h, names.size(), 4);
        names.insert(names.end(), s.name, s.name + std::strlen(s.name) + 1);
        put(b, h + 4, s.type, 4);
        put(b, h + 8, s.flags, arm ? 4 : 8);
        put(b, h + (arm ? 0x10 : 0x18), s.offset, arm ? 4 : 8);
        put(b, h + (arm ? 0x14 : 0x20), i + 1 == sections.size() ? names.size() + 10 : s.size, arm ? 4 : 8);
    }
    for (std::size_t i = 0; i < names.size(); ++i)
        put(b, kNames + i, names[i], 1);
    put(b, 0, 0x464C457Fu, 4);
    put(b, 4, arm ? 1 : 2, 1);
    put(b, 5, 1, 1);
    put(b, 18, arm ? 40 : 62, 2);
    put(b, arm ? 0x20 : 0x28, kHeaders, arm ? 4 : 8);
    put(b, arm ? 0x2E : 0x3A, entry, 2);
    put(b, arm ? 0x30 : 0x3C, sections.size() + 1, 2);
    put(b, arm ? 0x32 : 0x3E, sections.size(), 2);
    return b;
}

std::vector<std::pair<std::string, Bytes>> executables()
{
    std::mt19937 rng(5);
    std::vector<std::pair<std::string, Bytes>> out;
    Bytes b;
    mach_o(b, 0, true, 40000, rng);
    out.emplace_back("arm64 Mach-O", b);

    b.clear();  // ELF: a null section, then .text (executable) at 0x1000
    put(b, 0, 0x464C457Fu, 4);
    put(b, 4, 2, 1);
    put(b, 5, 1, 1);
    put(b, 18, 62, 2);
    put(b, 0x28, 0x200, 8);
    put(b, 0x3A, 64, 2);
    put(b, 0x3C, 2, 2);
    put(b, 0x200 + 64 + 4, 1, 4);
    put(b, 0x200 + 64 + 8, 6, 8);
    put(b, 0x200 + 64 + 0x18, 0x1000, 8);
    put(b, 0x200 + 64 + 0x20, 40000, 8);
    x86_code(b, 0x1000, 40000, rng);
    out.emplace_back("x86-64 ELF", b);
    Bytes arm_elf = b;
    put(arm_elf, 18, 183, 2);
    arm64_code(arm_elf, 0x1000, 10000, rng);
    out.emplace_back("arm64 ELF", arm_elf);

    b.clear();  // PE: one code section at 0x400
    put(b, 0, 0x5A4D, 2);
    put(b, 0x3C, 0x80, 4);
    put(b, 0x80, 0x00004550u, 4);
    put(b, 0x84, 0x8664, 2);
    put(b, 0x86, 1, 2);
    put(b, 0x94, 0xF0, 2);
    const std::size_t section = 0x80 + 24 + 0xF0;
    put(b, section + 16, 40000, 4);
    put(b, section + 20, 0x400, 4);
    put(b, section + 36, 0x60000020u, 4);
    x86_code(b, 0x400, 40000, rng);
    out.emplace_back("x86-64 PE", b);

    b.clear();  // universal: x86-64 at 0x1000, 64-bit Arm at 0x10000
    put_be(b, 0, 0xCAFEBABEu);
    put_be(b, 4, 2);
    put_be(b, 8, 0x01000007u);
    put_be(b, 16, 0x1000);
    put_be(b, 20, 0xF000);
    put_be(b, 28, 0x0100000Cu);
    put_be(b, 36, 0x10000);
    put_be(b, 40, 4096 + 20000 + 1024);
    mach_o(b, 0x1000, false, 20000, rng);
    mach_o(b, 0x10000, true, 20000, rng);
    out.emplace_back("universal Mach-O", b);

    // x86-64 code of whole instructions that calls a few functions and reads
    // a few globals relative to the instruction pointer (MOV and LEA with
    // ModRM mod 00, r/m 101), in an ELF file.
    std::mt19937 rng64(9);
    Bytes data_refs = out[1].second;
    for (std::size_t i = 0; i < 40000;) {
        const std::size_t at = 0x1000 + i;
        const std::uint32_t pick = rng64() % 8;
        if (pick < 3 && i + 7 <= 40000) {
            const auto target = static_cast<std::uint32_t>(0x20000 + 64 * (rng64() % 16));
            put(data_refs, at, pick == 0 ? 0x058B48 : 0x158D48, 3);  // MOV RAX / LEA RDX, [RIP + displacement]
            put(data_refs, at + 3, target - static_cast<std::uint32_t>(at + 7), 4);
            i += 7;
        } else if (pick == 3 && i + 5 <= 40000) {
            const auto target = static_cast<std::uint32_t>(0x1000 + 128 * (rng64() % 12));
            put(data_refs, at, 0xE8, 1);  // CALL
            put(data_refs, at + 1, target - static_cast<std::uint32_t>(at + 5), 4);
            i += 5;
        } else if (pick == 4 && i + 3 <= 40000) {
            put(data_refs, at, 0xC78948, 3);  // MOV RDI, RAX
            i += 3;
        } else if (pick == 5 && i + 2 <= 40000) {
            put(data_refs, at, 0xC031, 2);  // XOR EAX, EAX
            i += 2;
        } else {
            static constexpr std::uint8_t kOneByte[] = {0x5D, 0xC3, 0x90, 0x55};  // POP RBP, RET, NOP, PUSH RBP
            put(data_refs, at, kOneByte[rng64() % 4], 1);
            i += 1;
        }
    }
    out.emplace_back("x86-64 ELF with data references", data_refs);
    // The x86-64 PE marked as 32-bit x86, whose code gets the 32-bit transform.
    Bytes pe32 = out[3].second;
    put(pe32, 0x84, 0x14C, 2);
    out.emplace_back("x86 PE", pe32);

    // 32-bit x86 code of whole instructions in an ELF file: calls to a few
    // functions, jumps to functions and nearby, conditional jumps nearby,
    // and other instructions, among them the forms that 32-bit mode decodes
    // differently from 64-bit mode.
    std::mt19937 rng32(13);
    Bytes elf32;
    put(elf32, 0, 0x464C457Fu, 4);
    put(elf32, 4, 1, 1);
    put(elf32, 5, 1, 1);
    put(elf32, 18, 3, 2);
    put(elf32, 0x20, 0x200, 4);
    put(elf32, 0x2E, 40, 2);
    put(elf32, 0x30, 2, 2);
    put(elf32, 0x200 + 40 + 4, 1, 4);
    put(elf32, 0x200 + 40 + 8, 6, 4);
    put(elf32, 0x200 + 40 + 0x10, 0x1000, 4);
    put(elf32, 0x200 + 40 + 0x14, 40000, 4);
    for (std::size_t i = 0; i < 40000;) {
        const std::size_t at = 0x1000 + i;
        const auto near = [&](std::uint32_t reach) {
            return static_cast<std::uint32_t>(at) + rng32() % (2 * reach) - reach;
        };
        const auto function = [&] { return static_cast<std::uint32_t>(0x1000 + 128 * (rng32() % 12)); };
        const std::uint32_t pick = rng32() % 20;
        std::size_t length = 1;
        if (pick < 3 && i + 5 <= 40000) {
            put(elf32, at, 0xE8, 1);  // CALL
            put(elf32, at + 1, function() - static_cast<std::uint32_t>(at + 5), 4);
            length = 5;
        } else if (pick == 3 && i + 5 <= 40000) {
            put(elf32, at, 0xE9, 1);  // JMP
            put(elf32, at + 1, (rng32() % 2 ? function() : near(200)) - static_cast<std::uint32_t>(at + 5), 4);
            length = 5;
        } else if (pick < 6 && i + 6 <= 40000) {
            put(elf32, at, 0x0F, 1);  // Jcc
            put(elf32, at + 1, 0x80 + rng32() % 16, 1);
            put(elf32, at + 2, near(300) - static_cast<std::uint32_t>(at + 6), 4);
            length = 6;
        } else if (pick == 6 && i + 3 <= 40000) {
            put(elf32, at, 0x458B, 2);  // MOV EAX, [EBP + disp8]
            put(elf32, at + 2, 8 + 4 * (rng32() % 8), 1);
            length = 3;
        } else if (pick == 7 && i + 4 <= 40000) {
            put(elf32, at, 0x244489, 3);  // MOV [ESP + disp8], EAX
            put(elf32, at + 3, 4 * (rng32() % 8), 1);
            length = 4;
        } else if (pick == 8 && i + 5 <= 40000) {
            put(elf32, at, 0xB8 + rng32() % 8, 1);  // MOV r32, imm32
            put(elf32, at + 1, rng32() % 256, 4);
            length = 5;
        } else if (pick == 9 && i + 5 <= 40000) {
            put(elf32, at, 0xA1, 1);  // MOV EAX, [address]
            put(elf32, at + 1, 0x30000 + 4 * (rng32() % 64), 4);
            length = 5;
        } else if (pick == 10 && i + 6 <= 40000) {
            put(elf32, at, 0x05C4, 2);  // LES EAX, [address]
            put(elf32, at + 2, 0x30000 + 4 * (rng32() % 64), 4);
            length = 6;
        } else if (pick == 11 && i + 3 <= 40000) {
            put(elf32, at, 0x77F8C5, 3);  // VZEROUPPER
            length = 3;
        } else if (pick == 12 && i + 4 <= 40000) {
            put(elf32, at, 0xE866, 2);  // CALL with a 16-bit displacement
            put(elf32, at + 2, rng32() % 65536, 2);
            length = 4;
        } else {
            static constexpr std::uint8_t kOneByte[] = {0x55, 0x5D, 0x40, 0x48, 0x50, 0x58, 0xC3, 0x90};  // PUSH/POP EBP, INC/DEC EAX, PUSH/POP EAX, RET, NOP
            put(elf32, at, kOneByte[rng32() % 8], 1);
        }
        i += length;
    }
    out.emplace_back("x86 ELF", elf32);
    out.emplace_back("x86-64 ELF with unwind tables", unwind_elf(false, 21));
    out.emplace_back("Arm ELF with unwind tables", unwind_elf(true, 23));
    return out;
}

// An ELF file, 32-bit x86 or x86-64, with hundreds of small code sections of
// bytes that are mostly prefixes, opcodes and ModRM bytes of long
// instructions, so that the walk through many sections ends on an
// instruction that does not fit. Some sections end in 0F E8 followed by a
// CALL whose displacement starts 80: 0F E8 with ModRM 80 does not fit, and
// with the byte the transform of the CALL puts there it would.
Bytes tricky_code_elf(bool wide, std::uint32_t seed)
{
    std::mt19937 rng(seed);
    Bytes b;
    constexpr std::size_t kSections = 600, kTable = 0x100;
    const std::size_t entry = wide ? 64 : 40;
    put(b, 0, 0x464C457Fu, 4);
    put(b, 4, wide ? 2 : 1, 1);
    put(b, 5, 1, 1);
    put(b, 18, wide ? 62 : 3, 2);
    put(b, wide ? 0x28 : 0x20, kTable, wide ? 8 : 4);
    put(b, wide ? 0x3A : 0x2E, entry, 2);
    put(b, wide ? 0x3C : 0x30, kSections, 2);
    static constexpr std::uint8_t kTricky[] = {0xE8, 0xE9, 0x0F, 0x0F, 0x80, 0x85, 0x8F, 0x66, 0x67, 0xF2, 0xF3, 0xC4,
                                               0xC5, 0x62, 0xF6, 0xF7, 0x9A, 0xEA, 0x48, 0xA1, 0x38, 0x3A, 0x05, 0x84};
    std::size_t at = kTable + entry * kSections;
    for (std::size_t k = 0; k < kSections; ++k) {
        at += rng() % 4;  // sometimes adjacent to the section before
        std::size_t size = 1 + rng() % 40;
        const bool crafted = k % 10 == 0;
        if (crafted) {  // ends where the CALL's transform turns 80 into C0 or more
            size = 6 + rng() % 30;
            while ((at + size) % 256 != 0x40)
                ++at;
        }
        for (std::size_t i = 0; i < size; ++i)
            put(b, at + i, rng() % 3 ? kTricky[rng() % sizeof(kTricky)] : rng() % 256, 1);
        if (crafted) {
            put(b, at + size - 6, 0x80E80F, 3);
            put(b, at + size - 3, 0, 3);
        }
        const std::size_t s = kTable + entry * k;
        put(b, s + 4, 1, 4);
        put(b, s + 8, 6, wide ? 8 : 4);
        put(b, s + (wide ? 0x18 : 0x10), at, wide ? 8 : 4);
        put(b, s + (wide ? 0x20 : 0x14), size, wide ? 8 : 4);
        at += size;
    }
    b.resize(at + 64, 0);
    return b;
}

// Executables round-trip in every coding; with context models or byte codes
// their code is transformed (a code region table follows the header byte) and
// they compress smaller than the same bytes with a damaged header. Truncated
// and damaged headers round-trip too.
void test_code_filter()
{
    constexpr std::size_t kContainer = 8;  // container header before the packed stream
    for (const auto& [name, data] : executables()) {
        Bytes unknown = data;
        unknown[0] ^= 0x55;  // no longer an executable FLZ knows
        for (int coding = 0; coding < 3; ++coding) {
            flz::CompressOptions options;
            options.context_model = coding == 1;
            options.byte_codes = coding == 2;
            const Bytes packed = flz::compress(data, options);
            if (flz::decompress(packed) != data) {
                std::fprintf(stderr, "round trip failed: %s%s\n", name.c_str(), kCodings[static_cast<std::size_t>(coding)]);
                ++g_failures;
            }
            if (coding == 0)
                continue;
            CHECK((packed[kContainer] & 1) != 0);
            const Bytes plain = flz::compress(unknown, options);
            CHECK((plain[kContainer] & 1) == 0);
            if (packed.size() >= plain.size()) {
                std::fprintf(stderr, "code filter does not pay: %s%s: %zu >= %zu\n", name.c_str(),
                             kCodings[static_cast<std::size_t>(coding)], packed.size(), plain.size());
                ++g_failures;
            }
        }
        std::mt19937 rng(11);
        for (std::size_t size = 0; size < 700 && size < data.size(); size += 7) {
            Bytes cut(data.begin(), data.begin() + static_cast<std::ptrdiff_t>(size));
            if (size > 64)
                cut[rng() % 64] = static_cast<std::uint8_t>(rng());
            for (int coding = 1; coding < 3; ++coding)
                if (round_trip(cut, 0, coding) != cut) {
                    std::fprintf(stderr, "round trip failed: %s cut to %zu%s\n", name.c_str(), size,
                                 kCodings[static_cast<std::size_t>(coding)]);
                    ++g_failures;
                }
        }
    }
}

// The table transforms must restore every table, also damaged ones whose
// numbers lead anywhere: tables with bytes changed, pointers sent elsewhere,
// LEB128 numbers cut or joined and sections moved go through the transforms
// and back unchanged, and undoing them on arbitrary bytes stays inside the
// data (run under the address sanitizer to check the latter).
void test_unwind_tables()
{
    namespace d = flz::detail;
    std::mt19937 rng(17);
    for (const bool arm : {false, true}) {
        const Bytes data = unwind_elf(arm, 29);
        const std::vector<d::CodeRegion> regions = d::find_code_regions(data);
        std::vector<d::CodeRegion> tables;
        for (const d::CodeRegion& r : regions)
            if (d::is_table(r.kind))
                tables.push_back(r);
        CHECK(tables.size() == (arm ? 2u : 3u));
        if (tables.empty())
            continue;
        // The .eh_frame_hdr table of an intact file is predicted exactly.
        Bytes filtered = data;
        d::filter_code(filtered, regions, true);
        for (const d::CodeRegion& r : tables)
            if (r.kind == d::CodeKind::kEhFrameHeader)
                CHECK(std::all_of(filtered.begin() + static_cast<std::ptrdiff_t>(r.offset + 12),
                                  filtered.begin() + static_cast<std::ptrdiff_t>(r.offset + r.size), [](std::uint8_t v) { return v == 0; }));
        const std::size_t entry = arm ? 40 : 64, sections = arm ? 4 : 5;
        for (int trial = 0; trial < 4000; ++trial) {
            Bytes bad = data;
            const d::CodeRegion& t = tables[rng() % tables.size()];
            switch (trial % 4) {
                case 0:  // random bytes
                    for (std::uint32_t k = 0; k <= rng() % 8; ++k)
                        bad[t.offset + rng() % t.size] = static_cast<std::uint8_t>(rng());
                    break;
                case 1: {  // a 4-byte number pointing somewhere in a table, relative or absolute
                    const std::size_t at = t.offset + 4 * (rng() % (t.size / 4));
                    const d::CodeRegion& u = tables[rng() % tables.size()];
                    const std::uint64_t target = u.offset + rng() % u.size;
                    put(bad, at, rng() % 2 != 0 ? target - at : target, 4);
                    break;
                }
                case 2:  // a LEB128 number cut or joined to the next
                    for (std::uint32_t k = 0; k <= rng() % 3; ++k)
                        bad[t.offset + rng() % t.size] ^= 0x80;
                    break;
                default: {  // a table section moved and resized
                    const std::size_t h = 0x200 + entry * (2 + rng() % (sections - 1));
                    const d::CodeRegion& u = tables[rng() % tables.size()];
                    put(bad, h + (arm ? 0x10 : 0x18), u.offset + rng() % u.size, arm ? 4 : 8);
                    put(bad, h + (arm ? 0x14 : 0x20), rng() % (2 * u.size), arm ? 4 : 8);
                    break;
                }
            }
            const std::vector<d::CodeRegion> found = d::find_code_regions(bad);
            Bytes copy = bad;
            d::filter_code(copy, found, true);
            d::filter_code(copy, found, false);
            if (copy != bad) {
                std::fprintf(stderr, "table transforms do not restore %s tables, trial %d\n", arm ? "Arm" : "x86-64", trial);
                ++g_failures;
                break;
            }
            if (trial % 200 == 0)
                for (int coding = 1; coding < 3; ++coding)
                    CHECK(round_trip(bad, flz::kDefaultLevel, coding) == bad);
            for (std::uint32_t k = 0; k < 64; ++k)
                copy[t.offset + rng() % t.size] = static_cast<std::uint8_t>(rng());
            d::filter_code(copy, found, false);
        }
    }
}

// The x86 transforms decode instructions; the walk through a region must
// find the same instructions in the transformed data, also where a region ends
// in the middle of an instruction.
void test_instruction_walk()
{
    for (const bool wide : {false, true}) {
        for (std::uint32_t seed = 1; seed <= 3; ++seed) {
            const Bytes data = tricky_code_elf(wide, seed);
            for (int coding = 1; coding < 3; ++coding)
                if (round_trip(data, 3, coding) != data) {
                    std::fprintf(stderr, "round trip failed: %s tricky code, seed %u%s\n", wide ? "x86-64" : "x86", seed,
                                 kCodings[static_cast<std::size_t>(coding)]);
                    ++g_failures;
                }
        }
    }
}

// An XML document of about `size` bytes: a declaration, a DOCTYPE with an
// internal subset, then elements whose attributes hold numbers, colours and
// names in double or single quotes, text, comments, CDATA sections,
// processing instructions, empty elements, elements left open, closing tags
// that close no open element, and odd spacing inside tags.
Bytes generated_xml(std::size_t size, std::uint32_t seed)
{
    std::mt19937 rng(seed);
    std::string x = "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n<!DOCTYPE doc [ <!ENTITY e \"x\"> <!-- [no] --> ]>\n<doc version=\"2.1\">\n";
    static const char* const kNames[] = {"item", "point", "style", "group", "label", "path"};
    static const char* const kAttributes[] = {"id", "x", "y", "color", "name", "width", "kind", "d"};
    int depth = 1;
    while (x.size() < size) {
        const std::uint32_t pick = rng() % 20;
        const std::string name = kNames[rng() % 6];
        if (pick < 9) {
            x += std::string(static_cast<std::size_t>(depth) * 2, ' ') + "<" + name;
            for (std::uint32_t k = 0, n = rng() % 5; k < n; ++k) {
                const std::string a = kAttributes[rng() % 8];
                std::string v;
                if (a == "color") {
                    v = "#" + std::to_string(100000 + rng() % 900000);
                } else if (a == "name") {
                    v = "label " + std::to_string(rng() % 50);
                    v += rng() % 9 == 0 ? " > b" : "";
                } else {
                    v = std::to_string(static_cast<int>(rng() % 2000) - 1000) + ".";
                    v += std::to_string(rng() % 100);
                }
                const char quote = rng() % 7 == 0 ? '\'' : '"';
                x += rng() % 10 == 0 ? "  " : " ";
                x += a;
                x += rng() % 12 == 0 ? " = " : "=";
                x += quote + v + quote;
            }
            if (rng() % 4 == 0) {
                x += "/>\n";
            } else {
                x += ">" + std::string(rng() % 3 == 0 ? "text &amp; more " + std::to_string(rng() % 1000) : "") + "\n";
                ++depth;
                x += std::string(static_cast<std::size_t>(depth) * 2, ' ') + "<" + name + "/>";
                if (rng() % 3 != 0) {
                    x += "</" + name + ">\n";
                    --depth;
                } else {
                    x += "\n";
                }
            }
        } else if (pick < 13 && depth > 1) {
            x += "</" + std::string(rng() % 2 == 0 ? "group" : kNames[rng() % 6]);
            x += rng() % 15 == 0 ? " >\n" : ">\n";
            --depth;
        } else if (pick == 13) {
            x += "<!-- note " + std::to_string(rng() % 100) + " </item> -->\n";
        } else if (pick == 14) {
            x += "<![CDATA[ raw <" + name + " a=\"1\"> & ]]>\n";
        } else if (pick == 15) {
            x += "<?pi target " + std::to_string(rng() % 10) + "?>\n";
        } else if (pick == 16) {
            x += "<br>\n";
        } else {
            x += "plain text " + std::to_string(rng() % 10000) + " < not a tag\n";
        }
    }
    x += "</doc>\n";
    return Bytes(x.begin(), x.end());
}

// C++-like source text of about `size` bytes, indented by brace depth with
// spaces or tabs: namespaces left unindented, classes with access labels,
// functions whose arguments continue on aligned lines, switch with case
// labels, block and line comments, brackets inside strings, character
// literals, raw strings and comments, preprocessor lines with continuations,
// blank lines with white space, lines ending in CR LF, and brackets left
// unbalanced.
// Program text made of a few pieces repeated with their names renamed
// throughout: the same loop over j in place of i, and so on.
Bytes generated_renamed(std::size_t size, std::uint32_t seed)
{
    std::mt19937 rng(seed);
    static const char* const kPieces[] = {
        "    for (A = 0; A < B; ++A) {\n        C[A] = D[A] + E;\n        F += C[A];\n    }\n",
        "    if (A != nullptr && A->B > C) {\n        D = A->B - C;\n        E(A, D);\n    }\n",
        "    const int A = B(C, D);\n    if (A < 0)\n        return E(A);\n    F = A;\n",
        "    while (A < B && C[A] != D) {\n        E = F(C[A], E);\n        ++A;\n    }\n"};
    std::vector<std::string> names;
    for (int k = 0; k < 48; ++k) {
        std::string name;
        const std::uint32_t length = 1 + rng() % 7;
        for (std::uint32_t c = 0; c < length; ++c)
            name += static_cast<char>('a' + rng() % 26);
        names.push_back(name);
    }
    std::string x;
    while (x.size() < size) {
        const std::string piece = kPieces[rng() % 4];
        std::array<std::string, 6> chosen;
        for (std::string& name : chosen)
            name = names[rng() % names.size()];
        for (const char c : piece)
            if (c >= 'A' && c <= 'F')
                x += chosen[static_cast<std::size_t>(c - 'A')];
            else
                x += c;
    }
    return Bytes(x.begin(), x.end());
}

Bytes generated_source(std::size_t size, std::uint32_t seed)
{
    std::mt19937 rng(seed);
    static const char* const kNames[] = {"value", "count", "buffer", "index", "result", "first", "last", "size"};
    std::string x;
    std::string unit = "    ";
    int depth = 0;
    const auto indent = [&](int extra = 0) {
        std::string s;
        for (int k = 0; k < depth + extra; ++k)
            s += unit;
        return s;
    };
    while (x.size() < size) {
        // Every draw is a statement of its own, so the text does not depend
        // on the order in which a compiler evaluates operands.
        const std::uint32_t pick = rng() % 32;
        std::array<std::string, 3> n;
        for (std::string& name : n)
            name = kNames[rng() % 8];
        std::array<std::uint32_t, 3> r{};
        for (std::uint32_t& v : r)
            v = rng();
        std::array<std::string, 4> e;
        for (std::string& end : e)
            end = rng() % 40 == 0 ? "\r\n" : "\n";
        if (pick == 0 && depth == 0) {
            unit = r[0] % 3 == 0 ? "\t" : r[0] % 2 == 0 ? "  " : "    ";
            x += "namespace " + n[0] + " {" + e[0];
        } else if (pick < 3) {
            x += indent() + "class " + n[0] + "_type {" + e[0] + indent() + "public:" + e[1];
            ++depth;
            x += indent() + n[1] + "_type() = default;" + e[2];
            x += indent(-1) + (r[0] % 2 ? "private:" : "  protected:") + e[3];
        } else if (pick < 7) {
            x += indent() + "int " + n[0] + "(int " + n[1] + "," + e[0];
            x += indent() + std::string(5 + r[0] % 6, ' ') + "int " + n[2] + ") {" + e[1];
            ++depth;
        } else if (pick < 9) {
            x += indent() + (r[0] % 2 ? "if (" : "for (int i = 0; i < ") + n[0] + ")" + (r[1] % 3 ? " {" : "") + e[0];
            ++depth;
        } else if (pick < 11) {
            x += indent() + "switch (" + n[0] + ") {" + e[0] + indent() + "case 1:" + e[1] + indent(1) + n[1] + " = 0;" + e[2] +
                 indent() + "default:\n" + indent(1) + "break;\n" + indent() + "}" + e[3];
        } else if (pick < 16 && depth > 0) {
            --depth;
            x += indent() + (r[0] % 4 == 0 ? "};" : "}") + (r[1] % 6 == 0 ? "  // end" : "") + e[0];
        } else if (pick == 16) {
            x += indent() + "/* " + n[0] + " {" + e[0] + indent() + " * more ( words" + e[1] + indent() + " */" + e[2];
        } else if (pick == 17) {
            x += indent() + "const char* s = \"{ (\\\" [\"; char c = '{'; auto r = R\"x( } ) )x\";" + e[0];
        } else if (pick == 18) {
            x += "#define " + n[0] + "(a) \\" + e[0] + "    { (a) + \\" + e[1] + "      1; }" + e[2];
        } else if (pick == 19) {
            x += std::string(r[0] % 6, r[1] % 2 ? ' ' : '\t') + e[0];
        } else if (pick == 20) {
            x += indent() + "return " + n[0] + "(" + n[1] + ", [&] { return " + n[2] + "; }," + e[0] + indent() +
                 std::string(7 + r[0] % 4, ' ') + n[1] + ");" + e[1];
        } else if (pick == 21) {
            x += indent() + std::string(r[0] % 2 ? "(" : "]") + n[0] + e[0];
        } else if (pick == 22 && depth > 0) {
            x += indent() + "template <typename T," + e[0] + indent() + "          typename U>" + e[1];
        } else {
            x += indent() + n[0] + " = " + n[1] + " + " + std::to_string(r[0] % 1000) + ";" + (r[1] % 8 == 0 ? "  // note: " + n[2] : "") +
                 e[0];
        }
    }
    return Bytes(x.begin(), x.end());
}

// The indent transform must restore any text without the bytes 01 to 07,
// also damaged source; restoring a damaged stream must fail or give some
// bytes, staying inside the buffer (run under the address sanitizer to check
// the latter); source text packs smaller through it in every coding.
void test_source()
{
    namespace d = flz::detail;
    const Bytes source = generated_source(300000, 51);
    CHECK(d::source_transformable(source));
    std::mt19937 rng(53);
    for (int trial = 0; trial < 600; ++trial) {
        Bytes bad = source;
        if (trial > 0) {
            bad.resize(rng() % 3 == 0 ? rng() % 200 : 100 + rng() % bad.size());
            for (std::uint32_t k = 0, n = rng() % 16; k < n && !bad.empty(); ++k) {
                static constexpr char kSyntax[] = "{}()[]<>/*\"'R#\\;:, \t\r\n\n\nabc";
                bad[rng() % bad.size()] = rng() % 2 != 0 ? static_cast<std::uint8_t>(kSyntax[rng() % (sizeof(kSyntax) - 1)])
                                                         : static_cast<std::uint8_t>(rng() % 8 == 0 ? 0 : 8 + rng() % 248);
            }
        }
        const Bytes coded = d::transform_source(bad);
        Bytes out(bad.size(), 0xA5);
        if (!d::restore_source(coded, out) || out != bad) {
            std::fprintf(stderr, "indent transform does not restore the text, trial %d\n", trial);
            ++g_failures;
            break;
        }
        // Damaged: bytes of the stream changed (ranks and byte 07 among
        // them), the stream cut short, the size wrong.
        Bytes damaged = coded;
        for (int k = 0; k < 6 && !damaged.empty(); ++k)
            damaged[rng() % damaged.size()] = static_cast<std::uint8_t>(rng() % 3 == 0 ? rng() % 8 : rng() % 3 == 0 ? ' ' : rng());
        (void)d::restore_source(damaged, out);
        (void)d::restore_source(Bytes(coded.begin(), coded.begin() + static_cast<std::ptrdiff_t>(rng() % (coded.size() + 1))), out);
        Bytes other(bad.size() + rng() % 64 - std::min<std::size_t>(bad.size(), 32), 0);
        (void)d::restore_source(coded, other);
        if (trial % 100 == 0)
            for (int coding = 1; coding < 4; ++coding)
                CHECK(round_trip(bad, flz::kDefaultLevel, coding) == bad);
    }
    // Through the coder: the text takes the transform and packs smaller than
    // the same text with one byte that the transform does not take.
    Bytes plain = source;
    plain[plain.size() / 2] = d::kRawIndent;
    for (int coding = 1; coding < 4; ++coding) {
        flz::CompressOptions options;
        options.context_model = coding == 1;
        options.byte_codes = coding == 2;
        options.token_cells = coding == 3;
        const Bytes packed = flz::compress(source, options);
        CHECK(flz::decompress(packed) == source);
        if (coding == 3)
            CHECK(packed.size() > 10 && packed[8] == (d::kTokenCells | d::kCodeRegions) &&
                  packed[10] == static_cast<std::uint8_t>(d::CodeKind::kSource));
        else
            CHECK(packed.size() > 10 && (packed[8] & 1) != 0 && packed[10] == static_cast<std::uint8_t>(d::CodeKind::kSource));
        if (packed.size() >= flz::compress(plain, options).size()) {
            std::fprintf(stderr, "indent transform does not pay%s\n", kCodings[static_cast<std::size_t>(coding)]);
            ++g_failures;
        }
        // At the highest level the text is also coded as it is, and the
        // smaller kept.
        options.level = flz::kMaxLevel;
        CHECK(flz::decompress(flz::compress(source, options)) == source);
    }
    // Text that is not source keeps its plain coding.
    const Bytes text = generated_text(300000, 57);
    flz::CompressOptions options;
    options.context_model = true;
    const Bytes packed = flz::compress(text, options);
    CHECK(packed.size() > 8 && (packed[8] & 1) == 0);
}

// The XML transform must restore any document, also damaged ones, and
// joining damaged streams must fail or give some bytes, staying inside the
// buffers (run under the address sanitizer to check the latter); documents
// with attributes pack smaller through it.
void test_xml()
{
    namespace d = flz::detail;
    const Bytes doc = generated_xml(300000, 41);
    CHECK(d::looks_like_xml(doc));
    std::mt19937 rng(43);
    for (int trial = 0; trial < 600; ++trial) {
        Bytes bad = doc;
        if (trial > 0) {
            bad.resize(100 + rng() % bad.size());
            for (std::uint32_t k = 0, n = rng() % 12; k < n; ++k) {
                static constexpr char kMarkup[] = "<>/!?\"'=[]- \n-abc";
                bad[rng() % bad.size()] = rng() % 2 != 0 ? static_cast<std::uint8_t>(kMarkup[rng() % (sizeof(kMarkup) - 1)])
                                                         : static_cast<std::uint8_t>(3 + rng() % 253);
            }
        }
        const d::XmlSplit split = d::split_xml(bad);
        std::vector<std::span<const std::uint8_t>> spans(split.containers.begin(), split.containers.end());
        const auto join = [&](const Bytes& structure, std::vector<std::span<const std::uint8_t>> parts, Bytes& out) {
            out.assign(bad.size(), 0);
            if (structure.size() > out.size())
                return false;
            std::copy(structure.begin(), structure.end(), out.end() - static_cast<std::ptrdiff_t>(structure.size()));
            std::vector<std::span<const std::uint8_t>*> pointers;
            for (std::span<const std::uint8_t>& p : parts)
                pointers.push_back(&p);
            return d::join_xml(out, structure.size(), pointers);
        };
        Bytes out;
        if (!join(split.structure, spans, out) || out != bad) {
            std::fprintf(stderr, "XML transform does not restore the document, trial %d\n", trial);
            ++g_failures;
            break;
        }
        // Damaged: bytes of the main stream changed, a value cut short.
        Bytes structure = split.structure;
        for (int k = 0; k < 6; ++k)
            structure[rng() % structure.size()] = static_cast<std::uint8_t>(rng() % 4 == 0 ? rng() % 3 : rng());
        (void)join(structure, spans, out);
        if (!spans.empty() && !spans[0].empty())
            spans[0] = spans[0].first(spans[0].size() - 1);
        (void)join(split.structure, spans, out);
        if (trial % 100 == 0)
            for (int coding = 1; coding < 3; ++coding)
                CHECK(round_trip(bad, flz::kDefaultLevel, coding) == bad);
    }
    // Through the coder: the document takes the transform and packs smaller
    // than the same bytes without the declaration that makes it XML.
    Bytes plain = doc;
    plain[4] = 'y';  // "<?xyl"
    for (int coding = 1; coding < 3; ++coding) {
        flz::CompressOptions options;
        options.context_model = coding == 1;
        options.byte_codes = coding == 2;
        const Bytes packed = flz::compress(doc, options);
        CHECK(flz::decompress(packed) == doc);
        // The document's many numbers are taken out first and coded as
        // numbers (number_coding.hpp); what is left takes the transform.
        std::size_t stream = 8;
        if (packed.size() > 11 && packed[9] == 1 && packed[10] == static_cast<std::uint8_t>(d::CodeKind::kNumbers)) {
            std::vector<d::CodeRegion> regions;
            d::NumberTable table;
            std::size_t at = 9;
            CHECK(d::read_code_regions(packed, at, doc.size(), regions) && d::read_number_table(packed, at, doc.size(), table));
            stream = at;
        }
        CHECK(packed.size() > stream + 2 && (packed[stream] & 1) != 0 && packed[stream + 2] == static_cast<std::uint8_t>(d::CodeKind::kXml));
        if (packed.size() >= flz::compress(plain, options).size()) {
            std::fprintf(stderr, "XML transform does not pay%s\n", kCodings[static_cast<std::size_t>(coding)]);
            ++g_failures;
        }
        // At the highest level the document is also coded as it is, on a
        // thread of its own, and the smaller kept.
        options.level = flz::kMaxLevel;
        CHECK(flz::decompress(flz::compress(doc, options)) == doc);
    }
    // Token cells code an XML document both ways at every level, as words
    // and transformed with byte codes, and keep the smaller.
    for (int level = flz::kMinLevel; level <= flz::kMaxLevel; ++level) {
        flz::CompressOptions tokens, coded;
        tokens.token_cells = true;
        coded.byte_codes = true;
        tokens.level = coded.level = level;
        const Bytes packed = flz::compress(doc, tokens);
        CHECK(flz::decompress(packed) == doc);
        CHECK(packed.size() <= flz::compress(doc, coded).size());
        CHECK(flz::compress(doc, tokens) == packed);
    }
}

// The field split must restore any bytes, also ones that are no code, in
// regions that end inside instructions, in both modes; joining damaged
// streams must fail or give some bytes, and stay inside the buffers (run
// under the address sanitizer to check the latter).
void test_field_streams()
{
    namespace d = flz::detail;
    static constexpr std::uint8_t kCode[] = {0xE8, 0xE9, 0xEB, 0x74, 0x0F, 0x84, 0x8B, 0x89, 0x48, 0x4C, 0x66, 0x67, 0xF2, 0xF3,
                                             0xC4, 0xC5, 0x62, 0x05, 0x44, 0x24, 0x45, 0x80, 0x81, 0x83, 0xC7, 0xB8, 0xA1, 0xC8,
                                             0xF6, 0xF7, 0x9A, 0x0D, 0x15, 0x25, 0x3A, 0x38, 0xE3};
    std::mt19937 rng(31);
    for (int trial = 0; trial < 400; ++trial) {
        const bool wide = trial % 2 == 0;
        Bytes data(100 + rng() % 30000);
        for (std::uint8_t& b : data)
            b = static_cast<std::uint8_t>(rng() % 3 != 0 ? kCode[rng() % std::size(kCode)] : rng());
        std::vector<d::CodeRegion> regions;
        for (std::uint64_t at = rng() % 64; at < data.size();) {
            const std::uint64_t size = std::min<std::uint64_t>(1 + rng() % 4000, data.size() - at);
            regions.push_back({at, size, wide ? d::CodeKind::kX86_64Fields : d::CodeKind::kX86Fields});
            at += size + rng() % 40;
        }
        d::FieldStreams fields;
        const Bytes rest = d::split_fields(data, regions, fields);
        std::size_t taken = 0;
        for (const Bytes& f : fields)
            taken += f.size();
        CHECK(rest.size() + taken == data.size());
        const auto join = [&](const Bytes& left, const d::FieldStreams& f, Bytes& out) {
            out.assign(data.size(), 0);
            std::copy(left.begin(), left.end(), out.end() - static_cast<std::ptrdiff_t>(left.size()));
            std::array<std::span<const std::uint8_t>, d::kFieldStreams> spans;
            for (std::size_t k = 0; k < d::kFieldStreams; ++k)
                spans[k] = f[k];
            return d::join_fields(out, left.size(), regions, spans);
        };
        Bytes out;
        if (!join(rest, fields, out) || out != data) {
            std::fprintf(stderr, "field streams do not restore %s code, trial %d\n", wide ? "64-bit" : "32-bit", trial);
            ++g_failures;
            break;
        }
        // Damaged: a byte moved from one stream to another, or bytes left
        // changed; the sizes still add up.
        d::FieldStreams moved = fields;
        Bytes left = rest;
        std::size_t from = rng() % d::kFieldStreams, to = rng() % d::kFieldStreams;
        if (!moved[from].empty()) {
            moved[to].push_back(moved[from].back());
            moved[from].pop_back();
        }
        (void)join(left, moved, out);
        for (int k = 0; k < 8 && !left.empty(); ++k)
            left[rng() % left.size()] = static_cast<std::uint8_t>(rng());
        (void)join(left, fields, out);
    }
}

// A raw photograph in the TIFF layout of most cameras: the first directory
// describes a small RGB thumbnail and holds the camera's make, a SubIFDs entry
// and a stand-in for maker notes; the SubIFD describes the sensor data, an
// uncompressed 14-bit colour filter array in two strips; a stand-in for a
// preview JPEG sits between them. The scene has flat areas, edges, a ramp and
// texture, with noise that grows with the signal, above a black level of 512.
// A baseline JPEG image: an APP1 segment of random bytes (with a thumbnail
// JPEG in it, when asked), quantisation tables, the frame, JPEG's standard
// Huffman tables, a restart interval when asked, and coefficients that look
// like a photograph's: DC values that change slowly, AC values that thin out
// and shrink with the frequency, busier in some areas than in others, some
// blocks empty, some with the 63rd coefficient set, some values of full size.
// The entropy-coded data is written by jpeg_coding.hpp's writer. Marked
// progressive with its scan still sequential, or with a fill byte before the
// end of image marker, it is not an image jpeg_coding.hpp takes.
struct JpegSpec {
    std::size_t width = 200, height = 120;
    std::uint32_t seed = 81;
    std::size_t components = 3;
    std::uint8_t h = 2, v = 1;    // sampling of the first component; the others are 1x1
    std::uint32_t restart = 0;    // MCUs per restart interval
    bool trailer = false;         // a restart marker after the last MCU
    std::size_t app_bytes = 300;  // random bytes of the APP1 segment
    bool thumbnail = false;       // a thumbnail JPEG at the start of the APP1 segment
    bool progressive = false;     // marked progressive (SOF2), the scan sequential
    bool fill_byte = false;       // a fill byte FF before the end of image marker
    int detail = 4;               // how busy the picture is
};

// JPEG's standard Huffman tables (DC and AC, luminance and chrominance) as a
// DHT segment holds them.
const std::uint8_t kStandardHuffmanTables[] = {
    0x00, 0x00, 0x01, 0x05, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01,
    0x02, 0x03, 0x04, 0x05, 0x06, 0x07, 0x08, 0x09, 0x0A, 0x0B, 0x10, 0x00, 0x02, 0x01, 0x03, 0x03, 0x02, 0x04, 0x03,
    0x05, 0x05, 0x04, 0x04, 0x00, 0x00, 0x01, 0x7D, 0x01, 0x02, 0x03, 0x00, 0x04, 0x11, 0x05, 0x12, 0x21, 0x31, 0x41,
    0x06, 0x13, 0x51, 0x61, 0x07, 0x22, 0x71, 0x14, 0x32, 0x81, 0x91, 0xA1, 0x08, 0x23, 0x42, 0xB1, 0xC1, 0x15, 0x52,
    0xD1, 0xF0, 0x24, 0x33, 0x62, 0x72, 0x82, 0x09, 0x0A, 0x16, 0x17, 0x18, 0x19, 0x1A, 0x25, 0x26, 0x27, 0x28, 0x29,
    0x2A, 0x34, 0x35, 0x36, 0x37, 0x38, 0x39, 0x3A, 0x43, 0x44, 0x45, 0x46, 0x47, 0x48, 0x49, 0x4A, 0x53, 0x54, 0x55,
    0x56, 0x57, 0x58, 0x59, 0x5A, 0x63, 0x64, 0x65, 0x66, 0x67, 0x68, 0x69, 0x6A, 0x73, 0x74, 0x75, 0x76, 0x77, 0x78,
    0x79, 0x7A, 0x83, 0x84, 0x85, 0x86, 0x87, 0x88, 0x89, 0x8A, 0x92, 0x93, 0x94, 0x95, 0x96, 0x97, 0x98, 0x99, 0x9A,
    0xA2, 0xA3, 0xA4, 0xA5, 0xA6, 0xA7, 0xA8, 0xA9, 0xAA, 0xB2, 0xB3, 0xB4, 0xB5, 0xB6, 0xB7, 0xB8, 0xB9, 0xBA, 0xC2,
    0xC3, 0xC4, 0xC5, 0xC6, 0xC7, 0xC8, 0xC9, 0xCA, 0xD2, 0xD3, 0xD4, 0xD5, 0xD6, 0xD7, 0xD8, 0xD9, 0xDA, 0xE1, 0xE2,
    0xE3, 0xE4, 0xE5, 0xE6, 0xE7, 0xE8, 0xE9, 0xEA, 0xF1, 0xF2, 0xF3, 0xF4, 0xF5, 0xF6, 0xF7, 0xF8, 0xF9, 0xFA, 0x01,
    0x00, 0x03, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01, 0x02,
    0x03, 0x04, 0x05, 0x06, 0x07, 0x08, 0x09, 0x0A, 0x0B, 0x11, 0x00, 0x02, 0x01, 0x02, 0x04, 0x04, 0x03, 0x04, 0x07,
    0x05, 0x04, 0x04, 0x00, 0x01, 0x02, 0x77, 0x00, 0x01, 0x02, 0x03, 0x11, 0x04, 0x05, 0x21, 0x31, 0x06, 0x12, 0x41,
    0x51, 0x07, 0x61, 0x71, 0x13, 0x22, 0x32, 0x81, 0x08, 0x14, 0x42, 0x91, 0xA1, 0xB1, 0xC1, 0x09, 0x23, 0x33, 0x52,
    0xF0, 0x15, 0x62, 0x72, 0xD1, 0x0A, 0x16, 0x24, 0x34, 0xE1, 0x25, 0xF1, 0x17, 0x18, 0x19, 0x1A, 0x26, 0x27, 0x28,
    0x29, 0x2A, 0x35, 0x36, 0x37, 0x38, 0x39, 0x3A, 0x43, 0x44, 0x45, 0x46, 0x47, 0x48, 0x49, 0x4A, 0x53, 0x54, 0x55,
    0x56, 0x57, 0x58, 0x59, 0x5A, 0x63, 0x64, 0x65, 0x66, 0x67, 0x68, 0x69, 0x6A, 0x73, 0x74, 0x75, 0x76, 0x77, 0x78,
    0x79, 0x7A, 0x82, 0x83, 0x84, 0x85, 0x86, 0x87, 0x88, 0x89, 0x8A, 0x92, 0x93, 0x94, 0x95, 0x96, 0x97, 0x98, 0x99,
    0x9A, 0xA2, 0xA3, 0xA4, 0xA5, 0xA6, 0xA7, 0xA8, 0xA9, 0xAA, 0xB2, 0xB3, 0xB4, 0xB5, 0xB6, 0xB7, 0xB8, 0xB9, 0xBA,
    0xC2, 0xC3, 0xC4, 0xC5, 0xC6, 0xC7, 0xC8, 0xC9, 0xCA, 0xD2, 0xD3, 0xD4, 0xD5, 0xD6, 0xD7, 0xD8, 0xD9, 0xDA, 0xE2,
    0xE3, 0xE4, 0xE5, 0xE6, 0xE7, 0xE8, 0xE9, 0xEA, 0xF2, 0xF3, 0xF4, 0xF5, 0xF6, 0xF7, 0xF8, 0xF9, 0xFA};

Bytes generated_jpeg(const JpegSpec& spec)
{
    namespace j = flz::detail::jpeg_detail;
    std::mt19937 rng(spec.seed);
    Bytes b{0xFF, 0xD8};
    const auto segment = [&](std::uint8_t marker, const Bytes& body) {
        b.insert(b.end(), {0xFF, marker, static_cast<std::uint8_t>((body.size() + 2) >> 8), static_cast<std::uint8_t>(body.size() + 2)});
        b.insert(b.end(), body.begin(), body.end());
    };
    if (spec.app_bytes != 0 || spec.thumbnail) {
        Bytes app{'E', 'x', 'i', 'f', 0, 0};
        if (spec.thumbnail) {
            JpegSpec t;
            t.width = 160;
            t.height = 120;
            t.seed = spec.seed + 1;
            t.app_bytes = 0;
            const Bytes thumb = generated_jpeg(t);
            app.insert(app.end(), thumb.begin(), thumb.end());
        }
        for (std::size_t i = 0; i < spec.app_bytes; ++i)
            app.push_back(static_cast<std::uint8_t>(rng()));
        segment(0xE1, app);
    }
    const std::size_t tables_at = b.size();
    Bytes dqt;
    for (std::uint8_t t = 0; t < 2; ++t) {
        dqt.push_back(t);
        for (std::size_t k = 0; k < 64; ++k)
            dqt.push_back(static_cast<std::uint8_t>(std::min<std::size_t>(255, (t + 1) * (2 + k * 3 / 4))));
    }
    segment(0xDB, dqt);
    const std::size_t n = spec.components, sof_at = b.size();
    Bytes sof{8, static_cast<std::uint8_t>(spec.height >> 8), static_cast<std::uint8_t>(spec.height), static_cast<std::uint8_t>(spec.width >> 8),
              static_cast<std::uint8_t>(spec.width), static_cast<std::uint8_t>(n)};
    for (std::size_t c = 0; c < n; ++c)
        sof.insert(sof.end(), {static_cast<std::uint8_t>(c + 1), static_cast<std::uint8_t>(c == 0 ? spec.h << 4 | spec.v : 0x11),
                               static_cast<std::uint8_t>(c == 0 ? 0 : 1)});
    segment(0xC0, sof);
    segment(0xC4, Bytes(std::begin(kStandardHuffmanTables), std::end(kStandardHuffmanTables)));
    if (spec.restart != 0)
        segment(0xDD, {static_cast<std::uint8_t>(spec.restart >> 8), static_cast<std::uint8_t>(spec.restart)});
    Bytes sos{static_cast<std::uint8_t>(n)};
    for (std::size_t c = 0; c < n; ++c)
        sos.insert(sos.end(), {static_cast<std::uint8_t>(c + 1), static_cast<std::uint8_t>(c == 0 ? 0x00 : 0x11)});
    sos.insert(sos.end(), {0, 63, 0});
    segment(0xDA, sos);

    j::Frame f;
    if (!j::parse_frame(std::span(b).subspan(tables_at), f))
        return {};
    std::vector<std::int16_t> coefficients(static_cast<std::size_t>(f.blocks) * 64);
    const auto wave = [](std::size_t t, std::size_t period) { return static_cast<int>(t % (2 * period) < period ? t % (2 * period) : 2 * period - t % (2 * period)); };
    for (std::size_t c = 0; c < f.components.size(); ++c) {
        const j::Component& comp = f.components[c];
        for (std::size_t by = 0; by < comp.blocks_y; ++by)
            for (std::size_t bx = 0; bx < comp.blocks_x; ++bx) {
                std::int16_t* block = &coefficients[(comp.first + by * comp.blocks_x + bx) * 64];
                const int scale = c == 0 ? 12 : 3;
                block[0] = static_cast<std::int16_t>(std::clamp((wave(bx, 37) + wave(by, 23) - 30) * scale + static_cast<int>(rng() % 9) - 4, -1023, 1023));
                const int busy = spec.detail * (1 + wave(bx + 2 * by, 13)) / (c == 0 ? 6 : 12);
                const std::uint32_t kind = rng() % 101;
                for (std::size_t k = 1; k < 64; ++k) {
                    if (kind == 0 || static_cast<int>(rng() % 1000) >= busy * 300 / static_cast<int>(k + 3))
                        continue;
                    int magnitude = 1 + static_cast<int>(rng() % static_cast<std::uint32_t>(1 + busy * 24 / static_cast<int>(k + 1)));
                    if (rng() % 3000 == 0)
                        magnitude = 1023 - static_cast<int>(rng() % 100);
                    block[k] = static_cast<std::int16_t>(rng() % 2 ? magnitude : -magnitude);
                }
                if (kind == 1)
                    block[63] = static_cast<std::int16_t>(rng() % 2 ? 1 : -2);
            }
    }
    f.trailer = spec.trailer ? 8 : 0;
    j::ScanWriter writer(f, b);
    (void)writer.write(j::whole_view(f, coefficients.data(), 0, f.mcus_y));
    writer.finish();
    if (spec.fill_byte)
        b.insert(b.end() - 2, 0xFF);
    if (spec.progressive)
        b[sof_at + 1] = 0xC2;
    return b;
}

struct RawSpec {
    std::size_t width = 640, height = 480;
    std::uint32_t seed = 61;
    bool big_endian = false;
    bool green_diagonal = false;  // pattern G R / B G instead of R G / G B
    bool pattern = true;          // CFARepeatPatternDim and CFAPattern present
    bool contiguous = true;       // the two strips follow each other
    bool sensor_last = false;     // nothing after the sensor data
    std::uint32_t photometric = 32803;
    std::vector<std::uint8_t> colours;  // a pattern other than Bayer: n x n colours (0 red, 1 green, 2 blue)
    std::size_t preview = 20000;        // bytes of the stand-in preview
    // RAF only: Fujifilm's lossless compressed data of this many bits per
    // sample instead of 14-bit samples (0), in blocks of fuji_block columns;
    // with fuji_fill the samples past the width are not zero but continue the
    // mosaic.
    std::uint32_t fuji_bits = 0;
    std::uint32_t fuji_block = 768;
    bool fuji_fill = false;
    // RAF only: the samples packed in this many bits each, the rows following
    // each other bit by bit, the most significant bit first (0: two bytes per
    // sample); with raf_bare the container has no TIFF header and is the
    // samples themselves, two bytes each in the order big_endian gives.
    std::uint32_t raf_packed_bits = 0;
    bool raf_bare = false;
    std::optional<JpegSpec> jpeg;  // a generated JPEG for the preview instead of the stand-in
};

// The X-Trans pattern of Fujifilm cameras, as their RAF files store it: the
// X-T1, and later cameras that also write compressed data (X-T2, X-E4).
const std::vector<std::uint8_t> kXTrans{2, 1, 1, 0, 1, 1, 0, 1, 1, 2, 1, 1, 1, 2, 0, 1, 0, 2,
                                        0, 1, 1, 2, 1, 1, 2, 1, 1, 0, 1, 1, 1, 0, 2, 1, 2, 0};
const std::vector<std::uint8_t> kXTransLater{1, 0, 2, 1, 2, 0, 2, 1, 1, 0, 1, 1, 0, 1, 1, 2, 1, 1,
                                             1, 2, 0, 1, 0, 2, 0, 1, 1, 2, 1, 1, 2, 1, 1, 0, 1, 1};

std::size_t pattern_period(const std::vector<std::uint8_t>& colours)
{
    std::size_t n = 1;
    while (n * n < colours.size())
        ++n;
    return n;
}

// The raw photograph of the golden files and the corrupt input test: the
// smallest sensor data the detector takes.
RawSpec small_raw()
{
    RawSpec spec;
    spec.width = 256;
    spec.height = 128;
    spec.seed = 62;
    spec.preview = 2000;
    return spec;
}

struct TiffTag {
    std::uint16_t tag, type;
    std::vector<std::uint32_t> values;
};

// Samples of a colour filter mosaic, row by row: the scene per colour (0 red,
// 1 green, 2 blue) has flat areas, edges, a ramp and texture, with noise that
// grows with the signal, above a black level of 512, clipped at 16383.
std::vector<std::uint16_t> generated_mosaic(const RawSpec& spec, std::mt19937& rng)
{
    const std::size_t w = spec.width, h = spec.height;
    const auto scene = [&](std::size_t y, std::size_t x, int c) -> std::int64_t {
        std::int64_t v = 600 + static_cast<std::int64_t>(x * 3000 / w) + static_cast<std::int64_t>(y * 1500 / h);
        if (x > w / 3 && x < w / 2 && y > h / 4 && y < 3 * h / 4)
            v += 4000;                               // a bright block with sharp edges
        if (y > 2 * h / 3)
            v = 900 + static_cast<std::int64_t>((x / 3 + y / 5) % 9) * 150;  // texture
        if (x > 3 * w / 4 && y < h / 5)
            v = 16383;                              // clipped highlight
        return c == 1 || v == 16383 ? v : v * (c == 0 ? 7 : 5) / 10;
    };
    std::vector<std::uint16_t> samples(w * h);
    for (std::size_t y = 0; y < h; ++y)
        for (std::size_t x = 0; x < w; ++x) {
            const bool green = ((x + y + (spec.green_diagonal ? 1 : 0)) & 1) == 1;
            int c = green ? 1 : (((y & 1) == 0) == !spec.green_diagonal ? 0 : 2);
            if (!spec.colours.empty()) {
                const std::size_t n = pattern_period(spec.colours);
                c = spec.colours[(y % n) * n + x % n];
            }
            std::int64_t v = scene(y, x, c);
            if (v < 16383) {
                // About normal noise with a variance of v / 5 + 9.
                const std::int64_t u = static_cast<std::int64_t>(rng() % 1024 + rng() % 1024 + rng() % 1024 + rng() % 1024) - 2046;
                std::int64_t sd = 3;
                while (sd * sd < v / 5 + 9)
                    ++sd;
                v = std::clamp<std::int64_t>(512 + v + u * sd / 591, 0, 16383);
            }
            samples[y * w + x] = static_cast<std::uint16_t>(v);
        }
    return samples;
}

Bytes generated_raw(const RawSpec& spec)
{
    std::mt19937 rng(spec.seed);
    const auto put16 = [&](Bytes& b, std::size_t at, std::uint32_t v) {
        b[at + (spec.big_endian ? 0 : 1)] = static_cast<std::uint8_t>(v >> 8);
        b[at + (spec.big_endian ? 1 : 0)] = static_cast<std::uint8_t>(v);
    };
    const auto put32 = [&](Bytes& b, std::size_t at, std::uint32_t v) {
        put16(b, at + (spec.big_endian ? 0 : 2), v >> 16);
        put16(b, at + (spec.big_endian ? 2 : 0), v & 0xFFFF);
    };
    const auto ifd_size = [](const std::vector<TiffTag>& tags) {
        std::size_t n = 2 + 12 * tags.size() + 4;
        for (const TiffTag& t : tags) {
            const std::size_t bytes = t.values.size() * (t.type == 3 ? 2 : t.type == 4 ? 4 : 1);
            if (bytes > 4)
                n += bytes + (bytes & 1);
        }
        return n;
    };
    const auto write_ifd = [&](Bytes& b, std::size_t at, const std::vector<TiffTag>& tags, std::uint32_t next) {
        put16(b, at, static_cast<std::uint32_t>(tags.size()));
        std::size_t extra = at + 2 + 12 * tags.size() + 4;
        for (std::size_t i = 0; i < tags.size(); ++i) {
            const TiffTag& t = tags[i];
            const std::size_t e = at + 2 + 12 * i, unit = t.type == 3 ? 2 : t.type == 4 ? 4 : 1;
            put16(b, e, t.tag);
            put16(b, e + 2, t.type);
            put32(b, e + 4, static_cast<std::uint32_t>(t.values.size()));
            std::size_t v = e + 8;
            if (t.values.size() * unit > 4) {
                put32(b, e + 8, static_cast<std::uint32_t>(extra));
                v = extra;
                extra += t.values.size() * unit + (t.values.size() * unit & 1);
            }
            for (std::size_t k = 0; k < t.values.size(); ++k) {
                if (unit == 1)
                    b[v + k] = static_cast<std::uint8_t>(t.values[k]);
                else if (unit == 2)
                    put16(b, v + 2 * k, t.values[k]);
                else
                    put32(b, v + 4 * k, t.values[k]);
            }
        }
        put32(b, at + 2 + 12 * tags.size(), next);
    };

    const std::size_t w = spec.width, h = spec.height, sensor_bytes = w * h * 2;
    const Bytes jpeg = spec.jpeg ? generated_jpeg(*spec.jpeg) : Bytes{};
    const std::size_t thumb_w = 32, thumb_h = 24, thumb_bytes = thumb_w * thumb_h * 3, notes = 3000,
                      preview = spec.jpeg ? jpeg.size() : spec.preview;
    const std::string make = "Generic camera maker";
    std::vector<TiffTag> first{{256, 4, {static_cast<std::uint32_t>(thumb_w)}},
                               {257, 4, {static_cast<std::uint32_t>(thumb_h)}},
                               {258, 3, {8, 8, 8}},
                               {259, 3, {1}},
                               {262, 3, {2}},
                               {271, 2, {}},
                               {273, 4, {0}},
                               {277, 3, {3}},
                               {279, 4, {static_cast<std::uint32_t>(thumb_bytes)}},
                               {330, 4, {0}},
                               {37500, 7, {}}};
    for (char c : make)
        first[5].values.push_back(static_cast<std::uint8_t>(c));
    first[5].values.push_back(0);
    first[10].values.assign(notes, 0);
    for (std::uint32_t& v : first[10].values)
        v = rng() % 7 != 0 ? static_cast<std::uint32_t>("MakerNote fields "[rng() % 17]) : rng() % 256;
    std::vector<TiffTag> sub{{254, 4, {0}},
                             {256, 4, {static_cast<std::uint32_t>(w)}},
                             {257, 4, {static_cast<std::uint32_t>(h)}},
                             {258, 3, {14}},
                             {259, 3, {1}},
                             {262, 3, {spec.photometric}},
                             {273, 4, {0, 0}},
                             {277, 3, {1}},
                             {278, 4, {static_cast<std::uint32_t>(h / 2)}},
                             {279, 4, {static_cast<std::uint32_t>(w * (h / 2) * 2), static_cast<std::uint32_t>(w * (h - h / 2) * 2)}}};
    if (spec.pattern) {
        const auto n = static_cast<std::uint32_t>(spec.colours.empty() ? 2 : pattern_period(spec.colours));
        sub.push_back({33421, 3, {n, n}});
        std::vector<std::uint32_t> colours(spec.colours.begin(), spec.colours.end());
        if (spec.colours.empty())
            colours = spec.green_diagonal ? std::vector<std::uint32_t>{1, 0, 2, 1} : std::vector<std::uint32_t>{0, 1, 1, 2};
        sub.push_back({33422, 1, colours});
    }
    const std::size_t first_at = 8, sub_at = first_at + ifd_size(first), thumb_at = sub_at + ifd_size(sub);
    const std::size_t preview_at = thumb_at + thumb_bytes, gap = spec.contiguous ? 0 : 16;
    const std::size_t sensor_at = preview_at + preview, tail = spec.sensor_last ? 0 : 777;
    first[6].values[0] = static_cast<std::uint32_t>(thumb_at);
    first[9].values[0] = static_cast<std::uint32_t>(sub_at);
    sub[6].values = {static_cast<std::uint32_t>(sensor_at), static_cast<std::uint32_t>(sensor_at + w * (h / 2) * 2 + gap)};

    Bytes b(sensor_at + sensor_bytes + gap + tail);
    b[0] = b[1] = spec.big_endian ? 'M' : 'I';
    put16(b, 2, 42);
    put32(b, 4, static_cast<std::uint32_t>(first_at));
    write_ifd(b, first_at, first, 0);
    write_ifd(b, sub_at, sub, 0);
    for (std::size_t i = 0; i < thumb_bytes; ++i)
        b[thumb_at + i] = static_cast<std::uint8_t>(64 + i % 96);
    if (spec.jpeg) {
        std::copy(jpeg.begin(), jpeg.end(), b.begin() + static_cast<std::ptrdiff_t>(preview_at));
    } else {
        b[preview_at] = 0xFF;
        b[preview_at + 1] = 0xD8;
        for (std::size_t i = 2; i < preview; ++i)
            b[preview_at + i] = static_cast<std::uint8_t>(rng());
    }

    const std::vector<std::uint16_t> samples = generated_mosaic(spec, rng);
    for (std::size_t y = 0; y < h; ++y)
        for (std::size_t x = 0; x < w; ++x)
            put16(b, sensor_at + 2 * (y * w + x) + (y >= h / 2 ? gap : 0), samples[y * w + x]);
    for (std::size_t i = 0; i < gap; ++i)
        b[sensor_at + w * (h / 2) * 2 + i] = 0xEE;
    for (std::size_t i = 0; i < tail; ++i)
        b[sensor_at + sensor_bytes + gap + i] = static_cast<std::uint8_t>("trailer"[i % 7]);
    return b;
}

// Fujifilm's lossless compressed data of `samples` (spec.width x
// spec.height, 14 bits, scaled to spec.fuji_bits) as the camera writes it:
// blocks of spec.fuji_block columns, the samples placed by `colours`, past the
// width zeros or, with spec.fuji_fill, the sample 6 columns to the left.
Bytes fuji_compressed(const RawSpec& spec, const std::vector<std::uint16_t>& samples, const std::vector<std::uint8_t>& colours)
{
    namespace d = flz::detail;
    d::FujiData fuji;
    d::FujiHeader& h = fuji.header;
    h.xtrans = colours.size() == 36;
    h.bits = spec.fuji_bits;
    h.height = static_cast<std::uint32_t>(spec.height);
    h.width = static_cast<std::uint32_t>(spec.width);
    h.block_width = spec.fuji_block;
    h.blocks = (h.width + h.block_width - 1) / h.block_width;
    h.rounded_width = h.blocks * h.block_width;
    std::copy(colours.begin(), colours.end(), fuji.colours.begin());
    const std::size_t w = spec.width, rw = h.rounded_width;
    std::vector<std::uint16_t> image(rw * spec.height, 0);
    for (std::size_t y = 0; y < spec.height; ++y)
        for (std::size_t x = 0; x < rw; ++x) {
            if (x >= w) {
                image[y * rw + x] = spec.fuji_fill ? image[y * rw + x - 6] : 0;
                continue;
            }
            const std::uint32_t v = samples[y * w + x];
            image[y * rw + x] = static_cast<std::uint16_t>(spec.fuji_bits >= 14 ? v << (spec.fuji_bits - 14) : v >> (14 - spec.fuji_bits));
        }
    return d::fuji_detail::encode(image, fuji);
}

// A Fujifilm RAF file: the header with its big-endian pointers, a stand-in
// preview, the Fuji tags (the raw size, the layout and, when `pattern_tag`,
// the 36 colours of the pattern, turned half way round when `turned`), and
// the container of the sensor data with its little-endian TIFF directory. The
// sensor data is 14-bit samples of 2 bytes, or with spec.fuji_bits Fuji's
// compressed data of a mosaic of the pattern the camera places samples by: the
// tag read backwards.
Bytes generated_raf(const RawSpec& spec, bool pattern_tag, bool turned)
{
    std::mt19937 rng(spec.seed);
    const std::size_t w = spec.width, h = spec.height, jpeg_at = 160;
    Bytes tags;
    const auto be = [](Bytes& b, std::uint64_t v, int bytes) {
        for (int i = bytes - 1; i >= 0; --i)
            b.push_back(static_cast<std::uint8_t>(v >> (8 * i)));
    };
    be(tags, pattern_tag ? 3 : 2, 4);
    be(tags, 0x0100, 2);
    be(tags, 4, 2);
    be(tags, h, 2);
    be(tags, w, 2);
    be(tags, 0x0130, 2);
    be(tags, 4, 2);
    be(tags, 0x0C0C0C0C, 4);
    if (pattern_tag) {
        be(tags, 0x0131, 2);
        be(tags, 36, 2);
        for (std::size_t i = 0; i < 36; ++i)
            tags.push_back(spec.colours[turned ? 35 - i : i]);
    }
    Bytes preview(spec.preview);
    if (spec.jpeg) {
        preview = generated_jpeg(*spec.jpeg);
    } else {
        preview[0] = 0xFF;
        preview[1] = 0xD8;
        for (std::size_t i = 2; i < spec.preview; ++i)
            preview[i] = static_cast<std::uint8_t>(rng());
    }
    RawSpec scene = spec;
    if (spec.fuji_bits != 0 && !spec.colours.empty())
        scene.colours.assign(spec.colours.rbegin(), spec.colours.rend());
    const std::vector<std::uint16_t> samples = generated_mosaic(scene, rng);
    Bytes data;
    if (spec.fuji_bits == 0 && spec.raf_packed_bits != 0) {
        const std::uint32_t bits = spec.raf_packed_bits;
        std::uint64_t acc = 0;
        std::uint32_t held = 0;
        for (const std::uint16_t v : samples) {
            acc = acc << bits | static_cast<std::uint64_t>(v >> (14 - bits));
            for (held += bits; held >= 8; held -= 8)
                data.push_back(static_cast<std::uint8_t>(acc >> (held - 8)));
        }
        if (held != 0)
            data.push_back(static_cast<std::uint8_t>(acc << (8 - held)));
    } else if (spec.fuji_bits == 0) {
        for (const std::uint16_t v : samples) {
            data.push_back(static_cast<std::uint8_t>(spec.big_endian ? v >> 8 : v));
            data.push_back(static_cast<std::uint8_t>(spec.big_endian ? v : v >> 8));
        }
    } else {
        data = fuji_compressed(spec, samples, scene.colours.empty() ? std::vector<std::uint8_t>{0, 1, 1, 2} : scene.colours);
    }
    const std::size_t tags_at = jpeg_at + preview.size(), container_at = (tags_at + tags.size() + 15) / 16 * 16;
    const std::size_t strip = spec.raf_bare ? 0 : 2048, size = data.size();
    Bytes b(container_at + strip + size, 0);
    std::copy_n("FUJIFILMCCD-RAW 0201FF129502X-T1", 32, b.begin());
    std::copy_n("0540", 4, b.begin() + 60);
    const auto put_be = [&](std::size_t at, std::uint64_t v) {
        for (int i = 0; i < 4; ++i)
            b[at + static_cast<std::size_t>(i)] = static_cast<std::uint8_t>(v >> (24 - 8 * i));
    };
    put_be(84, jpeg_at);
    put_be(88, preview.size());
    put_be(92, tags_at);
    put_be(96, tags.size());
    put_be(100, container_at);
    put_be(104, strip + size);
    std::copy(preview.begin(), preview.end(), b.begin() + static_cast<std::ptrdiff_t>(jpeg_at));
    std::copy(tags.begin(), tags.end(), b.begin() + static_cast<std::ptrdiff_t>(tags_at));
    if (spec.raf_bare) {
        std::copy(data.begin(), data.end(), b.begin() + static_cast<std::ptrdiff_t>(container_at));
        return b;
    }
    // The container: "II*\0", the directory at 8 with the entry 0xF000 pointing
    // to the directory at 26 with the size, bits and strip of the sensor data.
    const auto le = [&](std::size_t at, std::uint64_t v, int bytes) {
        for (int i = 0; i < bytes; ++i)
            b[container_at + at + static_cast<std::size_t>(i)] = static_cast<std::uint8_t>(v >> (8 * i));
    };
    le(0, 0x002A4949, 4);
    le(4, 8, 4);
    le(8, 1, 2);
    le(10, 0xF000, 2);
    le(12, 13, 2);
    le(14, 1, 4);
    le(18, 26, 4);
    le(22, 0, 4);
    const std::uint32_t entries[][2] = {{0xF001, static_cast<std::uint32_t>(w)},
                                        {0xF002, static_cast<std::uint32_t>(h)},
                                        {0xF003, spec.fuji_bits != 0 ? spec.fuji_bits : spec.raf_packed_bits != 0 ? spec.raf_packed_bits : 14},
                                        {0xF007, static_cast<std::uint32_t>(strip)},
                                        {0xF008, static_cast<std::uint32_t>(size)}};
    le(26, std::size(entries), 2);
    for (std::size_t i = 0; i < std::size(entries); ++i) {
        le(28 + 12 * i, entries[i][0], 2);
        le(30 + 12 * i, 4, 2);
        le(32 + 12 * i, 1, 4);
        le(36 + 12 * i, entries[i][1], 4);
    }
    std::copy(data.begin(), data.end(), b.begin() + static_cast<std::ptrdiff_t>(container_at + strip));
    return b;
}

// The X-Trans RAF file of the golden files and the corrupt input test.
RawSpec small_raf()
{
    RawSpec spec = small_raw();
    spec.seed = 63;
    spec.colours = kXTrans;
    return spec;
}

// The RAF file with Fuji's compressed X-Trans data of the golden files and the
// corrupt input test: about the least compressed data the detector takes.
RawSpec small_fuji_raf()
{
    RawSpec spec = small_raw();
    spec.width = 380;
    spec.height = 246;
    spec.seed = 64;
    spec.colours = kXTransLater;
    spec.fuji_bits = 14;
    spec.fuji_block = 96;
    return spec;
}

// The RAF file of the golden files and the corrupt input test with a JPEG
// preview and Fuji's compressed data: a JPEG region and a sensor region.
RawSpec small_jpeg_raf()
{
    RawSpec spec = small_fuji_raf();
    spec.seed = 65;
    spec.jpeg = JpegSpec{};
    spec.jpeg->seed = 66;
    spec.jpeg->restart = 4;
    return spec;
}

// Writes TIFF structures for the generated raw files of the camera codecs.
struct TiffWriter {
    bool big = false;
    Bytes b;

    void put16(std::size_t at, std::uint32_t v)
    {
        b[at + (big ? 0 : 1)] = static_cast<std::uint8_t>(v >> 8);
        b[at + (big ? 1 : 0)] = static_cast<std::uint8_t>(v);
    }
    void put32(std::size_t at, std::uint32_t v)
    {
        put16(at + (big ? 0 : 2), v >> 16);
        put16(at + (big ? 2 : 0), v & 0xFFFF);
    }
    static std::size_t ifd_size(const std::vector<TiffTag>& tags)
    {
        std::size_t n = 2 + 12 * tags.size() + 4;
        for (const TiffTag& t : tags) {
            const std::size_t bytes = t.values.size() * (t.type == 3 ? 2 : t.type == 4 ? 4 : 1);
            if (bytes > 4)
                n += bytes + (bytes & 1);
        }
        return n;
    }
    void write_ifd(std::size_t at, const std::vector<TiffTag>& tags, std::uint32_t next)
    {
        put16(at, static_cast<std::uint32_t>(tags.size()));
        std::size_t extra = at + 2 + 12 * tags.size() + 4;
        for (std::size_t i = 0; i < tags.size(); ++i) {
            const TiffTag& t = tags[i];
            const std::size_t e = at + 2 + 12 * i, unit = t.type == 3 ? 2 : t.type == 4 ? 4 : 1;
            put16(e, t.tag);
            put16(e + 2, t.type);
            put32(e + 4, static_cast<std::uint32_t>(t.values.size()));
            std::size_t v = e + 8;
            if (t.values.size() * unit > 4) {
                put32(e + 8, static_cast<std::uint32_t>(extra));
                v = extra;
                extra += t.values.size() * unit + (t.values.size() * unit & 1);
            }
            for (std::size_t k = 0; k < t.values.size(); ++k) {
                if (unit == 1)
                    b[v + k] = static_cast<std::uint8_t>(t.values[k]);
                else if (unit == 2)
                    put16(v + 2 * k, t.values[k]);
                else
                    put32(v + 4 * k, t.values[k]);
            }
        }
        put32(at + 2 + 12 * tags.size(), next);
    }
};

// A Huffman table for lossless JPEG sizes 0 to 16, as a DHT segment's counts
// and symbols; with `repeat`, size 0 also has a second, 9-bit code.
std::pair<std::vector<std::uint8_t>, std::vector<std::uint8_t>> lossless_table(bool repeat)
{
    std::vector<std::uint8_t> counts{0, 0, 6, 2, 2, 2, 2, 2, static_cast<std::uint8_t>(repeat ? 2 : 1), 0, 0, 0, 0, 0, 0, 0};
    std::vector<std::uint8_t> symbols{0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16};
    if (repeat)
        symbols.push_back(0);
    return {counts, symbols};
}

// A lossless JPEG frame of `samples` (rows x columns x components, coding
// order), its data padded with 1 bits or 0 bits, ending with an end of image
// marker.
Bytes lossless_frame(const std::vector<std::uint16_t>& samples, std::uint32_t bits, std::uint32_t rows, std::uint32_t columns,
                     std::uint32_t components, std::uint32_t predictor, std::uint32_t transform, bool repeat, bool last_code,
                     bool zero_padded)
{
    namespace d = flz::detail;
    const auto [counts, symbols] = lossless_table(repeat);
    Bytes h{0xFF, 0xD8, 0xFF, 0xC4};
    const std::size_t dht = 2 + 1 + 16 + symbols.size();
    h.push_back(static_cast<std::uint8_t>(dht >> 8));
    h.push_back(static_cast<std::uint8_t>(dht));
    h.push_back(0x00);
    h.insert(h.end(), counts.begin(), counts.end());
    h.insert(h.end(), symbols.begin(), symbols.end());
    const std::size_t sof = 8 + 3 * components;
    h.insert(h.end(), {0xFF, 0xC3, static_cast<std::uint8_t>(sof >> 8), static_cast<std::uint8_t>(sof), static_cast<std::uint8_t>(bits),
                       static_cast<std::uint8_t>(rows >> 8), static_cast<std::uint8_t>(rows), static_cast<std::uint8_t>(columns >> 8),
                       static_cast<std::uint8_t>(columns), static_cast<std::uint8_t>(components)});
    for (std::uint32_t c = 0; c < components; ++c)
        h.insert(h.end(), {static_cast<std::uint8_t>(c + 1), 0x11, 0});
    const std::size_t sos = 6 + 2 * components;
    h.insert(h.end(), {0xFF, 0xDA, static_cast<std::uint8_t>(sos >> 8), static_cast<std::uint8_t>(sos), static_cast<std::uint8_t>(components)});
    for (std::uint32_t c = 0; c < components; ++c)
        h.insert(h.end(), {static_cast<std::uint8_t>(c + 1), 0x00});
    h.insert(h.end(), {static_cast<std::uint8_t>(predictor), 0, static_cast<std::uint8_t>(transform)});
    d::LosslessFrame f;
    if (!d::parse_lossless_frame(h, f, last_code) || !d::encode_lossless(f, samples.data(), h, zero_padded))
        return {};
    h.insert(h.end(), {0xFF, 0xD9});
    return h;
}

// Generated raw files whose sensor data a camera codec holds.
enum class CodecRaw {
    kPacked12,        // DNG-like: 12-bit samples packed, the most significant bit first, two strips
    kPadded14,        // Nikon-like: compression 34713 without a table, 14-bit samples, rows padded to 16 bytes
    kJpegTiles,       // DNG-like: lossless JPEG tiles of two components, bytes between them
    kJpegSonyTiles,   // Sony-like: tiles of four components two by two, column by column, samples shifted up 2
    kCanonSlices,     // CR2-like: compression 6, no photometric interpretation, three slices
    kNikonLossy,      // NEF-like: 12-bit lossy data with a split, the table in the maker notes
    kNikonLossless,   // NEF-like: 14-bit lossless data
    kOlympus,         // ORF-like
    kSony,            // ARW-like: Sony's blocks, made as a camera might (rounded deltas, the first largest)
    kPanasonic,       // RW2-like: raw format 4, with larger shifts and steps of 0 where the samples do not need them
    kPhaseOne,        // IIQ-like: format 3, rows from both ends in turn, some groups with a longer length than needed
};

// Sony's blocks of `samples` (11 bits, width a multiple of 32), made as a
// camera might: the largest and the smallest at their first places, the
// deltas rounded to the nearest step.
Bytes sony_blocks(const std::vector<std::uint16_t>& samples, std::size_t width, std::size_t height)
{
    Bytes out(width * height);
    for (std::size_t y = 0; y < height; ++y)
        for (std::size_t k = 0; k < width / 16; ++k) {
            std::array<std::uint32_t, 16> v{};
            for (std::size_t i = 0; i < 16; ++i)
                v[i] = samples[y * width + flz::detail::sony_detail::column_of(k, i)];
            std::uint32_t high = 0, low = 0;
            for (std::uint32_t i = 1; i < 16; ++i) {
                if (v[i] > v[high])
                    high = i;
                if (v[i] < v[low])
                    low = i;
            }
            if (low == high)
                low = high == 0 ? 1 : 0;
            std::uint32_t shift = 0;
            while (shift < 4 && (0x80u << shift) <= v[high] - v[low])
                ++shift;
            std::uint8_t* b = out.data() + y * width + k * 16;
            const std::uint32_t head = v[high] | v[low] << 11 | high << 22 | low << 26;
            for (std::size_t n = 0; n < 4; ++n)
                b[n] = static_cast<std::uint8_t>(head >> (8 * n));
            std::size_t bit = 30;
            for (std::uint32_t i = 0; i < 16; ++i) {
                if (i == high || i == low)
                    continue;
                const std::uint32_t delta = std::min<std::uint32_t>((v[i] - v[low] + (1u << shift >> 1)) >> shift, 0x7F);
                for (std::uint32_t n = 0; n < 7; ++n, ++bit)
                    if ((delta >> n & 1) != 0)
                        b[bit >> 3] = static_cast<std::uint8_t>(b[bit >> 3] | 1u << (bit & 7));
            }
        }
    return out;
}

struct CodecRawSpec {
    CodecRaw kind = CodecRaw::kJpegTiles;
    std::size_t width = 256, height = 128;
    std::uint32_t seed = 91;
    std::uint32_t compression_override = 0;  // when not 0, the raw directory's compression, to make a file the finder skips
};

// The samples a generated codec raw file holds, as its codec reads them.
std::vector<std::uint16_t> codec_raw_samples(const CodecRawSpec& spec)
{
    RawSpec m;
    m.width = spec.width;
    m.height = spec.height;
    m.seed = spec.seed;
    std::mt19937 rng(spec.seed);
    std::vector<std::uint16_t> s = generated_mosaic(m, rng);
    for (std::uint16_t& v : s) {
        switch (spec.kind) {
            case CodecRaw::kPacked12: case CodecRaw::kNikonLossy: case CodecRaw::kOlympus: v = static_cast<std::uint16_t>(v >> 2); break;
            case CodecRaw::kJpegSonyTiles: v = static_cast<std::uint16_t>((v >> 2) << 2); break;
            default: break;
        }
    }
    if (spec.kind == CodecRaw::kPanasonic) {
        // Panasonic's steps reach 127 at the smallest shift: blocks of two
        // levels with a little noise, and a flat band where larger shifts and
        // steps of 0 fit too.
        std::mt19937 noise(spec.seed + 2);
        for (std::size_t y = 0; y < spec.height; ++y)
            for (std::size_t x = 0; x < spec.width; ++x)
                s[y * spec.width + x] = static_cast<std::uint16_t>(
                    y >= spec.height / 3 && y < spec.height / 2 ? 1024 : 800 + 90 * ((x / 24 + y / 16) % 2) + noise() % 17);
    }
    if (spec.kind == CodecRaw::kSony) {
        // 11 bits, as the blocks made of them give them back.
        for (std::uint16_t& v : s)
            v = static_cast<std::uint16_t>(v >> 3);
        const Bytes blocks = sony_blocks(s, spec.width, spec.height);
        for (std::size_t y = 0; y < spec.height; ++y)
            for (std::size_t k = 0; k < spec.width / 16; ++k) {
                const auto block = flz::detail::sony_detail::decode_block(blocks.data() + y * spec.width + k * 16);
                for (std::size_t i = 0; i < 16; ++i)
                    s[y * spec.width + flz::detail::sony_detail::column_of(k, i)] = block[i];
            }
    }
    if (spec.kind == CodecRaw::kNikonLossy) {
        // The curve's index; after the split row, a gentle ramp, which the
        // second table codes (it codes larger differences only in steps).
        for (std::uint16_t& v : s)
            v = static_cast<std::uint16_t>(v / 6 + 3);
        for (std::size_t k = (spec.height / 2) * spec.width; k < s.size(); ++k)
            s[k] = static_cast<std::uint16_t>((k % spec.width) / 16 % 5);
        // The first two columns, predicted from two rows up, stay small
        // across the split.
        for (std::size_t y = 0; y < spec.height; ++y)
            s[y * spec.width] = s[y * spec.width + 1] = static_cast<std::uint16_t>(3 + y % 2);
    }
    return s;
}

Bytes generated_codec_raw(const CodecRawSpec& spec)
{
    namespace d = flz::detail;
    const std::size_t w = spec.width, h = spec.height;
    const std::vector<std::uint16_t> samples = codec_raw_samples(spec);
    if (spec.kind == CodecRaw::kPhaseOne) {
        // An IIQ file: a TIFF header, then Phase One's directory at byte 8
        // (offsets from there) with the size, the format, the data and a table
        // of row offsets; the rows come 0, h - 1, 1, h - 2, ...; every 97th
        // group of a colour takes 13 bits.
        std::vector<std::pair<std::uint64_t, std::uint8_t>> longer;
        for (std::uint64_t n = 5; n < (w / 8 * 2) * h; n += 97)
            longer.emplace_back(n, 9);
        Bytes data;
        std::vector<std::uint32_t> offsets(h);
        for (std::size_t k = 0; k < h; ++k) {
            const std::size_t y = k % 2 == 0 ? k / 2 : h - 1 - k / 2;
            offsets[y] = static_cast<std::uint32_t>(data.size());
            std::size_t next = static_cast<std::size_t>(
                std::lower_bound(longer.begin(), longer.end(), std::pair<std::uint64_t, std::uint8_t>{y * (w / 8 * 2), 0}) - longer.begin());
            (void)d::encode_phase_one_row(samples.data() + y * w, w, y * (w / 8 * 2), longer, next, data, true);
            data.insert(data.end(), {0, 0, 0, 0});
        }
        TiffWriter t;
        const std::size_t dir = 64, data_at = 256, table_at = data_at + data.size(), ifd_at = table_at + 4 * h;
        const std::vector<TiffTag> ifd{{271, 2, {'M', 'a', 'k', 'e', 'r', 0}}};
        t.b.assign(ifd_at + TiffWriter::ifd_size(ifd), 0);
        t.b[0] = t.b[1] = 'I';
        t.put16(2, 42);
        t.put32(4, static_cast<std::uint32_t>(ifd_at));
        t.write_ifd(ifd_at, ifd, 0);
        const Bytes magic{'I', 'I', 'I', 'I', 0x43, 0x77, 0x61, 0x52};
        std::copy(magic.begin(), magic.end(), t.b.begin() + 8);
        t.put32(16, static_cast<std::uint32_t>(dir - 8));
        const std::vector<std::array<std::uint32_t, 4>> entries{
            {0x108, 4, 4, static_cast<std::uint32_t>(w)},
            {0x109, 4, 4, static_cast<std::uint32_t>(h)},
            {0x10E, 4, 4, spec.compression_override != 0 ? 5u : 3u},
            {0x10F, 4, static_cast<std::uint32_t>(data.size()), static_cast<std::uint32_t>(data_at - 8)},
            {0x21C, 4, static_cast<std::uint32_t>(4 * h), static_cast<std::uint32_t>(table_at - 8)}};
        t.put32(dir, static_cast<std::uint32_t>(entries.size()));
        for (std::size_t i = 0; i < entries.size(); ++i)
            for (std::size_t k = 0; k < 4; ++k)
                t.put32(dir + 8 + 16 * i + 4 * k, entries[i][k]);
        std::copy(data.begin(), data.end(), t.b.begin() + static_cast<std::ptrdiff_t>(data_at));
        for (std::size_t y = 0; y < h; ++y)
            t.put32(table_at + 4 * y, offsets[y]);
        return t.b;
    }
    if (spec.kind == CodecRaw::kPanasonic) {
        // An RW2 file: its first directory gives the size (tags 2, 3), the raw
        // format (0x2D) and the offset of the codes (0x118), which run to the end.
        d::PanasonicData pd;
        for (std::size_t y = h / 3; y < h / 2; ++y)
            for (std::size_t g = 0; g < w / 14; g += 5)
                pd.shifts.emplace_back((y * ((w + 13) / 14) + g) * 4 + 1, 2);
        for (std::size_t k = (h / 3) * w + 2; k < (h / 2) * w; k += 97)
            if (k % w % 14 >= 2)
                pd.kept_by_zero.push_back(k);
        Bytes codes;
        (void)d::encode_panasonic(samples.data(), w, h, pd, codes, true);
        TiffWriter t;
        const std::vector<TiffTag> tags{{2, 3, {static_cast<std::uint32_t>(w)}},
                                        {3, 3, {static_cast<std::uint32_t>(h)}},
                                        {0x2D, 3, {spec.compression_override != 0 ? 5u : 4u}},
                                        {0x118, 4, {2048}}};
        t.b.assign(2048 + codes.size(), 0);
        t.b[0] = t.b[1] = 'I';
        t.put16(2, 0x55);
        t.put32(4, 8);
        t.write_ifd(8, tags, 0);
        for (std::size_t k = 8 + TiffWriter::ifd_size(tags); k < 2048; ++k)
            t.b[k] = static_cast<std::uint8_t>("Panasonic notes "[k % 16]);
        std::copy(codes.begin(), codes.end(), t.b.begin() + 2048);
        return t.b;
    }
    TiffWriter t;
    // The sensor data, and the raw directory's tags for it.
    Bytes data;
    std::vector<std::pair<std::size_t, std::size_t>> pieces;  // offset in `data`, size
    std::vector<TiffTag> raw{{254, 4, {0}}, {256, 4, {static_cast<std::uint32_t>(w)}}, {257, 4, {static_cast<std::uint32_t>(h)}}};
    std::uint32_t compression = 1, photometric = 32803, bits = 14;
    bool tiled = false;
    std::size_t tile_w = 0, tile_h = 0;
    std::vector<std::uint8_t> note_table;  // Nikon's linearisation table
    const auto add_piece = [&](const Bytes& bytes, std::size_t gap) {
        pieces.emplace_back(data.size(), bytes.size());
        data.insert(data.end(), bytes.begin(), bytes.end());
        for (std::size_t k = 0; k < gap; ++k)
            data.push_back(k % 2 == 0 ? 0x00 : 0x5A);
    };
    switch (spec.kind) {
        case CodecRaw::kPacked12: {
            bits = 12;
            for (std::size_t strip = 0; strip < 2; ++strip) {
                d::CodecParams p;
                p.bits = 12;
                p.grid = {w, h, w, h / 2, 1, 2};
                Bytes bytes;
                (void)d::codec_detail::pack(samples.data() + strip * (h / 2) * w, w, p, h / 2, bytes);
                add_piece(bytes, 0);
            }
            break;
        }
        case CodecRaw::kPadded14: {
            compression = 34713;
            d::CodecParams p;
            p.bits = 14;
            p.grid = {w, h, w, h, 1, 1};
            p.row_bytes = (w * 14 / 8 + 15) / 16 * 16;
            if (p.row_bytes == w * 14 / 8)
                p.row_bytes += 16;
            Bytes bytes;
            (void)d::codec_detail::pack(samples.data(), w, p, h, bytes);
            add_piece(bytes, 0);
            break;
        }
        case CodecRaw::kJpegTiles: case CodecRaw::kJpegSonyTiles: {
            compression = 7;
            tiled = true;
            tile_w = 64;
            tile_h = 32;
            const bool sony = spec.kind == CodecRaw::kJpegSonyTiles;
            const std::size_t across = (w + tile_w - 1) / tile_w, down = (h + tile_h - 1) / tile_h;
            std::vector<Bytes> tiles(across * down);
            for (std::size_t ty = 0; ty < down; ++ty)
                for (std::size_t tx = 0; tx < across; ++tx) {
                    std::vector<std::uint16_t> frame;
                    for (std::size_t y = 0; y < (sony ? tile_h / 2 : tile_h); ++y)
                        for (std::size_t x = 0; x < (sony ? tile_w / 2 : tile_w); ++x)
                            for (std::size_t c = 0; c < (sony ? 4u : 1u); ++c) {
                                const std::size_t yy = ty * tile_h + (sony ? 2 * y + c / 2 : y), xx = tx * tile_w + (sony ? 2 * x + c % 2 : x);
                                frame.push_back(yy < h && xx < w ? samples[yy * w + xx] : 0);
                            }
                    tiles[ty * across + tx] = sony ? lossless_frame(frame, 14, static_cast<std::uint32_t>(tile_h / 2),
                                                                    static_cast<std::uint32_t>(tile_w / 2), 4, 1, 0, false, false, false)
                                                   : lossless_frame(frame, 14, static_cast<std::uint32_t>(tile_h), static_cast<std::uint32_t>(tile_w / 2),
                                                                    2, 1, 0, false, false, false);
                }
            // Sony's come column by column; the DNG-like ones have a few bytes after each.
            for (std::size_t k = 0; k < tiles.size(); ++k) {
                const std::size_t i = sony ? k % down * across + k / down : k;
                pieces.resize(std::max(pieces.size(), i + 1));
                const std::size_t at = data.size();
                data.insert(data.end(), tiles[i].begin(), tiles[i].end());
                pieces[i] = {at, tiles[i].size()};
                for (std::size_t g = 0; g < (sony ? 0u : 3u); ++g)
                    data.push_back(0);
            }
            break;
        }
        case CodecRaw::kCanonSlices: {
            compression = 6;
            photometric = 0;
            // Three slices: two 96 wide, the last w - 192; the frame two components wide.
            std::vector<std::uint16_t> frame;
            for (std::size_t slice = 0; slice < 3; ++slice) {
                const std::size_t x0 = slice * 96, sw = slice < 2 ? 96 : w - 192;
                for (std::size_t y = 0; y < h; ++y)
                    for (std::size_t x = 0; x < sw; ++x)
                        frame.push_back(samples[y * w + x0 + x]);
            }
            add_piece(lossless_frame(frame, 14, static_cast<std::uint32_t>(h), static_cast<std::uint32_t>(w / 2), 2, 1, 0, true, true, false), 0);
            raw.push_back({0xC640, 3, {2, 96, static_cast<std::uint32_t>(w - 192)}});
            break;
        }
        case CodecRaw::kNikonLossy: case CodecRaw::kNikonLossless: {
            compression = 34713;
            const bool lossy = spec.kind == CodecRaw::kNikonLossy;
            bits = lossy ? 12 : 14;
            // The values are the samples less 3 for the lossy data, whose
            // ramp after the split goes down to -3 (the codec adds 3 back).
            std::vector<std::int32_t> values(samples.begin(), samples.end());
            if (lossy)
                for (std::int32_t& v : values)
                    v -= 3;
            d::NikonParams np;
            np.table = lossy ? 0 : 5;
            np.split = lossy ? h / 2 : 0;
            np.start = {values[0], values[1], values[w], values[w + 1]};
            Bytes bytes;
            (void)d::encode_nikon(values.data(), w, h, np, bytes, true);
            add_piece(bytes, 5);
            note_table.assign(lossy ? 600 : 46, 0);
            note_table[0] = lossy ? 0x44 : 0x46;
            note_table[1] = lossy ? 0x20 : 0x30;
            for (std::size_t k = 0; k < 4; ++k) {
                note_table[2 + 2 * k] = static_cast<std::uint8_t>(np.start[k] >> 8);
                note_table[3 + 2 * k] = static_cast<std::uint8_t>(np.start[k]);
            }
            note_table[10] = 0;
            note_table[11] = lossy ? 2 : 0;
            if (lossy) {
                note_table[562] = static_cast<std::uint8_t>(np.split >> 8);
                note_table[563] = static_cast<std::uint8_t>(np.split);
            }
            break;
        }
        case CodecRaw::kSony: {
            // The blocks of the 11-bit values the samples were decoded from.
            compression = 32767;
            bits = 12;
            RawSpec m;
            m.width = w;
            m.height = h;
            m.seed = spec.seed;
            std::mt19937 again(spec.seed);
            std::vector<std::uint16_t> eleven = generated_mosaic(m, again);
            for (std::uint16_t& v : eleven)
                v = static_cast<std::uint16_t>(v >> 3);
            add_piece(sony_blocks(eleven, w, h), 0);
            break;
        }
        case CodecRaw::kPanasonic:
        case CodecRaw::kPhaseOne:
            break;  // made above, as files of their own kinds
        case CodecRaw::kOlympus: {
            photometric = 1;
            bits = 16;
            Bytes bytes{1, 2, 3, 4, 5, 6, 7};
            (void)d::encode_olympus(samples.data(), w, h, 1, bytes, true);
            add_piece(bytes, 3);
            break;
        }
    }
    if (spec.compression_override != 0)
        compression = spec.compression_override;
    raw.push_back({258, 3, {bits}});
    raw.push_back({259, 3, {compression}});
    if (photometric != 0)
        raw.push_back({262, 3, {photometric}});
    raw.push_back({277, 3, {1}});
    if (tiled) {
        raw.push_back({322, 4, {static_cast<std::uint32_t>(tile_w)}});
        raw.push_back({323, 4, {static_cast<std::uint32_t>(tile_h)}});
        raw.push_back({324, 4, std::vector<std::uint32_t>(pieces.size(), 0)});
        raw.push_back({325, 4, {}});
        for (const auto& pc : pieces)
            raw.back().values.push_back(static_cast<std::uint32_t>(pc.second));
    } else {
        raw.push_back({273, 4, std::vector<std::uint32_t>(pieces.size(), 0)});
        raw.push_back({278, 4, {static_cast<std::uint32_t>(pieces.size() == 2 ? h / 2 : h)}});
        raw.push_back({279, 4, {}});
        for (const auto& pc : pieces)
            raw.back().values.push_back(static_cast<std::uint32_t>(pc.second));
    }
    if (photometric == 32803) {
        raw.push_back({33421, 3, {2, 2}});
        raw.push_back({33422, 1, {0, 1, 1, 2}});
    }
    std::sort(raw.begin(), raw.end(), [](const TiffTag& a, const TiffTag& b) { return a.tag < b.tag; });
    // The first directory with a sub-directory for the raw data (Olympus: the
    // raw data in the first), an EXIF directory with Nikon's maker notes.
    Bytes note;
    if (!note_table.empty()) {
        TiffWriter n;
        n.big = true;
        const std::vector<TiffTag> tags{{0x0096, 7, std::vector<std::uint32_t>(note_table.begin(), note_table.end())}};
        n.b.assign(8 + TiffWriter::ifd_size(tags), 0);
        n.b[0] = n.b[1] = 'M';
        n.put16(2, 42);
        n.put32(4, 8);
        n.write_ifd(8, tags, 0);
        note = {'N', 'i', 'k', 'o', 'n', 0, 2, 0x10, 0, 0};
        note.insert(note.end(), n.b.begin(), n.b.end());
    }
    const bool olympus = spec.kind == CodecRaw::kOlympus;
    std::vector<TiffTag> first{{256, 4, {16}}, {257, 4, {8}}, {271, 2, {'M', 'a', 'k', 'e', 'r', 0}}};
    if (!olympus)
        first.push_back({330, 4, {0}});
    if (!note.empty())
        first.push_back({0x8769, 4, {0}});
    std::vector<TiffTag> exif;
    if (!note.empty())
        exif.push_back({0x927C, 7, std::vector<std::uint32_t>(note.begin(), note.end())});
    if (olympus)
        first = raw;
    const std::size_t first_at = 8, raw_at = first_at + TiffWriter::ifd_size(first), exif_at = raw_at + (olympus ? 0 : TiffWriter::ifd_size(raw));
    const std::size_t data_at = (exif_at + (exif.empty() ? 0 : TiffWriter::ifd_size(exif)) + 1000 + 15) / 16 * 16;
    for (TiffTag& tag : first) {
        if (tag.tag == 330)
            tag.values = {static_cast<std::uint32_t>(raw_at)};
        if (tag.tag == 0x8769)
            tag.values = {static_cast<std::uint32_t>(exif_at)};
    }
    for (TiffTag& tag : olympus ? first : raw)
        if (tag.tag == 273 || tag.tag == 324)
            for (std::size_t k = 0; k < pieces.size(); ++k)
                tag.values[k] = static_cast<std::uint32_t>(data_at + pieces[k].first);
    t.b.assign(data_at + data.size() + 300, 0);
    t.b[0] = t.b[1] = 'I';
    t.put16(2, olympus ? 0x4F52 : 42);
    t.put32(4, static_cast<std::uint32_t>(first_at));
    t.write_ifd(first_at, first, 0);
    if (!olympus)
        t.write_ifd(raw_at, raw, 0);
    if (!exif.empty())
        t.write_ifd(exif_at, exif, 0);
    std::mt19937 rng(spec.seed + 1);
    for (std::size_t k = exif_at + (exif.empty() ? 0 : TiffWriter::ifd_size(exif)); k < data_at; ++k)
        t.b[k] = static_cast<std::uint8_t>("maker notes and more "[rng() % 21]);
    std::copy(data.begin(), data.end(), t.b.begin() + static_cast<std::ptrdiff_t>(data_at));
    for (std::size_t k = data_at + data.size(); k < t.b.size(); ++k)
        t.b[k] = static_cast<std::uint8_t>(k * 7);
    return t.b;
}

// The codec raw file of the golden files and the corrupt input test.
CodecRawSpec small_codec_raw(CodecRaw kind)
{
    CodecRawSpec spec;
    spec.kind = kind;
    spec.width = kind == CodecRaw::kPanasonic ? 518 : 512;  // Panasonic's rows: whole groups of 14
    spec.height = kind == CodecRaw::kPanasonic ? 384 : 192;  // its last block, coded with the rest, a small part
    spec.seed = 93 + static_cast<std::uint32_t>(kind);
    return spec;
}

// The sensor coder alone: exact for any samples and sizes, in both layouts and
// byte orders, Bayer with and without the networks; damaged codes are refused or give
// some samples, inside the buffers.
void test_sensor_coding()
{
    namespace d = flz::detail;
    std::mt19937 rng(71);
    const std::vector<std::pair<std::size_t, std::size_t>> sizes{{1, 1}, {2, 1}, {1, 2}, {3, 5}, {7, 2}, {8, 8}, {33, 17}, {130, 64}, {2049, 1100}};
    for (std::size_t s = 0; s < sizes.size(); ++s)
        for (int kind = 0; kind < 4; ++kind) {
            const auto [w, h] = sizes[s];
            Bytes data(w * h * 2);
            for (std::size_t i = 0; i < w * h; ++i) {
                std::uint32_t v = 0;
                switch (kind) {
                    case 0: v = 0; break;
                    case 1: v = 65535; break;
                    case 2: v = rng() & 0xFFFF; break;
                    default: v = static_cast<std::uint32_t>(512 + (i % w) * 7 + (i / w) * 3 + rng() % 40 + ((i % w + i / w) % 2) * 900); break;
                }
                data[2 * i] = static_cast<std::uint8_t>(v);
                data[2 * i + 1] = static_cast<std::uint8_t>(v >> 8);
            }
            // Bayer both ways, X-Trans, a 3x3 pattern, 2x2 with the greens in a
            // row, with the networks Bayer both ways, X-Trans and the 3x3
            // pattern, and with the quick coder X-Trans and Bayer.
            static const std::vector<std::vector<std::uint8_t>> kPatterns{
                {}, {}, kXTrans, {1, 0, 1, 2, 1, 2, 1, 0, 1}, {1, 1, 0, 2}, {}, {}, kXTrans, {1, 0, 1, 2, 1, 2, 1, 0, 1}, kXTrans, {}};
            for (std::size_t lay = 0; lay < kPatterns.size(); ++lay) {
                if (w * h > 1000000 && lay != 0 && lay != 2 && lay != 5 && lay != 7 && lay != 9)
                    continue;
                d::SensorLayout layout{w, h, (s + static_cast<std::size_t>(kind) + lay % 5) % 2 == 0, lay == 1 || lay == 6};
                layout.networks = lay >= 5 && lay <= 8;
                layout.quick = lay >= 9;
                if (!kPatterns[lay].empty()) {
                    layout.pattern = true;
                    layout.period = static_cast<std::uint32_t>(pattern_period(kPatterns[lay]));
                    std::copy(kPatterns[lay].begin(), kPatterns[lay].end(), layout.colours.begin());
                }
                if (layout.quick && !d::quick_takes(layout))
                    continue;
                const Bytes code = d::encode_sensor(data, layout);
                Bytes back(data.size(), 0xAB);
                if (!d::decode_sensor(code, layout, back) || back != data) {
                    std::fprintf(stderr, "sensor coder does not restore %zux%zu samples of kind %d, layout %zu\n", w, h, kind, lay);
                    ++g_failures;
                    continue;
                }
                if (kind == 3 && w * h > 1000000 && !layout.pattern && !layout.big_endian)  // the data has a Bayer-like checkerboard
                    CHECK(code.size() < data.size() / 2);
                for (int trial = 0; trial < (w * h > 100000 ? 4 : 40); ++trial) {
                    Bytes bad = code;
                    if (trial % 2 == 0)
                        bad.resize(rng() % bad.size());
                    else
                        for (int k = 0; k < 3; ++k)
                            bad[rng() % bad.size()] ^= static_cast<std::uint8_t>(1u << (rng() % 8));
                    (void)d::decode_sensor(bad, layout, back);
                }
            }
        }
}

// The camera codecs written in bands on all cores when unpacking give the
// bytes they give in one piece: Nikon's data (lossless, and lossy with a
// split), Olympus's, and lossless JPEG large enough to be cut; and bit runs
// joined on several cores make the bits they make joined one by one.
void test_codec_bands()
{
    namespace d = flz::detail;
    std::mt19937 rng(91);
    for (int t = 0; t < 3000; ++t) {
        std::vector<d::BitRun> runs(1 + rng() % 7);
        for (d::BitRun& r : runs) {
            const auto kind = rng() % 4;
            r.bytes.resize(kind == 0 ? 0 : kind == 1 ? rng() % 3 : rng() % 40);
            for (std::uint8_t& b : r.bytes)
                b = static_cast<std::uint8_t>(rng());
            r.count = static_cast<int>(rng() % 8);
            r.last = r.count != 0 ? static_cast<std::uint32_t>(rng()) & ((1u << r.count) - 1) : 0;
        }
        d::BitRun one;
        for (const d::BitRun& r : runs)
            one.append(r);
        const d::BitRun all = d::joined(std::span<const d::BitRun>(runs), [](std::size_t n, auto&& fn) { d::sensor_detail::for_each_band(n, fn); });
        CHECK(all.bytes == one.bytes && all.count == one.count && all.last == one.last);
    }
    RawSpec spec;
    spec.width = 1200;
    spec.height = 900;
    std::mt19937 again(92);
    const std::vector<std::uint16_t> samples = generated_mosaic(spec, again);
    const std::uint64_t w = spec.width, h = spec.height, rows = 218;
    const auto bands = [&](auto&& code) {
        std::vector<d::BitRun> runs(static_cast<std::size_t>((h + rows - 1) / rows));
        bool good = true;
        for (std::size_t b = 0; b < runs.size(); ++b)
            good = code(b * rows, std::min<std::uint64_t>(h, b * rows + rows), runs[b]) && good;
        CHECK(good);
        const d::BitRun all = d::joined(std::span<const d::BitRun>(runs), [](std::size_t n, auto&& fn) { d::sensor_detail::for_each_band(n, fn); });
        return Bytes(all.bytes.begin(), all.bytes.end());
    };
    for (const bool lossy : {false, true}) {
        // 14-bit values; for the lossy tables, as codec_raw_samples makes
        // them: a curve's index, after the split a gentle ramp, the first two
        // columns small.
        std::vector<std::int32_t> values(samples.begin(), samples.end());
        if (lossy)
            for (std::size_t k = 0; k < values.size(); ++k)
                values[k] = k % w < 2 ? static_cast<std::int32_t>(3 + k / w % 2)
                            : k / w >= 451 ? static_cast<std::int32_t>(k % w / 16 % 5)
                                           : samples[k] / 24 + 3;
        d::NikonParams np;
        np.table = lossy ? 0 : 5;
        np.split = lossy ? 451 : 0;
        np.start = {values[0], values[1], values[w], values[w + 1]};
        Bytes whole;
        CHECK(d::encode_nikon(values.data(), w, h, np, whole));
        CHECK(bands([&](std::uint64_t y0, std::uint64_t y1, d::BitRun& r) { return d::encode_nikon_rows(values.data(), w, y0, y1, np, r); }) == whole);
    }
    Bytes whole;
    CHECK(d::encode_olympus(samples.data(), w, h, 1, whole));
    CHECK(bands([&](std::uint64_t y0, std::uint64_t y1, d::BitRun& r) { return d::encode_olympus_rows(samples.data(), w, y0, y1, 1, r); }) == whole);
    // 2.2 million samples of two components, cut into bands.
    RawSpec big;
    big.width = 2000;
    big.height = 1100;
    std::mt19937 third(93);
    const std::vector<std::uint16_t> frame = generated_mosaic(big, third);
    for (const std::uint32_t predictor : {1u, 6u})
        for (const bool zeros : {false, true}) {
            const Bytes file = lossless_frame(frame, 14, 1100, 1000, 2, predictor, 0, false, false, zeros);
            d::LosslessFrame f;
            CHECK(!file.empty() && d::parse_lossless_frame(file, f, false));
            Bytes one, cut;
            CHECK(d::encode_lossless(f, frame.data(), one, zeros) && d::encode_lossless_banded(f, frame.data(), cut, zeros) && one == cut);
        }
}

// The networks of the sensor coders: their code of a generated Bayer mosaic
// and of an X-Trans one is the same on every machine (what is checked is its
// hash) and smaller than without them, and the probabilities of a
// distribution fit together.
inline constexpr std::uint64_t kSensorNetworkHash = 5077955929207495640ull;
inline constexpr std::uint64_t kPatternNetworkHash = 16812080271659220291ull;

void test_sensor_network()
{
    namespace d = flz::detail;
    RawSpec spec;
    spec.width = 400;
    spec.height = 300;
    std::mt19937 rng(72);
    for (const bool xtrans : {false, true}) {
        RawSpec spec_here = spec;
        if (xtrans)
            spec_here.colours = kXTrans;
        const std::vector<std::uint16_t> samples = generated_mosaic(spec_here, rng);
        d::SensorLayout layout{spec.width, spec.height};
        if (xtrans) {
            layout.pattern = true;
            layout.period = 6;
            std::copy(kXTrans.begin(), kXTrans.end(), layout.colours.begin());
        }
        const std::size_t without = d::encode_samples(samples, layout).size();
        layout.networks = true;
        const Bytes code = d::encode_samples(samples, layout);
        std::vector<std::uint16_t> back;
        CHECK(d::decode_samples(code, layout, back) && back == samples);
        if (code.size() * 100 > without * 98) {
            std::fprintf(stderr, "sensor networks do not pay%s: %zu vs %zu\n", xtrans ? " on X-Trans" : "", code.size(), without);
            ++g_failures;
        }
        std::uint64_t hash = 14695981039346656037ull;
        for (const std::uint8_t b : code) {
            hash ^= b;
            hash *= 1099511628211ull;
        }
        if (hash != (xtrans ? kPatternNetworkHash : kSensorNetworkHash)) {
            std::fprintf(stderr, "sensor network code%s hashes to %llu\n", xtrans ? " of X-Trans" : "", static_cast<unsigned long long>(hash));
            ++g_failures;
        }
    }
    // From the smallest expected size to the largest, at both ends and in the
    // middle of the samples' range, with extreme inputs.
    using Distribution = d::sensor_network::Distribution;
    for (const std::int64_t scale16 : {std::int64_t{4}, std::int64_t{100}, std::int64_t{16} * 65535})
        for (const std::int32_t centre : {0, 1000, 65535})
            for (int kind = 0; kind < 3; ++kind)
                for (const bool green : {false, true})
                    for (const bool pattern : {false, true}) {
                        alignas(16) std::array<std::int8_t, d::sensor_network::round4(d::sensor_network::kInputs)> in{};
                        for (int k = 0; k < d::sensor_network::kInputs; ++k)
                            in[static_cast<std::size_t>(k)] = static_cast<std::int8_t>(kind == 0 ? 0 : (k + kind) % 2 == 0 ? 127 : -127);
                        const Distribution p(pattern, green, in.data(), centre, scale16);
                        std::uint64_t before = 0;
                        for (int e = 0; e < 17; ++e) {
                            const std::uint64_t under = p.within(std::int64_t{1} << e);
                            CHECK(under >= before && under <= Distribution::kOne);
                            before = under;
                        }
                        CHECK(p.within(1) == p.value(0));
                        CHECK(p.within(2) == p.value(-1) + p.value(0) + p.value(1));
                    }
}

// Fujifilm's compressed data alone: samples encode into data that decodes into
// them again, for X-Trans and Bayer, 12, 14 and 16 bits, small and large
// blocks, the full range of values (which needs the escape code), and samples
// past the width that are zero or not; fuji_samples and fuji_restore undo each
// other. Headers of other shapes and patterns that do not place every sample
// are refused; damaged data is refused or decodes into some samples, inside
// the buffers.
void test_fuji_coding()
{
    namespace d = flz::detail;
    std::mt19937 rng(73);
    const std::vector<std::uint8_t> xtrans(kXTransLater.rbegin(), kXTransLater.rend());
    struct Case {
        bool xtrans;
        std::uint32_t bits, block, width, height;
    };
    const Case cases[] = {{true, 14, 768, 1000, 36}, {true, 12, 24, 50, 12}, {true, 16, 96, 96, 6},
                          {false, 14, 24, 47, 18},   {false, 12, 768, 768, 12}, {false, 16, 48, 100, 30}};
    for (const Case& c : cases)
        for (int kind = 0; kind < 4; ++kind) {
            d::FujiData fuji;
            d::FujiHeader& h = fuji.header;
            h.xtrans = c.xtrans;
            h.bits = c.bits;
            h.height = c.height;
            h.width = c.width;
            h.block_width = c.block;
            h.blocks = (c.width + c.block - 1) / c.block;
            h.rounded_width = h.blocks * c.block;
            if (c.xtrans)
                std::copy(xtrans.begin(), xtrans.end(), fuji.colours.begin());
            else
                fuji.colours = {0, 1, 1, 2};
            const std::uint32_t max = (1u << c.bits) - 1, rw = h.rounded_width;
            std::vector<std::uint16_t> image(std::size_t{rw} * c.height);
            for (std::size_t y = 0; y < c.height; ++y)
                for (std::size_t x = 0; x < rw; ++x) {
                    std::uint32_t v = 0;
                    switch (kind) {
                        case 0: v = 0; break;
                        case 1: v = max; break;
                        case 2: v = rng() & max; break;
                        default:
                            v = std::min<std::uint32_t>(max, static_cast<std::uint32_t>(200 + x * 5 + y * 9 + rng() % 60 + (x + y) % 2 * 700));
                            break;
                    }
                    image[y * rw + x] = static_cast<std::uint16_t>(x < c.width || kind == 2 ? v : 0);
                }
            const Bytes data = d::fuji_detail::encode(image, fuji);
            std::vector<std::uint16_t> back;
            if (data.empty() || d::fuji_data_size(data, h) != data.size() || !d::fuji_detail::decode(data, fuji, back) || back != image) {
                std::fprintf(stderr, "Fuji coding does not restore %ux%u samples of %u bits, kind %d\n", c.width, c.height, c.bits, kind);
                ++g_failures;
                continue;
            }
            std::vector<std::uint16_t> samples;
            std::uint64_t width = 0;
            CHECK(d::fuji_samples(data, fuji, samples, width));
            CHECK(width == (kind == 2 ? rw : c.width));
            const std::vector<std::uint16_t> kept = samples;
            Bytes out(data.size());
            CHECK(d::fuji_restore(samples, width, fuji, out) && out == data);
            samples = kept;
            for (int trial = 0; trial < 20; ++trial) {
                Bytes bad = data;
                if (trial % 2 == 0)
                    bad.resize(rng() % bad.size());
                else
                    for (int k = 0; k < 3; ++k)
                        bad[rng() % bad.size()] ^= static_cast<std::uint8_t>(1u << (rng() % 8));
                std::vector<std::uint16_t> some;
                (void)d::fuji_detail::decode(bad, fuji, some);
                std::uint64_t w = 0;
                if (d::fuji_samples(bad, fuji, some, w)) {
                    Bytes again(bad.size());
                    CHECK(d::fuji_restore(some, w, fuji, again) && again == bad);
                }
            }
            if (kind != 3)
                continue;
            // fuji_restore refuses samples above the maximum and widths or
            // counts that do not fit.
            if (c.bits < 16) {
                std::vector<std::uint16_t> high = samples;
                high[high.size() / 2] = static_cast<std::uint16_t>(max + 1);
                CHECK(!d::fuji_restore(high, width, fuji, out));
            }
            std::vector<std::uint16_t> copy = samples;
            CHECK(!d::fuji_restore(copy, width + 1, fuji, out));
            copy.pop_back();
            CHECK(!d::fuji_restore(copy, width, fuji, out));
            Bytes longer(data.size() + 16);
            copy = samples;
            CHECK(!d::fuji_restore(copy, width, fuji, longer));
        }
    // Headers: one of each shape the coder takes, then changes it refuses.
    d::FujiHeader h;
    h.xtrans = true;
    h.bits = 14;
    h.height = 4038;
    h.width = 6048;
    h.block_width = 768;
    h.blocks = 8;
    h.rounded_width = 6144;
    const Bytes good = d::fuji_header_bytes(h);
    d::FujiHeader read;
    CHECK(good.size() == 16 && d::read_fuji_header(good, read) && read.width == 6048 && read.rounded_width == 6144 && read.xtrans);
    // The signature, lossy data, the type, the bits, a height that is no
    // multiple of 6, the rounded width, the width past it or a block short of
    // it, the block width, the number of blocks and of groups of rows.
    const std::pair<std::size_t, std::uint8_t> changes[] = {{0, 'J'}, {2, 0}, {3, 1}, {4, 13}, {6, 0xC7}, {8, 0x01}, {9, 0x18},
                                                            {9, 0x14}, {12, 0x01}, {13, 9}, {15, 0xA2}};
    for (const auto& [at, v] : changes) {
        Bytes bad = good;
        bad[at] = v;
        if (d::read_fuji_header(bad, read)) {
            std::fprintf(stderr, "Fuji header with byte %zu changed to %u is taken\n", at, v);
            ++g_failures;
        }
    }
    CHECK(!d::read_fuji_header(std::span(good).first(15), read));
    // Patterns that do not place every sample: the X-T1's tag read backwards
    // (its rows lie otherwise), a colour other than red, green and blue, and a
    // Bayer pattern with the greens in a row.
    d::FujiData fuji;
    fuji.header = h;
    fuji.header.height = 6;
    fuji.header.width = fuji.header.rounded_width = fuji.header.block_width = 768;
    fuji.header.blocks = 1;
    const std::vector<std::uint16_t> flat(768 * 6, 1000);
    std::copy(kXTrans.rbegin(), kXTrans.rend(), fuji.colours.begin());
    CHECK(d::fuji_detail::encode(flat, fuji).empty());
    std::copy(xtrans.begin(), xtrans.end(), fuji.colours.begin());
    CHECK(!d::fuji_detail::encode(flat, fuji).empty());
    fuji.colours[7] = 3;
    CHECK(d::fuji_detail::encode(flat, fuji).empty());
    fuji.header.xtrans = false;
    fuji.colours = {1, 1, 0, 2};
    CHECK(d::fuji_detail::encode(flat, fuji).empty());
}

// Raw files through the coder: the sensor data is found and coded by its own
// model, in every layout the detector accepts; files it does not accept still
// round trip; damaged directories never break detection.
// The kinds of the code regions of a stream `packed` of `size` bytes, or
// nothing when it has no region table.
std::vector<flz::detail::CodeKind> region_kinds(const Bytes& packed, std::size_t size)
{
    namespace d = flz::detail;
    std::vector<d::CodeRegion> regions;
    std::size_t at = 9;
    if (packed.size() <= at || (packed[8] & 1) == 0 || !d::read_code_regions(packed, at, size, regions))
        return {};
    std::vector<d::CodeKind> kinds;
    for (const d::CodeRegion& r : regions)
        kinds.push_back(r.kind);
    return kinds;
}

// The JPEG coder alone: images of every sampling, with and without restart
// markers (and one after the last MCU), sizes that are no multiples of the
// MCU, one component, several bands; the region starts after the
// application segments and is found again inside them (a thumbnail); the
// code is smaller and decodes into exactly the bytes. Images it does not take
// are not found: marked progressive with a sequential scan, a fill byte
// before the end; data that would not be written again the same is refused
// by the encoder. Damaged codes are refused or give some bytes, inside the
// buffer.
void test_jpeg_coding()
{
    namespace d = flz::detail;
    std::vector<JpegSpec> specs(7);
    specs[1].width = 203;
    specs[1].height = 117;
    specs[1].h = specs[1].v = 2;
    specs[1].restart = 7;
    specs[2].h = 1;
    specs[2].restart = 1;
    specs[2].detail = 9;
    specs[3].components = 1;
    specs[3].width = 401;
    specs[3].height = 297;
    specs[3].restart = 5;
    specs[3].trailer = true;
    specs[4].restart = 4;
    specs[4].trailer = true;
    specs[4].thumbnail = true;
    specs[5].width = 2600;  // two bands
    specs[5].height = 1800;
    specs[5].restart = 4;
    specs[6].components = 1;
    specs[6].h = 1;
    specs[6].app_bytes = 0;
    specs[6].detail = 1;
    specs[6].width = 640;
    specs[6].height = 480;
    std::mt19937 rng(131);
    for (std::size_t i = 0; i < specs.size(); ++i) {
        specs[i].seed = 120 + static_cast<std::uint32_t>(i);
        const Bytes jpeg = generated_jpeg(specs[i]);
        const std::vector<d::JpegRegion> found = d::find_jpeg_regions(jpeg, {});
        const std::size_t app = specs[i].app_bytes == 0 && !specs[i].thumbnail ? 0 : 4 + 6 + specs[i].app_bytes;
        if (found.size() != (specs[i].thumbnail ? 2u : 1u) || found.back().offset + found.back().size != jpeg.size() ||
            (!specs[i].thumbnail && found.back().offset != 2 + app)) {
            std::fprintf(stderr, "JPEG image %zu not found\n", i);
            ++g_failures;
            continue;
        }
        if (specs[i].thumbnail)
            CHECK(found[0].offset > 2 && found[0].offset + found[0].size < found[1].offset);
        CHECK(d::find_jpeg_regions(jpeg, {{0, jpeg.size()}}).empty());
        for (const d::JpegRegion& r : found) {
            const std::span<const std::uint8_t> region = std::span(jpeg).subspan(r.offset, r.size);
            const Bytes code = d::encode_jpeg(region);
            Bytes back(region.size(), 0xAB);
            if (code.empty() || !d::decode_jpeg(code, back) || !std::equal(back.begin(), back.end(), region.begin())) {
                std::fprintf(stderr, "JPEG coder does not restore image %zu\n", i);
                ++g_failures;
                continue;
            }
            if (code.size() * 100 >= region.size() * 95) {
                std::fprintf(stderr, "JPEG coding of image %zu does not pay: %zu of %zu\n", i, code.size(), region.size());
                ++g_failures;
            }
            Bytes longer(region.size() + 1);
            CHECK(!d::decode_jpeg(code, longer));
            for (int trial = 0; trial < (region.size() > 1000000 ? 4 : 30); ++trial) {
                Bytes bad = code;
                if (trial % 2 == 0)
                    bad.resize(rng() % bad.size());
                else
                    for (int k = 0; k < 3; ++k)
                        bad[rng() % bad.size()] ^= static_cast<std::uint8_t>(1u << (rng() % 8));
                (void)d::decode_jpeg(bad, back);
            }
        }
    }
    // Not taken.
    JpegSpec spec;
    spec.progressive = true;
    CHECK(d::find_jpeg_regions(generated_jpeg(spec), {}).empty());
    spec.progressive = false;
    spec.fill_byte = true;
    CHECK(d::find_jpeg_regions(generated_jpeg(spec), {}).empty());
    // A restart interval padded with 0 bits: found, but the encoder refuses it.
    spec.fill_byte = false;
    spec.restart = 3;
    Bytes padded = generated_jpeg(spec);
    std::size_t marker = padded.size() - 2;
    for (std::size_t p = 2; p + 1 < padded.size(); ++p)
        if (padded[p] == 0xFF && padded[p + 1] == 0xD0) {
            marker = p;
            break;
        }
    std::size_t at = marker - 1;
    while (padded[at] == 0xFF || (padded[at] & 1) == 0)
        --at;
    padded[at] &= 0xFE;
    const std::vector<d::JpegRegion> r = d::find_jpeg_regions(padded, {});
    if (!r.empty()) {
        const std::span<const std::uint8_t> region = std::span(padded).subspan(r[0].offset, r[0].size);
        const Bytes code = d::encode_jpeg(region);
        Bytes back(region.size());
        CHECK(code.empty() || (d::decode_jpeg(code, back) && std::equal(back.begin(), back.end(), region.begin())));
    }
    CHECK(round_trip(padded, flz::kDefaultLevel, 1) == padded);
    // Damaged images: found or not, coded or not, they come back.
    const Bytes good = generated_jpeg(specs[1]);
    for (int trial = 0; trial < 40; ++trial) {
        Bytes bad = good;
        if (trial % 3 == 0)
            bad.resize(rng() % bad.size());
        for (int k = 0; k < 1 + trial % 4 && !bad.empty(); ++k)
            bad[rng() % bad.size()] = static_cast<std::uint8_t>(rng());
        for (const d::JpegRegion& g : d::find_jpeg_regions(bad, {})) {
            const std::span<const std::uint8_t> region = std::span(bad).subspan(g.offset, g.size);
            const Bytes code = d::encode_jpeg(region);
            Bytes back(region.size());
            CHECK(code.empty() || (d::decode_jpeg(code, back) && std::equal(back.begin(), back.end(), region.begin())));
        }
        if (trial % 8 == 0)
            CHECK(round_trip(bad, flz::kDefaultLevel, 1 + trial % 2) == bad);
    }
}

// The progressive JPEG images of tests/data, written by other encoders from a
// drawn picture: libjpeg's cjpeg with its standard scans and optimised
// tables; with a scan script of interleaved DC scans of some components,
// successive approximation, 4:2:2 sampling and restarts, at a size of partial
// MCUs; grayscale; Apple's ImageIO. Each is found whole, its code is smaller
// and decodes into exactly its bytes. Written again with end-of-band runs
// that end where no encoder of these ends them (a low limit of waiting
// correction bits and ends after arbitrary blocks), an image still comes
// back. Damaged images come back too, coded or not; damaged codes are
// refused or give some bytes, inside the buffer.
void test_progressive_jpeg(const fs::path& dir)
{
    namespace d = flz::detail;
    namespace j = flz::detail::jpeg_detail;
    std::mt19937 rng(171);
    // The size of the image's code, 0 when it is not restored.
    const auto restores = [&](const Bytes& jpeg, const char* name, bool damage) -> std::size_t {
        const std::vector<d::JpegRegion> found = d::find_jpeg_regions(jpeg, {});
        if (found.size() != 1 || found[0].offset + found[0].size != jpeg.size()) {
            std::fprintf(stderr, "progressive JPEG image %s not found\n", name);
            ++g_failures;
            return 0;
        }
        const std::span<const std::uint8_t> region = std::span(jpeg).subspan(found[0].offset, found[0].size);
        const Bytes code = d::encode_jpeg(region);
        Bytes back(region.size(), 0xAB);
        if (code.empty() || !d::decode_jpeg(code, back) || !std::equal(back.begin(), back.end(), region.begin())) {
            std::fprintf(stderr, "JPEG coder does not restore progressive image %s\n", name);
            ++g_failures;
            return 0;
        }
        if (code.size() * 100 >= region.size() * 95) {
            std::fprintf(stderr, "JPEG coding of progressive image %s does not pay: %zu of %zu\n", name, code.size(), region.size());
            ++g_failures;
        }
        Bytes longer(region.size() + 1);
        CHECK(!d::decode_jpeg(code, longer));
        for (int trial = 0; damage && trial < 60; ++trial) {
            Bytes bad = code;
            if (trial % 2 == 0)
                bad.resize(rng() % bad.size());
            else
                for (int k = 0; k < 3; ++k)
                    bad[rng() % bad.size()] ^= static_cast<std::uint8_t>(1u << (rng() % 8));
            (void)d::decode_jpeg(bad, back);
        }
        CHECK(round_trip(jpeg, flz::kDefaultLevel, 1) == jpeg);
        return code.size();
    };
    for (const char* name : {"progressive_libjpeg.jpg", "progressive_scans.jpg", "progressive_gray.jpg", "progressive_imageio.jpg"}) {
        const Bytes good = read_file(dir / name);
        restores(good, name, true);
        // Damaged images: found or not, coded or not, they come back.
        for (int trial = 0; trial < 40; ++trial) {
            Bytes bad = good;
            if (trial % 3 == 0)
                bad.resize(rng() % bad.size());
            for (int k = 0; k < 1 + trial % 4 && !bad.empty(); ++k)
                bad[rng() % bad.size()] = static_cast<std::uint8_t>(rng());
            for (const d::JpegRegion& g : d::find_jpeg_regions(bad, {})) {
                const std::span<const std::uint8_t> region = std::span(bad).subspan(g.offset, g.size);
                const Bytes code = d::encode_jpeg(region);
                Bytes back(region.size());
                CHECK(code.empty() || (d::decode_jpeg(code, back) && std::equal(back.begin(), back.end(), region.begin())));
            }
            if (trial % 8 == 0)
                CHECK(round_trip(bad, flz::kDefaultLevel, 1 + trial % 2) == bad);
        }
    }

    // Runs that end against the rule: the scans written again from the
    // image's coefficients, refinement scans with a limit of 20 waiting
    // bits, every scan of AC coefficients with exceptions after arbitrary
    // blocks.
    const Bytes jpeg = read_file(dir / "progressive_libjpeg.jpg");
    const std::size_t start = d::find_jpeg_regions(jpeg, {}).at(0).offset;
    const std::span<const std::uint8_t> region = std::span(jpeg).subspan(start);
    j::ProgressiveImage im;
    std::vector<std::int16_t> coefficients;
    std::vector<Bytes> segments;  // before each scan's data, and before the end of image marker
    std::size_t p = 0;
    for (;;) {
        const std::size_t from = p;
        const j::Segments s = j::parse_progressive(region, p, im);
        segments.emplace_back(region.begin() + static_cast<std::ptrdiff_t>(from), region.begin() + static_cast<std::ptrdiff_t>(p));
        if (s != j::Segments::kScan)
            break;
        if (coefficients.empty())
            coefficients.assign(static_cast<std::size_t>(im.f.blocks) * 64, 0);
        std::vector<std::uint32_t> ends;
        const std::size_t size = j::decode_progressive_scan(region.subspan(p), im, im.scans.back(), coefficients.data(), ends);
        CHECK(size > 0);
        if (size == 0)
            return;
        p += size;
    }
    CHECK(im.scans.size() > 4 && region.size() - p == 2);
    Bytes rewritten(jpeg.begin(), jpeg.begin() + static_cast<std::ptrdiff_t>(start));
    std::size_t refinements = 0;
    for (std::size_t i = 0; i < im.scans.size(); ++i) {
        j::Scan& s = im.scans[i];
        if (s.ss > 0) {
            for (std::uint32_t b = rng() % 5; b < j::scan_mcus(im.f, s); b += 1 + rng() % 9)
                s.exceptions.push_back(b);
            if (s.ah > 0) {
                s.waiting = 20;
                ++refinements;
            }
        }
        rewritten.insert(rewritten.end(), segments[i].begin(), segments[i].end());
        CHECK(j::write_progressive_scan(im, s, coefficients.data(), rewritten, nullptr));
    }
    rewritten.insert(rewritten.end(), segments.back().begin(), segments.back().end());
    rewritten.insert(rewritten.end(), {0xFF, 0xD9});
    CHECK(refinements > 0 && rewritten != jpeg);
    // The same coefficients, with the limit and the exceptions kept too.
    CHECK(restores(rewritten, "with invented runs", false) > restores(jpeg, "progressive_libjpeg.jpg", false) + 50);
}

// A deflate stream of `raw` as an encoder of the replay `r` would write it,
// with some of its tokens changed (with one chance in `odds` each): a match
// written as literals or shortened, another position of the chain taken. The
// blocks hold `block` tokens each, as zlib makes them, except every fifth,
// written with the fixed code, and a stored block of the bytes of a few
// literals now and then.
Bytes deflate_stream(const Bytes& raw, flz::detail::deflate_detail::Replay r, std::uint32_t odds, std::size_t block, std::mt19937& rng)
{
    namespace dd = flz::detail::deflate_detail;
    dd::ZlibReplay replay(raw, r);
    dd::Stream stream;
    std::size_t at = 0;
    while (at < raw.size()) {
        dd::Token t = replay.predict();
        if (odds != 0 && rng() % odds == 0) {
            if (t.length != 0 && rng() % 2 == 0)
                t = {};
            else if (t.length > 3)
                t.length = static_cast<std::uint16_t>(3 + rng() % (t.length - 3));
            else if (t.length != 0)
                replay.chain(64, [&](std::uint32_t d, std::uint32_t l) {
                    if (l >= t.length && rng() % 3 == 0) {
                        t.distance = static_cast<std::uint16_t>(d);
                        return false;
                    }
                    return true;
                });
        }
        if (t.length != 0) {
            bool same = t.distance != 0 && t.distance <= at && at + t.length <= raw.size();
            for (std::size_t i = 0; same && i < t.length; ++i)
                same = raw[at + i] == raw[at + i - t.distance];
            if (!same) {
                std::fprintf(stderr, "deflate stream: token at %zu does not fit the data\n", at);
                ++g_failures;
                return {};
            }
        }
        stream.tokens.push_back(t);
        replay.advance(t);
        at += t.length != 0 ? t.length : 1;
    }
    std::size_t first = 0, start = 0;
    for (std::size_t n = 0; first < stream.tokens.size(); ++n) {
        dd::Block b;
        b.size = static_cast<std::uint32_t>(std::min(block, stream.tokens.size() - first));
        std::size_t bytes = 0;
        bool literals = true;
        for (std::size_t i = first; i < first + b.size; ++i) {
            bytes += stream.tokens[i].length != 0 ? stream.tokens[i].length : 1;
            literals &= stream.tokens[i].length == 0;
        }
        dd::zlib_block(std::span<const dd::Token>(stream.tokens).subspan(first, b.size), raw, start, b);
        if (n % 5 == 4)
            b.type = 1;
        if (n % 7 == 6 && literals && bytes < 65536)
            b.type = 0;
        if (b.type == 0)
            b.size = static_cast<std::uint32_t>(bytes);
        else if (b.type == 1)
            dd::fixed_lengths(b.lengths);
        stream.blocks.push_back(b);
        first += b.size;
        start += bytes;
    }
    Bytes out;
    CHECK(dd::write(stream, raw, out));
    return out;
}

// The deflate coder: streams of zlib's levels, hash sizes and strategies come
// back whole, also with tokens no replay predicts, with fixed and stored
// blocks; their codes are small when the replay is the stream's own. Damaged
// codes are refused or give some bytes; a stream that ends early, or damaged,
// is refused or comes back.
void test_deflate_coding()
{
    namespace d = flz::detail;
    namespace dd = flz::detail::deflate_detail;
    std::mt19937 rng(181);
    // Data with repeats near and far: rows of a picture, then words.
    Bytes raw;
    for (std::size_t y = 0; y < 300; ++y)
        for (std::size_t x = 0; x < 400; ++x)
            raw.push_back(static_cast<std::uint8_t>((x * 3 + y * 5) / 7 + (rng() % 5 == 0 ? rng() % 9 : 0)));
    const Bytes text = generated_text(60000, 182);
    raw.insert(raw.end(), text.begin(), text.end());
    struct Case {
        dd::Replay replay;
        std::uint32_t odds;
        std::size_t block;
    };
    const std::vector<Case> cases = {{{1, 8, 15, dd::kDefault}, 0, 16383},  {{6, 8, 15, dd::kDefault}, 0, 16383},
                                     {{9, 9, 15, dd::kDefault}, 0, 32767},  {{6, 8, 15, dd::kFiltered}, 0, 16383},
                                     {{3, 7, 12, dd::kDefault}, 0, 8191},   {{1, 8, 15, dd::kRunLength}, 0, 16383},
                                     {{1, 8, 15, dd::kHuffmanOnly}, 0, 16383}, {{6, 8, 15, dd::kDefault}, 20, 5000},
                                     {{4, 9, 15, dd::kDefault}, 3, 777}};
    for (std::size_t i = 0; i < cases.size(); ++i) {
        const Case& k = cases[i];
        const Bytes stream = deflate_stream(raw, k.replay, k.odds, k.block, rng);
        if (stream.empty())
            continue;
        Bytes back_raw;
        std::size_t size = 0;
        const Bytes code = d::encode_deflate(stream, k.replay.window, 2, back_raw, size, raw.size());
        Bytes back;
        if (code.empty() || size != stream.size() || back_raw != raw || !d::decode_deflate(code, raw, back) || back != stream) {
            dd::Stream parsed;
            Bytes parsed_raw;
            const bool parses = dd::parse(stream, parsed, parsed_raw, raw.size());
            Bytes again;
            const bool writes = parses && dd::write(parsed, parsed_raw, again) && again == stream;
            std::fprintf(stderr, "deflate coder does not restore stream %zu (code %zu, parses %d, writes back %d, raw same %d)\n", i, code.size(), parses,
                         writes, parsed_raw == raw);
            ++g_failures;
            continue;
        }
        if (k.odds == 0 && code.size() * 100 > stream.size()) {
            std::fprintf(stderr, "deflate stream %zu of its own replay costs %zu of %zu\n", i, code.size(), stream.size());
            ++g_failures;
        }
        for (int trial = 0; trial < 40; ++trial) {
            Bytes bad = code;
            if (trial % 2 == 0)
                bad.resize(rng() % bad.size());
            else
                for (int n = 0; n < 3; ++n)
                    bad[rng() % bad.size()] ^= static_cast<std::uint8_t>(1u << (rng() % 8));
            Bytes out;
            (void)d::decode_deflate(bad, raw, out);
        }
        for (int trial = 0; trial < 10; ++trial) {
            Bytes bad = stream;
            if (trial % 2 == 0)
                bad.resize(rng() % bad.size());
            else
                bad[rng() % bad.size()] ^= static_cast<std::uint8_t>(1u << (rng() % 8));
            Bytes r2;
            std::size_t n = 0;
            const Bytes c2 = d::encode_deflate(bad, 15, 2, r2, n, raw.size() * 2);
            Bytes out;
            CHECK(c2.empty() || (d::decode_deflate(c2, r2, out) && out.size() == n && std::equal(out.begin(), out.end(), bad.begin())));
        }
    }
}

// The PNG files of tests/data, written from a drawn picture by Python's zlib
// (levels 1, 6 and 9, filtered and run length strategies, one hash size of
// 9, short IDAT chunks, every filter type; RGB, RGBA, grey, grey and alpha,
// 16-bit RGB), by Pillow and by Apple's ImageIO: each one's region is its
// IDAT chunks, its code is smaller and decodes into exactly those chunks, and
// the file comes back through the container, also inside other bytes. Damaged
// files come back, coded or not; damaged codes are refused or give some bytes.
// The pixel networks give the same predictions on every machine and with
// either evaluation (8-bit dot products or plain loops): a hash of the
// predictions for a generated picture is fixed. A sample's distribution
// adds up to one and falls off from its centre.
inline constexpr std::uint64_t kPixelNetworkHash = 9566230041352037854ull;

void test_pixel_network()
{
    namespace pn = flz::detail::pixel_network;
    const std::size_t w = 37, h = 23, c = 3;
    std::vector<std::uint16_t> s(w * h * c);
    std::uint32_t state = 12345;
    for (std::size_t y = 0; y < h; ++y)
        for (std::size_t x = 0; x < w; ++x)
            for (std::size_t ch = 0; ch < c; ++ch) {
                state = state * 1664525u + 1013904223u;
                s[(y * w + x) * c + ch] = static_cast<std::uint16_t>((x * 7 + y * 5 + ch * 40 + (state >> 28)) & 255);
            }
    const std::array<std::uint8_t, 4> order{1, 0, 2, 3};
    std::uint64_t hash = 14695981039346656037ull;
    pn::Inputs inputs;
    for (std::size_t y = 0; y < h; ++y)
        for (std::size_t x = 0; x < w; ++x) {
            const std::uint16_t* line = &s[y * w * c];
            inputs.start({line, y > 0 ? line - w * c : nullptr, y > 1 ? line - 2 * w * c : nullptr, w, c, x}, order);
            for (int k = 0; k < 3; ++k) {
                std::int32_t reference = 0;
                const std::int8_t* in = inputs.get(k, reference);
                const pn::Prediction p = pn::predict(k, in, reference);
                for (const std::int32_t v : {p.mean, p.scale}) {
                    hash ^= static_cast<std::uint32_t>(v);
                    hash *= 1099511628211ull;
                }
                const pn::Distribution d(p, reference, 255);
                CHECK(d.at_least(1) + d.value(0) == std::uint64_t{1} << 31);
                CHECK(d.at_least(4) <= d.at_least(2) && d.at_least(2) <= d.at_least(1));
            }
        }
    if (hash != kPixelNetworkHash) {
        std::fprintf(stderr, "pixel network predictions hash to %llu\n", static_cast<unsigned long long>(hash));
        ++g_failures;
    }
}

void test_png_coding(const fs::path& dir)
{
    namespace d = flz::detail;
    std::mt19937 rng(191);
    for (const char* name : {"png_zlib1_rgb.png", "png_zlib6f_rgba.png", "png_zlib9_gray.png", "png_zlib6_rgb16.png", "png_zlib1rle_ga.png",
                             "png_pillow_rgb.png", "png_imageio_rgb.png"}) {
        const Bytes file = read_file(dir / name);
        const std::vector<d::PngRegion> found = d::find_png_regions(file, {});
        // The region starts with the first IDAT chunk, after the header, and
        // ends no later than the IEND chunk.
        if (found.size() != 1 || found[0].offset < 8 + 25 || found[0].offset + found[0].size > file.size() - 12 ||
            std::memcmp(&file[found[0].offset + 4], "IDAT", 4) != 0 || found[0].header.width != d::png_detail::be32(&file[16]) ||
            found[0].header.height != d::png_detail::be32(&file[20]) || found[0].header.depth != file[24] || found[0].header.colour != file[25]) {
            std::fprintf(stderr, "PNG file %s not found\n", name);
            ++g_failures;
            continue;
        }
        const std::span<const std::uint8_t> region = std::span(file).subspan(found[0].offset, found[0].size);
        const Bytes code = d::encode_png(region, found[0].header);
        // 8-bit images are coded with the pixel networks (flag 8 after the
        // width, height, depth and colour type).
        {
            std::size_t at = 0;
            std::uint64_t v = 0;
            CHECK(d::read_varint(code, at, v) && d::read_varint(code, at, v) && at + 2 < code.size());
            CHECK(((code[at + 2] & 8) != 0) == (found[0].header.depth == 8));
        }
        Bytes back(region.size(), 0xAB);
        if (code.empty() || !d::decode_png(code, back) || !std::equal(back.begin(), back.end(), region.begin())) {
            std::fprintf(stderr, "PNG coder does not restore %s\n", name);
            ++g_failures;
            continue;
        }
        if (code.size() * 100 >= region.size() * 90) {
            std::fprintf(stderr, "PNG coding of %s does not pay: %zu of %zu\n", name, code.size(), region.size());
            ++g_failures;
        }
        Bytes longer(region.size() + 1);
        CHECK(!d::decode_png(code, longer));
        for (int trial = 0; trial < 30; ++trial) {
            Bytes bad = code;
            if (trial % 2 == 0)
                bad.resize(rng() % bad.size());
            else
                for (int n = 0; n < 3; ++n)
                    bad[rng() % bad.size()] ^= static_cast<std::uint8_t>(1u << (rng() % 8));
            try {
                (void)d::decode_png(bad, back);
            } catch (const std::bad_alloc&) {
            }
        }
        for (int coding = 1; coding < 4; ++coding) {
            flz::CompressOptions options;
            options.context_model = coding == 1;
            options.byte_codes = coding == 2;
            options.token_cells = coding == 3;
            const Bytes packed = flz::compress(file, options);
            CHECK(flz::decompress(packed) == file);
            CHECK(region_kinds(packed, file.size()) == std::vector<d::CodeKind>{d::CodeKind::kPng});
        }
        // Damaged files: found or not, coded or not, they come back.
        for (int trial = 0; trial < 12; ++trial) {
            Bytes bad = file;
            if (trial % 3 == 0)
                bad.resize(rng() % bad.size());
            for (int k = 0; k < 1 + trial % 4; ++k)
                bad[rng() % bad.size()] = static_cast<std::uint8_t>(rng());
            for (const d::PngRegion& g : d::find_png_regions(bad, {})) {
                const std::span<const std::uint8_t> r = std::span(bad).subspan(g.offset, g.size);
                const Bytes c = d::encode_png(r, g.header);
                Bytes b(r.size());
                CHECK(c.empty() || (d::decode_png(c, b) && std::equal(b.begin(), b.end(), r.begin())));
            }
            if (trial % 4 == 0)
                CHECK(round_trip(bad, flz::kDefaultLevel, 2) == bad);
        }
    }
    // The image data of one file in IDAT chunks of uneven lengths, one of
    // them empty, then also with a wrong CRC: their lengths are listed in the
    // code, and then their CRCs too.
    {
        const Bytes file = read_file(dir / "png_zlib1_rgb.png");
        Bytes head, idat, tail;
        for (std::size_t p = 8; p < file.size();) {
            const std::size_t length = d::png_detail::be32(&file[p]);
            Bytes& to = std::memcmp(&file[p + 4], "IDAT", 4) == 0 ? idat : idat.empty() ? head : tail;
            to.insert(to.end(), file.begin() + static_cast<std::ptrdiff_t>(p + (&to == &idat ? 8 : 0)),
                      file.begin() + static_cast<std::ptrdiff_t>(p + (&to == &idat ? 8 + length : 12 + length)));
            p += 12 + length;
        }
        for (int wrong_crc = 0; wrong_crc < 2; ++wrong_crc) {
            Bytes uneven(file.begin(), file.begin() + 8);
            uneven.insert(uneven.end(), head.begin(), head.end());
            std::size_t from = 0;
            for (const std::size_t length : {std::size_t{100}, std::size_t{0}, std::size_t{9000}, idat.size() - 9100}) {
                Bytes chunk;
                d::png_detail::put_be32(chunk, static_cast<std::uint32_t>(length));
                chunk.insert(chunk.end(), {'I', 'D', 'A', 'T'});
                chunk.insert(chunk.end(), idat.begin() + static_cast<std::ptrdiff_t>(from), idat.begin() + static_cast<std::ptrdiff_t>(from + length));
                d::png_detail::put_be32(chunk, d::png_detail::crc32(0, std::span(chunk).subspan(4)) ^ (wrong_crc != 0 && length == 9000 ? 1u : 0u));
                uneven.insert(uneven.end(), chunk.begin(), chunk.end());
                from += length;
            }
            uneven.insert(uneven.end(), tail.begin(), tail.end());
            const std::vector<d::PngRegion> found = d::find_png_regions(uneven, {});
            CHECK(found.size() == 1);
            if (found.size() != 1)
                continue;
            const std::span<const std::uint8_t> region = std::span(uneven).subspan(found[0].offset, found[0].size);
            const Bytes code = d::encode_png(region, found[0].header);
            Bytes back(region.size());
            CHECK(!code.empty() && d::decode_png(code, back) && std::equal(back.begin(), back.end(), region.begin()));
            flz::CompressOptions options;
            options.byte_codes = true;
            const Bytes packed = flz::compress(uneven, options);
            CHECK(flz::decompress(packed) == uneven);
            CHECK(region_kinds(packed, uneven.size()) == std::vector<d::CodeKind>{d::CodeKind::kPng});
        }
    }
    // Two PNG files among other bytes, and a JPEG image after them.
    Bytes mixed = generated_text(20000, 192);
    const Bytes a = read_file(dir / "png_zlib1_rgb.png"), b = read_file(dir / "png_imageio_rgb.png");
    mixed.insert(mixed.begin() + 5000, a.begin(), a.end());
    mixed.insert(mixed.end() - 3000, b.begin(), b.end());
    JpegSpec jpeg;
    jpeg.seed = 193;
    const Bytes j = generated_jpeg(jpeg);
    mixed.insert(mixed.end(), j.begin(), j.end());
    flz::CompressOptions options;
    options.byte_codes = true;
    const Bytes packed = flz::compress(mixed, options);
    CHECK(flz::decompress(packed) == mixed);
    CHECK((region_kinds(packed, mixed.size()) == std::vector<d::CodeKind>{d::CodeKind::kPng, d::CodeKind::kPng, d::CodeKind::kJpeg}));
}

// A zlib stream of `raw`: the header for the replay `r`, its deflate stream as
// deflate_stream writes it (one token in `odds` changed), the Adler-32 check.
Bytes zlib_stream(const Bytes& raw, flz::detail::deflate_detail::Replay r, std::uint32_t odds, std::mt19937& rng)
{
    const auto cmf = static_cast<std::uint8_t>((r.window - 8) << 4 | 8);
    const std::uint32_t level_bits = r.level < 2 ? 0 : r.level < 6 ? 1 : r.level == 6 ? 2 : 3;
    std::uint32_t flg = level_bits << 6;
    flg += (31 - (cmf * 256u + flg) % 31) % 31;
    Bytes out{cmf, static_cast<std::uint8_t>(flg)};
    const Bytes deflated = deflate_stream(raw, r, odds, 16383, rng);
    out.insert(out.end(), deflated.begin(), deflated.end());
    flz::detail::png_detail::put_be32(out, flz::detail::png_detail::adler32(raw));
    return out;
}

// Long deflate streams of the levels that search lazily are coded in pieces
// of about half a megabyte of decompressed bytes: they come back whole, also
// with tokens no replay predicts, the pieces cost next to nothing over one
// code, and a stream of a fast level stays in one code. Damaged codes are
// refused or give some bytes; tables of pieces that do not fit are refused.
void test_deflate_pieces()
{
    namespace d = flz::detail;
    namespace dd = flz::detail::deflate_detail;
    std::mt19937 rng(601);
    // Rows of a picture, then words: 1.8 MB.
    Bytes raw;
    for (std::size_t y = 0; y < 900; ++y)
        for (std::size_t x = 0; x < 1000; ++x)
            raw.push_back(static_cast<std::uint8_t>((x * 3 + y * 5) / 7 + (rng() % 5 == 0 ? rng() % 9 : 0)));
    const Bytes text = generated_text(900000, 602);
    raw.insert(raw.end(), text.begin(), text.end());
    struct Case {
        dd::Replay replay;
        std::uint32_t odds;
        bool pieces;
    };
    const std::vector<Case> cases = {{{6, 8, 15, dd::kDefault}, 0, true},
                                     {{9, 9, 15, dd::kDefault}, 0, true},
                                     {{4, 8, 15, dd::kFiltered}, 50, true},
                                     {{1, 8, 15, dd::kDefault}, 0, false}};
    Bytes fast_code;
    for (std::size_t i = 0; i < cases.size(); ++i) {
        const Case& k = cases[i];
        const Bytes stream = deflate_stream(raw, k.replay, k.odds, 16383, rng);
        if (stream.empty())
            continue;
        Bytes back_raw, back;
        std::size_t size = 0;
        const Bytes code = d::encode_deflate(stream, k.replay.window, 2, back_raw, size, raw.size());
        if (code.size() < 3 || size != stream.size() || back_raw != raw || !d::decode_deflate(code, raw, back) || back != stream) {
            std::fprintf(stderr, "deflate coder does not restore long stream %zu (code %zu)\n", i, code.size());
            ++g_failures;
            continue;
        }
        if (((code[0] & dd::kInPieces) != 0) != k.pieces) {
            std::fprintf(stderr, "deflate stream %zu: in pieces %d, replay level %d strategy %d\n", i, (code[0] & dd::kInPieces) != 0,
                         d::deflate_replay(code).level, d::deflate_replay(code).strategy);
            ++g_failures;
        }
        if (!k.pieces) {
            fast_code = code;
            continue;
        }
        // The number of pieces, and the size against one code of the stream.
        std::size_t at = 2;
        std::uint64_t pieces = 0;
        CHECK(d::read_varint(code, at, pieces) && pieces >= 2 && pieces <= raw.size() / dd::kPieceBytes);
        dd::Stream parsed;
        Bytes parsed_raw;
        CHECK(dd::parse(stream, parsed, parsed_raw, raw.size()));
        d::RangeEncoder whole;
        CHECK(dd::code_stream(whole, d::deflate_replay(code), raw, parsed));
        const std::size_t one = whole.finish().size();
        if (code.size() > one + one / 20 + 64 * pieces) {
            std::fprintf(stderr, "deflate stream %zu in %llu pieces costs %zu, in one code %zu\n", i, static_cast<unsigned long long>(pieces), code.size(), one);
            ++g_failures;
        }
        if (k.odds == 0)
            CHECK(code.size() * 100 <= stream.size());
        // A piece that does not start where the code says, a table cut
        // short, a number of pieces that cannot be.
        {
            Bytes bad = code;
            bad[at] ^= 1;  // the first piece's length
            Bytes out;
            CHECK(!d::decode_deflate(bad, raw, out) || out != stream);
            out.clear();
            CHECK(!d::decode_deflate(Bytes(code.begin(), code.begin() + static_cast<std::ptrdiff_t>(at)), raw, out));
            for (const std::uint8_t count : {std::uint8_t{0}, std::uint8_t{1}}) {
                out.clear();
                CHECK(!d::decode_deflate(Bytes{code[0], code[1], count}, raw, out));
            }
            bad = code;
            bad[0] |= 0x80;
            out.clear();
            CHECK(!d::decode_deflate(bad, raw, out));
            // Other decompressed bytes: the code does not fit, or gives another stream.
            Bytes other = raw;
            other[other.size() / 2] ^= 0x55;
            out.clear();
            CHECK(!d::decode_deflate(code, other, out) || out != stream);
        }
        for (int trial = 0; trial < 30; ++trial) {
            Bytes bad = code;
            if (trial % 3 == 0)
                bad.resize(rng() % bad.size());
            else
                for (int n = 0; n < 3; ++n)
                    bad[rng() % (trial % 3 == 1 ? std::min<std::size_t>(bad.size(), 16) : bad.size())] ^= static_cast<std::uint8_t>(1u << (rng() % 8));
            Bytes out;
            (void)d::decode_deflate(bad, raw, out);
        }
    }
    // A fast level cannot be in pieces.
    if (!fast_code.empty()) {
        fast_code[0] |= dd::kInPieces;
        Bytes out;
        CHECK(!d::decode_deflate(fast_code, raw, out));
    }
}

// A PNG file of a drawn picture of `width` by `height` RGB pixels, its rows
// filtered with every filter type in turn and its image data a zlib stream
// of level 6 in one IDAT chunk.
Bytes generated_png(std::uint32_t width, std::uint32_t height, std::uint32_t seed)
{
    namespace pd = flz::detail::png_detail;
    std::mt19937 rng(seed);
    pd::Png png;
    png.width = width;
    png.height = height;
    png.depth = 8;
    png.colour = 2;
    CHECK(pd::set_layout(png));
    Bytes pixels, filters, raw;
    for (std::uint32_t y = 0; y < height; ++y) {
        filters.push_back(static_cast<std::uint8_t>(y % 5));
        for (std::uint32_t x = 0; x < width; ++x) {
            // Slopes, a tile that repeats, and a little noise.
            const std::uint32_t tile = ((x / 8) % 7 == 3 && (y / 8) % 5 == 2) ? 40 : 0, noise = rng() % 16 == 0 ? rng() % 4 : 0;
            pixels.push_back(static_cast<std::uint8_t>((x + 2 * y) / 9 + tile + noise));
            pixels.push_back(static_cast<std::uint8_t>(200 - (x * 3 + y) / 16 + noise));
            pixels.push_back(static_cast<std::uint8_t>((x * y) / 4096 + tile));
        }
    }
    pd::filter(pixels, png, filters, raw);
    Bytes file(pd::kSignature.begin(), pd::kSignature.end());
    const auto chunk = [&](const char* type, const Bytes& body) {
        Bytes c;
        pd::put_be32(c, static_cast<std::uint32_t>(body.size()));
        c.insert(c.end(), type, type + 4);
        c.insert(c.end(), body.begin(), body.end());
        pd::put_be32(c, pd::crc32(0, std::span(c).subspan(4)));
        file.insert(file.end(), c.begin(), c.end());
    };
    Bytes header;
    pd::put_be32(header, width);
    pd::put_be32(header, height);
    header.insert(header.end(), {8, 2, 0, 0, 0});
    chunk("IHDR", header);
    chunk("IDAT", zlib_stream(raw, {6, 8, 15, flz::detail::deflate_detail::kDefault}, 0, rng));
    chunk("IEND", {});
    return file;
}

// Small bands (image_coding.hpp): an image of one to eight million samples
// is coded in up to twelve bands that follow the first, and comes back; the
// bands cost little; a code read with the other choice of bands is refused.
// A PNG file of such an image is coded with small bands and its image data
// in pieces; the archive of it in tests/data unpacks and is made again byte
// for byte.
void test_small_bands(const fs::path& dir)
{
    namespace d = flz::detail;
    CHECK(!d::takes_small_bands({100, 100, 3, 8}));
    CHECK(!d::takes_small_bands({700, 400, 1, 8}));
    CHECK(d::takes_small_bands({800, 600, 3, 8}));
    CHECK(d::takes_small_bands({1400, 1400, 3, 8}));
    CHECK(!d::takes_small_bands({2000, 1500, 3, 8}));
    CHECK(d::image_detail::band_starts({800, 600, 3, 8}, true).size() == 2);
    CHECK(d::image_detail::band_starts({1400, 1400, 3, 8}, true).size() == 11);
    CHECK(d::image_detail::band_starts({1700, 1600, 3, 8}, true).size() == 12);
    CHECK(d::image_detail::band_starts({4000, 3, 1, 8}, true).size() == 1);
    CHECK(d::image_detail::band_starts({1400, 1400, 3, 8}, false).size() == 2);
    std::mt19937 rng(611);
    struct Case {
        d::ImageLayout layout;
        bool network;
    };
    for (const Case& k : {Case{{800, 450, 3, 8}, true}, Case{{1000, 560, 3, 8}, false}, Case{{900, 400, 3, 16}, false}, Case{{1300, 900, 1, 8}, true}}) {
        const d::ImageLayout& layout = k.layout;
        const std::uint32_t top = layout.depth == 16 ? 65535 : 255, scale = layout.depth == 16 ? 97 : 1;
        std::vector<std::uint16_t> samples;
        for (std::uint32_t y = 0; y < layout.height; ++y)
            for (std::uint32_t x = 0; x < layout.width; ++x)
                for (std::uint32_t c = 0; c < layout.channels; ++c) {
                    const std::uint32_t tile = ((x / 8) % 7 == 3 && (y / 8) % 5 == 2) ? 40 : 0;
                    samples.push_back(static_cast<std::uint16_t>((((x * (c + 1) + 2 * y) / 9 + tile + rng() % 6) * scale) & top));
                }
        const Bytes small = d::encode_image(samples, layout, k.network, true), large = d::encode_image(samples, layout, k.network, false);
        std::vector<std::uint16_t> back(samples.size());
        CHECK(d::decode_image(small, layout, back, k.network, true) && back == samples);
        std::fill(back.begin(), back.end(), 0);
        CHECK(d::decode_image(large, layout, back, k.network, false) && back == samples);
        CHECK(!d::decode_image(small, layout, back, k.network, false));
        CHECK(!d::decode_image(large, layout, back, k.network, true));
        std::uint64_t bands = 0;
        std::size_t at = 0;
        CHECK(d::read_varint(small, at, bands) && bands == d::image_detail::band_starts(layout, true).size() && bands >= 2);
        if (small.size() > large.size() + large.size() / 100 + 64) {
            std::fprintf(stderr, "small bands cost %zu bytes, large ones %zu\n", small.size(), large.size());
            ++g_failures;
        }
        for (int trial = 0; trial < 6; ++trial) {
            Bytes bad = small;
            if (trial % 2 == 0)
                bad.resize(rng() % bad.size());
            else
                for (int n = 0; n < 3; ++n)
                    bad[rng() % bad.size()] ^= static_cast<std::uint8_t>(1u << (rng() % 8));
            (void)d::decode_image(bad, layout, back, k.network, true);
        }
    }
    // A PNG file: the flag for small bands in its code, its image data in pieces.
    const Bytes png = generated_png(800, 600, 612);
    const std::vector<d::PngRegion> found = d::find_png_regions(png, {});
    CHECK(found.size() == 1);
    if (found.size() == 1) {
        const std::span<const std::uint8_t> region = std::span(png).subspan(found[0].offset, found[0].size);
        const Bytes code = d::encode_png(region, found[0].header);
        Bytes back(region.size());
        CHECK(!code.empty() && d::decode_png(code, back) && std::equal(back.begin(), back.end(), region.begin()));
        std::size_t at = 0;
        std::uint64_t width = 0, height = 0;
        CHECK(d::read_varint(code, at, width) && d::read_varint(code, at, height) && width == 800 && height == 600);
        if (code.size() > at + 2) {
            CHECK((code[at + 2] & 16) != 0);
            // The same code without the flag names other bands: refused.
            Bytes bad = code;
            bad[at + 2] = static_cast<std::uint8_t>(bad[at + 2] & ~16);
            CHECK(!d::decode_png(bad, back));
            bad[at + 2] |= 32;
            CHECK(!d::decode_png(bad, back));
        }
        for (int trial = 0; trial < 20; ++trial) {
            Bytes bad = code;
            if (trial % 2 == 0)
                bad.resize(rng() % bad.size());
            else
                for (int n = 0; n < 3; ++n)
                    bad[rng() % bad.size()] ^= static_cast<std::uint8_t>(1u << (rng() % 8));
            (void)d::decode_png(bad, back);
        }
    }
    for (const bool byte_codes : {true, false}) {
        flz::CompressOptions options;
        options.byte_codes = byte_codes;
        options.context_model = !byte_codes;
        const Bytes packed = flz::compress(png, options);
        CHECK(flz::decompress(packed) == png);
        CHECK(region_kinds(packed, png.size()) == std::vector<d::CodeKind>{d::CodeKind::kPng});
        CHECK(packed.size() * 2 < png.size());
        if (byte_codes) {
            const Bytes golden = read_file(dir / "png_pieces_m3y.flz");
            CHECK(flz::decompress(golden) == png);
            CHECK(packed == golden);
        }
    }
}

// The bytes with every "%PDF-" changed to "%PDX-": coded with no stream decompressed.
Bytes without_pdf_marker(Bytes v)
{
    for (std::size_t i = 0; i + 5 <= v.size(); ++i)
        if (std::memcmp(&v[i], "%PDF-", 5) == 0)
            v[i + 3] = 'X';
    return v;
}

bool contains(const Bytes& data, std::string_view what)
{
    return std::search(data.begin(), data.end(), what.begin(), what.end()) != data.end();
}

// PDF documents (pdf_coding.hpp). The PDF file of tests/data (written by
// Python's zlib: page content at level 6, a font at level 9, a picture at
// level 1 with a window of 4 KB, metadata whose Adler-32 check is wrong and
// whose "stream" ends with a carriage return alone, and a JPEG image): its four
// Flate streams are decompressed in place, cost a few bytes, and the JPEG
// image of the transformed input is coded by its own model; every coding but
// the classic one packs it smaller than with no stream decompressed, the same
// every time, and it comes back. In a document of streams written by replays,
// some with tokens no replay predicts, streams too small to pay or cut short
// are left as they are, and so are those that decompress into 8 times their
// size or more unless every stream is taken (by context models); so are
// streams across a file start in joined files. Damaged packed documents are
// refused or give some bytes.
void test_pdf_coding(const fs::path& dir)
{
    namespace d = flz::detail;
    namespace dd = flz::detail::deflate_detail;
    std::mt19937 rng(201);
    const Bytes sample = read_file(dir / "pdf_sample.pdf");
    {
        const d::PdfTransform t = d::transform_pdf(sample, {}, SIZE_MAX);
        std::size_t code = 0, other_checks = 0;
        for (const d::PdfStream& s : t.streams) {
            code += s.code.size();
            other_checks += s.own_check ? 0 : 1;
        }
        CHECK(t.streams.size() == 4 && other_checks == 1 && code < 100);
        CHECK(contains(t.transformed, "BT /F1 11 Tf") && contains(t.transformed, "FLZ test document"));
    }
    for (int coding = 1; coding < 4; ++coding) {
        flz::CompressOptions options;
        options.context_model = coding == 1;
        options.byte_codes = coding == 2;
        options.token_cells = coding == 3;
        const Bytes packed = flz::compress(sample, options);
        CHECK(flz::decompress(packed) == sample);
        CHECK(region_kinds(packed, sample.size()) == std::vector<d::CodeKind>{d::CodeKind::kPdf});
        CHECK(flz::compress(sample, options) == packed);
        const std::size_t without = flz::compress(without_pdf_marker(sample), options).size();
        if (packed.size() >= without) {
            std::fprintf(stderr, "PDF coding does not pay%s: %zu vs %zu\n", kCodings[static_cast<std::size_t>(coding)], packed.size(), without);
            ++g_failures;
        }
        // The transformed input, after the tables, has its JPEG image as a region.
        std::vector<d::CodeRegion> regions;
        std::vector<d::PdfEntry> entries;
        std::uint64_t transformed = 0;
        std::size_t at = 9;
        CHECK(d::read_code_regions(packed, at, sample.size(), regions) && d::read_pdf_table(packed, at, sample.size(), transformed, entries) &&
              entries.size() == 4 && at < packed.size() && (packed[at] & 1) != 0);
        if (at < packed.size() && (packed[at] & 1) != 0) {
            std::size_t inner = at + 1;
            regions.clear();
            CHECK(d::read_code_regions(packed, inner, transformed, regions) && regions.size() == 1 && regions[0].kind == d::CodeKind::kJpeg);
        }
    }
    CHECK(flz::decompress(flz::compress(sample)) == sample);
    CHECK(region_kinds(flz::compress(sample), sample.size()).empty());
    // A document of streams written by replays: page content (paths with
    // numbers), a picture with noise, text, a stream too small to pay and
    // zeros, which decompress into many times their size.
    Bytes content;
    for (int i = 0; i < 3000; ++i) {
        std::string line = std::to_string(rng() % 600) + " ";
        line += std::to_string(rng() % 800) + (i % 3 == 0 ? " m\n" : " l\n");
        content.insert(content.end(), line.begin(), line.end());
    }
    Bytes picture;
    for (std::size_t y = 0; y < 120; ++y)
        for (std::size_t x = 0; x < 300; ++x)
            picture.push_back(static_cast<std::uint8_t>((x * 5 + y * 3) / 4 + rng() % 13));
    const Bytes text = generated_text(30000, 202);
    const Bytes tiny = {'q', ' ', '1', ' ', '0', ' ', '0', ' ', '1', ' ', '0', ' ', '0', ' ', 'c', 'm', ' ', 'Q'};
    const Bytes zeros(200000, 0);
    struct Part {
        Bytes stream;
        const char* line_end;
        bool takes;        // a stream the coding takes, its expansion apart
        std::size_t raw;   // the bytes it decompresses into
    };
    std::vector<Part> parts;
    parts.push_back({zlib_stream(content, {6, 8, 15, dd::kDefault}, 0, rng), "\n", true, content.size()});
    parts.push_back({zlib_stream(picture, {9, 9, 15, dd::kDefault}, 20, rng), "\r\n", true, picture.size()});
    parts.push_back({zlib_stream(tiny, {6, 8, 15, dd::kDefault}, 0, rng), "\n", false, tiny.size()});
    parts.push_back({zlib_stream(zeros, {1, 8, 15, dd::kDefault}, 0, rng), "\n", true, zeros.size()});
    parts.push_back({zlib_stream(text, {3, 7, 12, dd::kDefault}, 3, rng), "\r", true, text.size()});
    CHECK(parts[0].raw / parts[0].stream.size() < 8 && parts[1].raw / parts[1].stream.size() < 8 && parts[3].raw / parts[3].stream.size() >= 8);
    Bytes cut = zlib_stream(picture, {6, 8, 15, dd::kDefault}, 0, rng);
    cut.resize(cut.size() - 2);
    Bytes doc;
    const auto add = [&](std::string_view s) { doc.insert(doc.end(), s.begin(), s.end()); };
    add("%PDF-1.7\n%\xE2\xE3\xCF\xD3\n");
    std::vector<std::size_t> offsets;
    for (std::size_t i = 0; i < parts.size(); ++i) {
        add(std::to_string(i + 1) + " 0 obj\n<< /Length " + std::to_string(parts[i].stream.size()) + " /Filter /FlateDecode >>\nstream" +
            parts[i].line_end);
        offsets.push_back(doc.size());
        doc.insert(doc.end(), parts[i].stream.begin(), parts[i].stream.end());
        add("\nendstream\nendobj\n");
    }
    add("9 0 obj\n<< /Length 5000 /Filter /FlateDecode >>\nstream\n");
    doc.insert(doc.end(), cut.begin(), cut.end());
    for (const auto& [ratio, all] : {std::pair{std::size_t{8}, false}, std::pair{SIZE_MAX, true}}) {
        const d::PdfTransform t = d::transform_pdf(doc, {}, ratio);
        std::vector<std::size_t> taken;
        for (const d::PdfStream& s : t.streams)
            taken.push_back(s.offset);
        std::vector<std::size_t> expected;
        for (std::size_t i = 0; i < parts.size(); ++i)
            if (parts[i].takes && (all || parts[i].raw / parts[i].stream.size() < 8))
                expected.push_back(offsets[i]);
        if (taken != expected) {
            std::fprintf(stderr, "PDF streams taken (limit %zu): %zu, expected %zu\n", ratio, taken.size(), expected.size());
            ++g_failures;
        }
    }
    for (int coding = 0; coding < 4; ++coding)
        CHECK(round_trip(doc, flz::kDefaultLevel, coding) == doc);
    // Joined files: text, the document, the sample; then a file start inside
    // the first stream of the document, whose stream is then left as it is.
    Bytes joined = generated_text(5000, 203);
    std::vector<std::uint64_t> starts = {joined.size()};
    joined.insert(joined.end(), doc.begin(), doc.end());
    starts.push_back(joined.size());
    joined.insert(joined.end(), sample.begin(), sample.end());
    for (int inside = 0; inside < 2; ++inside) {
        std::vector<std::uint64_t> s = starts;
        if (inside != 0)
            s.insert(s.begin() + 1, starts[0] + offsets[0] + 100);
        const d::PdfTransform t = d::transform_pdf(joined, s, 8);
        const bool first_taken = std::any_of(t.streams.begin(), t.streams.end(), [&](const d::PdfStream& x) { return x.offset == starts[0] + offsets[0]; });
        CHECK(first_taken == (inside == 0) && t.member_starts.size() == s.size());
        flz::CompressOptions options;
        options.byte_codes = true;
        options.member_starts = s;
        const Bytes packed = flz::compress(joined, options);
        CHECK(flz::decompress(packed) == joined);
        // Damaged packed data: refused or some bytes, never a crash.
        for (int trial = 0; trial < 60; ++trial) {
            Bytes bad = packed;
            if (trial % 3 == 0)
                bad.resize(8 + rng() % (bad.size() - 8));
            for (int n = 0; n < 1 + trial % 3; ++n)
                bad[8 + rng() % std::min<std::size_t>(bad.size() - 8, 400)] ^= static_cast<std::uint8_t>(1u << (rng() % 8));
            try {
                (void)flz::decompress(bad);
            } catch (const flz::Error&) {
            } catch (const std::bad_alloc&) {
            }
        }
    }
}

// A document whose text is drawn as a typesetter draws it: lines of TJ arrays
// whose words are cut into pieces with moves between them and word spaces of
// the line's width, in three fonts, Polish letters written \ddd and
// parentheses written \( \); single strings before Tj; numbers before the
// first and after the last string, a decimal, two strings with nothing
// between them; a binary stream that holds every byte value; and operands
// written in ways the rules of pdf_text_coding.hpp do not write, which stay
// as they are.
Bytes generated_pdf_text(std::size_t lines, std::uint32_t seed)
{
    std::mt19937 rng(seed);
    static constexpr std::array<const char*, 24> kWords{"jesie\xb3", "wie\xbf", "\xbfyto", "ch\xb3op", "pole", "dzie\xf1", "rano", "pod",
                                                       "las", "wiatr", "(cicho)", "dom", "matka", "s\xb3o\xf1""ce", "drog\xea", "ko\xf1",
                                                       "kto", "nad", "gdzie", "jak", "tak", "nie", "si\xea", "wszyscy"};
    const auto string = [](const std::string& s) {
        std::string out = "(";
        for (const unsigned char c : s) {
            if (c >= 128) {
                char octal[8];
                std::snprintf(octal, sizeof octal, "\\%03o", c);
                out += octal;
            } else if (c == '(' || c == ')' || c == '\\') {
                out += '\\';
                out += static_cast<char>(c);
            } else {
                out += static_cast<char>(c);
            }
        }
        return out + ")";
    };
    std::string s = "%PDF-1.3\n1 0 obj << /Length 0 >>\nstream\nBT\n";
    for (std::size_t line = 0; line < lines; ++line) {
        s += "/F" + std::to_string(1 + rng() % 3) + " 10.909 Tf 0 -13.549 Td";
        if (line % 9 == 4) {
            std::string text;
            for (int w = 0; w < 6; ++w)
                text += std::string(kWords[rng() % kWords.size()]) + (w < 5 ? " " : "");
            s += string(text) + (line % 2 ? "Tj\n" : " Tj\n");
            continue;
        }
        const int space = -333 - static_cast<int>(rng() % 40);
        s += "[";
        if (line % 13 == 0)
            s += "-500";
        const int words = 4 + static_cast<int>(rng() % 6);
        for (int w = 0; w < words; ++w) {
            std::string word = kWords[rng() % kWords.size()];
            std::size_t from = 0;
            for (std::size_t k = 1; k < word.size(); ++k)
                if (rng() % 5 == 0) {
                    s += string(word.substr(from, k - from));
                    static constexpr std::array<const char*, 7> kMoves{"-1", "1", "28", "-28", "27", "56", "-12.5"};
                    s += (line % 31 == 7 && k == 2) ? "" : kMoves[rng() % kMoves.size()];
                    from = k;
                }
            s += string(word.substr(from));
            if (w + 1 < words)
                s += std::to_string(space - static_cast<int>(rng() % 2));
        }
        if (line % 17 == 3)
            s += "250";
        s += "]TJ\n";
    }
    s += "[ (left) -5 (alone) ] TJ\n(two\\nlines)Tj\n(\\12)Tj\n[(a)05(b)]TJ\n[(a)+5(b)]TJ\n[(a)-0(b)]TJ\n[(a).5(b)]TJ\n(a(b)c)Tj\n()Tj\n";
    s += "ET\nendstream\nendobj\n2 0 obj << /Length 1024 >>\nstream\n";
    for (int k = 0; k < 1024; ++k)
        s += static_cast<char>(k & 255);
    s += "\nendstream\nendobj\n%%EOF\n";
    return Bytes(s.begin(), s.end());
}

// Documents as a typesetting program makes them, whose numbers between the
// strings follow from the letters' own widths (which the /Widths of the
// document round), kerns, and spaces stretched so that every line but a
// paragraph's last ends at the margin: two positions are followed, and the
// difference is written where it reaches half a thousandth. Two documents:
// the first with its fonts written out, its text in two sizes, dotted lines
// of contents and lines of two pieces in two fonts; the second with its fonts
// inside a stream of objects and other widths under the same names. All in
// 1,024ths of a thousandth of the font size. `exact`: the documents give the
// letters' own widths.
Bytes generated_typeset(std::size_t paragraphs, std::uint32_t seed, bool exact = false)
{
    std::mt19937 rng(seed);
    static constexpr std::array<const char*, 28> kWords{"the", "river", "rises", "slowly", "over", "stones", "and", "every", "winter", "Anna", "waits",
                                                        "for", "boats", "that", "never", "carry", "news", "of", "travellers", "who", "went", "away",
                                                        "tomorrow", "bridge", "is", "a", "quiet", "place"};
    struct Font {
        std::array<std::int64_t, 128> width{}, shown{};  // the letters' own, and as the document gives them
        std::int64_t space = 0;
    };
    const auto make_font = [&](std::int64_t space) {
        Font f;
        f.space = space;
        for (std::size_t c = 33; c < 127; ++c) {
            f.width[c] = (250 + static_cast<std::int64_t>(rng() % 500)) * 1024;
            f.width[c] += static_cast<std::int64_t>(rng() % 1024);
            f.shown[c] = exact ? f.width[c] : (f.width[c] + 512) / 1024 * 1024;
        }
        return f;
    };
    const auto kern = [](char a, char b) -> std::int64_t {
        const auto is = [&](std::string_view pair) { return pair[0] == a && pair[1] == b; };
        return is("ve") || is("wa") || is("ay") ? -28444 : is("bo") || is("ow") ? 28444 : is("An") ? -85333 : 0;
    };
    const auto number = [](std::int64_t v) { return std::to_string(v); };
    // A width as a document writes it, with up to three digits after the point.
    const auto shown = [&](std::int64_t w) {
        std::string digits = number((w % 1024 * 1000 + 512) / 1024);
        return w % 1024 == 0 ? number(w / 1024) : number(w / 1024) + "." + std::string(3 - digits.size(), '0') + digits;
    };
    const auto is_end = [](char c) { return c == '.' || c == '?'; };
    std::string s;
    // The words from `first` to `last` as one array, each space `stretch`
    // wider (in 65,536ths) than its natural width.
    const auto set = [&](const Font& f, const std::vector<std::string>& words, std::size_t first, std::size_t last, std::int64_t stretch) {
        std::int64_t own = 0, reader = 0;
        s += "[(";
        for (std::size_t w = first; w < last; ++w) {
            if (w > first) {
                const char before = words[w - 1].back();
                own += f.space + (is_end(before) ? 113778 : 0) + stretch * (is_end(before) ? 3000 : before == ',' ? 1250 : 1000) / 1000 / 64;
            }
            for (std::size_t k = 0; k < words[w].size(); ++k) {
                const char c = words[w][k];
                if (k > 0)
                    own += kern(words[w][k - 1], c);
                const std::int64_t off = own - reader;
                if (off >= 512 || off <= -512) {
                    const std::int64_t v = off > 0 ? (off + 512) / 1024 : -((512 - off) / 1024);
                    s += ")" + number(-v) + "(";
                    reader += v * 1024;
                }
                s += c;
                own += f.width[static_cast<std::size_t>(c)];
                reader += f.shown[static_cast<std::size_t>(c)];
            }
        }
        s += ")]TJ";
    };
    const auto natural = [&](const Font& f, const std::vector<std::string>& words, std::size_t first, std::size_t last, std::int64_t& shares) {
        std::int64_t length = 0;
        shares = 0;
        for (std::size_t w = first; w < last; ++w) {
            if (w > first) {
                const char before = words[w - 1].back();
                length += f.space + (is_end(before) ? 113778 : 0);
                shares += is_end(before) ? 3000 : before == ',' ? 1250 : 1000;
            }
            for (std::size_t k = 0; k < words[w].size(); ++k)
                length += f.width[static_cast<std::size_t>(words[w][k])] + (k > 0 ? kern(words[w][k - 1], words[w][k]) : 0);
        }
        return length;
    };
    for (int document = 0; document < 2; ++document) {
        const std::array<Font, 2> fonts{make_font(341333), make_font(384000)};
        s += "%PDF-1.5\n";
        const auto widths = [&](const Font& f) {
            std::string all = "[";
            for (std::size_t c = 33; c < 127; ++c)
                all += (c > 33 ? " " : "") + shown(f.shown[c]);
            return all + "]";
        };
        const std::string font_start = "<< /Type /Font /Subtype /Type1 /FirstChar 33 /LastChar 126 /Widths ";
        if (document == 0) {
            s += "1 0 obj\n<< /Font << /F1 2 0 R /F2 3 0 R /F9 77 0 R >> >>\nendobj\n";
            s += "2 0 obj\n" + font_start + "4 0 R >>\nendobj\n3 0 obj\n" + font_start + widths(fonts[1]) + " >>\nendobj\n";
            s += "4 0 obj\n[1 2 3]\nendobj\n4 0 obj\n" + widths(fonts[0]) + "\nendobj\n";
        } else {
            const std::array<std::string, 4> objects{"<< /F1 6 0 R /F2 7 0 R >>", font_start + "8 0 R >>", font_start + "9 0 R >>", widths(fonts[0])};
            std::string index, body;
            for (std::size_t k = 0; k < objects.size(); ++k) {
                index += number(static_cast<std::int64_t>(k + 5)) + " " + number(static_cast<std::int64_t>(body.size())) + " ";
                body += objects[k] + "\n";
            }
            s += "1 0 obj\n<< /Font 5 0 R >>\nendobj\n9 0 obj\n" + widths(fonts[1]) + "\nendobj\n";
            s += "2 0 obj\n<< /Type /ObjStm /N 4 /First " + number(static_cast<std::int64_t>(index.size())) + " >>\nstream\n" + index + body + "endstream\nendobj\n";
        }
        s += "10 0 obj << /Length 0 >>\nstream\nBT\n/F1 10.909 Tf 148.712 707.125 Td ";
        for (int entry = 0; entry < 12; ++entry) {  // the contents
            s += "[(" + std::string(kWords[rng() % kWords.size()]) + ")";
            for (int dot = 0; dot < 20; ++dot)
                s += dot == 0 ? "-" + number(400 + entry * 7) + "(.)" : "-777(.)";
            s += "]TJ 0 -13.549 Td ";
        }
        for (std::size_t paragraph = 0; paragraph < paragraphs; ++paragraph) {
            const Font& f = fonts[paragraph % 5 == 4 ? 1 : 0];
            const std::int64_t margin = (paragraph % 5 == 4 ? std::int64_t{38000} : std::int64_t{31625}) * 1024;
            s += paragraph % 5 == 4 ? "/F2 8.966 Tf " : "/F1 10.909 Tf ";
            std::vector<std::string> words;
            for (std::size_t n = 40 + rng() % 60; n > 0; --n) {
                std::string word = kWords[rng() % kWords.size()];
                const std::uint32_t mark = rng() % 12;
                words.push_back(word + (mark == 0 ? "," : mark == 1 ? "." : ""));
            }
            for (std::size_t first = 0; first < words.size();) {
                std::size_t last = first + 1;
                std::int64_t shares = 0;
                while (last < words.size() && natural(f, words, first, last + 1, shares) <= margin)
                    ++last;
                const std::int64_t left = margin - natural(f, words, first, last, shares);
                set(f, words, first, last, last < words.size() && shares > 0 ? left * 64 * 1000 / shares : 0);
                s += " 0 -13.549 Td ";
                first = last;
            }
            // A line of two pieces: a title and what follows it.
            const std::vector<std::string> title{"Anna", "waits", "for", "news"};
            std::int64_t shares = 0;
            const std::int64_t length = natural(fonts[1], title, 0, title.size(), shares) * 10909 / 1024 / 1000 + 5000;  // in thousandths of a point
            s += "\n/F2 10.909 Tf ";
            set(fonts[1], title, 0, title.size(), 0);
            const std::string decimals = number(length % 1000);
            s += "/F1 10.909 Tf " + number(length / 1000) + "." + std::string(3 - decimals.size(), '0') + decimals + " 0 Td ";
            set(fonts[0], title, 0, title.size(), 0);
            s += " -" + number(length / 1000) + "." + std::string(3 - decimals.size(), '0') + decimals + " -20.5 Td ";
        }
        s += "\nET\nendstream\nendobj\n%%EOF\n";
    }
    return Bytes(s.begin(), s.end());
}

// Text of PDF documents taken out of its drawing operators
// (pdf_text_coding.hpp): the literals are taken and put back exactly, those
// written otherwise stay in the rest, none is taken across the start of a
// joined file; every coding packs the document back exactly, context models
// with the text taken out and smaller than with it in; a document of strings
// with spaces gets no word spaces; the numbers of a typeset document follow
// from its widths and lines (pdf_spacing.hpp) in a fraction of the bytes;
// damaged codes are refused or give some bytes; and reference archives decode.
void test_pdf_text(const fs::path& dir)
{
    namespace d = flz::detail;
    const Bytes sample = generated_pdf_text(1500, 41);
    const auto restored = [](const d::PdfTextTransform& t, std::size_t size) {
        std::vector<std::uint8_t> table;
        d::write_pdf_text_table(table, t);
        d::PdfTextTable read;
        std::size_t at = 0;
        Bytes back(size);
        if (!d::read_pdf_text_table(table, at, size, read) || at != table.size() || !d::restore_pdf_text(read, t.rest, t.text, back))
            return Bytes{};
        return back;
    };
    {
        const d::PdfTextTransform t = d::transform_pdf_text(sample, {});
        CHECK(t.literals > 1400 && t.flags == (d::kPdfTextSpaces | d::kPdfTextOctalHigh));
        const Bytes word{'j', 'e', 's', 'i', 'e', 0xB3};
        CHECK(std::search(t.text.begin(), t.text.end(), word.begin(), word.end()) != t.text.end());
        CHECK(contains(t.text, "(cicho)") && !contains(t.text, "\\263"));
        for (const char* left : {"[ (left) -5 (alone) ] TJ", "(two\\nlines)Tj", "(\\12)Tj", "[(a)05(b)]TJ", "[(a)+5(b)]TJ", "[(a)-0(b)]TJ",
                                 "[(a).5(b)]TJ", "(a(b)c)Tj", "()Tj"})
            CHECK(contains(t.rest, left));
        CHECK(restored(t, sample.size()) == sample);
        // A start of a joined file inside the first literal: it stays, the
        // others are taken, and the start moves into the rest.
        constexpr std::string_view kTd = "Td[";
        const auto first = static_cast<std::uint64_t>(std::search(sample.begin(), sample.end(), kTd.begin(), kTd.end()) - sample.begin()) + 5;
        const d::PdfTextTransform joined = d::transform_pdf_text(sample, {first});
        CHECK(joined.literals + 1 == t.literals && joined.member_starts.size() == 1 && restored(joined, sample.size()) == sample);
        if (joined.member_starts.size() == 1)
            CHECK(joined.member_starts[0] == first);
    }
    // Strings that hold their own spaces: no word spaces are put in.
    {
        std::string s = "%PDF-1.4\nstream\nBT\n";
        for (int line = 0; line < 200; ++line)
            s += "/F1 9 Tf [(Line " + std::to_string(line) + " of the)-120(table, set )-2(with spaces)]TJ\n";
        s += "ET\nendstream\n";
        const Bytes spaced(s.begin(), s.end());
        const d::PdfTextTransform t = d::transform_pdf_text(spaced, {});
        CHECK(t.literals == 200 && (t.flags & d::kPdfTextSpaces) == 0 && restored(t, spaced.size()) == spaced);
    }
    for (int coding = 1; coding < 4; ++coding) {
        flz::CompressOptions options;
        options.context_model = coding == 1;
        options.byte_codes = coding == 2;
        options.token_cells = coding == 3;
        const Bytes packed = flz::compress(sample, options);
        CHECK(flz::decompress(packed) == sample);
        CHECK(flz::compress(sample, options) == packed);
        if (coding == 1) {
            CHECK(region_kinds(packed, sample.size()) == std::vector<d::CodeKind>{d::CodeKind::kPdfText});
            const std::size_t without = flz::compress(without_pdf_marker(sample), options).size();
            if (packed.size() >= without) {
                std::fprintf(stderr, "PDF text does not pay: %zu vs %zu\n", packed.size(), without);
                ++g_failures;
            }
        }
    }
    CHECK(flz::decompress(flz::compress(sample)) == sample);
    // Damaged archives are refused or give some bytes, never more.
    {
        flz::CompressOptions options;
        options.context_model = true;
        const Bytes packed = flz::compress(sample, options);
        std::mt19937 rng(43);
        for (int trial = 0; trial < 60; ++trial) {
            Bytes bad = packed;
            const std::size_t at = 9 + rng() % (bad.size() - 9);
            bad[at] = static_cast<std::uint8_t>(bad[at] ^ (1u << (rng() % 8)));
            try {
                (void)flz::decompress(bad);
            } catch (const flz::Error&) {
            }
        }
    }
    // Numbers that follow from the lines (pdf_spacing.hpp).
    for (const bool exact : {false, true}) {
        const Bytes set = generated_typeset(40, 51, exact);
        const d::PdfTextTransform t = d::transform_pdf_text(set, {});
        CHECK((t.flags & d::kPdfTextFollowed) != 0 && restored(t, set.size()) == set);
        if (t.code.size() * 4 >= t.plain_code.size()) {
            std::fprintf(stderr, "Letter spacing does not follow: %zu vs %zu\n", t.code.size(), t.plain_code.size());
            ++g_failures;
        }
        d::PdfTextTransform plain = t;
        plain.unfollow();
        CHECK((plain.flags & d::kPdfTextFollowed) == 0 && restored(plain, set.size()) == set);
        // The fonts of the document alone: without them the numbers cost more.
        Bytes nameless = set;
        for (std::string_view key : {"/Widths", "/ObjStm"})
            for (auto at = nameless.begin(); (at = std::search(at, nameless.end(), key.begin(), key.end())) != nameless.end();)
                at[1] = 'X';
        const d::PdfTextTransform without = d::transform_pdf_text(nameless, {});
        CHECK(restored(without, nameless.size()) == nameless && without.code.size() > t.code.size());
    }
    // The widths of both ways to write a font, the later of an object written
    // twice; places on the page.
    {
        const Bytes set = generated_typeset(1, 53);
        constexpr std::string_view kStart = "%PDF-";
        const auto second = std::search(set.begin() + 5, set.end(), kStart.begin(), kStart.end());
        const std::array<Bytes, 2> documents{Bytes(set.begin(), second), Bytes(second, set.end())};
        for (const Bytes& document : documents) {
            const std::vector<d::pdf_spacing::FontWidths> fonts = d::pdf_spacing::read_fonts(document);
            CHECK(fonts.size() == 2);
            for (const auto& f : fonts) {
                CHECK(f.width[32] == d::pdf_spacing::FontWidths::kNone && f.width[127] == d::pdf_spacing::FontWidths::kNone);
                for (std::size_t c = 33; c < 127; ++c)
                    CHECK(f.width[c] >= 250 * 1024 && f.width[c] <= 750 * 1024 && f.width[c] % 1024 == 0);
            }
        }
        d::pdf_spacing::PlaceTracker place;
        for (const char c : std::string_view("BT /F8 9.9626 Tf 1 0 0 1 72 -10.5 Tm 5.25 -11.955 Td -.5 0 Td [] TJ "))
            place.feed(static_cast<std::uint8_t>(c));
        CHECK(place.size() == 99626 && place.x() == 76750 && place.y() == -22455);
    }
    {
        // Every coding packs such a document back exactly; held to little
        // time or memory, its numbers are coded as they are or stay.
        const Bytes set = generated_typeset(40, 51);
        flz::CompressOptions options;
        options.context_model = true;
        const Bytes packed = flz::compress(set, options);
        CHECK(flz::decompress(packed) == set && flz::describe(packed).find("letter spacing followed") != std::string::npos);
        CHECK(flz::decompress(flz::compress(set)) == set);
        for (const std::uint32_t time : {300U, 1000U, flz::kNoTimeLimit})
            for (const std::uint64_t memory : {std::uint64_t{0}, std::uint64_t{8} << 20}) {
                flz::CompressOptions held;
                held.xz_speed = true;
                held.time_allowed = time;
                held.memory_allowed = memory;
                CHECK(flz::decompress(flz::compress(set, held)) == set);
            }
        // Damaged codes, texts and widths are refused or give other bytes,
        // never more.
        const d::PdfTextTransform t = d::transform_pdf_text(set, {});
        std::mt19937 rng(59);
        for (int trial = 0; trial < 300; ++trial) {
            d::PdfTextTransform bad = t;
            Bytes& part = trial % 3 == 0 ? bad.code : trial % 3 == 1 ? bad.rest : bad.text;
            for (int k = 0; k < 1 + trial % 7; ++k) {
                const std::size_t at = rng() % (trial % 6 == 1 ? std::min<std::size_t>(part.size(), 4000) : part.size());
                part[at] = static_cast<std::uint8_t>(trial % 2 == 0 ? part[at] ^ (1u << (rng() % 8)) : '0' + rng() % 10);
            }
            (void)restored(bad, set.size());
        }
    }
    {
        // Lines whose arrays change between very large and very small fonts,
        // so that a stretch taken from one to the other has no bounds.
        static constexpr std::array<const char*, 6> kSizes{"99999.9999", "0.0001", "10", "0.01", "5000", "1"};
        std::mt19937 rng(67);
        std::string s = "%PDF-1.4\n";
        for (int line = 0; line < 300; ++line) {
            s += "BT\n";
            for (int part = 0; part < 4; ++part) {
                const std::size_t font = rng() % 3, size = rng() % kSizes.size();
                s += "/F" + std::to_string(font) + " " + kSizes[size] + " Tf [";
                if (part > 0)
                    s += "-" + std::to_string(rng() % 2000);
                for (int word = 0; word < 5; ++word) {
                    if (word > 0)
                        s += rng() % 2 != 0 ? "-30000" : "-334";
                    s += std::string("(ab") + static_cast<char>('a' + rng() % 20) + ")";
                }
                s += "]TJ\n";
            }
            s += "ET\n";
        }
        const Bytes sizes(s.begin(), s.end());
        const d::PdfTextTransform t = d::transform_pdf_text(sizes, {});
        CHECK(t.literals == 1200 && restored(t, sizes.size()) == sizes);
    }
    {
        // A kern and spaces that a few lines have with up to fifteen digits.
        static constexpr std::array<const char*, 6> kOdd{"999999999999999", "-149", "4001", "-999999999999999", "123456789012", "30001"};
        std::mt19937 rng(71);
        std::string s = "%PDF-1.4\n/F1 10 Tf BT\n";
        for (int line = 0; line < 600; ++line) {
            const auto odd = rng() % 80;
            s += "[(w)";
            s += odd < kOdd.size() ? kOdd[odd] : "28";
            s += "(ave)-";
            s += odd == kOdd.size() ? "999999999999999" : std::to_string(330 + rng() % 9);
            s += "(over.)-444(it)-" + std::to_string(330 + rng() % 9) + "(all)]TJ\n";
        }
        s += "ET\n";
        const Bytes kerns(s.begin(), s.end());
        const d::PdfTextTransform t = d::transform_pdf_text(kerns, {});
        CHECK(t.literals == 600 && restored(t, kerns.size()) == kerns);
    }
    const Bytes golden = read_file(dir / "pdf_text_m3x.flz");
    CHECK(flz::decompress(golden) == generated_pdf_text(300, 47));
    CHECK(region_kinds(golden, generated_pdf_text(300, 47).size()) == std::vector<d::CodeKind>{d::CodeKind::kPdfText});
    const Bytes followed = read_file(dir / "pdf_text_followed_m3x.flz");
    CHECK(flz::decompress(followed) == generated_typeset(12, 61));
    CHECK(flz::describe(followed).find("letter spacing followed") != std::string::npos);
}

// A GIF file of `images` pictures (an animation after the first, the second
// marked interlaced) of 16 colours, drawn as a diagram is: flat areas, lines
// and blocks of text-like strokes; `length`: the sub-blocks' length; `early`:
// the table is cleared one code earlier, and the first picture is noise,
// which fills it; with `uneven`, the last picture's sub-blocks are of
// different lengths; with `optimised`, the first picture is written by an
// encoder that takes shorter strings in places; with `drawn`, discs of
// many sizes are drawn over the pictures.
Bytes generated_gif(int images, std::uint32_t seed, int length, bool early, bool uneven = false, bool optimised = false, bool drawn = false)
{
    namespace d = flz::detail;
    std::mt19937 rng(seed);
    Bytes g = {'G', 'I', 'F', '8', '9', 'a', 200, 0, 150, 0, 0xF3, 0, 0};
    for (int c = 0; c < 16; ++c)
        for (int k = 0; k < 3; ++k)
            g.push_back(static_cast<std::uint8_t>((c * 37 + k * 91) & 255));
    for (int image = 0; image < images; ++image) {
        const int w = image == 0 ? 200 : 120, h = image == 0 ? 150 : 90;
        if (image > 0) {
            const Bytes control = {0x21, 0xF9, 4, 0, 10, 0, 0, 0};
            g.insert(g.end(), control.begin(), control.end());
        }
        g.insert(g.end(), {0x2C, 0, 0, 0, 0, static_cast<std::uint8_t>(w), 0, static_cast<std::uint8_t>(h), 0,
                           static_cast<std::uint8_t>(image == 1 ? 0x40 : 0)});
        Bytes px(static_cast<std::size_t>(w * h), static_cast<std::uint8_t>(image % 3));
        for (int y = 0; y < h; ++y)
            for (int x = 0; x < w; ++x) {
                std::uint8_t& v = px[static_cast<std::size_t>(y * w + x)];
                if (early && image == 0)  // noise, which fills the table
                    v = static_cast<std::uint8_t>(rng() % 16);
                else if (y % 20 == 0 || x % 40 == 0)
                    v = 15;
                else if ((y / 6) % 3 == 1 && (x / 3 + y) % 5 < 2 && rng() % 7 != 0)
                    v = static_cast<std::uint8_t>(7 + image);
            }
        for (int k = 0; drawn && k < 300; ++k) {  // discs of any size and colour
            const int cx = static_cast<int>(rng() % 200), cy = static_cast<int>(rng() % 150), size = static_cast<int>(4 + rng() % 200);
            const std::uint8_t colour = static_cast<std::uint8_t>(rng() % 16);
            for (int y = 0; y < h; ++y)
                for (int x = 0; x < w; ++x)
                    if ((x - cx) * (x - cx) + (y - cy) * (y - cy) < size)
                        px[static_cast<std::size_t>(y * w + x)] = colour;
        }
        g.push_back(4);
        // An optimising encoder: at every 97th string a shorter one, and a
        // string with two codes coded by the newer.
        std::vector<d::gif_detail::LzwShort> shorts;
        if (optimised && image == 0)
            for (std::uint32_t step = 50; step < 1500; step += 97)
                shorts.push_back({step, 1});
        const Bytes lzw = d::gif_detail::encode_lzw(px, 4, early, shorts, optimised && image == 0);
        std::size_t at = 0;
        for (int b = 0; at < lzw.size(); ++b) {
            const std::size_t n = std::min<std::size_t>(uneven && image + 1 == images ? 100 + 50 * (b % 3) : static_cast<std::size_t>(length), lzw.size() - at);
            g.push_back(static_cast<std::uint8_t>(n));
            g.insert(g.end(), lzw.begin() + static_cast<std::ptrdiff_t>(at), lzw.begin() + static_cast<std::ptrdiff_t>(at + n));
            at += n;
        }
        g.push_back(0);
    }
    g.push_back(0x3B);
    return g;
}

// SQLite databases (database_coding.hpp), opened into columns and put together
// again. The samples, made up: tables and indexes of every kind SQLite's own
// functions make, with long records, free places and a table without row
// numbers, on pages of 1024 bytes; UTF-16 with a map of pointers and curves of
// floats; and pages of 512 bytes that keep 12 at their ends, 0 and 1 written
// as old versions do.
void test_database_coding(const fs::path& dir)
{
    namespace d = flz::detail;
    namespace b = d::database_detail;
    const auto rebuilt = [](const Bytes& input, const d::DatabaseTransform& t) {
        Bytes table;
        d::write_database_table(table, t);
        std::size_t at = 0;
        std::uint64_t size = 0;
        std::vector<d::DatabaseEntry> read;
        Bytes back(input.size(), 0xAA);
        return d::read_database_table(table, at, input.size(), size, read) && at == table.size() && size == t.transformed.size() &&
               d::restore_databases(read, t.transformed, back) && back == input;
    };
    std::vector<Bytes> samples;
    Bytes joined;
    for (const char* name : {"database_places.db", "database_curves.db", "database_older.db", "database_orders.db"}) {
        samples.push_back(read_file(dir / name));
        const Bytes& file = samples.back();
        const d::DatabaseTransform t = d::transform_databases(file, {});
        CHECK(t.databases.size() == 1 && t.databases[0].size == file.size() && rebuilt(file, t));
        CHECK(t.values > 0 && t.sorted > 0 && t.held > 0 && t.transformed.size() < file.size() * 7 / 10);
        joined.insert(joined.end(), file.begin(), file.end());
    }

    // The order of whole numbers and floats, exact where a float cannot hold the number.
    {
        const auto bits = [](double v) { return std::bit_cast<std::uint64_t>(v); };
        const auto order = [](std::int64_t v, double f) {
            if (f >= 9223372036854775808.0 || f < -9223372036854775808.0)
                return f > 0 ? -1 : 1;
            const auto whole = static_cast<std::int64_t>(f);
            const double rest = f - static_cast<double>(whole);
            return v != whole ? (v < whole ? -1 : 1) : rest > 0 ? -1 : rest < 0 ? 1 : 0;
        };
        constexpr std::int64_t kMost = std::numeric_limits<std::int64_t>::max(), kLeast = std::numeric_limits<std::int64_t>::min();
        std::vector<std::int64_t> whole{0, 1, -1, 2, kMost, kMost - 1, kLeast, kLeast + 1, (std::int64_t{1} << 53) + 1, -(std::int64_t{1} << 53) - 1, std::int64_t{1} << 53};
        std::vector<double> floats{0.0, -0.0, 0.5, -0.5, 1.0, -1.0, 1e300, -1e300, 5e-324, 9223372036854775808.0, -9223372036854775808.0, 9007199254740992.0, 9007199254740994.0,
                                   std::numeric_limits<double>::infinity(), -std::numeric_limits<double>::infinity()};
        std::mt19937_64 rng(81);
        for (int k = 0; k < 300; ++k) {
            whole.push_back(static_cast<std::int64_t>(rng()) >> (rng() % 64));
            floats.push_back(static_cast<double>(whole.back()));
            floats.push_back(std::nextafter(floats.back(), rng() % 2 == 0 ? 1e300 : -1e300));
        }
        bool good = true;
        for (const std::int64_t v : whole)
            for (const double f : floats)
                good = good && b::compare_with_float(v, bits(f)) == order(v, f);
        for (const double x : floats)
            for (const double y : floats)
                good = good && (b::place_of(bits(x)) < b::place_of(bits(y))) == (x < y);
        CHECK(good);
    }

    // What is opened stays an input that can be packed.
    CHECK(d::max_databases_transformed(100) == 4496 && d::max_databases_transformed(flz::kMaxInputSize) == flz::kMaxInputSize);

    // Records of every mix of values, by columns and back: whole numbers small
    // and large, of the types SQLite gives them, old versions gave them or
    // none would; floats in curves; texts of one length, with and without line
    // feeds and zero bytes; rows of different lengths, or without values.
    {
        std::mt19937_64 rng(83);
        int as_records = 0;
        for (int trial = 0; trial < 400; ++trial) {
            const std::size_t columns = trial % 7 == 0 ? 0 : 1 + rng() % 9, count = rng() % (trial % 2 == 0 ? 40 : 200);
            const bool ragged = trial % 5 == 0, old = trial % 3 == 0;
            std::vector<int> mix(columns);
            for (int& m : mix)
                m = static_cast<int>(rng() % 10);
            std::deque<Bytes> held;
            b::Rows rows;
            for (std::size_t r = 0; r < count; ++r) {
                for (std::size_t c = 0; c < (ragged ? rng() % (columns + 1) : columns); ++c) {
                    Bytes& data = held.emplace_back(8);
                    std::uint64_t type = 0;
                    const auto whole = [&](std::int64_t v, bool odd) {
                        type = odd ? 6 : b::type_of(v, old);
                        b::put_whole(data.data(), v, b::length_of(type));
                    };
                    const int m = mix[c] == 9 ? static_cast<int>(rng() % 9) : mix[c];
                    if (m == 1 || (m == 2 && rng() % 2 == 0))
                        whole(static_cast<std::int64_t>(rng() % (rng() % 9 == 0 ? 100 : 96)), false);
                    else if (m == 3)
                        whole(static_cast<std::int64_t>(rng()) >> (rng() % 64), false);
                    else if (m == 4)
                        whole(static_cast<std::int64_t>(rng() % 3), rng() % 4 == 0);
                    else if (m == 5) {
                        type = 7;
                        const std::uint64_t bits = std::bit_cast<std::uint64_t>(static_cast<double>(r * 10 + c) / 8);
                        for (int k = 0; k < 8; ++k)
                            data[static_cast<std::size_t>(k)] = static_cast<std::uint8_t>(bits >> (56 - 8 * k));
                    } else if (m >= 6) {
                        data.resize(m == 6 ? 5 : rng() % 12);
                        for (std::uint8_t& v : data)
                            v = m == 8 ? static_cast<std::uint8_t>(rng()) : static_cast<std::uint8_t>('a' + rng() % 26);
                        if (m == 7 && !data.empty() && rng() % 9 == 0)
                            data[0] = trial % 2 == 0 ? '\n' : 0;
                        type = 12 + 2 * data.size() + (m == 8 ? 0 : 1);
                    }
                    rows.fields.push_back({type, data.data()});
                }
                rows.first.push_back(rows.fields.size());
            }
            b::Streams out;
            // By columns, by records, or whichever a coin says.
            const b::SizeOf coin = [&](b::View v) -> std::uint64_t { return trial % 4 == 1 ? v.size() : trial % 4 == 2 ? ~v.size() : v[0]; };
            const bool records = b::put_rows(out, rows, trial % 4 == 0 ? b::SizeOf{} : coin);
            as_records += records ? 1 : 0;
            b::Readers in{b::Reader(out.side), b::Reader(out.numbers), b::Reader(out.text), b::Reader(out.raw)};
            std::size_t r = 0;
            const bool same = b::get_rows(in, count, rows.fields.size(), [&](std::span<const b::Field> row) {
                const std::span<const b::Field> good = r < rows.size() ? rows[r] : std::span<const b::Field>{};
                ++r;
                return std::equal(row.begin(), row.end(), good.begin(), good.end(), [](const b::Field& x, const b::Field& y) {
                    return x.type == y.type && std::equal(x.data, x.data + b::length_of(x.type), y.data);
                });
            });
            CHECK(same && r == count && in.side.rest().empty() && in.numbers.rest().empty() && in.text.rest().empty() && in.raw.rest().empty());
            b::Readers again{b::Reader(out.side), b::Reader(out.numbers), b::Reader(out.text), b::Reader(out.raw)};
            CHECK(rows.fields.empty() || !b::get_rows(again, count, rows.fields.size() - 1, [](std::span<const b::Field>) { return true; }));  // more than are allowed
        }
        CHECK(as_records > 20 && as_records < 300);
    }

    // Joined files: databases at any place, their starts moved; none across the start of a file.
    {
        const std::string_view words = "between the databases";
        const Bytes between(words.begin(), words.end());
        Bytes input = between;
        std::vector<std::uint64_t> starts{0};
        for (const Bytes& file : samples) {
            starts.push_back(input.size());
            input.insert(input.end(), file.begin(), file.end());
            starts.push_back(input.size());
            input.insert(input.end(), between.begin(), between.end());
        }
        const d::DatabaseTransform t = d::transform_databases(input, starts);
        CHECK(t.databases.size() == samples.size() && rebuilt(input, t) && t.member_starts.size() == starts.size());
        for (std::size_t k = 0; k < starts.size() && k < t.member_starts.size(); ++k)
            if (k % 2 == 0)
                CHECK(std::equal(between.begin(), between.end(), t.transformed.begin() + static_cast<std::ptrdiff_t>(t.member_starts[k])) &&
                      t.member_starts[k] % b::kAlignment == starts[k] % b::kAlignment);
        const std::uint64_t inside = starts[3] + 5000;
        const d::DatabaseTransform cut = d::transform_databases(input, {0, inside});
        CHECK(cut.databases.size() == samples.size() - 1 && cut.member_starts.size() == 2 && rebuilt(input, cut));
        // Databases that do not say how many pages they have end with the last one in use.
        Bytes old;
        for (const Bytes& file : samples) {
            const std::size_t at = old.size();
            old.insert(old.end(), file.begin(), file.end());
            std::fill_n(old.begin() + static_cast<std::ptrdiff_t>(at) + 28, 4, std::uint8_t{0});
        }
        old.insert(old.end(), between.begin(), between.end());
        const d::DatabaseTransform all = d::transform_databases(old, {});
        CHECK(all.databases.size() == samples.size() && rebuilt(old, all));
    }
    // One whose pages stand beside it once more, as in its log, stays as it is:
    // there they would no longer be found again. Two alike are both opened.
    {
        const b::SizeOf size = [](b::View v) { return v.size(); };
        const Bytes& file = samples[0];
        constexpr std::size_t kPage = 1024;
        Bytes log = file;
        for (std::size_t at = kPage; at < file.size(); at += kPage) {
            log.insert(log.end(), 24, std::uint8_t{7});
            log.insert(log.end(), file.begin() + static_cast<std::ptrdiff_t>(at), file.begin() + static_cast<std::ptrdiff_t>(at + kPage));
        }
        CHECK(d::transform_databases(log, {}).databases.size() == 1 && d::transform_databases(log, {}, size).databases.empty());
        Bytes twice = file;
        twice.insert(twice.end(), file.begin(), file.end());
        CHECK(d::transform_databases(twice, {}, size).databases.size() == 2);
        CHECK(b::found_outside(log, {{0, file.size(), kPage}})[0] > 240 && b::found_outside(twice, {{0, file.size(), kPage}, {file.size(), file.size(), kPage}})[1] == 0);
    }
    // What no encoder writes is refused: bits that mean nothing, bytes left
    // over at the end of a stream, other bytes than zeros to fill it up.
    for (const Bytes& file : samples) {
        const d::DatabaseTransform t = d::transform_databases(file, {}, [](b::View v) { return v.size(); });
        CHECK(t.databases.size() == 1 && rebuilt(file, t));
        const d::DatabaseEntry& e = t.databases[0];
        Bytes back(file.size());
        const auto side = static_cast<std::size_t>(e.streams[0]);
        int unseen = 0;
        for (std::size_t at = 0; at < side; at += side > 4000 ? 1 + side / 4000 : 1) {
            Bytes bad = t.transformed;
            bad[at] ^= 64;
            unseen += d::restore_database(bad, e, back) && back == file ? 1 : 0;
        }
        CHECK(unseen == 0);
        std::size_t end = 0;
        for (std::size_t k = 0; k < b::kStreams; ++k) {
            end += static_cast<std::size_t>(e.streams[k]);
            Bytes longer = t.transformed;
            longer.insert(longer.begin() + static_cast<std::ptrdiff_t>(end), k == 3 ? b::kAlignment : 1, std::uint8_t{0});
            d::DatabaseEntry more = e;
            more.streams[k] += k == 3 ? b::kAlignment : 1;
            CHECK(!d::restore_database(longer, more, back));
        }
        Bytes filled = t.transformed;
        filled.push_back(1);
        d::DatabaseEntry more = e;
        ++more.streams[3];
        CHECK(!d::restore_database(filled, more, back));
    }
    // One that was cut short, one whose first page is not a table, headers with nothing behind them.
    {
        const Bytes& file = samples[0];
        CHECK(d::transform_databases(std::span(file).first(file.size() - 1024), {}).databases.empty());
        Bytes other = file;
        other[100] = 7;
        CHECK(d::transform_databases(other, {}).databases.empty());
        Bytes headers;
        for (int k = 0; k < 3000; ++k)
            headers.insert(headers.end(), file.begin(), file.begin() + 100);
        CHECK(d::transform_databases(headers, {}).databases.empty());
        CHECK(d::transform_databases({}, {}).databases.empty() && d::transform_databases(std::span(file).first(100), {}).databases.empty());
    }

    // Every coding opens them, and packs them smaller for it.
    for (int coding = 1; coding < 4; ++coding) {
        flz::CompressOptions options;
        options.context_model = coding == 1;
        options.byte_codes = coding == 2;
        options.token_cells = coding == 3;
        const Bytes packed = flz::compress(joined, options);
        CHECK(flz::decompress(packed) == joined && flz::compress(joined, options) == packed);
        CHECK(region_kinds(packed, joined.size()) == std::vector<d::CodeKind>{d::CodeKind::kDatabases});
        CHECK(flz::describe(packed).find("SQLite databases (4) > ") == 0);
        Bytes plain = joined;
        for (std::size_t i = 0; i + b::kMagic.size() <= plain.size(); ++i)
            if (std::memcmp(&plain[i], b::kMagic.data(), b::kMagic.size()) == 0)
                plain[i] = 'X';
        const std::size_t without = flz::compress(plain, options).size();
        if (packed.size() * 10 >= without * 9) {
            std::fprintf(stderr, "database coding does not pay%s: %zu vs %zu\n", kCodings[static_cast<std::size_t>(coding)], packed.size(), without);
            ++g_failures;
        }
    }
    CHECK(flz::decompress(flz::compress(joined)) == joined);
    // Under limits: opened where the time and the memory reach, and otherwise left as they are.
    {
        flz::CompressOptions options;
        options.xz_speed = true;
        options.time_allowed = 100000;
        const Bytes packed = flz::compress(joined, options);
        CHECK(flz::decompress(packed) == joined);
        CHECK(region_kinds(packed, joined.size()) == std::vector<d::CodeKind>{d::CodeKind::kDatabases});
        options.memory_allowed = std::uint64_t{8} << 20;
        const Bytes small = flz::compress(joined, options);
        CHECK(flz::decompress(small) == joined);
        CHECK(region_kinds(small, joined.size()) != std::vector<d::CodeKind>{d::CodeKind::kDatabases});
    }

    // What no encoder writes: an index of 250 columns that are all the same one,
    // of a table of 20,500 rows, for a file of 256 KiB. Refused before its
    // values are gathered.
    {
        constexpr std::size_t kPage = 4096, kPages = 64, kLeaves = 41, kCells = 500;
        b::Streams s;
        s.raw.assign(samples[0].begin(), samples[0].begin() + b::kHeader);
        b::put16(&s.raw[16], kPage);
        d::write_varint(s.side, 2);
        for (const std::uint8_t kind : {b::kTable, b::kIndex}) {
            s.side.push_back(kind);
            s.side.push_back(1);
            const std::size_t leaves = kind == b::kTable ? kLeaves : 10;
            for (std::size_t p = 0; p <= leaves; ++p) {
                d::write_varint(s.side, p == 0 ? leaves - 1 : kCells);
                d::write_varint(s.numbers, 0);  // the page after the one before
            }
            if (kind == b::kTable) {
                b::put_numbers(s.numbers, std::vector<std::int64_t>(kLeaves * kCells, 0));
                b::put_numbers(s.numbers, std::vector<std::int64_t>(kLeaves - 1, 0));
                s.side.push_back(0);  // by columns
                b::put_marks(s.side, std::vector<std::uint64_t>(kLeaves * kCells, 1));
                s.side.push_back(0);
                b::put_marks(s.side, std::vector<std::uint64_t>(kLeaves * kCells, b::kNothing));
                s.side.insert(s.side.end(), kLeaves * kCells + kLeaves - 1, 0);  // the cells in order
                d::write_varint(s.numbers, 0);  // no gaps
                s.side.push_back(0);
                s.side.insert(s.side.end(), kLeaves + 1, 0);
            } else {
                for (const std::uint8_t v : {1, 0, 0, 250})
                    s.side.push_back(v);
                s.side.insert(s.side.end(), 500, 0);
                for (std::size_t r = 0; r < kLeaves * kCells; ++r)
                    s.side.push_back(r < 10 * kCells + 9);
            }
        }
        const auto restores = [&](const b::Streams& of) {
            d::DatabaseEntry e{0, kPage * kPages, {of.side.size(), of.numbers.size(), of.text.size(), of.raw.size()}};
            Bytes all = of.side;
            for (const Bytes* more : {&of.numbers, &of.text, &of.raw})
                all.insert(all.end(), more->begin(), more->end());
            Bytes file(kPage * kPages);
            return d::restore_database(all, e, file);
        };
        CHECK(!restores(s));
        // The table alone, whose other pages are empty.
        b::Streams table = s;
        table.side.resize(table.side.size() - (2 + 1 + 10 * 2 + 4 + 500 + kLeaves * kCells));
        table.side[0] = 1;
        table.side.push_back(0);
        table.numbers.resize(table.numbers.size() - 11);
        table.raw.resize(table.raw.size() + (kPages - 1 - kLeaves) * kPage);
        CHECK(restores(table));
    }
    // Damaged streams, tables and databases: read or refused, and a damaged
    // database that is opened comes back as it was.
    {
        std::mt19937 rng(82);
        for (const Bytes& file : samples) {
            const d::DatabaseTransform t = d::transform_databases(file, {});
            Bytes table, back(file.size());
            d::write_database_table(table, t);
            for (int trial = 0; trial < 1500; ++trial) {
                Bytes bad = t.transformed;
                for (int k = 0; k <= trial % 3; ++k)
                    bad[rng() % (trial % 2 == 0 ? std::min<std::size_t>(bad.size(), 300) : bad.size())] = static_cast<std::uint8_t>(trial % 5 == 0 ? 255 : rng());
                (void)d::restore_databases(t.databases, bad, back);
                Bytes other = table;
                other[rng() % other.size()] = static_cast<std::uint8_t>(rng());
                std::size_t at = 0;
                std::uint64_t size = 0;
                std::vector<d::DatabaseEntry> entries;
                if (d::read_database_table(other, at, file.size(), size, entries)) {
                    bad = t.transformed;
                    bad.resize(static_cast<std::size_t>(size));
                    (void)d::restore_databases(entries, bad, back);
                }
                Bytes changed = file;
                for (int k = 0; k <= trial % 4; ++k)
                    changed[rng() % (trial % 2 == 0 ? std::size_t{600} : changed.size())] = static_cast<std::uint8_t>(rng());
                const d::DatabaseTransform again = d::transform_databases(changed, {});
                CHECK(again.databases.empty() || rebuilt(changed, again));
            }
        }
    }
    // A table of databases inside another is no packed file of ours.
    {
        flz::CompressOptions options;
        options.byte_codes = true;
        const Bytes packed = flz::compress(samples[2], options);
        d::DatabaseTransform t = d::transform_databases(samples[2], {});
        Bytes nested(8);
        nested.push_back(d::kByteCodes | d::kCodeRegions);
        d::write_code_regions(nested, {d::CodeRegion{0, samples[2].size(), d::CodeKind::kDatabases}});
        d::write_database_table(nested, t);
        const Bytes inner = flz::compress(t.transformed, options);
        Bytes good = nested;
        good.insert(good.end(), inner.begin() + 8, inner.end());
        nested.insert(nested.end(), packed.begin() + 8, packed.end());
        for (Bytes* file : {&good, &nested}) {
            d::store_le32(file->data(), static_cast<std::uint32_t>(samples[2].size()));
            d::store_le32(file->data() + 4, static_cast<std::uint32_t>(file->size() - 8));
        }
        CHECK(flz::decompress(good) == samples[2]);
        bool refused = false;
        try {
            (void)flz::decompress(nested);
        } catch (const flz::Error& e) {
            refused = std::string(e.what()).find("bad table of databases") != std::string::npos;
        }
        CHECK(refused);
    }
    // Archives kept as they were written: every later version reads them.
    for (const char* name : {"databases_m3y.flz", "databases_m4x.flz"}) {
        CHECK(flz::describe(read_file(dir / name)).find("SQLite databases (4) > ") == 0);
        CHECK(flz::decompress(read_file(dir / name)) == joined);
    }
}

// GIF images (gif_coding.hpp): the LZW data of every picture the encoder
// writes again exactly is decompressed in place and written back exactly, in
// files with 255- and 254-byte sub-blocks, a table cleared one code early,
// interlaced and animated pictures; pictures of uneven sub-blocks and those
// across the start of a joined file stay as they are; every coding but the
// classic one packs a file of them smaller than with no picture decompressed,
// and back; damaged archives are refused or give some bytes; a reference
// archive decodes.
void test_gif_coding(const fs::path& dir)
{
    namespace d = flz::detail;
    const auto rebuilt = [](const Bytes& input, const d::GifTransform& t) {
        Bytes table;
        d::write_gif_table(table, t);
        std::size_t at = 0;
        d::GifTable read;
        Bytes back(input.size());
        return d::read_gif_table(table, at, input.size(), read) && at == table.size() && read.transformed == t.transformed.size() && read.apart == 0 &&
               d::restore_gifs(read.entries, t.transformed, back) && back == input;
    };
    Bytes joined;
    for (const auto& [length, early] : {std::pair{255, false}, std::pair{254, true}}) {
        const Bytes gif = generated_gif(3, static_cast<std::uint32_t>(length), length, early);
        const d::GifTransform t = d::transform_gifs(gif, {});
        CHECK(t.pictures.size() == 3 && rebuilt(gif, t));
        if (!t.pictures.empty())
            CHECK(t.pictures[0].pixels == 200 * 150 && t.pictures[0].length == length && (t.pictures[0].flags != 0) == early);
        joined.insert(joined.end(), gif.begin(), gif.end());
    }
    {
        const Bytes gif = generated_gif(3, 9, 255, false, true);
        const d::GifTransform t = d::transform_gifs(gif, {});
        CHECK(t.pictures.size() == 2 && rebuilt(gif, t));
    }
    {
        // An optimising encoder's picture: the places of its shorter strings are kept.
        const Bytes gif = generated_gif(3, 13, 255, false, false, true);
        const d::GifTransform t = d::transform_gifs(gif, {});
        CHECK(t.pictures.size() == 3 && rebuilt(gif, t));
        if (!t.pictures.empty())
            CHECK((t.pictures[0].flags & d::kGifShorts) != 0 && !t.pictures[0].shorts.empty());
        flz::CompressOptions quick;
        quick.byte_codes = true;
        quick.xz_speed = true;
        CHECK(flz::decompress(flz::compress(gif, quick)) == gif);
    }
    {
        // A start of a joined file inside the first picture of the second file.
        const Bytes first = generated_gif(3, 255, 255, false);
        const std::uint64_t inside = first.size() + 900;
        const d::GifTransform t = d::transform_gifs(joined, {first.size(), inside});
        CHECK(t.pictures.size() == 5 && t.member_starts.size() == 2 && rebuilt(joined, t));
    }
    for (int coding = 1; coding < 4; ++coding) {
        flz::CompressOptions options;
        options.context_model = coding == 1;
        options.byte_codes = coding == 2;
        options.token_cells = coding == 3;
        const Bytes packed = flz::compress(joined, options);
        CHECK(flz::decompress(packed) == joined);
        CHECK(region_kinds(packed, joined.size()) == std::vector<d::CodeKind>{d::CodeKind::kGif});
        CHECK(flz::compress(joined, options) == packed);
        Bytes plain = joined;
        for (std::size_t i = 0; i + 4 <= plain.size(); ++i)
            if (std::memcmp(&plain[i], "GIF8", 4) == 0)
                plain[i + 2] = 'X';
        const std::size_t without = flz::compress(plain, options).size();
        if (packed.size() >= without) {
            std::fprintf(stderr, "GIF coding does not pay%s: %zu vs %zu\n", kCodings[static_cast<std::size_t>(coding)], packed.size(), without);
            ++g_failures;
        }
    }
    CHECK(flz::decompress(flz::compress(joined)) == joined);
    {
        flz::CompressOptions options;
        options.context_model = true;
        const Bytes packed = flz::compress(joined, options);
        std::mt19937 rng(61);
        for (int trial = 0; trial < 60; ++trial) {
            Bytes bad = packed;
            const std::size_t at = 9 + rng() % (bad.size() - 9);
            bad[at] = static_cast<std::uint8_t>(bad[at] ^ (1u << (rng() % 8)));
            try {
                (void)flz::decompress(bad);
            } catch (const flz::Error&) {
            }
        }
    }
    CHECK(flz::decompress(read_file(dir / "gif_m3x.flz")) == generated_gif(3, 71, 254, false));
    // The pictures coded apart, with the starts of joined files moved.
    {
        const std::vector<std::uint64_t> starts{0, 700, joined.size() - 3};
        const d::GifTransform t = d::transform_gifs(joined, starts);
        CHECK(t.pictures.size() == 4 && t.member_starts.size() == 3);  // none of those with a start inside
        for (const std::vector<std::uint64_t>& places : {starts, std::vector<std::uint64_t>{0, joined.size() - 3}, starts}) {
            d::GifTransform some = d::transform_gifs(joined, places);
            for (d::GifPicture& g : some.pictures)
                g.flags |= d::kGifApart;
            std::vector<std::uint64_t> moved = some.member_starts;
            const Bytes rest = d::without_pictures(some, moved);
            std::vector<d::PalettePicture> pictures = d::pictures_of(some, rest);
            CHECK(!pictures.empty() && std::none_of(pictures.begin(), pictures.end(), [](const d::PalettePicture& q) { return q.palette.empty(); }));
            some.colours = places.size() == 3;
            some.palette_bits = d::palette_detail::kMinTableBits;
            some.palette_code = d::encode_palette_pictures(pictures, some.palette_bits, some.colours);
            CHECK(moved.size() == places.size() && std::is_sorted(moved.begin(), moved.end()) && moved.front() == 0 && moved.back() == rest.size() - 3);
            Bytes table;
            d::write_gif_table(table, some);
            std::size_t at = 0;
            d::GifTable read;
            CHECK(d::read_gif_table(table, at, joined.size(), read) && at == table.size() && read.apart + rest.size() == some.transformed.size());
            CHECK(read.colours == some.colours);
            Bytes whole(static_cast<std::size_t>(read.apart));
            whole.insert(whole.end(), rest.begin(), rest.end());
            d::put_apart(read, d::decode_apart(read, rest), whole);
            CHECK(whole == some.transformed);
            Bytes back(joined.size());
            CHECK(d::restore_gifs(read.entries, whole, back) && back == joined);
            // Without the bytes that hold the palettes, or with others, it gives some pixels.
            Bytes others = rest;
            for (std::uint8_t& v : others)
                v = static_cast<std::uint8_t>(v ^ 0x5A);
            CHECK(d::decode_apart(read, {}).size() == read.apart && d::decode_apart(read, others).size() == read.apart);
        }
    }
    flz::CompressOptions smallest;
    smallest.context_model = true;
    smallest.level = flz::kMaxLevel;
    const Bytes drawn = generated_gif(3, 5, 255, false, false, false, true), apart = flz::compress(drawn, smallest);
    CHECK(flz::decompress(apart) == drawn && flz::decompress(flz::compress(joined, smallest)) == joined);
    CHECK(flz::describe(apart).find("GIF pictures (3), by the model of pictures, as colours > ") == 0);
    for (const char* name : {"gif_m4x.flz", "gif2_m4x.flz"}) {
        CHECK(flz::describe(read_file(dir / name)).find("GIF pictures (3), by the model of pictures > ") == 0);
        CHECK(flz::decompress(read_file(dir / name)) == generated_gif(3, 71, 254, false, false, false, true));
    }
}

// The coder of pictures alone: flat pictures, noise, all values, pictures a
// pixel wide and of one pixel, the last row short; damaged code gives some
// pixels.
// A page of `lines` lines of made-up letters, some with a halftone below, one
// bit a pixel; `ones`: paper is ones.
Bytes generated_page(std::size_t row, std::size_t lines, std::uint32_t seed, bool ones, bool halftone = false)
{
    std::mt19937 rng(seed);
    std::vector<std::array<std::uint32_t, 24>> letters(20);
    for (auto& letter : letters) {
        letter = {};
        for (int stroke = 0; stroke < 3; ++stroke) {  // a bar or a slope, three pixels wide
            const std::uint32_t from = rng() % 12, slope = rng() % 3;
            for (std::uint32_t y = 0; y < 24; ++y)
                letter[y] |= rng() % 40 == 0 ? 0u : 7u << (from + (slope == 0 ? 0 : slope == 1 ? y / 4 : (23 - y) / 4));
            if (stroke == 0)
                letter[seed % 24] |= 0x3FFFF;
        }
    }
    const std::size_t height = lines * 40 + (halftone ? 64 : 0);
    Bytes page(row * height);
    const auto ink = [&](std::size_t x, std::size_t y) { page[y * row + x / 8] |= static_cast<std::uint8_t>(128 >> (x % 8)); };
    for (std::size_t line = 0; line < lines; ++line)
        for (std::size_t x = 40; x + 70 < row * 8; x += 22) {
            const std::uint32_t which = rng() % 26;
            for (std::size_t y = 0; y < 24 && which < letters.size(); ++y)
                for (std::size_t k = 0; k < 24; ++k)
                    if ((letters[which][y] >> k & 1) != 0)
                        ink(x + k, line * 40 + 8 + y);
        }
    if (halftone)
        for (std::size_t y = height - 64; y < height; ++y)
            for (std::size_t x = 40; x + 40 < row * 8; ++x)
                if (((x + y) % 6 < 3 && (x + 5 * y) % 6 < 3) != (rng() % 50 == 0))
                    ink(x, y);
    if (ones)
        for (std::uint8_t& b : page)
            b = static_cast<std::uint8_t>(~b);
    return page;
}

// A picture in the fax code of T.6 as a PDF document holds it.
Bytes fax_in_pdf(const Bytes& page, std::size_t row, const std::string& more, flz::detail::FaxForm form = {})
{
    form.columns = static_cast<std::uint32_t>(row * 8);
    const Bytes code = flz::detail::write_fax(form, page.data(), page.size() / row);
    const std::string head = "%PDF-1.4\n7 0 obj\n<</Type/XObject/Width 9 0 R/Filter/CCITTFaxDecode/DecodeParms<</Columns " + std::to_string(row * 8) + "/K -1" + more + ">>/Length " +
                             std::to_string(code.size()) + ">>stream\r\n",
                      tail = "\nendstream\nendobj\n";
    Bytes out(head.begin(), head.end());
    out.insert(out.end(), code.begin(), code.end());
    out.insert(out.end(), tail.begin(), tail.end());
    return out;
}

Bytes fax_in_tiff(const Bytes& page, std::size_t row, std::size_t strips, bool little, bool reversed);

// The fax code of T.6 (fax_coding.hpp): pictures of many widths written and
// read again in every form, places coded another way than T.6 says, damaged
// codes, which end the picture and are written as they were, and the places of
// codes in PDF documents and TIFF files.
void test_fax_coding()
{
    namespace d = flz::detail;
    std::mt19937 rng(31);
    const auto read = [](const Bytes& code, d::FaxForm form) {
        form.end_mark = false;
        form.last = 0;
        form.others.clear();
        return d::read_fax(code, form, SIZE_MAX);
    };
    for (int trial = 0; trial < 400; ++trial) {
        d::FaxForm form;
        form.columns = trial % 4 == 0 ? 1 + rng() % 20 : 1 + rng() % 6000;
        form.aligned = rng() % 3 == 0;
        form.reversed = rng() % 3 == 0;
        form.end_mark = trial % 2 == 0;
        const std::size_t row = (form.columns + 7) / 8, rows = 1 + rng() % 30;
        Bytes pixels(row * rows);
        const std::uint32_t how = rng() % 4;
        for (std::uint8_t& b : pixels) {
            const std::uint32_t any = rng();
            b = static_cast<std::uint8_t>(how == 0 ? any : how == 1 ? (any % 11 == 0 ? any >> 8 : 0) : how == 2 ? 255 : any % 3 == 0 ? 0 : 15);
        }
        for (std::size_t y = 1; y < rows; ++y)  // some rows like the one above
            if (rng() % 2 == 0)
                std::copy_n(pixels.begin() + static_cast<std::ptrdiff_t>((y - 1) * row), row, pixels.begin() + static_cast<std::ptrdiff_t>(y * row));
        if (form.columns % 8 != 0)
            for (std::size_t y = 0; y < rows; ++y)
                pixels[y * row + row - 1] &= static_cast<std::uint8_t>(0xFF00 >> (form.columns % 8));
        const Bytes code = d::write_fax(form, pixels.data(), rows);
        const d::FaxPicture p = read(code, form);
        CHECK(p.rows >= rows && std::equal(pixels.begin(), pixels.end(), p.pixels.begin()));
        CHECK(!form.end_mark || (p.rows == rows && p.form.end_mark && p.bytes == code.size()));
        CHECK(d::write_fax(p.form, p.pixels.data(), p.rows) == Bytes(code.begin(), code.begin() + static_cast<std::ptrdiff_t>(p.bytes)));
        // One place coded another way.
        d::FaxForm other = form;
        other.others = {rng() % 40 * 2 + rng() % 2};
        if (const Bytes different = d::write_fax(other, pixels.data(), rows); !different.empty() && different != code && form.end_mark) {
            const d::FaxPicture q = read(different, form);
            CHECK(q.rows == rows && q.pixels == pixels && q.form.others == other.others && d::write_fax(q.form, q.pixels.data(), q.rows) == different);
        }
        Bytes bad = code;
        bad[rng() % bad.size()] ^= static_cast<std::uint8_t>(1u << rng() % 8);
        const d::FaxPicture q = read(bad, form);
        CHECK(q.bytes <= bad.size() && d::write_fax(q.form, q.pixels.data(), q.rows) == Bytes(bad.begin(), bad.begin() + static_cast<std::ptrdiff_t>(q.bytes)));
    }
    // A code made by hand from the tables of T.4 and T.6: 16 white pixels (1);
    // five white, three black, then white (001 1100 10, 1); the end mark.
    {
        const Bytes code{0x9C, 0xA0, 0x02, 0x00, 0x20};
        d::FaxForm form;
        form.columns = 16;
        const d::FaxPicture p = read(code, form);
        CHECK(p.rows == 2 && (p.pixels == Bytes{0, 0, 7, 0}) && p.form.end_mark && p.bytes == code.size());
        form.end_mark = true;
        CHECK(d::write_fax(form, p.pixels.data(), 2) == code);
    }
    const Bytes page = generated_page(40, 6, 33, false);
    const auto found = [](const Bytes& in) { return d::find_faxes(in, 0, in.size()); };
    const Bytes document = fax_in_pdf(page, 40, "/EncodedByteAlign true", {0, true});
    CHECK(found(document).size() == 1 && found(document)[0].form.columns == 320 && found(document)[0].form.aligned);
    CHECK(found(fax_in_pdf(page, 40, "/BlackIs1 true")).size() == 1);
    const auto places = d::find_fax_bitmaps(document, {});
    CHECK(places.size() == 1 && places[0].row == 40 && places[0].rows >= 240);
    CHECK(d::find_fax_bitmaps(document, {document.size() / 2}).empty() || d::find_fax_bitmaps(document, {document.size() / 2})[0].begin + d::find_fax_bitmaps(document, {document.size() / 2})[0].fax_bytes <= document.size() / 2);

    // A TIFF file whose directory names itself as the next one, with as many
    // strips as the file could have: they are read a few times, not thousands.
    {
        Bytes loop{'I', 'I', 42, 0, 8, 0, 0, 0, 4, 0};
        constexpr std::uint32_t kStrips = 8000, kList = 10 + 4 * 12 + 4;
        for (const auto& [tag, count, value] : {std::array<std::uint32_t, 3>{256, 1, 800}, {259, 1, 4}, {273, kStrips, kList}, {279, kStrips, kList}}) {
            append(loop, tag | 4 << 16, 4);
            append(loop, count, 4);
            append(loop, value, 4);
        }
        append(loop, 8, 4);
        for (std::uint32_t k = 0; k < kStrips; ++k)
            append(loop, 100 + k, 4);
        std::vector<d::FaxPlace> strips;
        d::fax_detail::find_tiff_faxes(loop, 0, loop.size(), strips);
        CHECK(strips.size() >= kStrips && strips.size() <= loop.size());
        const Bytes tiff = fax_in_tiff(generated_page(90, 10, 44, false), 90, 4, true, false);
        strips.clear();
        d::fax_detail::find_tiff_faxes(tiff, 0, tiff.size(), strips);
        CHECK(strips.size() == 4);
    }

    // Blank pages of nearly 8 MiB in 1 KiB of code each: only so many as the limit for the input allows, on both sides.
    const Bytes blank(3000, 0xFF);
    d::bitmap_detail::Bitmap sheet;
    sheet.row = 1024;
    sheet.rows = 8000;
    sheet.fax_bytes = 1024;
    sheet.fax.columns = 8192;
    std::vector<d::bitmap_detail::Bitmap> pages(3, sheet);
    for (std::size_t k = 0; k < pages.size(); ++k)
        pages[k].begin = k * 1024;
    const auto written = [](const std::vector<d::bitmap_detail::Bitmap>& pictures) {
        d::BitmapTransform t;
        t.pictures = pictures;
        t.codes.resize(d::bitmap_detail::sheets_of(pictures).size());
        Bytes out;
        d::write_bitmap_table(out, t, 1);
        return out;
    };
    const auto taken = [](const Bytes& table, std::uint64_t size) {
        std::size_t at = 0;
        d::BitmapTable t;
        return d::read_bitmap_table(table, at, size, t);
    };
    const Bytes three = written(pages);
    CHECK(!taken(three, 3 * 1024) && taken(three, 1 << 20));
    d::bound_faxes(pages, 3 * 1024);
    CHECK(pages.size() == 2 && taken(written(pages), 3 * 1024));
}

// A TIFF file with a picture in strips of the compression 4, in either order of bytes.
Bytes fax_in_tiff(const Bytes& page, std::size_t row, std::size_t strips, bool little, bool reversed)
{
    Bytes out;
    const auto put = [&](std::uint32_t v, std::size_t bytes) {
        for (std::size_t k = 0; k < bytes; ++k)
            out.push_back(static_cast<std::uint8_t>(v >> 8 * (little ? k : bytes - 1 - k)));
    };
    const std::size_t rows = page.size() / row, each = (rows + strips - 1) / strips;
    flz::detail::FaxForm form;
    form.columns = static_cast<std::uint32_t>(row * 8);
    form.reversed = reversed;
    form.end_mark = true;
    std::vector<Bytes> codes;
    std::size_t size = 8;
    for (std::size_t y = 0; y < rows; y += each) {
        codes.push_back(flz::detail::write_fax(form, page.data() + y * row, std::min(each, rows - y)));
        size += codes.back().size();
    }
    out = little ? Bytes{'I', 'I', 42, 0} : Bytes{'M', 'M', 0, 42};
    put(static_cast<std::uint32_t>(size + 8 * codes.size()), 4);
    for (const Bytes& c : codes)
        out.insert(out.end(), c.begin(), c.end());
    for (std::size_t k = 0, at = 8; k < codes.size(); at += codes[k++].size())
        put(static_cast<std::uint32_t>(at), 4);
    for (const Bytes& c : codes)
        put(static_cast<std::uint32_t>(c.size()), 4);
    const std::uint32_t count = static_cast<std::uint32_t>(codes.size()), lists = static_cast<std::uint32_t>(size);
    put(6, 2);
    const auto entry = [&](std::uint32_t tag, std::uint32_t n, std::uint32_t value) {
        put(tag, 2);
        put(4, 2);
        put(n, 4);
        put(value, 4);
    };
    entry(256, 1, form.columns);
    entry(257, 1, static_cast<std::uint32_t>(rows));
    entry(259, 1, 4);
    entry(266, 1, reversed ? 2 : 1);
    entry(273, count, count == 1 ? 8 : lists);
    entry(279, count, count == 1 ? static_cast<std::uint32_t>(codes[0].size()) : lists + 4 * count);
    put(0, 4);
    return out;
}

// Black-and-white pictures (bitmap_coding.hpp): found where they lie by their
// bytes alone, or in the fax code of PDF documents and TIFF files, taken out,
// coded, and put back.
void test_bitmap_coding(const fs::path& dir)
{
    namespace d = flz::detail;
    const auto text = [](std::size_t size, std::uint32_t seed) {
        std::mt19937 rng(seed);
        Bytes t;
        while (t.size() < size) {
            const std::uint32_t number = rng() % 500, end = rng() % 9;  // in this order with every compiler
            for (const char c : "word" + std::to_string(number) + (end == 0 ? "\n" : " "))
                t.push_back(static_cast<std::uint8_t>(c));
        }
        t.resize(size);
        return t;
    };
    const auto joined = [](std::initializer_list<Bytes> parts) {
        Bytes all;
        for (const Bytes& p : parts)
            all.insert(all.end(), p.begin(), p.end());
        return all;
    };
    const auto rebuilt = [](const Bytes& input, const d::BitmapTransform& t) {
        Bytes table;
        d::write_bitmap_table(table, t, 2);
        for (std::size_t cut = 0; cut < table.size(); cut += table.size() < 200 ? 1 : 97) {
            d::BitmapTable part;
            std::size_t at = 0;
            CHECK(!d::read_bitmap_table(std::span(table).first(cut), at, input.size(), part));
        }
        d::BitmapTable read;
        std::size_t at = 0;
        Bytes back(input.size());
        if (!d::read_bitmap_table(table, at, input.size(), read) || at != table.size() || read.rest_size != t.rest.size())
            return false;
        return d::put_bitmaps(read, back) && d::put_around_bitmaps(read, t.rest, back) && back == input;
    };
    // Small pictures between text, after stretches that look like a part of one
    // block by block and have no rows: the search must not pass over them.
    {
        std::mt19937 rng(8);
        Bytes smooth;  // bytes with one or two changes from bit to bit
        for (unsigned v = 1; v < 255; ++v)
            if (std::popcount((v ^ v >> 1) & 127) <= 2)
                smooth.push_back(static_cast<std::uint8_t>(v));
        const auto rowless = [&] {
            Bytes b(12288);
            for (auto& v : b)
                v = rng() % 5 < 2 ? std::uint8_t{0} : smooth[rng() % smooth.size()];
            return b;
        };
        const Bytes page = generated_page(50, 12, 9, false), between = text(30000, 7);
        Bytes input;
        std::vector<std::size_t> starts;
        for (int k = 0; k < 6; ++k)
            input = joined({input, rowless(), between});
        for (int k = 0; k < 3; ++k) {
            starts.push_back(input.size());
            input = joined({input, page, between, rowless(), between});
        }
        const auto pictures = d::find_bitmaps(input, {});
        for (const std::size_t start : starts)
            CHECK(std::any_of(pictures.begin(), pictures.end(), [&](const auto& p) {
                return p.row == 50 && p.begin < start + page.size() / 4 && p.begin + p.bytes() > start + page.size() * 3 / 4;
            }));
    }
    flz::CompressOptions slowest;
    slowest.context_model = true;
    slowest.level = flz::kMaxLevel;
    // Rows of an even and of an odd number of bytes, paper zeros and ones, by itself and after a header.
    for (const auto& [row, ones, halftone] : {std::tuple{std::size_t{100}, false, false}, std::tuple{std::size_t{77}, true, false}, std::tuple{std::size_t{130}, false, true}}) {
        const Bytes page = generated_page(row, 14, static_cast<std::uint32_t>(row), ones, halftone);
        for (const std::size_t before : {std::size_t{0}, std::size_t{4000}, std::size_t{10001}}) {
            const Bytes input = before == 0 ? page : joined({text(before, 3), page, text(7000, 4)});
            d::BitmapTransform t;
            t.pictures = d::find_bitmaps(input, {});
            CHECK(t.pictures.size() == 1);
            if (t.pictures.size() != 1)
                continue;
            const auto& p = t.pictures[0];
            CHECK(p.row == row);
            CHECK(p.begin + 2 * row >= before && p.begin <= before + 2 * row && p.bytes() + 5 * row >= page.size() && p.bytes() <= page.size() + 20 * row);
            d::take_bitmaps(input, {}, 1, t);
            CHECK(t.pictures[0].ones == ones);
            CHECK(rebuilt(input, t));
        }
    }
    const Bytes first = generated_page(100, 12, 5, false), second = generated_page(150, 9, 6, true, true);
    const Bytes both = joined({text(5000, 7), first, text(9000, 8), second, text(3000, 9)});
    {
        // Two pictures with other rows and little between them, also where three rows of one are two of the other.
        const auto pictures = d::find_bitmaps(both, {});
        CHECK(pictures.size() == 2 && pictures[0].row == 100 && pictures[1].row == 150);
    }
    {
        // Two files, the border inside the first picture: no picture reaches across it.
        const std::uint64_t border = 5000 + 100 * 200;
        d::BitmapTransform t;
        t.pictures = d::find_bitmaps(both, {border});
        CHECK(!t.pictures.empty());
        for (const auto& p : t.pictures)
            CHECK(p.begin >= border || p.begin + p.bytes() <= border);
        d::take_bitmaps(both, {border}, 4, t);
        CHECK(t.member_starts.size() == 1 && t.member_starts[0] < border && rebuilt(both, t));
    }
    // Nothing in text, in random bytes, or in an input of zeros.
    {
        std::mt19937 rng(11);
        Bytes noise(60000);
        for (std::uint8_t& b : noise)
            b = static_cast<std::uint8_t>(rng());
        CHECK(d::find_bitmaps(text(60000, 12), {}).empty() && d::find_bitmaps(noise, {}).empty() && d::find_bitmaps(Bytes(60000), {}).empty() && d::find_bitmaps(Bytes(100), {}).empty());
    }
    // Pictures of every small size, of anything.
    {
        std::mt19937 rng(13);
        for (const std::size_t row : {8, 9, 15, 16, 31})
            for (const std::size_t rows : {1, 2, 3, 40})
                for (int what = 0; what < 4; ++what) {
                    d::bitmap_detail::Bitmap b;
                    b.row = row;
                    b.rows = rows;
                    Bytes in(row * rows), out(row * rows);
                    for (std::uint8_t& v : in)
                        v = what == 0 ? 0 : what == 1 ? 255 : what == 2 ? static_cast<std::uint8_t>(rng()) : static_cast<std::uint8_t>(rng() % 9 == 0 ? rng() : 0);
                    d::bitmap_detail::look_at(b, in.data());
                    d::bitmap_detail::decode_bitmap(b, d::bitmap_detail::encode_bitmap(b, in.data()), out.data());
                    CHECK(in == out);
                    // Any code unpacks to some picture.
                    Bytes any(50);
                    for (std::uint8_t& v : any)
                        v = static_cast<std::uint8_t>(rng());
                    d::bitmap_detail::decode_bitmap(b, any, out.data());
                }
    }
    const Bytes packed = flz::compress(both, slowest);
    CHECK(flz::decompress(packed) == both);
    CHECK(region_kinds(packed, both.size()) == std::vector<d::CodeKind>{d::CodeKind::kBitmaps});
    CHECK(flz::compress(both, slowest) == packed);
    CHECK(flz::describe(packed).find("black-and-white pictures") != std::string::npos);
    // By itself, and by codings that unpack faster, which leave the pictures alone.
    const Bytes alone = flz::compress(first, slowest);
    CHECK(flz::decompress(alone) == first && alone.size() * 5 < flz::compress(first).size() * 3);
    CHECK(flz::decompress(flz::compress(both)) == both);
    // Pages of a document in the fax code make a sheet, strips of a TIFF file, too.
    {
        const Bytes pages = joined({text(3000, 41), fax_in_pdf(generated_page(80, 8, 42, false), 80, ""), fax_in_pdf(generated_page(80, 8, 42, false), 80, "/EncodedByteAlign true", {0, true}),
                                    fax_in_pdf(generated_page(60, 8, 43, false), 60, "")});
        d::BitmapTransform t;
        t.pictures = d::find_fax_bitmaps(pages, {});
        d::join_bitmaps(t.pictures);
        CHECK(t.pictures.size() == 3 && t.pictures[1].follows && !t.pictures[2].follows);
        d::take_bitmaps(pages, {}, 2, t);
        CHECK(t.codes.size() == 2 && rebuilt(pages, t));
        const Bytes small = flz::compress(pages, slowest);
        CHECK(flz::decompress(small) == pages && flz::describe(small).find("fax code opened") != std::string::npos);
        for (const auto& [strips, little, reversed] : {std::tuple{std::size_t{1}, true, false}, std::tuple{std::size_t{5}, true, true}, std::tuple{std::size_t{5}, false, false}}) {
            const Bytes tiff = fax_in_tiff(generated_page(90, 10, 44, false), 90, strips, little, reversed);
            d::BitmapTransform u;
            u.pictures = d::find_fax_bitmaps(tiff, {});
            d::join_bitmaps(u.pictures);
            CHECK(u.pictures.size() == strips && std::count_if(u.pictures.begin(), u.pictures.end(), [](const auto& p) { return p.follows; }) == static_cast<std::ptrdiff_t>(strips - 1));
            d::take_bitmaps(tiff, {}, 1, u);
            CHECK(u.codes.size() == 1 && rebuilt(tiff, u));
        }
    }
    // The golden file: a page and one with a halftone, between text, and two in a fax code.
    {
        const Bytes input = joined({text(3000, 21), generated_page(64, 5, 22, false), text(5000, 23), generated_page(40, 5, 24, true, true), text(2000, 25), fax_in_pdf(generated_page(50, 6, 26, false), 50, ""), fax_in_pdf(generated_page(50, 5, 26, false, true), 50, "")});
        const Bytes golden = read_file(dir / "bitmaps_m4x.flz");
        CHECK(flz::decompress(golden) == input);
        CHECK(flz::compress(input, slowest) == golden);
        CHECK(region_kinds(golden, input.size()) == std::vector<d::CodeKind>{d::CodeKind::kBitmaps});
        CHECK(d::find_bitmaps(input, {}).size() == 2 && d::find_fax_bitmaps(input, {}).size() == 2);
    }
    // Under limits.
    for (const auto& [time, memory, taken] : {std::tuple{200000u, std::uint64_t{0}, true}, std::tuple{200u, std::uint64_t{0}, false}, std::tuple{200000u, std::uint64_t{256} << 20, true},
                                              std::tuple{200000u, std::uint64_t{8} << 20, false}, std::tuple{flz::kNoTimeLimit, std::uint64_t{0}, true}}) {
        flz::CompressOptions options;
        options.byte_codes = true;
        options.xz_speed = true;
        options.level = flz::kMaxLevel;
        options.time_allowed = time;
        options.memory_allowed = memory;
        const Bytes limited = flz::compress(both, options);
        CHECK(flz::decompress(limited) == both);
        const auto kinds = region_kinds(limited, both.size());
        CHECK((kinds == std::vector<d::CodeKind>{d::CodeKind::kBitmaps}) == taken);
    }
    // Damage is told, or changes the data; it never does harm.
    std::mt19937 rng(17);
    for (int trial = 0; trial < 60; ++trial) {
        Bytes bad = packed;
        // Half of them in the tables at the start.
        const std::size_t at = 9 + rng() % ((trial % 2 == 0 ? std::min<std::size_t>(bad.size(), 60) : bad.size()) - 9);
        bad[at] = static_cast<std::uint8_t>(bad[at] ^ (1u << (rng() % 8)));
        try {
            CHECK(flz::decompress(bad) != both);
        } catch (const flz::Error&) {
        }
    }
    for (std::size_t size = 0; size < packed.size(); size += 1 + packed.size() / 40) {
        bool told = false;
        try {
            (void)flz::decompress(std::span(packed).first(size));
        } catch (const flz::Error&) {
            told = true;
        }
        CHECK(told);
    }
}

void test_palette_coding()
{
    namespace d = flz::detail;
    std::mt19937 rng(79);
    struct Shape {
        std::size_t width, pixels;
        unsigned values;
    };
    std::vector<Bytes> pixels;
    std::vector<std::size_t> widths;
    for (const Shape& s : {Shape{100, 9950, 4}, Shape{1, 300, 256}, Shape{64, 64 * 64, 256}, Shape{5, 1, 256}, Shape{300, 299, 2}, Shape{100, 10000, 4}}) {
        Bytes p(s.pixels);
        for (std::size_t i = 0; i < p.size(); ++i)
            p[i] = static_cast<std::uint8_t>(i % s.width > 0 && rng() % 8 != 0 ? p[i - 1] : i >= s.width && rng() % 2 != 0 ? p[i - s.width] : rng() % s.values);
        pixels.push_back(p);
        widths.push_back(s.width);
    }
    // Palettes of all lengths: none, some colours, all, with colours twice, and with half a colour at the end.
    std::vector<Bytes> palettes;
    for (const std::size_t size : {std::size_t{12}, std::size_t{768}, std::size_t{100}, std::size_t{0}, std::size_t{6}, std::size_t{12}}) {
        Bytes p(size);
        for (std::size_t i = 0; i < size; ++i)
            p[i] = i >= 30 && i % 5 == 0 ? p[i - 30] : static_cast<std::uint8_t>(rng());
        palettes.push_back(p);
    }
    palettes[5] = palettes[0];
    const auto as_pictures = [&](std::vector<Bytes>& from) {
        std::vector<d::PalettePicture> pictures;
        for (std::size_t i = 0; i < from.size(); ++i)
            pictures.push_back({from[i], widths[i], palettes[i]});
        return pictures;
    };
    for (const auto& [bits, colours] : {std::pair{d::palette_detail::kMinTableBits, false}, std::pair{13, false}, std::pair{d::palette_detail::kMinTableBits, true}, std::pair{13, true}}) {
        std::vector<Bytes> from = pixels, back = pixels;
        const Bytes code = d::encode_palette_pictures(as_pictures(from), bits, colours);
        CHECK(from == pixels);
        for (Bytes& b : back)
            std::fill(b.begin(), b.end(), std::uint8_t{0});
        d::decode_palette_pictures(code, as_pictures(back), bits, colours, true);
        CHECK(back == pixels);
        for (int trial = 0; trial < 20; ++trial) {
            Bytes bad = code;
            bad[rng() % bad.size()] ^= static_cast<std::uint8_t>(1u << rng() % 8);
            if (trial % 4 == 0)
                bad.resize(rng() % bad.size());
            d::decode_palette_pictures(bad, as_pictures(back), bits, colours, trial % 5 != 0);
        }
    }
}

// The description of a container (flz::describe): the coding, each
// transform with what it took, the word code's version; an empty container,
// one cut short and damaged ones are described without unpacking or
// throwing.
void test_describe(const fs::path& dir)
{
    const auto has = [](const std::string& s, std::string_view what) {
        if (s.find(what) == std::string::npos) {
            std::fprintf(stderr, "description \"%s\" lacks \"%s\"\n", s.c_str(), std::string(what).c_str());
            ++g_failures;
        }
    };
    flz::CompressOptions words;
    words.context_model = true;
    words.level = flz::kMaxLevel;
    has(flz::describe(flz::compress(generated_prose(300000, 31, true), words)), "words, version");
    flz::CompressOptions models;
    models.context_model = true;
    Bytes gifs = generated_gif(3, 255, 255, false);
    has(flz::describe(flz::compress(gifs, models)), "GIF pictures (3) > ");
    has(flz::describe(flz::compress(read_file(dir / "database_places.db"), models)), "SQLite databases (1) > ");
    has(flz::describe(flz::compress(generated_pdf_text(1500, 41), models)), "PDF text (");
    flz::CompressOptions cells;
    cells.token_cells = true;
    has(flz::describe(flz::compress(generated_text(400000, 7), cells)), "token cells");
    has(flz::describe(flz::compress(generated_text(100000, 7))), "classic");
    has(flz::describe(flz::compress(Bytes{})), "empty");
    const Bytes packed = flz::compress(gifs, models);
    (void)flz::describe(std::span(packed).first(packed.size() / 2));
    std::mt19937 rng(71);
    for (int trial = 0; trial < 200; ++trial) {
        Bytes bad = packed;
        bad[8 + rng() % (bad.size() - 8)] ^= static_cast<std::uint8_t>(1u << (rng() % 8));
        (void)flz::describe(bad);
    }
}

// H.264 video (video_coding.hpp, h264_syntax.hpp).

// Bits written most significant first, with the Exp-Golomb codes of H.264.
struct BitWriter {
    Bytes bytes;
    int used = 0;  // bits used of the last byte
    void bit(std::uint32_t b)
    {
        if (used == 0)
            bytes.push_back(0);
        bytes.back() = static_cast<std::uint8_t>(bytes.back() | (b & 1) << (7 - used));
        used = (used + 1) & 7;
    }
    void bits(std::uint32_t v, int n)
    {
        for (int i = n - 1; i >= 0; --i)
            bit(v >> i);
    }
    void ue(std::uint32_t v)
    {
        const int n = static_cast<int>(std::bit_width(v + 1)) - 1;
        bits(0, n);
        bits(v + 1, n + 1);
    }
    void se(std::int32_t v) { ue(v > 0 ? static_cast<std::uint32_t>(2 * v - 1) : static_cast<std::uint32_t>(-2 * v)); }
    void trailing()
    {
        bit(1);
        while (used != 0)
            bit(0);
    }
};

// An Annex B NAL unit from its header byte and RBSP.
void put_nal(Bytes& stream, std::uint8_t head, const Bytes& rbsp)
{
    for (const std::uint8_t b : {0, 0, 0, 1})
        stream.push_back(b);
    stream.push_back(head);
    flz::detail::h264_detail::escape(rbsp.data(), rbsp.size(), stream, 0, true);
}

// Writes the decisions it chooses with the CABAC encoder: random syntax of
// every kind, I_PCM macroblocks among it, ending each slice where planned.
struct SyntaxGenerator {
    explicit SyntaxGenerator(Bytes& out, std::mt19937& r) : enc(out), rng(r) {}
    flz::detail::h264_detail::CabacEncoder enc;
    std::mt19937& rng;
    std::uint8_t st[1024];
    int last_mb = 0, mb = 0, pcm_percent = 0;
    int pcm_count = 0;

    int choose(int percent) { return static_cast<int>(rng() % 100) < percent ? 1 : 0; }
    int decision(int ctx, const flz::detail::h264_detail::Where& w)
    {
        using namespace flz::detail::h264_detail;
        int percent = 50;
        switch (w.element) {
            case kSkip: percent = 35; break;
            case kMvd: percent = w.index == 0 ? 50 : 30; break;
            case kQpDelta: percent = w.index == 0 ? 20 : 30; break;
            case kCodedBlockFlag: percent = 60; break;
            case kSignificant: percent = 40; break;
            case kLast: percent = 30; break;
            case kLevel: percent = 30; break;
            default: break;
        }
        const int bit = choose(percent);
        enc.decision(st[ctx], bit);
        return bit;
    }
    int bypass(const flz::detail::h264_detail::Where&)
    {
        const int bit = choose(50);
        enc.bypass(bit);
        return bit;
    }
    int terminate(const flz::detail::h264_detail::Where& w)
    {
        const int bit = w.element == flz::detail::h264_detail::kEndOfSlice ? (mb == last_mb ? 1 : 0) : choose(pcm_percent);
        enc.terminate(bit);
        return bit;
    }
    void pcm(std::size_t bytes)
    {
        enc.align();
        for (std::size_t i = 0; i < bytes; ++i)
            enc.raw_byte(static_cast<std::uint8_t>(rng()));
        enc.start();
        ++pcm_count;
    }
    void mb_start(int x, int y) { mb = y * 1000 + x; }
};

struct SyntaxConfig {
    int profile, chroma_format, bit_depth, width_mbs, height_mbs;
    bool transform_8x8, direct_8x8;
    int pcm_percent, slices_per_picture;
};

// An Annex B stream of `frames` pictures (I, then P and B) whose slices hold
// random syntax; `pcm` receives the number of I_PCM macroblocks in it.
Bytes generated_h264(const SyntaxConfig& c, int frames, std::mt19937& rng, int& pcm)
{
    namespace h = flz::detail::h264_detail;
    Bytes stream;
    BitWriter sps;
    sps.bits(static_cast<std::uint32_t>(c.profile), 8);
    sps.bits(0, 8);
    sps.bits(40, 8);
    sps.ue(0);
    if (c.profile != 66 && c.profile != 77) {
        sps.ue(static_cast<std::uint32_t>(c.chroma_format));
        sps.ue(static_cast<std::uint32_t>(c.bit_depth - 8));
        sps.ue(static_cast<std::uint32_t>(c.bit_depth - 8));
        sps.bit(0);
        sps.bit(0);
    }
    sps.ue(0);  // log2_max_frame_num_minus4
    sps.ue(0);  // pic_order_cnt_type
    sps.ue(0);  // log2_max_pic_order_cnt_lsb_minus4
    sps.ue(1);  // max_num_ref_frames
    sps.bit(0);
    sps.ue(static_cast<std::uint32_t>(c.width_mbs - 1));
    sps.ue(static_cast<std::uint32_t>(c.height_mbs - 1));
    sps.bit(1);  // frame_mbs_only_flag
    sps.bit(c.direct_8x8 ? 1 : 0);
    sps.bit(0);  // frame_cropping_flag
    sps.bit(0);  // vui_parameters_present_flag
    sps.trailing();
    put_nal(stream, 0x67, sps.bytes);
    BitWriter pps;
    pps.ue(0);
    pps.ue(0);
    pps.bit(1);  // entropy_coding_mode_flag
    pps.bit(0);
    pps.ue(0);   // num_slice_groups_minus1
    pps.ue(0);
    pps.ue(0);
    pps.bit(0);
    pps.bits(0, 2);
    pps.se(0);   // pic_init_qp_minus26
    pps.se(0);
    pps.se(0);
    pps.bit(1);  // deblocking_filter_control_present_flag
    pps.bit(0);
    pps.bit(0);
    if (c.transform_8x8) {
        pps.bit(1);
        pps.bit(0);
        pps.se(0);
    }
    pps.trailing();
    put_nal(stream, 0x68, pps.bytes);
    h::Sps sp;
    h::Pps pp;
    {
        int id = 0;
        std::vector<h::Sps> table(h::kSpsCount);
        h::BitReader br(sps.bytes.data(), sps.bytes.size());
        sp = h::parse_sps(br, id);
        table[0] = sp;
        h::BitReader br2(pps.bytes.data(), pps.bytes.size());
        pp = h::parse_pps(br2, id, table.data());
    }
    h::Picture pic;
    const int total = c.width_mbs * c.height_mbs;
    pcm = 0;
    for (int f = 0; f < frames; ++f) {
        const int type = f == 0 ? h::kSliceI : (f % 3 == 2 ? h::kSliceB : h::kSliceP);
        int first = 0;
        for (int s = 0; s < c.slices_per_picture && first < total; ++s) {
            const int count = s + 1 == c.slices_per_picture ? total - first : 1 + static_cast<int>(rng() % static_cast<std::uint32_t>(total - first));
            const int last = first + count - 1;
            const int qp = 20 + static_cast<int>(rng() % 12);
            const int init_idc = static_cast<int>(rng() % 3);
            BitWriter hb;
            hb.ue(static_cast<std::uint32_t>(first));
            hb.ue(static_cast<std::uint32_t>(type));
            hb.ue(0);
            hb.bits(static_cast<std::uint32_t>(f & 15), 4);  // frame_num
            if (f == 0)
                hb.ue(0);  // idr_pic_id
            hb.bits(static_cast<std::uint32_t>((2 * f) & 15), 4);  // pic_order_cnt_lsb
            if (type == h::kSliceB)
                hb.bit(1);  // direct_spatial_mv_pred_flag
            if (type != h::kSliceI) {
                hb.bit(0);  // num_ref_idx_active_override_flag
                hb.bit(0);  // ref_pic_list_modification_flag_l0
            }
            if (type == h::kSliceB)
                hb.bit(0);
            const bool reference = type != h::kSliceB;
            if (reference) {
                if (f == 0) {
                    hb.bit(0);
                    hb.bit(0);
                } else {
                    hb.bit(0);
                }
            }
            if (type != h::kSliceI)
                hb.ue(static_cast<std::uint32_t>(init_idc));
            hb.se(qp - 26);
            hb.ue(1);  // disable_deblocking_filter_idc
            while (hb.used != 0)
                hb.bit(1);  // cabac_alignment_one_bit
            h::SliceHeader header;
            header.first_mb = first;
            header.slice_type = type;
            header.num_ref_idx_active[0] = type != h::kSliceI ? 1 : 0;
            header.num_ref_idx_active[1] = type == h::kSliceB ? 1 : 0;
            header.cabac_init_idc = type != h::kSliceI ? init_idc : 0;
            header.slice_qp = qp;
            Bytes rbsp = hb.bytes;
            SyntaxGenerator gen(rbsp, rng);
            gen.enc.start_ = rbsp.size();
            gen.pcm_percent = c.pcm_percent;
            gen.last_mb = (last / c.width_mbs) * 1000 + last % c.width_mbs;
            h::init_contexts(gen.st, type, header.cabac_init_idc, qp);
            gen.enc.start();
            h::SliceWalker<SyntaxGenerator>(sp, pp, header, pic, gen).walk();
            gen.enc.align();
            pcm += gen.pcm_count;
            put_nal(stream, static_cast<std::uint8_t>((reference ? (f == 0 ? 0x60 : 0x40) : 0) | (f == 0 ? 5 : 1)), rbsp);
            first = last + 1;
        }
    }
    return stream;
}

// A copy of `data` in which the video coder finds no video: the sample
// description of an MP4 file renamed, or the first start code of an Annex B
// stream broken.
Bytes video_hidden(Bytes v)
{
    for (std::size_t i = 0; i + 4 <= v.size(); ++i)
        if (std::memcmp(&v[i], "avc1", 4) == 0)
            v[i + 3] = 'X';
    if (v.size() > 4 && v[0] == 0 && v[1] == 0)
        v[2] = v[3] = 9;
    return v;
}

// Slices whose data the transform takes out.
std::size_t taken_slices(const flz::detail::VideoTransform& t)
{
    return static_cast<std::size_t>(std::count_if(t.entries.begin(), t.entries.end(), [](const flz::detail::VideoEntry& e) { return !e.parameter_set; }));
}

// The CABAC engines: decisions of random contexts with random values, and
// bypass and terminating bins, written by the word-wise encoder of
// h264_syntax.hpp, give the bytes of the standard's bit-serial encoder
// (clause 9.3.4.2, written out here) and read back as written.
void test_cabac_engine()
{
    namespace h = flz::detail::h264_detail;
    std::mt19937 rng(301);
    for (int trial = 0; trial < 200; ++trial) {
        std::vector<int> kinds, bins, ctxs;
        const int n = 1 + static_cast<int>(rng() % 20000);
        for (int i = 0; i < n; ++i) {
            const int kind = static_cast<int>(rng() % 16) == 0 ? 1 : 0;  // 0 decision, 1 bypass
            kinds.push_back(kind);
            ctxs.push_back(static_cast<int>(rng() % 64));
            const int skew = static_cast<int>(rng() % 100);
            bins.push_back(skew < 3 + trial % 40 ? 1 : 0);
        }
        Bytes fast;
        h::CabacEncoder enc(fast);
        std::uint8_t st[64];
        for (int i = 0; i < 64; ++i)
            st[i] = static_cast<std::uint8_t>(rng() % 126);
        std::uint8_t start[64];
        std::memcpy(start, st, sizeof st);
        enc.start();
        for (int i = 0; i < n; ++i) {
            if (kinds[static_cast<std::size_t>(i)] == 1)
                enc.bypass(bins[static_cast<std::size_t>(i)]);
            else
                enc.decision(st[ctxs[static_cast<std::size_t>(i)]], bins[static_cast<std::size_t>(i)]);
        }
        enc.terminate(1);
        enc.align();
        // The standard's encoder, bit by bit.
        Bytes serial;
        {
            std::uint8_t s2[64];
            std::memcpy(s2, start, sizeof s2);
            std::uint32_t low = 0, range = 510, outstanding = 0;
            bool first = true;
            std::uint8_t acc = 0;
            int nacc = 0;
            const auto write = [&](int b) {
                acc = static_cast<std::uint8_t>((acc << 1) | b);
                if (++nacc == 8) {
                    serial.push_back(acc);
                    nacc = 0;
                    acc = 0;
                }
            };
            const auto put = [&](int b) {
                if (first)
                    first = false;
                else
                    write(b);
                for (; outstanding > 0; --outstanding)
                    write(1 - b);
            };
            const auto renorm = [&] {
                while (range < 256) {
                    if (low < 256) {
                        put(0);
                    } else if (low >= 512) {
                        low -= 512;
                        put(1);
                    } else {
                        low -= 256;
                        ++outstanding;
                    }
                    range <<= 1;
                    low <<= 1;
                }
            };
            for (int i = 0; i < n; ++i) {
                const int bin = bins[static_cast<std::size_t>(i)];
                if (kinds[static_cast<std::size_t>(i)] == 1) {
                    low <<= 1;
                    if (bin != 0)
                        low += range;
                    if (low >= 1024) {
                        put(1);
                        low -= 1024;
                    } else if (low < 512) {
                        put(0);
                    } else {
                        low -= 512;
                        ++outstanding;
                    }
                    continue;
                }
                std::uint8_t& s = s2[ctxs[static_cast<std::size_t>(i)]];
                const int p = s >> 1, mps = s & 1;
                const std::uint32_t lps = flz::detail::h264_tables::kRangeLps[p][(range >> 6) & 3];
                range -= lps;
                if (bin != mps) {
                    low += range;
                    range = lps;
                }
                s = h::next_state(s, bin);
                renorm();
            }
            range -= 2;
            low += range;
            range = 2;
            renorm();
            put(static_cast<int>((low >> 9) & 1));
            write(static_cast<int>((low >> 8) & 1));
            write(1);
            while (nacc != 0)
                write(0);
        }
        CHECK(fast == serial);
        h::CabacDecoder dec;
        dec.start(fast.data(), fast.size());
        std::memcpy(st, start, sizeof st);
        bool same = true;
        for (int i = 0; i < n && same; ++i) {
            const int got = kinds[static_cast<std::size_t>(i)] == 1 ? dec.bypass() : dec.decision(st[ctxs[static_cast<std::size_t>(i)]]);
            same = got == bins[static_cast<std::size_t>(i)];
        }
        CHECK(same && dec.terminate() == 1 && (dec.bit_position() + 7) / 8 == fast.size());
    }
}

// H.264 video. The sample videos of tests/data (drawn by a script, written
// by FFmpeg's libx264 encoder: High profile with B pictures, three reference
// pictures, weighted prediction, two slices per picture and the 8x8
// transform in MP4, 4:2:2 as an Annex B stream, and CAVLC in MP4; by Apple's
// VideoToolbox encoder: Main profile in a QuickTime file, as screen
// recordings are) have all their CABAC slices taken, pack smaller than with
// their video hidden in every coding but the classic one, the same every
// time, and come back; the CAVLC video is left as it is. Streams of random
// syntax written here (4:0:0, 4:2:0 and 4:2:2, 8 and 10 bits, the 8x8
// transform, I_PCM macroblocks, P and B slices, several slices per picture)
// come back too; videos joined into one input are found in each file.
void test_video_coding(const fs::path& dir)
{
    namespace d = flz::detail;
    std::mt19937 rng(302);
    for (const char* name : {"video_apple.mov", "video_x264.mp4", "video_x264_422.h264", "video_x264_cavlc.mp4"}) {
        const Bytes sample = read_file(dir / name);
        const bool cavlc = std::strstr(name, "cavlc") != nullptr;
        const d::VideoTransform t = d::transform_video(sample, {});
        CHECK(cavlc ? t.entries.empty() : taken_slices(t) == (std::strstr(name, "x264.mp4") ? 48u : 24u));
        for (int coding = 1; coding < 4; ++coding) {
            flz::CompressOptions options;
            options.context_model = coding == 1;
            options.byte_codes = coding == 2;
            options.token_cells = coding == 3;
            const Bytes packed = flz::compress(sample, options);
            CHECK(flz::decompress(packed) == sample);
            CHECK(flz::compress(sample, options) == packed);
            if (cavlc) {
                CHECK(region_kinds(packed, sample.size()) != std::vector<d::CodeKind>{d::CodeKind::kVideo});
                continue;
            }
            CHECK(region_kinds(packed, sample.size()) == std::vector<d::CodeKind>{d::CodeKind::kVideo});
            const std::size_t without = flz::compress(video_hidden(sample), options).size();
            if (packed.size() >= without * 9 / 10) {
                std::fprintf(stderr, "video coding does not pay for %s%s: %zu vs %zu\n", name, kCodings[static_cast<std::size_t>(coding)],
                             packed.size(), without);
                ++g_failures;
            }
        }
        CHECK(flz::decompress(flz::compress(sample)) == sample);
        CHECK(region_kinds(flz::compress(sample), sample.size()).empty());
    }
    // Random syntax of every kind.
    const SyntaxConfig configs[] = {
        {100, 1, 8, 11, 7, true, true, 8, 1},  {77, 1, 8, 12, 8, false, true, 0, 2}, {122, 2, 8, 9, 7, true, false, 10, 3},
        {110, 1, 10, 9, 6, false, false, 15, 2}, {100, 0, 8, 12, 7, true, true, 12, 1}, {122, 2, 10, 8, 6, true, true, 20, 2},
    };
    int pcm_total = 0;
    for (const SyntaxConfig& c : configs) {
        int pcm = 0;
        const Bytes stream = generated_h264(c, 9, rng, pcm);
        pcm_total += pcm;
        const d::VideoTransform t = d::transform_video(stream, {});
        std::size_t slices = 0;
        for (const d::video_detail::NalRef& n : d::video_detail::video_nals(stream, {}))
            slices += (stream[n.offset] & 31) == 1 || (stream[n.offset] & 31) == 5 ? 1 : 0;
        CHECK(slices >= 9 && taken_slices(t) == slices);
        flz::CompressOptions options;
        options.byte_codes = true;
        const Bytes packed = flz::compress(stream, options);
        CHECK(flz::decompress(packed) == stream);
        CHECK(region_kinds(packed, stream.size()) == std::vector<d::CodeKind>{d::CodeKind::kVideo});
        options.byte_codes = false;
        options.context_model = true;
        CHECK(flz::decompress(flz::compress(stream, options)) == stream);
    }
    CHECK(pcm_total > 20);
    // Videos joined into one input, with their file starts.
    {
        const Bytes a = read_file(dir / "video_apple.mov"), b = read_file(dir / "video_x264_422.h264");
        Bytes joined = a;
        joined.insert(joined.end(), b.begin(), b.end());
        const std::vector<std::uint64_t> starts{0, a.size()};
        CHECK(taken_slices(d::transform_video(joined, starts)) == 48u);
        flz::CompressOptions options;
        options.byte_codes = true;
        options.member_starts = starts;
        CHECK(flz::decompress(flz::compress(joined, options)) == joined);
    }
    // Several segments, decoded side by side, each with the parameter sets in
    // force at its start.
    {
        const Bytes sample = read_file(dir / "video_x264.mp4");
        d::VideoTransform t = d::transform_video(sample, {}, 2000);
        CHECK(t.segment_entries.size() > 3 && taken_slices(t) == 48u);
        Bytes table;
        d::write_video_table(table, t);
        d::VideoTable read;
        std::size_t at = 0;
        Bytes out(sample.size());
        CHECK(d::read_video_table(table, at, sample.size(), read) && at == table.size() && d::restore_video(read, t.reduced, out) &&
              out == sample);
    }
    // Damaged tables are refused or give some bytes.
    {
        flz::CompressOptions options;
        options.byte_codes = true;
        const Bytes sample = read_file(dir / "video_x264.mp4");
        const Bytes good = flz::compress(sample, options);
        std::size_t refused = 0;
        for (int trial = 0; trial < 400; ++trial) {
            Bytes bad = good;
            const std::size_t at = 9 + rng() % std::min<std::size_t>(bad.size() - 9, 600);
            bad[at] ^= static_cast<std::uint8_t>(1u << (rng() % 8));
            try {
                flz::decompress(bad);
            } catch (const flz::Error&) {
                ++refused;
            }
        }
        CHECK(refused > 200);
    }
}

// Appends the `bytes` low bytes of `v`, least significant first.
void put_le(Bytes& out, std::uint64_t v, int bytes)
{
    for (int i = 0; i < bytes; ++i)
        out.push_back(static_cast<std::uint8_t>(v >> (8 * i)));
}

// A member of a generated ZIP file: its name, its bytes, its data as stored
// (deflate data, or the bytes themselves when stored), the method (8 deflate,
// 0 stored) and the general purpose flags (bit 0 encrypted, bit 3 sizes in a
// data descriptor after the data).
struct ZipPart {
    std::string name;
    Bytes raw, data;
    std::uint16_t method = 8, flags = 0;
};

// A ZIP file of `parts`: local headers and data (with data descriptors where
// the flags ask for them), the central directory and its end record; the
// offset of each part's data to `offsets`.
Bytes zip_file(const std::vector<ZipPart>& parts, std::vector<std::size_t>& offsets)
{
    namespace pd = flz::detail::png_detail;
    Bytes out, directory;
    offsets.clear();
    for (const ZipPart& p : parts) {
        const std::uint32_t crc = pd::crc32(0, p.raw);
        const bool descriptor = (p.flags & 8) != 0;
        const std::size_t local = out.size();
        put_le(out, 0x04034B50u, 4);
        put_le(out, 20, 2);
        put_le(out, p.flags, 2);
        put_le(out, p.method, 2);
        put_le(out, 0x5A210000u, 4);  // time and date
        put_le(out, descriptor ? 0 : crc, 4);
        put_le(out, descriptor ? 0 : p.data.size(), 4);
        put_le(out, descriptor ? 0 : p.raw.size(), 4);
        put_le(out, p.name.size(), 2);
        put_le(out, 0, 2);
        out.insert(out.end(), p.name.begin(), p.name.end());
        offsets.push_back(out.size());
        out.insert(out.end(), p.data.begin(), p.data.end());
        if (descriptor) {
            put_le(out, 0x08074B50u, 4);
            put_le(out, crc, 4);
            put_le(out, p.data.size(), 4);
            put_le(out, p.raw.size(), 4);
        }
        put_le(directory, 0x02014B50u, 4);
        put_le(directory, 0x0314, 2);
        put_le(directory, 20, 2);
        put_le(directory, p.flags, 2);
        put_le(directory, p.method, 2);
        put_le(directory, 0x5A210000u, 4);
        put_le(directory, crc, 4);
        put_le(directory, p.data.size(), 4);
        put_le(directory, p.raw.size(), 4);
        put_le(directory, p.name.size(), 2);
        put_le(directory, 0, 2);
        put_le(directory, 0, 2);
        put_le(directory, 0, 2);
        put_le(directory, 0, 2);
        put_le(directory, 0x81A40000u, 4);
        put_le(directory, local, 4);
        directory.insert(directory.end(), p.name.begin(), p.name.end());
    }
    const std::size_t start = out.size();
    out.insert(out.end(), directory.begin(), directory.end());
    put_le(out, 0x06054B50u, 4);
    put_le(out, 0, 4);
    put_le(out, parts.size(), 2);
    put_le(out, parts.size(), 2);
    put_le(out, directory.size(), 4);
    put_le(out, start, 4);
    put_le(out, 0, 2);
    return out;
}

// A gzip member of `raw`: a header with the file name `name` and the extra
// flags of the replay's level, its deflate stream as deflate_stream writes it
// (one token in `odds` changed), then the CRC-32 and size of `raw`, the CRC-32
// changed when `wrong_check`; the offset of its deflate data to `offset`.
Bytes gzip_member(const Bytes& raw, flz::detail::deflate_detail::Replay r, std::uint32_t odds, std::string_view name, bool wrong_check,
                  std::size_t& offset, std::mt19937& rng)
{
    Bytes out = {0x1F, 0x8B, 8, 8, 0, 0, 0, 0, static_cast<std::uint8_t>(r.level == 9 ? 2 : r.level == 1 ? 4 : 0), 3};
    out.insert(out.end(), name.begin(), name.end());
    out.push_back(0);
    offset = out.size();
    const Bytes deflated = deflate_stream(raw, r, odds, 16383, rng);
    out.insert(out.end(), deflated.begin(), deflated.end());
    put_le(out, flz::detail::png_detail::crc32(0, raw) ^ (wrong_check ? 1u : 0u), 4);
    put_le(out, raw.size(), 4);
    return out;
}

// The bytes with every ZIP local header signature and gzip magic changed:
// coded with no member decompressed.
Bytes without_zip_markers(Bytes v)
{
    for (std::size_t i = 0; i + 4 <= v.size(); ++i) {
        if (v[i] == 'P' && v[i + 1] == 'K' && v[i + 2] == 3 && v[i + 3] == 4)
            v[i + 3] = 7;
        if (v[i] == 0x1F && v[i + 1] == 0x8B && v[i + 2] == 8)
            v[i + 2] = 9;
    }
    return v;
}

// ZIP and gzip files (zip_coding.hpp). The ZIP file of tests/data (written
// by Python's zipfile: a text at zlib level 6, the PDF file of tests/data at
// level 9 and a stored ZIP file holding a note at level 1): all three members
// are decompressed in place, the stored one's inside the stored file, and the
// PDF document's streams then are too. Every coding but the classic one packs
// it smaller than with no member decompressed, the same every time, and it
// comes back. In generated files of members written by replays, some with
// tokens no replay predicts: members too small to pay, encrypted, cut short
// or of one stored block are left as they are; a member with a data
// descriptor is taken, and so are members that decompress into many times
// their size; the member of a ZIP file deflated inside another is taken by a
// second transform; gzip members are taken, with their CRC-32 and size
// written again when they are right; members across a file start in joined
// files are left as they are. Damaged packed files are refused or give some
// bytes.
void test_zip_coding(const fs::path& dir)
{
    namespace d = flz::detail;
    namespace dd = flz::detail::deflate_detail;
    std::mt19937 rng(301);
    const Bytes sample = read_file(dir / "zip_sample.zip");
    {
        const d::ZipTransform t = d::transform_zip(sample, {});
        std::size_t code = 0;
        for (const d::ZipMember& m : t.members)
            code += m.code.size();
        CHECK(t.members.size() == 3 && code < 60);
        CHECK(contains(t.transformed, "%PDF-") && contains(t.transformed, "The amber jars stay on the left"));
    }
    for (int coding = 1; coding < 4; ++coding) {
        flz::CompressOptions options;
        options.context_model = coding == 1;
        options.byte_codes = coding == 2;
        options.token_cells = coding == 3;
        const Bytes packed = flz::compress(sample, options);
        CHECK(flz::decompress(packed) == sample);
        CHECK(region_kinds(packed, sample.size()) == std::vector<d::CodeKind>{d::CodeKind::kZip});
        CHECK(flz::compress(sample, options) == packed);
        const std::size_t without = flz::compress(without_zip_markers(sample), options).size();
        if (packed.size() >= without) {
            std::fprintf(stderr, "ZIP coding does not pay%s: %zu vs %zu\n", kCodings[static_cast<std::size_t>(coding)], packed.size(), without);
            ++g_failures;
        }
        // The transformed input, after the tables, is coded with its PDF
        // document's streams decompressed in place.
        std::vector<d::CodeRegion> regions;
        std::vector<d::ZipEntry> entries;
        std::uint64_t transformed = 0;
        std::size_t at = 9;
        CHECK(d::read_code_regions(packed, at, sample.size(), regions) && d::read_zip_table(packed, at, sample.size(), transformed, entries) &&
              entries.size() == 3 && at + 2 < packed.size() && packed[at] == (d::kByteCodes | d::kCodeRegions));
        if (at + 2 < packed.size()) {
            std::size_t inner = at + 1;
            regions.clear();
            CHECK(d::read_code_regions(packed, inner, transformed, regions) && regions.size() == 1 && regions[0].kind == d::CodeKind::kPdf);
        }
    }
    CHECK(flz::decompress(flz::compress(sample)) == sample);
    CHECK(region_kinds(flz::compress(sample), sample.size()).empty());
    // A ZIP file of members written by replays: text, a picture with noise,
    // text with tokens no replay predicts, a member too small to pay, an
    // encrypted one, one with a data descriptor, zeros (which decompress into
    // many times their size), a stored ZIP file with a member of its own, a
    // deflated one with a member of its own, a member of one stored block, and
    // a member cut short.
    const Bytes text = generated_text(40000, 302);
    Bytes picture;
    for (std::size_t y = 0; y < 100; ++y)
        for (std::size_t x = 0; x < 300; ++x)
            picture.push_back(static_cast<std::uint8_t>((x * 5 + y * 3) / 4 + rng() % 13));
    const Bytes other = generated_text(25000, 303);
    const Bytes tiny = {'a', 'b', 'c', ' ', 'a', 'b', 'c', '\n'};
    const Bytes zeros(150000, 0);
    const Bytes note = generated_text(12000, 304);
    std::vector<std::size_t> inner_offsets;
    const Bytes inner = zip_file({{"note.txt", note, deflate_stream(note, {6, 8, 15, dd::kDefault}, 0, 16383, rng)}}, inner_offsets);
    std::vector<ZipPart> parts;
    parts.push_back({"text.txt", text, deflate_stream(text, {6, 8, 15, dd::kDefault}, 0, 16383, rng)});
    parts.push_back({"picture.bin", picture, deflate_stream(picture, {9, 9, 15, dd::kDefault}, 20, 16383, rng)});
    parts.push_back({"other.txt", other, deflate_stream(other, {3, 7, 15, dd::kDefault}, 3, 16383, rng)});
    parts.push_back({"tiny.txt", tiny, deflate_stream(tiny, {6, 8, 15, dd::kDefault}, 0, 16383, rng)});
    parts.push_back({"secret.txt", text, deflate_stream(text, {6, 8, 15, dd::kDefault}, 0, 16383, rng), 8, 1});
    parts.push_back({"streamed.txt", other, deflate_stream(other, {6, 8, 15, dd::kDefault}, 0, 16383, rng), 8, 8});
    parts.push_back({"zeros.bin", zeros, deflate_stream(zeros, {1, 8, 15, dd::kDefault}, 0, 16383, rng)});
    parts.push_back({"inner.zip", inner, inner, 0, 0});
    // The deflated ZIP file also stores a text, so that deflate codes it
    // with Huffman codes rather than as a stored block, in which its member
    // would be found at once.
    const Bytes readme = generated_text(20000, 306);
    const Bytes bundled = generated_text(4000, 307);
    std::vector<std::size_t> bundle_offsets;
    const Bytes bundle = zip_file({{"readme.txt", readme, readme, 0, 0},
                                   {"inside.txt", bundled, deflate_stream(bundled, {6, 8, 15, dd::kDefault}, 0, 16383, rng)}},
                                  bundle_offsets);
    parts.push_back({"bundle.zip", bundle, deflate_stream(bundle, {6, 8, 15, dd::kDefault}, 0, 16383, rng)});
    Bytes block = {1, static_cast<std::uint8_t>(picture.size()), static_cast<std::uint8_t>(picture.size() >> 8),
                   static_cast<std::uint8_t>(~picture.size()), static_cast<std::uint8_t>(~picture.size() >> 8)};
    block.insert(block.end(), picture.begin(), picture.end());
    parts.push_back({"plain.bin", picture, block});
    Bytes cut = deflate_stream(picture, {6, 8, 15, dd::kDefault}, 0, 16383, rng);
    cut.resize(cut.size() / 2);
    parts.push_back({"cut.bin", picture, cut});
    std::vector<std::size_t> offsets;
    const Bytes zip = zip_file(parts, offsets);
    std::vector<std::size_t> expected = {offsets[0], offsets[1], offsets[2], offsets[5], offsets[6], offsets[7] + inner_offsets[0], offsets[8]};
    {
        const d::ZipTransform t = d::transform_zip(zip, {});
        std::vector<std::size_t> taken;
        for (const d::ZipMember& m : t.members)
            taken.push_back(m.offset);
        if (taken != expected) {
            std::fprintf(stderr, "ZIP members taken: %zu, expected %zu\n", taken.size(), expected.size());
            ++g_failures;
        }
    }
    for (int coding = 0; coding < 4; ++coding)
        CHECK(round_trip(zip, flz::kDefaultLevel, coding) == zip);
    {
        // The transformed input is itself transformed, its one member the one
        // inside the deflated ZIP file.
        flz::CompressOptions options;
        options.byte_codes = true;
        const Bytes packed = flz::compress(zip, options);
        std::vector<d::CodeRegion> regions;
        std::vector<d::ZipEntry> entries;
        std::uint64_t transformed = 0, inner_transformed = 0;
        std::size_t at = 9;
        CHECK(d::read_code_regions(packed, at, zip.size(), regions) && d::read_zip_table(packed, at, zip.size(), transformed, entries) &&
              entries.size() == expected.size() && at + 2 < packed.size() && packed[at] == (d::kByteCodes | d::kCodeRegions));
        if (at + 2 < packed.size()) {
            ++at;
            regions.clear();
            CHECK(d::read_code_regions(packed, at, transformed, regions) && regions.size() == 1 && regions[0].kind == d::CodeKind::kZip &&
                  d::read_zip_table(packed, at, transformed, inner_transformed, entries) && entries.size() == 1 &&
                  entries[0].decoded == bundled.size());
        }
    }
    {
        // ZIP files deflated inside each other four deep: kMaxZipLayers
        // transforms nest, and the file comes back.
        Bytes nest = generated_text(3000, 308);
        for (int depth = 0; depth < 4; ++depth) {
            const Bytes note_text = generated_text(6000, 309 + static_cast<std::uint32_t>(depth));
            std::vector<std::size_t> nest_offsets;
            nest = zip_file({{"note.txt", note_text, note_text, 0, 0}, {"next.zip", nest, deflate_stream(nest, {6, 8, 15, dd::kDefault}, 0, 16383, rng)}},
                            nest_offsets);
        }
        flz::CompressOptions options;
        options.byte_codes = true;
        const Bytes packed = flz::compress(nest, options);
        CHECK(flz::decompress(packed) == nest);
        int layers = 0;
        std::size_t at = 8;
        std::uint64_t size = nest.size();
        while (at + 2 < packed.size() && packed[at] == (d::kByteCodes | d::kCodeRegions) && packed[at + 1] == 1 &&
               packed[at + 2] == static_cast<std::uint8_t>(d::CodeKind::kZip)) {
            std::vector<d::CodeRegion> regions;
            std::vector<d::ZipEntry> entries;
            std::uint64_t transformed = 0;
            ++at;
            if (!d::read_code_regions(packed, at, size, regions) || !d::read_zip_table(packed, at, size, transformed, entries))
                break;
            size = transformed;
            ++layers;
        }
        CHECK(layers == d::zip_detail::kMaxZipLayers);
    }
    // A gzip file of two members, the second with a wrong CRC-32, then bytes
    // of no member.
    std::size_t first = 0, second = 0;
    Bytes gz = gzip_member(text, {9, 8, 15, dd::kDefault}, 0, "text.txt", false, first, rng);
    const Bytes more = gzip_member(picture, {6, 8, 15, dd::kDefault}, 50, "picture.bin", true, second, rng);
    const std::size_t first_end = gz.size();
    second += first_end;
    gz.insert(gz.end(), more.begin(), more.end());
    gz.insert(gz.end(), tiny.begin(), tiny.end());
    {
        // The first member takes its trailer, the second leaves it as it is.
        const d::ZipTransform t = d::transform_zip(gz, {});
        CHECK(t.members.size() == 2 && t.members[0].offset == first && t.members[0].trailer &&
              t.members[0].offset + t.members[0].stored == first_end && t.members[1].offset == second && !t.members[1].trailer &&
              t.members[1].offset + t.members[1].stored == first_end + more.size() - 8);
        CHECK(contains(t.transformed, std::string_view(reinterpret_cast<const char*>(text.data()), 200)));
    }
    for (int coding = 0; coding < 4; ++coding)
        CHECK(round_trip(gz, flz::kDefaultLevel, coding) == gz);
    // Joined files: text, the ZIP file, the gzip file; then a file start
    // inside the first member of the ZIP file, which is then left as it is.
    Bytes joined = generated_text(5000, 305);
    std::vector<std::uint64_t> starts = {joined.size()};
    joined.insert(joined.end(), zip.begin(), zip.end());
    starts.push_back(joined.size());
    joined.insert(joined.end(), gz.begin(), gz.end());
    for (int inside = 0; inside < 2; ++inside) {
        std::vector<std::uint64_t> s = starts;
        if (inside != 0)
            s.insert(s.begin() + 1, starts[0] + offsets[0] + 100);
        const d::ZipTransform t = d::transform_zip(joined, s);
        const bool first_taken = std::any_of(t.members.begin(), t.members.end(), [&](const d::ZipMember& m) { return m.offset == starts[0] + offsets[0]; });
        CHECK(first_taken == (inside == 0) && t.member_starts.size() == s.size() && t.members.size() == expected.size() + 2 - inside);
        flz::CompressOptions options;
        options.byte_codes = true;
        options.member_starts = s;
        const Bytes packed = flz::compress(joined, options);
        CHECK(flz::decompress(packed) == joined);
        // Damaged packed data: refused or some bytes, never a crash.
        for (int trial = 0; trial < 60; ++trial) {
            Bytes bad = packed;
            if (trial % 3 == 0)
                bad.resize(8 + rng() % (bad.size() - 8));
            for (int n = 0; n < 1 + trial % 3; ++n)
                bad[8 + rng() % std::min<std::size_t>(bad.size() - 8, 400)] ^= static_cast<std::uint8_t>(1u << (rng() % 8));
            try {
                (void)flz::decompress(bad);
            } catch (const flz::Error&) {
            } catch (const std::bad_alloc&) {
            }
        }
    }
}

// Numbers coded as numbers (number_coding.hpp): the sample text of a colour
// table, a table of readings, a log and a mesh; numerals written every way;
// joined files; more numerals than one model takes; damaged codes.
void test_number_coding(const fs::path& dir)
{
    namespace d = flz::detail;
    namespace nd = flz::detail::number_detail;
    std::mt19937 rng(401);
    const auto text = [](const std::string& s) { return Bytes(s.begin(), s.end()); };
    // The numerals of `data` taken out and put back; the number taken.
    const auto round_trip = [](const Bytes& data, const std::vector<std::uint64_t>& starts) {
        const d::NumberTransform t = d::transform_numbers(data, starts);
        if (t.numerals == 0)
            return std::uint64_t{0};
        Bytes table;
        d::write_number_table(table, t);
        d::NumberTable read;
        std::size_t at = 0;
        Bytes back(data.size());
        CHECK(d::read_number_table(table, at, data.size(), read) && at == table.size() && read.numerals == t.numerals && read.mark == t.mark &&
              read.skeleton_size == t.skeleton.size());
        CHECK(d::restore_numbers(read, t.skeleton, back) && back == data);
        CHECK(static_cast<std::uint64_t>(std::count(t.skeleton.begin(), t.skeleton.end(), t.mark)) == t.numerals);
        return t.numerals;
    };
    const Bytes sample = read_file(dir / "numbers_sample.txt");
    CHECK(round_trip(sample, {}) > 10000);
    {
        // The code of the numerals is a small part of what the digits took.
        const d::NumberTransform t = d::transform_numbers(sample, {});
        CHECK(t.code.size() * 10 < sample.size() - t.skeleton.size());
        CHECK(std::none_of(t.skeleton.begin(), t.skeleton.end(), nd::is_digit));
    }
    // An input that uses every byte value keeps its numerals in the text.
    Bytes every_byte = sample;
    for (int b = 0; b < 256; ++b)
        every_byte.push_back(static_cast<std::uint8_t>(b));
    CHECK(d::transform_numbers(every_byte, {}).numerals == 0);
    for (int coding = 1; coding < 4; ++coding) {
        flz::CompressOptions options;
        options.context_model = coding == 1;
        options.byte_codes = coding == 2;
        options.token_cells = coding == 3;
        const Bytes packed = flz::compress(sample, options);
        CHECK(flz::decompress(packed) == sample);
        CHECK(region_kinds(packed, sample.size()) == std::vector<d::CodeKind>{d::CodeKind::kNumbers});
        CHECK(flz::compress(sample, options) == packed);
        const Bytes as_text = flz::compress(every_byte, options);
        CHECK(flz::decompress(as_text) == every_byte);
        if (packed.size() * 2 >= as_text.size()) {
            std::fprintf(stderr, "number coding does not pay%s: %zu vs %zu\n", kCodings[static_cast<std::size_t>(coding)], packed.size(), as_text.size());
            ++g_failures;
        }
    }
    CHECK(flz::decompress(flz::compress(sample)) == sample);
    CHECK(region_kinds(flz::compress(sample), sample.size()).empty());

    // Numerals written every way, each text repeated until it holds enough
    // of them: signs, zeros in front, no digit before the point, more digits
    // than one numeral holds, points in a row, exponents, hexadecimal words
    // and base64 runs that stay text, dates and times, lines ending both
    // ways, one long line.
    const std::vector<std::string> pieces = {
        "+1 -1 +-1 -+1 --1 ++1 -0 +0 0 -0.0 +.5 -.5 .5 5. 5.. ..5 1.2.3.4 1..2 - + . -. +.\n",
        "007 0007 00 000 0.0 0.00 00.50 0.5 .50 100 0100 -007 +007 -00.50\n",
        "123456789012345678901234567890.123456789012345678901234567890 99999999999999999999999 0.000000000000000000000001\n",
        "18446744073709551616 999999999999999999 -999999999999999999 1000000000000000000 12345678901234567.89 123456789012345678.9\n",
        "1.5e-3 2E+10 -3.234632000000000063e-01 6.02e23 1e5 1e-5 1E+5 e5 e-5\n",
        "deadbeef 0x1F 1a5 27d 396 c68e22c387 4d4d4d ff 00ff00 abc123 123abc x86_64 utf8 3f2a11ee-9c4d\n",
        "iVBORw0KGgoAAAANSUhEUgAABAAAAAQACAMAAABI+Pnx8YTzmO/08YCm7+lI/f1///Z4//j/dvic/+j/ 12 34\n",
        "2026-12-15 10:05:09\r\n2026-12-15 10:05:10\r\n2026-12-16 00:00:00\r\n1999-01-01 23:59:59\r\n",
    };
    for (const std::string& piece : pieces) {
        std::string repeated;
        for (int k = 0; k < 40; ++k)
            repeated += piece;
        const Bytes data = text(repeated);
        CHECK(round_trip(data, {}) >= nd::kMinNumerals);
        CHECK(flz::decompress(flz::compress(data)) == data);
    }
    // Numerals at random: whole numbers and fractions of every length, runs
    // that rise by a fixed step, grids, values on a 16-bit grid, repeats.
    for (int trial = 0; trial < 40; ++trial) {
        std::string s;
        const int kind = trial % 5;
        const std::size_t columns = 1 + rng() % 6;
        const char separator = ",; \t/"[rng() % 5];
        std::vector<std::int64_t> row(columns, 0), step(columns, 1);
        for (std::size_t c = 0; c < columns; ++c) {
            row[c] = static_cast<std::int64_t>(rng() % 100000) - 50000;
            step[c] = static_cast<std::int64_t>(rng() % 200) - 100;
        }
        const std::size_t rows = 200 + rng() % 600;
        for (std::size_t r = 0; r < rows; ++r) {
            for (std::size_t c = 0; c < columns; ++c) {
                char buffer[64];
                switch (kind) {
                    case 0:  // steps
                        row[c] += step[c];
                        std::snprintf(buffer, sizeof buffer, "%lld", static_cast<long long>(row[c]));
                        break;
                    case 1:  // fractions with a fixed number of digits, drifting
                        row[c] += static_cast<std::int64_t>(rng() % 21) - 10;
                        std::snprintf(buffer, sizeof buffer, "%lld.%03u", static_cast<long long>(row[c] / 1000), static_cast<unsigned>((row[c] < 0 ? -row[c] : row[c]) % 1000));
                        break;
                    case 2:  // a grid of 16-bit values, row by row
                        std::snprintf(buffer, sizeof buffer, "0.%06u",
                                      static_cast<unsigned>(((r % 17 * 3000 + r / 17 * 211 + c * 977) % 65536 * 1000000ull + 32767) / 65535 % 1000000));
                        break;
                    case 3:  // any number of digits
                        std::snprintf(buffer, sizeof buffer, "%llu", static_cast<unsigned long long>(rng()) << (rng() % 30) >> (rng() % 40));
                        break;
                    default:  // a few values that repeat
                        std::snprintf(buffer, sizeof buffer, "%u.%u", static_cast<unsigned>(rng() % 7), static_cast<unsigned>(rng() % 3) * 25);
                        break;
                }
                s += buffer;
                s += c + 1 < columns ? separator : '\n';
            }
        }
        const Bytes data = text(s);
        CHECK(round_trip(data, {}) >= rows * columns);
        if (trial < 10) {
            flz::CompressOptions options;
            options.context_model = trial % 2 == 0;
            options.byte_codes = trial % 2 != 0;
            const Bytes packed = flz::compress(data, options);
            CHECK(flz::decompress(packed) == data);
        }
    }
    // Joined files: no numeral runs from one into the next, a file of few
    // digits keeps them, and the starts move into the skeleton.
    {
        std::string table, prose;
        for (int i = 0; i < 300; ++i)
            table += std::to_string(1000 + i * 3) + "," + std::to_string(i % 7) + (i < 299 ? "\n" : ",77");
        for (int i = 0; i < 200; ++i)
            prose += "The amber jars stay on shelf " + std::to_string(i % 9) + " until the evening. ";
        Bytes joined = text(table);
        const std::uint64_t second = joined.size();
        const Bytes more = text("42," + table);
        joined.insert(joined.end(), more.begin(), more.end());
        const std::uint64_t third = joined.size();
        const Bytes words = text(prose);
        joined.insert(joined.end(), words.begin(), words.end());
        const std::vector<std::uint64_t> starts = {0, second, third};
        const d::NumberTransform t = d::transform_numbers(joined, starts);
        CHECK(t.numerals == 601 + 602 && t.member_starts.size() == 3 && t.member_starts[0] == 0);
        if (t.member_starts.size() == 3) {
            const auto s1 = static_cast<std::size_t>(t.member_starts[1]), s2 = static_cast<std::size_t>(t.member_starts[2]);
            CHECK(s1 >= 2 && t.skeleton[s1 - 1] == t.mark && t.skeleton[s1] == t.mark && t.skeleton[s1 + 1] == ',');
            CHECK(t.skeleton.size() - s2 == words.size() && std::equal(words.begin(), words.end(), t.skeleton.begin() + static_cast<std::ptrdiff_t>(s2)));
        }
        CHECK(round_trip(joined, starts) == 601 + 602);
        // As one file, the two tables meet in one numeral, and the words give up theirs too.
        CHECK(round_trip(joined, {}) == 601 + 602 - 1 + 200);
    }
    // More numerals than one model takes.
    {
        std::string s;
        s.reserve(40u << 20);
        for (std::size_t i = 0; i < nd::kModelNumerals / 3 + 1000; ++i)
            s += std::to_string(i) + " " + std::to_string(i % 1000 * 7) + "." + std::to_string(i % 10) + " " + std::to_string((i * 2654435761u) % 97) + "\n";
        CHECK(round_trip(text(s), {}) > nd::kModelNumerals);
    }
    // A damaged code or skeleton is refused or gives other bytes, never a
    // fault.
    {
        const d::NumberTransform t = d::transform_numbers(sample, {});
        Bytes back(sample.size());
        std::size_t refused = 0;
        for (int trial = 0; trial < 3000; ++trial) {
            Bytes code = t.code, skeleton = t.skeleton;
            d::NumberTable table{skeleton.size(), t.numerals, t.mark, {}};
            switch (trial % 5) {
                case 0:
                    for (int k = 0; k < 1 + trial % 4; ++k)
                        code[rng() % code.size()] ^= static_cast<std::uint8_t>(1u << (rng() % 8));
                    break;
                case 1: code.resize(rng() % code.size()); break;
                case 2:
                    for (std::uint8_t& b : code)
                        b = static_cast<std::uint8_t>(rng());
                    break;
                case 3:  // a mark more or less, or another byte
                    skeleton[rng() % skeleton.size()] = trial % 2 ? t.mark : static_cast<std::uint8_t>(rng());
                    table.numerals = static_cast<std::uint64_t>(std::count(skeleton.begin(), skeleton.end(), t.mark));
                    break;
                default: table.numerals += 1 + rng() % 3; break;
            }
            table.code = code;
            refused += !d::restore_numbers(table, skeleton, back);
        }
        CHECK(refused > 1000);
        Bytes table;
        d::write_number_table(table, t);
        for (int trial = 0; trial < 2000; ++trial) {
            Bytes bad = table;
            bad[rng() % 16] = static_cast<std::uint8_t>(rng());
            if (trial % 3 == 0)
                bad.resize(rng() % bad.size());
            d::NumberTable read;
            std::size_t at = 0;
            if (d::read_number_table(bad, at, sample.size(), read) && read.skeleton_size == t.skeleton.size())
                (void)d::restore_numbers(read, t.skeleton, back);
        }
    }
}

void test_raw()
{
    namespace d = flz::detail;
    const Bytes base = generated_raw({});
    const std::vector<d::SensorRegion> found = d::find_sensor_regions(base);
    CHECK(found.size() == 1 && found[0].size == 640 * 480 * 2 && found[0].layout.width == 640 && found[0].layout.height == 480 &&
          !found[0].layout.big_endian && !found[0].layout.green_diagonal);
    RawSpec other;
    other.photometric = 32804;  // not a colour filter array: no sensor region
    const Bytes plain = generated_raw(other);
    CHECK(d::find_sensor_regions(plain).empty());
    for (int coding = 0; coding < 4; ++coding) {
        flz::CompressOptions options;
        options.context_model = coding == 1;
        options.byte_codes = coding == 2;
        options.token_cells = coding == 3;
        const Bytes packed = flz::compress(base, options);
        CHECK(flz::decompress(packed) == base);
        if (coding == 0)
            continue;
        CHECK(packed.size() > 10 && (packed[8] & 1) != 0 && packed[10] == static_cast<std::uint8_t>(d::CodeKind::kSensor));
        // The same file without what marks it as a raw photograph may have
        // its sensor data taken as an array of samples (sample_coding.hpp),
        // which knows nothing of the colour filter and packs these made-up
        // samples about as small: the sensor coding stays within a
        // hundredth of it.
        const std::size_t without = flz::compress(plain, options).size();
        if (packed.size() * 100 > without * 101) {
            std::fprintf(stderr, "sensor coding does not pay%s: %zu vs %zu\n", kCodings[static_cast<std::size_t>(coding)], packed.size(), without);
            ++g_failures;
        }
        options.level = flz::kMaxLevel;
        CHECK(flz::decompress(flz::compress(base, options)) == base);
    }
    // Layouts: big-endian, greens on the main diagonal, no pattern given,
    // sensor data at the end, X-Trans, a 3x3 pattern, 2x2 with the greens in a
    // row, strips apart (as packed data, raw_codecs.hpp); and one not taken: a
    // colour other than red, green and blue.
    std::vector<std::pair<RawSpec, bool>> variants(9);
    variants[0].first.big_endian = true;
    variants[1].first.green_diagonal = true;
    variants[2].first.pattern = false;
    variants[3].first.sensor_last = true;
    variants[4].first.colours = kXTrans;
    variants[5].first.colours = {1, 0, 1, 2, 1, 2, 1, 0, 1};
    variants[6].first.colours = {1, 1, 0, 2};
    variants[7].first.contiguous = false;
    variants[8].first.colours = {0, 1, 3, 2};
    for (std::size_t i = 0; i < variants.size(); ++i) {
        RawSpec& spec = variants[i].first;
        spec.seed = 80 + static_cast<std::uint32_t>(i);
        variants[i].second = i < 8;
        const Bytes raw = generated_raw(spec);
        const std::vector<d::SensorRegion> r = d::find_sensor_regions(raw);
        CHECK(r.size() == (variants[i].second ? 1u : 0u));
        // Strips apart: two-byte samples with the bytes between kept.
        if (i == 7)
            CHECK(r.size() == 1 && r[0].codec && r[0].codec->params.codec == d::SensorCodec::kPacked && r[0].codec->params.bits == 16);
        if (!r.empty()) {
            CHECK(r[0].layout.big_endian == spec.big_endian);
            CHECK(r[0].layout.pattern == !spec.colours.empty());
            if (spec.colours.empty())
                CHECK(r[0].layout.green_diagonal == spec.green_diagonal);
        }
        for (int coding = 1; coding < 3; ++coding)
            CHECK(round_trip(raw, flz::kDefaultLevel, coding) == raw);
    }
    // Fujifilm RAF: X-Trans with its pattern tag as stored, turned half way
    // round (the alignment finds it either way), and Bayer without the tag; a
    // width and height that are no multiples of the pattern.
    {
        RawSpec spec;
        spec.width = 646;
        spec.height = 484;
        spec.seed = 95;
        spec.colours = kXTrans;
        const Bytes raf = generated_raf(spec, true, false);
        const std::vector<d::SensorRegion> r = d::find_sensor_regions(raf);
        CHECK(r.size() == 1 && r[0].layout.pattern && r[0].layout.period == 6 && r[0].size == 646 * 484 * 2 &&
              !r[0].layout.big_endian);
        Bytes plain = raf;
        plain[0] = 'X';  // not a RAF file: no sensor region
        CHECK(d::find_sensor_regions(plain).empty());
        std::size_t sizes[2] = {};
        for (int coding = 1; coding < 4; ++coding) {
            flz::CompressOptions options;
            options.context_model = coding == 1;
            options.byte_codes = coding == 2;
            options.token_cells = coding == 3;
            const Bytes packed = flz::compress(raf, options);
            CHECK(flz::decompress(packed) == raf);
            CHECK(packed.size() > 10 && (packed[8] & 1) != 0 && packed[10] == static_cast<std::uint8_t>(d::CodeKind::kSensor));
            if (coding == 1) {
                sizes[0] = packed.size();
                // The same data without what marks it as a raw photograph
                // packs about as small on these made-up samples: the sensor
                // coding stays within a hundredth of it.
                const std::size_t without = flz::compress(plain, options).size();
                if (packed.size() * 100 > without * 101) {
                    std::fprintf(stderr, "sensor coding of X-Trans does not pay: %zu vs %zu\n", packed.size(), without);
                    ++g_failures;
                }
            }
        }
        const Bytes turned = generated_raf(spec, true, true);
        flz::CompressOptions options;
        options.context_model = true;
        const Bytes packed = flz::compress(turned, options);
        CHECK(flz::decompress(packed) == turned);
        sizes[1] = packed.size();
        if (sizes[1] * 1000 > sizes[0] * 1005) {
            std::fprintf(stderr, "X-Trans pattern turned round is not found: %zu vs %zu\n", sizes[1], sizes[0]);
            ++g_failures;
        }
        spec.colours.clear();
        const Bytes bayer = generated_raf(spec, false, false);
        const std::vector<d::SensorRegion> rb = d::find_sensor_regions(bayer);
        CHECK(rb.size() == 1 && !rb[0].layout.pattern);
        CHECK(round_trip(bayer, flz::kDefaultLevel, 1) == bayer);
        // Older cameras: X-Trans packed in 12 bits and Bayer in 14 (X-M1,
        // XF10), and containers without a TIFF header that are the samples
        // themselves in either byte order (FinePix S cameras); a container a
        // sample short is not taken.
        for (int kind = 0; kind < 5; ++kind) {
            RawSpec old = spec;
            old.colours = kind == 0 ? kXTrans : std::vector<std::uint8_t>{};
            old.raf_packed_bits = kind == 0 ? 12 : kind == 1 ? 14 : 0;
            old.raf_bare = kind >= 2;
            old.big_endian = kind == 3;
            Bytes file = generated_raf(old, kind == 0, false);
            if (kind == 4) {
                // The size in the header one sample less than the tags give.
                const std::size_t size = 646 * 484 * 2 - 2;
                for (int i = 0; i < 4; ++i)
                    file[104 + static_cast<std::size_t>(i)] = static_cast<std::uint8_t>(size >> (24 - 8 * i));
                CHECK(d::find_sensor_regions(file).empty());
                continue;
            }
            const std::vector<d::SensorRegion> ro = d::find_sensor_regions(file);
            CHECK(ro.size() == 1 && ro[0].layout.pattern == (kind == 0) && ro[0].layout.width == 646 &&
                  ro[0].layout.height == 484 && ro[0].offset + ro[0].size == file.size());
            if (ro.size() != 1)
                continue;
            if (kind < 2)
                CHECK(ro[0].codec && ro[0].codec->params.codec == d::SensorCodec::kPacked &&
                      ro[0].codec->params.bits == old.raf_packed_bits && ro[0].size == (646 * 484 * old.raf_packed_bits + 7) / 8);
            else
                CHECK(!ro[0].codec && ro[0].size == 646 * 484 * 2 && ro[0].layout.big_endian == old.big_endian);
            Bytes other = file;
            other[0] = 'X';
            for (int coding = 1; coding < 4; ++coding) {
                flz::CompressOptions options;
                options.context_model = coding == 1;
                options.byte_codes = coding == 2;
                options.token_cells = coding == 3;
                const Bytes packed = flz::compress(file, options);
                CHECK(flz::decompress(packed) == file);
                CHECK(packed.size() > 10 && (packed[8] & 1) != 0 && packed[10] == static_cast<std::uint8_t>(d::CodeKind::kSensor));
                if (coding == 1 && packed.size() * 100 > flz::compress(other, options).size() * 101) {
                    std::fprintf(stderr, "sensor coding of an older RAF %d does not pay\n", kind);
                    ++g_failures;
                }
            }
            flz::CompressOptions fast;
            fast.raw_speed = true;
            CHECK(flz::decompress(flz::compress(file, fast)) == file);
            // Damaged headers and tags.
            std::mt19937 damage(98 + static_cast<std::uint32_t>(kind));
            for (int trial = 0; trial < 60; ++trial) {
                Bytes bad = file;
                if (trial % 3 == 0)
                    bad.resize(damage() % bad.size());
                for (int k = 0; k < 1 + trial % 4 && !bad.empty(); ++k) {
                    const std::size_t at = trial % 2 == 0 ? damage() % 112 : 160 + old.preview + damage() % 40;
                    if (at < bad.size())
                        bad[at] = static_cast<std::uint8_t>(damage());
                }
                (void)d::find_sensor_regions(bad);
                if (trial % 20 == 0)
                    CHECK(round_trip(bad, flz::kDefaultLevel, 1) == bad);
            }
        }
        // Damaged headers, tags and container directories.
        std::mt19937 rng(97);
        for (int trial = 0; trial < 300; ++trial) {
            Bytes bad = raf;
            if (trial % 3 == 0)
                bad.resize(rng() % bad.size());
            const std::size_t container = 160 + spec.preview;
            for (int k = 0; k < 1 + trial % 5 && !bad.empty(); ++k) {
                const std::size_t at = trial % 2 == 0 ? rng() % 112 : container + rng() % 200;
                if (at < bad.size())
                    bad[at] = static_cast<std::uint8_t>(rng());
            }
            (void)d::find_sensor_regions(bad);
            if (trial % 50 == 0)
                CHECK(round_trip(bad, flz::kDefaultLevel, 1) == bad);
        }
    }
    // Fujifilm RAF with Fuji's lossless compressed data: X-Trans of 14 bits in
    // blocks of 96 columns (the width no multiple of them), Bayer of 12 and 16
    // bits, and samples past the width that are not zero. The samples are coded
    // by their own model and the compressed data made again exactly. Data that
    // would not be made again the same (a padding byte that is not zero) stays
    // with the rest.
    {
        std::vector<RawSpec> specs(4);
        for (std::size_t i = 0; i < specs.size(); ++i) {
            RawSpec& spec = specs[i];
            spec.width = 380;
            spec.height = 246;
            spec.seed = 100 + static_cast<std::uint32_t>(i);
            spec.colours = kXTransLater;
            spec.fuji_bits = 14;
            spec.fuji_block = 96;
        }
        specs[1].colours.clear();
        specs[1].fuji_bits = 12;
        specs[1].width = 400;
        specs[1].height = 300;
        specs[2].colours.clear();
        specs[2].fuji_bits = 16;
        specs[2].fuji_block = 48;
        specs[3].fuji_fill = true;
        for (std::size_t i = 0; i < specs.size(); ++i) {
            const RawSpec& spec = specs[i];
            const Bytes raf = generated_raf(spec, !spec.colours.empty(), false);
            const std::vector<d::SensorRegion> r = d::find_sensor_regions(raf);
            CHECK(r.size() == 1 && r[0].fuji && r[0].fuji->header.xtrans == !spec.colours.empty() &&
                  r[0].fuji->header.bits == spec.fuji_bits && r[0].layout.pattern == !spec.colours.empty() &&
                  r[0].offset + r[0].size == raf.size());
            Bytes plain = raf;
            plain[0] = 'X';
            for (int coding = 1; coding < 4; ++coding) {
                flz::CompressOptions options;
                options.context_model = coding == 1;
                options.byte_codes = coding == 2;
                options.token_cells = coding == 3;
                const Bytes packed = flz::compress(raf, options);
                CHECK(flz::decompress(packed) == raf);
                CHECK(packed.size() > 10 && (packed[8] & 1) != 0 && packed[10] == static_cast<std::uint8_t>(d::CodeKind::kSensor));
                if (coding == 1 && packed.size() * 100 >= flz::compress(plain, options).size() * 98) {
                    std::fprintf(stderr, "sensor coding of Fuji's compressed data %zu does not pay\n", i);
                    ++g_failures;
                }
            }
            if (i != 0)
                continue;
            // A padding byte that is not zero: the data stays with the rest.
            const Bytes data(raf.begin() + static_cast<std::ptrdiff_t>(r[0].offset), raf.end());
            // The end of the first block: after the header, the sizes and its data.
            const std::size_t first =
                16 + 16 + (std::size_t{data[16]} << 24 | std::size_t{data[17]} << 16 | std::size_t{data[18]} << 8 | data[19]);
            Bytes padded = raf;
            std::size_t pad = r[0].offset + first - 1;
            while (padded[pad] != 0)
                --pad;
            padded[pad] = 0x55;
            std::vector<std::uint16_t> samples;
            std::uint64_t width = 0;
            CHECK(!d::fuji_samples(std::span(padded).subspan(r[0].offset), *r[0].fuji, samples, width));
            CHECK(round_trip(padded, flz::kDefaultLevel, 1) == padded);
            // Damaged headers, block sizes and blocks.
            std::mt19937 rng(99);
            for (int trial = 0; trial < 60; ++trial) {
                Bytes bad = raf;
                for (int k = 0; k < 1 + trial % 3; ++k) {
                    const std::size_t at = r[0].offset + (trial % 2 == 0 ? rng() % 64 : rng() % data.size());
                    bad[at] = static_cast<std::uint8_t>(rng());
                }
                (void)d::find_sensor_regions(bad);
                if (trial % 10 == 0)
                    CHECK(round_trip(bad, flz::kDefaultLevel, 1) == bad);
            }
        }
    }
    // JPEG previews: in a RAF file before Fuji's compressed data, in a TIFF
    // raw file before the sensor data (with a thumbnail in it), and JPEG
    // images without a raw file: alone, two between other bytes, and one
    // that is not taken (marked progressive, its scan sequential). Each is
    // coded through its coefficients, also with -z.
    {
        RawSpec spec = small_fuji_raf();
        spec.jpeg = JpegSpec{};
        spec.jpeg->restart = 4;
        Bytes tiff_jpeg;
        {
            RawSpec tiff = small_raw();
            tiff.jpeg = JpegSpec{};
            tiff.jpeg->thumbnail = true;
            tiff.jpeg->seed = 141;
            tiff_jpeg = generated_raw(tiff);
        }
        JpegSpec alone;
        alone.seed = 142;
        alone.width = 640;
        alone.height = 480;
        Bytes mixed(5000);
        std::mt19937 bytes(143);
        for (std::uint8_t& x : mixed)
            x = static_cast<std::uint8_t>(bytes());
        JpegSpec first, second;
        first.seed = 144;
        second.seed = 145;
        second.components = 1;
        const Bytes a = generated_jpeg(first), b2 = generated_jpeg(second);
        mixed.insert(mixed.begin() + 1000, a.begin(), a.end());
        mixed.insert(mixed.end() - 700, b2.begin(), b2.end());
        JpegSpec progressive;
        progressive.progressive = true;
        const std::vector<std::pair<Bytes, std::vector<d::CodeKind>>> files{
            {generated_raf(spec, true, false), {d::CodeKind::kJpeg, d::CodeKind::kSensor}},
            {tiff_jpeg, {d::CodeKind::kJpeg, d::CodeKind::kJpeg, d::CodeKind::kSensor}},
            {generated_jpeg(alone), {d::CodeKind::kJpeg}},
            {mixed, {d::CodeKind::kJpeg, d::CodeKind::kJpeg}},
            {generated_jpeg(progressive), {}}};
        for (std::size_t i = 0; i < files.size(); ++i) {
            const Bytes& file = files[i].first;
            for (int coding = 1; coding < 4; ++coding) {
                flz::CompressOptions options;
                options.context_model = coding == 1;
                options.byte_codes = coding == 2;
                options.token_cells = coding == 3;
                const Bytes packed = flz::compress(file, options);
                CHECK(flz::decompress(packed) == file);
                if (region_kinds(packed, file.size()) != files[i].second) {
                    std::fprintf(stderr, "JPEG file %zu%s: regions not as expected\n", i, kCodings[static_cast<std::size_t>(coding)]);
                    ++g_failures;
                }
            }
        }
    }
    // Damaged directories and truncated files.
    std::mt19937 rng(91);
    for (int trial = 0; trial < 300; ++trial) {
        Bytes bad = base;
        if (trial % 3 == 0)
            bad.resize(rng() % bad.size());
        for (int k = 0; k < 1 + trial % 5 && !bad.empty(); ++k)
            bad[rng() % std::min<std::size_t>(bad.size(), 400)] = static_cast<std::uint8_t>(rng());
        (void)d::find_sensor_regions(bad);
        if (trial % 30 == 0)
            CHECK(round_trip(bad, flz::kDefaultLevel, 1 + trial % 2) == bad);
    }
    // A width whose double does not fit 64 bits is refused.
    {
        const Bytes small = generated_raw(small_raw());
        flz::CompressOptions options;
        options.context_model = true;
        const Bytes packed = flz::compress(small, options);
        const std::span<const std::uint8_t> stream(packed.data() + 8, packed.size() - 8);
        std::size_t at = 1, width_end = 0;
        std::uint64_t width = 0;
        std::vector<d::CodeRegion> table;
        CHECK(d::read_code_regions(stream, at, small.size(), table) && table.size() == 1);
        width_end = at;
        CHECK(d::read_varint(stream, width_end, width) && width == 256);
        Bytes bad(packed.begin(), packed.begin() + 8 + static_cast<std::ptrdiff_t>(at));
        d::write_varint(bad, std::uint64_t{1} << 63);
        bad.insert(bad.end(), packed.begin() + 8 + static_cast<std::ptrdiff_t>(width_end), packed.end());
        d::store_le32(bad.data() + 4, static_cast<std::uint32_t>(bad.size() - 8));
        bool refused = false;
        try {
            (void)flz::decompress(bad);
        } catch (const flz::Error&) {
            refused = true;
        }
        CHECK(refused);
    }
    // The bytes outside the regions and the regions join back for any layout of regions.
    for (int trial = 0; trial < 200; ++trial) {
        Bytes data(1 + rng() % 5000);
        for (std::uint8_t& x : data)
            x = static_cast<std::uint8_t>(rng());
        std::vector<d::CodeRegion> table;
        std::vector<Bytes> parts;
        for (std::size_t at = rng() % 50; at < data.size();) {
            const std::size_t size = std::min<std::size_t>(1 + rng() % 900, data.size() - at);
            table.push_back({at, size, rng() % 2 ? d::CodeKind::kSensor : d::CodeKind::kJpeg});
            parts.emplace_back(data.begin() + static_cast<std::ptrdiff_t>(at), data.begin() + static_cast<std::ptrdiff_t>(at + size));
            const std::size_t gaps = rng() % 3;
            at += size + gaps * (rng() % 70);
        }
        const Bytes rest = d::split_regions(data, table);
        Bytes out(data.size(), 0);
        for (std::size_t i = 0; i < table.size(); ++i)
            std::copy(parts[i].begin(), parts[i].end(), out.begin() + static_cast<std::ptrdiff_t>(table[i].offset));
        CHECK(d::place_rest(out, rest, table) && out == data);
        if (!rest.empty())
            CHECK(!d::place_rest(out, std::span<const std::uint8_t>(rest).first(rest.size() - 1), table));
    }
}

void test_compression_works()
{
    const Bytes zeros(1 << 20, 0);
    CHECK(flz::compress(zeros).size() < 1000);
    // Input that the other codings pack tighter than a container may claim
    // must still unpack.
    Bytes period(4 << 20);
    for (std::size_t i = 0; i < period.size(); ++i)
        period[i] = static_cast<std::uint8_t>("abcab"[i % 5]);
    for (const Bytes& data : {Bytes(4 << 20, 'x'), period})
        for (int coding = 0; coding < 4; ++coding)
            CHECK(round_trip(data, flz::kDefaultLevel, coding) == data);
    const Bytes empty;
    CHECK(flz::compress(empty).size() == 8);
    CHECK(flz::decompress(flz::compress(empty)).empty());
}

void test_deterministic()
{
    const auto inputs = generated_inputs(100000, 7);
    const Bytes& data = inputs.back().second;
    CHECK(flz::compress(data) == flz::compress(data));
}

// Lossless JPEG alone: frames of any bits, components, predictors and point
// transforms come back as their samples and their data again; Huffman tables
// that give a size two codes write either; damaged data is refused or gives
// some samples.
void test_lossless_jpeg()
{
    namespace d = flz::detail;
    std::mt19937 rng(101);
    int case_number = 0;
    for (const std::uint32_t bits : {8u, 12u, 14u, 16u})
        for (const std::uint32_t components : {1u, 2u, 4u})
            for (std::uint32_t predictor = 1; predictor <= 7; ++predictor) {
                ++case_number;
                const std::uint32_t rows = 9 + rng() % 20, columns = 5 + rng() % 30, transform = case_number % 5 == 0 ? 1 : 0;
                const bool repeat = case_number % 3 == 0, last = repeat && case_number % 2 == 0, zeros = case_number % 4 == 1;
                std::vector<std::uint16_t> samples(std::size_t{rows} * columns * components);
                const std::uint32_t top = (1u << (bits - transform)) - 1;
                for (std::size_t i = 0; i < samples.size(); ++i)
                    samples[i] = static_cast<std::uint16_t>(i % 11 == 0 ? rng() & top : (i * 37 / 5 + rng() % 9) & top);
                const Bytes frame = lossless_frame(samples, bits, rows, columns, components, predictor, transform, repeat, last, zeros);
                d::LosslessFrame f;
                CHECK(!frame.empty() && d::parse_lossless_frame(frame, f, last) && f.repeats == repeat);
                const std::span<const std::uint8_t> scan = std::span(frame).subspan(f.header_size);
                const std::size_t size = d::lossless_scan_size(scan);
                CHECK(size + 2 == scan.size());
                std::vector<std::uint16_t> back(samples.size());
                CHECK(d::decode_lossless(scan.first(size), f, back.data()) && back == samples);
                Bytes again;
                CHECK(d::encode_lossless(f, back.data(), again, zeros) && again.size() == size &&
                      std::equal(again.begin(), again.end(), scan.begin()));
                for (int trial = 0; trial < 20; ++trial) {
                    Bytes bad(scan.begin(), scan.begin() + static_cast<std::ptrdiff_t>(size));
                    if (trial % 2 == 0)
                        bad.resize(rng() % (bad.size() + 1));
                    else if (!bad.empty())
                        bad[rng() % bad.size()] ^= static_cast<std::uint8_t>(1u << (rng() % 8));
                    (void)d::decode_lossless(bad, f, back.data());
                }
            }
    // Headers not taken: a DCT frame, sampling factors other than 1, a
    // restart interval.
    const Bytes frame = lossless_frame(std::vector<std::uint16_t>(64, 5), 12, 8, 8, 1, 1, 0, false, false, false);
    std::size_t sof = 0;
    while (sof + 1 < frame.size() && !(frame[sof] == 0xFF && frame[sof + 1] == 0xC3))
        ++sof;
    d::LosslessFrame f;
    CHECK(d::parse_lossless_frame(frame, f));
    Bytes bad = frame;
    bad[sof + 1] = 0xC0;
    CHECK(!d::parse_lossless_frame(bad, f));
    bad = frame;
    bad[sof + 11] = 0x21;
    CHECK(!d::parse_lossless_frame(bad, f));
    bad = frame;
    const Bytes restart{0xFF, 0xDD, 0x00, 0x04, 0x00, 0x10};
    bad.insert(bad.begin() + 2, restart.begin(), restart.end());
    CHECK(!d::parse_lossless_frame(bad, f));
}

// The camera codecs (raw_codecs.hpp), through generated raw files: each is
// found, its samples are those it was made of, its parameters are written
// and read back, and the file comes back through FLZ, smaller than without
// the codec; damaged parameters are refused or make other bytes, never more.
void test_raw_codecs()
{
    namespace d = flz::detail;
    std::mt19937 rng(102);
    const std::vector<std::pair<CodecRaw, d::SensorCodec>> kinds{
        {CodecRaw::kPacked12, d::SensorCodec::kPacked},         {CodecRaw::kPadded14, d::SensorCodec::kPacked},
        {CodecRaw::kJpegTiles, d::SensorCodec::kLosslessJpeg},  {CodecRaw::kJpegSonyTiles, d::SensorCodec::kLosslessJpeg},
        {CodecRaw::kCanonSlices, d::SensorCodec::kLosslessJpeg}, {CodecRaw::kNikonLossy, d::SensorCodec::kNikon},
        {CodecRaw::kNikonLossless, d::SensorCodec::kNikon},      {CodecRaw::kOlympus, d::SensorCodec::kOlympus},
        {CodecRaw::kSony, d::SensorCodec::kSony},                {CodecRaw::kPanasonic, d::SensorCodec::kPanasonic},
        {CodecRaw::kPhaseOne, d::SensorCodec::kPhaseOne}};
    for (const auto& [kind, codec] : kinds) {
        const CodecRawSpec spec = small_codec_raw(kind);
        const Bytes raw = generated_codec_raw(spec);
        const std::vector<d::SensorRegion> found = d::find_sensor_regions(raw);
        if (found.size() != 1 || !found[0].codec || found[0].codec->params.codec != codec) {
            std::fprintf(stderr, "codec raw %d not found\n", static_cast<int>(kind));
            ++g_failures;
            continue;
        }
        d::CodecSource source = *found[0].codec;
        const std::span<const std::uint8_t> region = std::span(raw).subspan(static_cast<std::size_t>(found[0].offset),
                                                                             static_cast<std::size_t>(found[0].size));
        std::vector<std::uint16_t> samples;
        if (!d::codec_samples(region, source, samples)) {
            std::fprintf(stderr, "codec raw %d: samples do not make its bytes\n", static_cast<int>(kind));
            ++g_failures;
            continue;
        }
        const std::vector<std::uint16_t> expected = codec_raw_samples(spec);
        std::vector<std::uint16_t> unshifted = samples;
        for (std::uint16_t& v : unshifted)
            v = static_cast<std::uint16_t>(v << source.params.shift);
        // The grid may hold padding past the image: compare the image.
        bool same = source.params.grid.width >= spec.width && source.params.grid.height >= spec.height;
        for (std::size_t y = 0; same && y < spec.height; ++y)
            for (std::size_t x = 0; same && x < spec.width; ++x)
                same = unshifted[y * source.params.grid.width + x] == expected[y * spec.width + x];
        CHECK(same);
        CHECK(source.params.shift == (kind == CodecRaw::kJpegSonyTiles ? 2u : 0u));
        Bytes params;
        d::write_codec_params(params, source.params);
        d::CodecParams read;
        CHECK(d::read_codec_params(params, codec, found[0].size, read));
        Bytes again(region.size());
        std::vector<std::uint16_t> copy = samples;
        CHECK(d::codec_restore(copy, read, again) && std::equal(again.begin(), again.end(), region.begin()));
        for (int trial = 0; trial < 200; ++trial) {
            Bytes bad = params;
            if (trial % 2 == 0)
                bad.resize(rng() % bad.size());
            else
                bad[rng() % bad.size()] ^= static_cast<std::uint8_t>(1u << (rng() % 8));
            if (!d::read_codec_params(bad, codec, found[0].size, read) || read.grid.width * read.grid.height != samples.size())
                continue;
            copy = samples;
            (void)d::codec_restore(copy, read, again);
        }
        // Through FLZ, every coding; smaller than the same file whose raw directory names another compression.
        CodecRawSpec other = spec;
        other.compression_override = 99;
        const Bytes plain = generated_codec_raw(other);
        CHECK(d::find_sensor_regions(plain).empty());
        for (int coding = 1; coding < 4; ++coding) {
            flz::CompressOptions options;
            options.context_model = coding == 1;
            options.byte_codes = coding == 2;
            options.token_cells = coding == 3;
            const Bytes packed = flz::compress(raw, options);
            CHECK(flz::decompress(packed) == raw);
            CHECK(packed.size() > 10 && (packed[8] & 1) != 0 && packed[10] == static_cast<std::uint8_t>(d::CodeKind::kSensor));
            // Panasonic's blocks of 16 bytes are records, which byte codes
            // have contexts for, and the generated picture is far more
            // regular than a photograph, where the sensor model is a tenth
            // smaller: here it need only come close.
            const std::size_t without = flz::compress(plain, options).size();
            if (packed.size() * 100 >= without * (kind == CodecRaw::kPanasonic ? 104 : 98)) {
                std::fprintf(stderr, "codec raw %d does not pay%s: %zu vs %zu\n", static_cast<int>(kind),
                             kCodings[static_cast<std::size_t>(coding)], packed.size(), without);
                ++g_failures;
            }
        }
    }
    // Pieces too short, a tile list that is neither row by row nor column by
    // column, a Nikon file without its table that its strip does not fit as
    // packed: not taken.
    {
        Bytes raw = generated_codec_raw(small_codec_raw(CodecRaw::kJpegSonyTiles));
        const d::raw_detail::Tiff t(raw);
        d::raw_detail::Directory dir;
        CHECK(d::raw_detail::read_directory(t, t.u32(4), dir));
        d::raw_detail::Directory sub;
        CHECK(d::raw_detail::read_directory(t, d::raw_detail::value(t, dir.sub_ifds, 0), sub));
        // Swap the first two tiles of the list.
        const std::size_t at = static_cast<std::size_t>(sub.tile_offsets.at);
        std::swap_ranges(raw.begin() + static_cast<std::ptrdiff_t>(at), raw.begin() + static_cast<std::ptrdiff_t>(at + 4),
                         raw.begin() + static_cast<std::ptrdiff_t>(at + 4));
        const std::size_t counts = static_cast<std::size_t>(sub.tile_counts.at);
        std::swap_ranges(raw.begin() + static_cast<std::ptrdiff_t>(counts), raw.begin() + static_cast<std::ptrdiff_t>(counts + 4),
                         raw.begin() + static_cast<std::ptrdiff_t>(counts + 4));
        CHECK(d::find_sensor_regions(raw).empty());
        flz::CompressOptions options;
        options.context_model = true;
        CHECK(flz::decompress(flz::compress(raw, options)) == raw);
    }
}

// A TIFF raw file whose 1.3 MB of colour filter array data has a compression
// FLZ does not know: random bytes, or bytes that shrink.
Bytes opaque_raw(bool random)
{
    TiffWriter t;
    const std::size_t size = 1300000, data_at = 4096;
    const std::vector<TiffTag> tags{{256, 4, {1024}}, {257, 4, {1000}}, {258, 3, {14}}, {259, 3, {34892}},
                                    {262, 3, {32803}}, {273, 4, {static_cast<std::uint32_t>(data_at)}},
                                    {277, 3, {1}}, {279, 4, {static_cast<std::uint32_t>(size)}}};
    t.b.assign(data_at + size + 100, 0);
    t.b[0] = t.b[1] = 'I';
    t.put16(2, 42);
    t.put32(4, 8);
    t.write_ifd(8, tags, 0);
    std::mt19937 rng(111);
    for (std::size_t k = 0; k < size; ++k)
        t.b[data_at + k] = static_cast<std::uint8_t>(random ? rng() : (k * 7 / 3) % 19);
    return t.b;
}

// Camera data no coder here takes: a TIFF raw image of a compression FLZ
// does not know is kept as it is when it hardly shrinks (random bytes) and
// coded as usual when it shrinks; a CR3 file's raw track is kept as it is
// either way.
void test_stored()
{
    namespace d = flz::detail;
    const auto kind_of = [](const Bytes& packed) { return packed.size() > 10 && (packed[8] & 1) != 0 ? packed[10] : 0; };
    flz::CompressOptions options;
    options.context_model = true;
    for (const bool random : {true, false}) {
        const Bytes raw = opaque_raw(random);
        const std::vector<d::SensorRegion> found = d::find_sensor_regions(raw);
        CHECK(found.size() == 1 && found[0].stored == 1 && found[0].size == 1300000);
        const Bytes packed = flz::compress(raw, options);
        CHECK(flz::decompress(packed) == raw);
        CHECK((kind_of(packed) == static_cast<std::uint8_t>(d::CodeKind::kStored)) == random);
    }
    // A CR3 file: ftyp "crx ", a moov box with a track whose sample
    // description holds a CMP1 box, its sample size and chunk offset, then
    // the data, compressible as it is.
    Bytes cr3;
    const auto box = [](const char* type, const Bytes& body) {
        Bytes b(8);
        const std::size_t size = 8 + body.size();
        for (int k = 0; k < 4; ++k) {
            b[static_cast<std::size_t>(k)] = static_cast<std::uint8_t>(size >> (24 - 8 * k));
            b[static_cast<std::size_t>(4 + k)] = static_cast<std::uint8_t>(type[k]);
        }
        b.insert(b.end(), body.begin(), body.end());
        return b;
    };
    const auto be32 = [](std::uint32_t v) { return Bytes{static_cast<std::uint8_t>(v >> 24), static_cast<std::uint8_t>(v >> 16),
                                                          static_cast<std::uint8_t>(v >> 8), static_cast<std::uint8_t>(v)}; };
    const std::uint32_t size = 1200000;
    Bytes stsd = be32(0), stsz = be32(0), stco = be32(0);
    for (const Bytes& part : {be32(1), be32(0)})  // the count and the offset, set below
        stco.insert(stco.end(), part.begin(), part.end());
    stsd.insert(stsd.end(), {'C', 'R', 'A', 'W', 'C', 'M', 'P', '1', 0, 0});
    for (const Bytes& part : {be32(size), be32(1)})
        stsz.insert(stsz.end(), part.begin(), part.end());
    Bytes ftyp = box("ftyp", Bytes{'c', 'r', 'x', ' ', 0, 0, 0, 1});
    // The chunk offset: after ftyp, moov and the mdat header.
    for (int pass = 0; pass < 2; ++pass) {
        Bytes stbl;
        for (const Bytes& b : {box("stsd", stsd), box("stsz", stsz), box("stco", stco)})
            stbl.insert(stbl.end(), b.begin(), b.end());
        const Bytes moov = box("moov", box("trak", box("mdia", box("minf", box("stbl", stbl)))));
        const std::uint32_t offset = static_cast<std::uint32_t>(ftyp.size() + moov.size() + 8);
        stco = be32(0);
        for (const Bytes& part : {be32(1), be32(offset)})
            stco.insert(stco.end(), part.begin(), part.end());
        if (pass == 1) {
            Bytes data(size);
            for (std::size_t k = 0; k < size; ++k)
                data[k] = static_cast<std::uint8_t>(k * 7 / 3 % 19);
            cr3 = ftyp;
            cr3.insert(cr3.end(), moov.begin(), moov.end());
            const Bytes mdat = box("mdat", data);
            cr3.insert(cr3.end(), mdat.begin(), mdat.end());
        }
    }
    const std::vector<d::SensorRegion> found = d::find_sensor_regions(cr3);
    CHECK(found.size() == 1 && found[0].stored == 2 && found[0].size == size && found[0].offset + size == cr3.size());
    const Bytes packed = flz::compress(cr3, options);
    CHECK(flz::decompress(packed) == cr3 && kind_of(packed) == static_cast<std::uint8_t>(d::CodeKind::kStored));
}

void test_golden(const fs::path& dir)
{
    for (const char* name : {"sample.txt", "sample.bin"}) {
        const Bytes original = read_file(dir / name);
        std::string stem = name;
        stem[stem.find('.')] = '_';
        for (int level : {0, 3, 4}) {
            const Bytes packed = read_file(dir / (stem + "_m" + std::to_string(level) + ".flz"));
            CHECK(flz::decompress(packed) == original);
        }
        for (int level = flz::kMinLevel; level <= flz::kMaxLevel; ++level) {
            CHECK(round_trip(original, level) == original);
            CHECK(round_trip(original, level, 1) == original);
            CHECK(round_trip(original, level, 2) == original);
        }
        // Archives made with the context model, fixed when each coding was
        // introduced: level 3, and level 4 (rich text contexts for sample.txt).
        CHECK(flz::decompress(read_file(dir / (stem + "_m3x.flz"))) == original);
        CHECK(flz::decompress(read_file(dir / (stem + "_m4x.flz"))) == original);
        // And one made with byte codes.
        CHECK(flz::decompress(read_file(dir / (stem + "_m3y.flz"))) == original);
    }
    // An archive of token cells.
    CHECK(flz::decompress(read_file(dir / "sample_txt_m4z.flz")) == read_file(dir / "sample.txt"));
    // Archives of a generated XML document, transformed.
    const Bytes xml = generated_xml(300000, 41);
    CHECK(flz::decompress(read_file(dir / "xml_m3x.flz")) == xml);
    CHECK(flz::decompress(read_file(dir / "xml_m3y.flz")) == xml);
    // Archives of generated source text, with indents transformed.
    const Bytes source = generated_source(300000, 51);
    CHECK(flz::decompress(read_file(dir / "source_m3x.flz")) == source);
    CHECK(flz::decompress(read_file(dir / "source_m3y.flz")) == source);
    CHECK(flz::decompress(read_file(dir / "source_m3z.flz")) == source);
    // Archives of generated executables, with code region tables; the 64-bit
    // Arm one with word contexts, x86 ones with branch streams and with field
    // streams, the last two with unwind and exception tables.
    for (const auto& [name, data] : executables()) {
        if (name == "universal Mach-O") {
            CHECK(flz::decompress(read_file(dir / "exe_universal_m3x.flz")) == data);
            CHECK(flz::decompress(read_file(dir / "exe_universal_m3y.flz")) == data);
        }
        if (name == "arm64 Mach-O")
            CHECK(flz::decompress(read_file(dir / "exe_arm64_m3x.flz")) == data);
        if (name == "x86-64 ELF with data references") {
            CHECK(flz::decompress(read_file(dir / "exe_x86_64_m3x.flz")) == data);
            CHECK(flz::decompress(read_file(dir / "exe_x86_64_fields_m3y.flz")) == data);
        }
        if (name == "x86 ELF") {
            CHECK(flz::decompress(read_file(dir / "exe_x86_m3x.flz")) == data);
            CHECK(flz::decompress(read_file(dir / "exe_x86_m3y.flz")) == data);
            CHECK(flz::decompress(read_file(dir / "exe_x86_fields_m3x.flz")) == data);
        }
        if (name == "x86-64 ELF with unwind tables")
            CHECK(flz::decompress(read_file(dir / "exe_unwind_x86_64_m3y.flz")) == data);
        if (name == "Arm ELF with unwind tables")
            CHECK(flz::decompress(read_file(dir / "exe_unwind_arm_m3x.flz")) == data);
    }
    // Archives of a generated raw photograph, its sensor data coded by its own model.
    const Bytes raw = generated_raw(small_raw());
    CHECK(flz::decompress(read_file(dir / "raw_m3x.flz")) == raw);
    CHECK(flz::decompress(read_file(dir / "raw_m3y.flz")) == raw);
    // And with the networks of the Bayer coder.
    CHECK(flz::decompress(read_file(dir / "raw_net_m3x.flz")) == raw);
    // And of generated X-Trans RAF files, with 14-bit samples and with Fuji's
    // compressed data.
    CHECK(flz::decompress(read_file(dir / "raw_xtrans_m3x.flz")) == generated_raf(small_raf(), true, false));
    CHECK(flz::decompress(read_file(dir / "raw_fuji_m3x.flz")) == generated_raf(small_fuji_raf(), true, false));
    // Both again with the networks of patterns.
    CHECK(flz::decompress(read_file(dir / "raw_xtrans_net_m3x.flz")) == generated_raf(small_raf(), true, false));
    CHECK(flz::decompress(read_file(dir / "raw_fuji_net_m3x.flz")) == generated_raf(small_fuji_raf(), true, false));
    // And with -r, their samples by the quick coder of X-Trans.
    CHECK(flz::decompress(read_file(dir / "raw_xtrans_r.flz")) == generated_raf(small_raf(), true, false));
    CHECK(flz::decompress(read_file(dir / "raw_fuji_r.flz")) == generated_raf(small_fuji_raf(), true, false));
    // And of one with a JPEG preview, coded through its coefficients.
    CHECK(flz::decompress(read_file(dir / "raw_jpeg_m3x.flz")) == generated_raf(small_jpeg_raf(), true, false));
    // And of a progressive JPEG image.
    CHECK(flz::decompress(read_file(dir / "jpeg_progressive_m3x.flz")) == read_file(dir / "progressive_imageio.jpg"));
    // And of PNG images coded through their pixels: one written by Pillow,
    // whose deflate data differs from zlib's, and a 16-bit one.
    // The same Pillow image and an RGBA one coded with the pixel networks.
    for (const auto& [archive, image] : {std::pair{"png_pillow_m3x.flz", "png_pillow_rgb.png"}, std::pair{"png_rgb16_m3y.flz", "png_zlib6_rgb16.png"},
                                         std::pair{"png_pillow_net_m3x.flz", "png_pillow_rgb.png"}, std::pair{"png_rgba_net_m3x.flz", "png_zlib6f_rgba.png"}}) {
        const Bytes packed = read_file(dir / archive);
        const Bytes png = read_file(dir / image);
        CHECK(flz::decompress(packed) == png);
        CHECK(region_kinds(packed, png.size()) == std::vector<flz::detail::CodeKind>{flz::detail::CodeKind::kPng});
    }
    for (const char* archive : {"pdf_m3y.flz", "pdf_m3x.flz"}) {
        const Bytes packed = read_file(dir / archive);
        const Bytes pdf = read_file(dir / "pdf_sample.pdf");
        CHECK(flz::decompress(packed) == pdf);
        CHECK(region_kinds(packed, pdf.size()) == std::vector<flz::detail::CodeKind>{flz::detail::CodeKind::kPdf});
    }
    // And of H.264 videos: Apple's encoder in a QuickTime file, libx264 in MP4.
    for (const auto& [archive, video] : {std::pair{"video_m3y.flz", "video_apple.mov"}, std::pair{"video_m3x.flz", "video_x264.mp4"}}) {
        const Bytes packed = read_file(dir / archive);
        const Bytes original = read_file(dir / video);
        CHECK(flz::decompress(packed) == original);
        CHECK(region_kinds(packed, original.size()) == std::vector<flz::detail::CodeKind>{flz::detail::CodeKind::kVideo});
    }
    // And of a ZIP file whose members are decompressed in place, a PDF
    // document among them with its streams decompressed too.
    for (const char* archive : {"zip_m3y.flz", "zip_m3x.flz"}) {
        const Bytes packed = read_file(dir / archive);
        const Bytes zip = read_file(dir / "zip_sample.zip");
        CHECK(flz::decompress(packed) == zip);
        CHECK(region_kinds(packed, zip.size()) == std::vector<flz::detail::CodeKind>{flz::detail::CodeKind::kZip});
    }
    // And of a text that is largely numbers, its numerals coded as numbers.
    for (const char* archive : {"numbers_m3y.flz", "numbers_m3x.flz"}) {
        const Bytes packed = read_file(dir / archive);
        const Bytes numbers = read_file(dir / "numbers_sample.txt");
        CHECK(flz::decompress(packed) == numbers);
        CHECK(region_kinds(packed, numbers.size()) == std::vector<flz::detail::CodeKind>{flz::detail::CodeKind::kNumbers});
    }
    // And of a file with arrays of binary samples, coded as samples: in
    // pieces with codes of their own, and as an earlier build wrote them,
    // all in one code.
    for (const char* archive : {"samples_m3y.flz", "samples_m3x.flz", "samples_shared_m3y.flz", "samples_shared_m3x.flz"}) {
        const Bytes packed = read_file(dir / archive);
        const Bytes samples = read_file(dir / "samples_sample.bin");
        CHECK(flz::decompress(packed) == samples);
        CHECK(region_kinds(packed, samples.size()) == std::vector<flz::detail::CodeKind>{flz::detail::CodeKind::kSamples});
    }
    // And of raw files whose sensor data a camera codec holds: lossless JPEG
    // tiles two by two, column by column, with low bits 0; Nikon's lossy data
    // with a split; packed data with padded rows; Olympus's data; Sony's
    // blocks; Panasonic's codes; Phase One's rows from both ends.
    CHECK(flz::decompress(read_file(dir / "raw_ljpeg_m3x.flz")) == generated_codec_raw(small_codec_raw(CodecRaw::kJpegSonyTiles)));
    CHECK(flz::decompress(read_file(dir / "raw_nikon_m3x.flz")) == generated_codec_raw(small_codec_raw(CodecRaw::kNikonLossy)));
    CHECK(flz::decompress(read_file(dir / "raw_nikon_net_m3x.flz")) == generated_codec_raw(small_codec_raw(CodecRaw::kNikonLossy)));
    CHECK(flz::decompress(read_file(dir / "raw_packed_m3y.flz")) == generated_codec_raw(small_codec_raw(CodecRaw::kPadded14)));
    CHECK(flz::decompress(read_file(dir / "raw_olympus_m3x.flz")) == generated_codec_raw(small_codec_raw(CodecRaw::kOlympus)));
    CHECK(flz::decompress(read_file(dir / "raw_sony_m3x.flz")) == generated_codec_raw(small_codec_raw(CodecRaw::kSony)));
    CHECK(flz::decompress(read_file(dir / "raw_panasonic_m3x.flz")) == generated_codec_raw(small_codec_raw(CodecRaw::kPanasonic)));
    CHECK(flz::decompress(read_file(dir / "raw_phase_one_m3x.flz")) == generated_codec_raw(small_codec_raw(CodecRaw::kPhaseOne)));
}

// Records of 28 bytes, as a star catalogue holds them: two floating-point
// numbers of 8 bytes with bits that no model foresees, two letters, a 16-bit
// number and two numbers of 4 bytes.
Bytes generated_records(std::size_t count, std::uint32_t seed)
{
    std::mt19937 rng(seed);
    Bytes v;
    v.reserve(count * 28);
    const auto put = [&](std::uint64_t value, int bytes) {
        for (int b = 0; b < bytes; ++b)
            v.push_back(static_cast<std::uint8_t>(value >> (8 * b)));
    };
    for (std::size_t i = 0; i < count; ++i) {
        put(0x4000000000000000u + (std::uint64_t{i} << 34) + (rng() & 0x3FFFFFFFFu), 8);
        put(0x3FE0000000000000u + (std::uint64_t{rng() & 0xFFFFF} << 32) + rng(), 8);
        v.push_back(static_cast<std::uint8_t>("ABFGKM"[rng() % 6]));
        v.push_back(static_cast<std::uint8_t>('0' + rng() % 10));
        put(600 + rng() % 400, 2);
        for (int k = 0; k < 2; ++k)
            put((rng() & 1 ? 0x80000000u : 0u) + 0x33000000u + (rng() & 0x1FFFFFFu), 4);
    }
    return v;
}

// Lines of a table in which every column takes after the one above it: names
// and codes of letters and digits, of which a line changes a few or, with
// `fresh`, every one for another of its kind. The lines are not all of one length.
Bytes generated_columns(std::size_t lines, std::uint32_t seed, bool fresh)
{
    std::mt19937 rng(seed);
    std::string line = "  QK  4a17   bd  9c03-f1   0x77e2  AB   31dd   zq  k08-77  ";
    Bytes v;
    for (std::size_t i = 0; i < lines; ++i) {
        for (std::size_t change = 0; change < (fresh ? line.size() : 6); ++change) {
            char& c = line[fresh ? change : rng() % line.size()];
            if (c >= '0' && c <= '9')
                c = static_cast<char>('0' + (c - '0' + 1 + (fresh || rng() % 8 == 0 ? rng() % 10 : 0)) % 10);
            else if (c >= 'a' && c <= 'z')
                c = static_cast<char>('a' + (c - 'a' + 1 + rng() % (fresh ? 26 : 2)) % 26);
            else if (c >= 'A' && c <= 'Z')
                c = static_cast<char>('A' + rng() % 26);
        }
        v.insert(v.end(), line.begin(), line.end());
        v.insert(v.end(), rng() % 4, std::uint8_t{'.'});
        v.push_back(static_cast<std::uint8_t>(i & 0xFF));
        v.push_back(static_cast<std::uint8_t>(rng() & 0xFF));
    }
    return v;
}

// The context modes of byte codes (table_coding.hpp): records of one length
// are coded by the place in the record, tables by the byte above; each comes
// back exactly, at every level. Every context stays within the map. A record
// length below the least is refused. Text that is half a table is coded with
// byte codes where they are smaller than token cells.
void test_literal_contexts(const fs::path& dir)
{
    using namespace flz::detail;
    for (std::uint32_t length = kMinRecord; length <= kMaxRecord; ++length) {
        const Record record(length);
        CHECK(context_map_end(kContextRecord, record) <= kLiteralContexts);
        CHECK(record.bits >= 2 && record.bits <= 8);
        CHECK(record.context(length - 1, 255) + 1 == context_map_end(kContextRecord, record));
        CHECK(record.context(std::uint64_t{length} * 5, 0) == 0);
    }
    for (std::uint32_t mode = 0; mode < kContextModes; ++mode)
        for (int b = 0; b < 256; ++b) {
            const auto byte = static_cast<std::uint8_t>(b);
            const auto other = static_cast<std::uint8_t>(b * 7 + 3);
            CHECK(literal_context({static_cast<std::uint64_t>(b), byte, other, byte, other, static_cast<std::uint64_t>(b)}, mode, Record(28)) < kLiteralContexts);
        }

    flz::CompressOptions codes;
    codes.level = 3;
    codes.byte_codes = true;
    // The context mode of the first block: it follows the file's 8 bytes, the
    // header flags and the block's two numbers of 32 bits; the record length
    // less one follows it.
    constexpr std::size_t kModeByte = 17;
    const auto first_mode = [](const Bytes& packed) { return std::uint32_t{packed.at(kModeByte)} & 7u; };
    const auto record_of = [](const Bytes& packed) { return ((packed.at(kModeByte) >> 3 | packed.at(kModeByte + 1) << 5) & 0xFF) + 1; };
    const Bytes records = generated_records(3000, 801), columns = generated_columns(3000, 802, false), kinds = generated_columns(1500, 804, true);
    for (const Bytes* data : {&records, &columns, &kinds}) {
        for (int level = flz::kMinLevel; level <= flz::kMaxLevel; ++level) {
            flz::CompressOptions options = codes;
            options.level = level;
            const Bytes packed = flz::compress(*data, options);
            CHECK(flz::decompress(packed) == *data);
            CHECK(flz::compress(*data, options) == packed);
        }
    }
    const Bytes packed = flz::compress(records, codes);
    CHECK(packed.at(8) == flz::detail::kByteCodes);
    CHECK(first_mode(packed) == kContextRecord);
    CHECK(record_of(packed) == 28);
    // About 18 of a record's 28 bytes are bits that no model foresees.
    CHECK(packed.size() < records.size() * 3 / 4);
    CHECK(first_mode(flz::compress(columns, codes)) == kContextAbove);
    CHECK(first_mode(flz::compress(kinds, codes)) == kContextClasses);
    // Archives with each of these modes, made when they were introduced.
    CHECK(flz::decompress(read_file(dir / "records_m3y.flz")) == records);
    CHECK(flz::decompress(read_file(dir / "columns_m3y.flz")) == columns);
    CHECK(flz::decompress(read_file(dir / "kinds_m3y.flz")) == kinds);

    // Record lengths of one and two bytes have modes of their own.
    for (const std::uint32_t length : {1u, 2u}) {
        Bytes damaged = packed;
        damaged[kModeByte] = static_cast<std::uint8_t>((length - 1) << 3 | kContextRecord);
        damaged[kModeByte + 1] = static_cast<std::uint8_t>(damaged[kModeByte + 1] & 0xF8);
        std::string what;
        try {
            (void)flz::decompress(damaged);
        } catch (const flz::Error& e) {
            what = e.what();
        }
        CHECK(what.find("record length") != std::string::npos);
    }

    // Text of which a part is binary: the automatic coding is as small as
    // byte codes alone, where those are smaller.
    Bytes mixed;
    const Bytes words = generated_text(300000, 803);
    for (std::size_t i = 0, w = 0; w + 60 <= words.size(); ++i, w += 60) {
        mixed.insert(mixed.end(), words.begin() + static_cast<std::ptrdiff_t>(w), words.begin() + static_cast<std::ptrdiff_t>(w + 60));
        mixed.insert(mixed.end(), records.begin() + static_cast<std::ptrdiff_t>(i % 3000 * 28), records.begin() + static_cast<std::ptrdiff_t>(i % 3000 * 28 + 12));
    }
    flz::CompressOptions automatic;
    automatic.level = 3;
    automatic.token_cells = true;
    const Bytes best = flz::compress(mixed, automatic);
    CHECK(flz::decompress(best) == mixed);
    CHECK(best.size() <= flz::compress(mixed, codes).size());
}

// The samples of a scan-like picture: clouds, a slope that differs by the
// channel, noise, a dark frame at its left, and values spread by a tone
// curve so that some never come.
std::vector<std::uint16_t> generated_scan(const flz::detail::ImageLayout& layout, std::uint32_t seed)
{
    std::mt19937 rng(seed);
    constexpr std::uint32_t kCell = 8;
    const std::uint32_t across = layout.width / kCell + 2, down = layout.height / kCell + 2;
    std::vector<int> cloud(std::size_t{across} * down);
    for (int& v : cloud)
        v = static_cast<int>(rng() % 80);
    const int top = layout.depth == 8 ? 255 : 65535, unit = layout.depth == 8 ? 1 : 64;
    std::vector<std::uint16_t> samples;
    for (std::uint32_t y = 0; y < layout.height; ++y)
        for (std::uint32_t x = 0; x < layout.width; ++x) {
            const std::size_t cell = std::size_t{y / kCell} * across + x / kCell;
            const int right = static_cast<int>(x % kCell), low = static_cast<int>(y % kCell), full = static_cast<int>(kCell);
            const int clouds = ((cloud[cell] * (full - right) + cloud[cell + 1] * right) * (full - low) +
                                (cloud[cell + across] * (full - right) + cloud[cell + across + 1] * right) * low) / (full * full);
            const int shared = static_cast<int>(rng() % 5);
            for (int c = 0; c < layout.channels; ++c) {
                const int own = static_cast<int>(rng() % 4);
                const int level = 60 + clouds + static_cast<int>(x) * c / 16 + shared + own;
                samples.push_back(static_cast<std::uint16_t>(x < layout.width / 8 ? 0 : std::min(level * unit * 5 / 4, top)));
            }
        }
    return samples;
}
// Damages `packed`, which unpacks to `input`, in `times` places, one at a
// time, half of them near its start, where the tables stand: it must be
// refused or unpack to something else, and never read outside itself.
void check_damage(const Bytes& packed, const Bytes& input, int times, std::uint32_t seed)
{
    std::mt19937 rng(seed);
    for (int k = 0; k < times; ++k) {
        Bytes bad = packed;
        const std::size_t reach = k % 2 == 0 ? std::min<std::size_t>(packed.size(), 200) : packed.size();
        const std::size_t at = rng() % reach;
        const auto by = static_cast<std::uint8_t>(1 + rng() % 255);
        bad[at] = static_cast<std::uint8_t>(bad[at] ^ by);
        if (k % 8 == 7)
            bad.resize(at);
        try {
            CHECK(flz::decompress(bad) != input || bad.size() == packed.size());
        } catch (const flz::Error&) {
        }
    }
}


// Pictures coded with trained filters: exact at every shape, depth and number
// of channels, over bands, with few filters and many; smaller than the
// general picture coder's; no damaged code read outside its picture. In a
// file, a picture is found where it lies, to its first row and pixel, also
// between other data, in the right byte order, and within limits of time and
// memory.
void test_trained_pictures()
{
    namespace d = flz::detail;
    namespace t = d::trained_detail;
    // The solver: x = 3, -2 and 1/2 of whole-number equations.
    {
        std::vector<t::Real> x;
        CHECK(t::solve({8, 2, 4, 22, 0, 10, 2, -13, 0, 0, 20, 18}, 3, x) && x.size() == 3);
        CHECK(x[0].rounded(10, 1 << 20) == 3 << 10 && x[1].rounded(10, 1 << 20) == -(2 << 10) && x[2].rounded(10, 1 << 20) == 1 << 9);
        CHECK(!t::solve({0, 1, 1, 1, 4, 5}, 2, x));
        CHECK(t::Real(7).rounded(0, 5) == 5 && t::Real(-7).rounded(1, 100) == -14 && (t::Real(1) / t::Real(3)).rounded(2, 100) == 1 && t::Real(0).rounded(60, 9) == 0);
        CHECK((t::Real(INT64_MAX) * t::Real(INT64_MAX)).rounded(-63, INT64_MAX) > INT64_MAX - 8 && (t::Real(1) - t::Real(INT64_MAX)).rounded(0, INT64_MAX) == -INT64_MAX);
    }
    // The logarithms rise, and the ones of powers of two are even steps.
    {
        const t::Logarithm& log = t::Logarithm::get();
        bool rises = true;
        for (std::int64_t v = 1; v < 20000; ++v)
            rises = rises && log.odds(v + 1, v) >= 0 && log.odds(v, v) == 0;
        CHECK(rises && log.odds(2, 1) == 177 && log.odds(1024, 1) == 1774 && log.odds(1, 1024) == -1774 && log.odds(std::int64_t{1} << 60, 1) == 2047);
    }
    const auto layout_of = [](std::uint32_t width, std::uint32_t height, int channels, int depth) {
        d::ImageLayout l;
        l.width = width;
        l.height = height;
        l.channels = static_cast<std::uint8_t>(channels);
        l.depth = static_cast<std::uint8_t>(depth);
        return l;
    };
    const auto decoded = [](const Bytes& code, const d::ImageLayout& layout, std::vector<std::uint16_t>& back) {
        d::TrainedCode read;
        back.assign(std::size_t{layout.width} * layout.height * layout.channels, 0);
        if (!read.read(code, layout))
            return false;
        for (std::size_t b = read.bands(); b-- > 0;) {
            std::vector<std::uint16_t> samples;
            if (!read.decode(b, samples))
                return false;
            const std::size_t begin = read.band_begin(b);
            CHECK(begin + samples.size() <= back.size());
            std::copy(samples.begin(), samples.end(), back.begin() + static_cast<std::ptrdiff_t>(begin));
        }
        return true;
    };
    struct Shape {
        std::uint32_t width, height;
        int channels, depth;
        t::Training how;
    };
    const std::vector<Shape> shapes{{8, 1, 1, 8, {}},           {8, 2, 4, 16, {}},           {9, 40, 3, 8, {1, 1, 1, 16, 1 << 20}}, {300, 200, 1, 16, {}},
                                    {301, 97, 3, 8, {5, 33, 3}}, {128, 130, 2, 16, {7, 128, 2}}, {500, 400, 1, 8, {32, 9, 2, 16, 1 << 14}}, {90, 300, 4, 8, {3, 20, 2}}};
    for (const Shape& shape : shapes) {
        const d::ImageLayout layout = layout_of(shape.width, shape.height, shape.channels, shape.depth);
        std::vector<std::uint16_t> samples = generated_scan(layout, 5), back;
        CHECK(t::takes(layout));
        const Bytes code = d::encode_trained(samples, layout, shape.how);
        CHECK(decoded(code, layout, back) && back == samples);
        CHECK(code == d::encode_trained(samples, layout, shape.how));
        // The extremes: noise over the whole range, one value, the highest one.
        std::mt19937 rng(8);
        for (std::uint16_t& v : samples)
            v = static_cast<std::uint16_t>(shape.depth == 8 ? rng() & 255 : rng() % 3 == 0 ? 65535 : rng() & 65535);
        CHECK(decoded(d::encode_trained(samples, layout, shape.how), layout, back) && back == samples);
        std::fill(samples.begin(), samples.end(), static_cast<std::uint16_t>(shape.depth == 8 ? 255 : 65535));
        CHECK(decoded(d::encode_trained(samples, layout, shape.how), layout, back) && back == samples);
    }
    CHECK(!t::takes(layout_of(7, 100, 1, 8)) && !t::takes(layout_of(100, 0, 1, 8)) && !t::takes(layout_of(100, 100, 5, 8)) && !t::takes(layout_of(100, 100, 1, 12)) &&
          !t::takes(layout_of(1 << 17, 1 << 15, 1, 8)));
    // Bands cover every row once.
    for (const std::uint32_t height : {1u, 2u, 5u, 99u, 1000u, 7777u})
        for (const int bits : {16, 20, 26}) {
            const t::Bands bands = t::bands_of(layout_of(1000, height, 3, 8), bits);
            CHECK(bands.rows >= 1 && (bands.count - 1) * bands.rows < height && bands.count * bands.rows >= height);
        }
    // Damage: refused, or other samples in range, never more.
    {
        const d::ImageLayout layout = layout_of(120, 90, 1, 8);
        const std::vector<std::uint16_t> samples = generated_scan(layout, 6);
        const Bytes code = d::encode_trained(samples, layout, {});
        std::vector<std::uint16_t> back;
        for (std::size_t at = 0; at < code.size(); at += at < 8 ? 1 : 101)
            for (const int turn : {1, 0x80, 0xFF}) {
                Bytes bad = code;
                bad[at] = static_cast<std::uint8_t>(bad[at] ^ turn);
                if (decoded(bad, layout, back))
                    CHECK(std::all_of(back.begin(), back.end(), [](std::uint16_t v) { return v <= 255; }));
            }
        for (std::size_t size = 0; size < 12; ++size)
            (void)decoded(Bytes(code.begin(), code.begin() + static_cast<std::ptrdiff_t>(size)), layout, back);
        CHECK(!decoded(Bytes(code.begin(), code.begin() + 4), layout, back) && !decoded(code, layout_of(7, 90, 1, 8), back));
        (void)decoded(code, layout_of(60, 180, 1, 8), back);
        (void)decoded(code, layout_of(40, 90, 3, 8), back);
    }
    // In files: text, a big-endian picture of 16 bits, one of 8 bits in
    // three channels, noise.
    const auto bytes_of = [](const std::vector<std::uint16_t>& samples, int depth) {
        Bytes out;
        for (const std::uint16_t v : samples) {
            if (depth == 16)
                out.push_back(static_cast<std::uint8_t>(v >> 8));
            out.push_back(static_cast<std::uint8_t>(v));
        }
        return out;
    };
    const auto join = [](std::initializer_list<Bytes> parts) {
        Bytes all;
        for (const Bytes& p : parts)
            all.insert(all.end(), p.begin(), p.end());
        return all;
    };
    const d::ImageLayout gray = layout_of(500, 330, 1, 16), color = layout_of(300, 310, 3, 8);
    const std::vector<std::uint16_t> scan = generated_scan(gray, 9), photo = generated_scan(color, 10);
    const Bytes text = generated_text(40001, 12), noise = generated_inputs(20000, 13)[0].second;
    const Bytes file = join({text, bytes_of(scan, 16), bytes_of(photo, 8), noise});
    {
        const d::GeneralSize general = [](std::span<const std::uint8_t> part) { return part.size(); };
        d::TrainedPictures how;
        how.tried = true;
        const d::SampleTransform taken = d::transform_samples(file, {}, {}, general, nullptr, how);
        const std::size_t begin[2] = {text.size(), text.size() + 500 * 330 * 2}, row[2] = {1000, 900};
        CHECK(taken.stretches.size() == 2);
        for (std::size_t k = 0; k < std::min<std::size_t>(taken.stretches.size(), 2); ++k) {
            const d::sample_detail::Stretch& s = taken.stretches[k];
            CHECK(s.trained && s.picture && !s.own && !s.follows && s.row * static_cast<std::size_t>(s.channels) * static_cast<std::size_t>(s.width) == row[k]);
            CHECK(s.width == (k == 0 ? 2 : 1) && s.big == (k == 0) && s.begin + row[k] >= begin[k] && s.begin <= begin[k] + row[k]);
        }
        Bytes table, back(file.size());
        d::write_sample_table(table, taken);
        d::SampleTable read;
        std::size_t at = 0;
        CHECK(d::read_sample_table(table, at, file.size(), read) && at == table.size() && d::restore_samples(read, taken.rest, back) && back == file);
        // The marks of a stretch: none but the encoder's reads as trained filters for samples they do not take.
        for (std::size_t k = 0; k < 24; ++k)
            for (int bit = 0; bit < 8; ++bit) {
                Bytes bad = table;
                bad[k] = static_cast<std::uint8_t>(bad[k] ^ (1 << bit));
                at = 0;
                if (d::read_sample_table(bad, at, file.size(), read))
                    (void)d::restore_samples(read, taken.rest, back);
            }
    }
    flz::CompressOptions slowest;
    slowest.level = flz::kMaxLevel;
    slowest.context_model = true;
    flz::CompressOptions quicker = slowest;
    quicker.level = 3;
    const Bytes packed = flz::compress(file, slowest);
    CHECK(flz::decompress(packed) == file);
    check_damage(packed, file, 60, 43);
    const Bytes plainly = flz::compress(file, quicker);
    CHECK(flz::decompress(plainly) == file && packed.size() < plainly.size());
    flz::CompressOptions held;
    held.xz_speed = true;
    held.time_allowed = flz::kNoTimeLimit;
    held.memory_allowed = std::uint64_t{24} << 20;
    const Bytes small = flz::compress(file, held);
    CHECK(flz::decompress(small) == file && small.size() < plainly.size());
    held.time_allowed = 2000 * 100;
    held.memory_allowed = 0;
    const Bytes timed = flz::compress(file, held);
    CHECK(flz::decompress(timed) == file && timed.size() < plainly.size());
}

// A file of molecules as chemical databases give them: chains and rings of
// bonds of one length, hydrogens at the end that most atoms hold, small
// errors of the last digit, names and properties between the tables. Some
// molecules have two parts, an atom far off, a coordinate of minus zero, or
// a table that no drawing in a plane has.
std::string generated_molecules(std::size_t count, std::uint32_t seed, bool crlf)
{
    std::mt19937 rng(seed);
    const std::string end = crlf ? "\r\n" : "\n";
    // The corners of a hexagon of sides of 1, and two steps out from each, in ten-thousandths.
    constexpr int kX[6] = {10000, 5000, -5000, -10000, -5000, 5000}, kY[6] = {0, 8660, 8660, 0, -8660, -8660};
    std::string out;
    for (std::size_t n = 0; n < count; ++n) {
        struct Atom {
            int x, y;
            const char* kind;
        };
        struct Bond {
            std::size_t a, b;
            int order;
        };
        std::vector<Atom> atoms;
        std::vector<Bond> bonds;
        const std::size_t rings = 1 + rng() % 3;
        for (std::size_t r = 0; r < rings; ++r) {
            const std::size_t first = atoms.size();
            const int left = static_cast<int>(r) * 40000 + 30000;
            for (std::size_t k = 0; k < 6; ++k) {
                const std::uint32_t which = rng() % 12;
                atoms.push_back({left + kX[k], kY[k], which == 0 ? " N " : which == 1 ? " O " : " C "});
                if (k > 0)
                    bonds.push_back({first + k - 1, first + k, k % 2 == 0 ? 1 : 2});
            }
            bonds.push_back({first, first + 5, 1});
            if (r > 0 && rng() % 8 != 0) {  // two atoms between this ring and the one before
                atoms.push_back({left - 20000, 0, " C "});
                bonds.push_back({first - (r > 1 ? 7 : 6), first + 6, 1});
                bonds.push_back({first + 3, first + 6, 1});
            } else if (r > 0) {
                atoms.push_back({left, 25000, "Cl "});
            }
        }
        const std::size_t heavy = atoms.size();
        for (std::size_t k = 0; k < heavy; ++k)
            if (rng() % 3 != 0) {
                const std::size_t ring = k % 7;
                const int dx = ring < 6 ? kX[ring] * 62 / 100 : 0, dy = ring < 6 ? kY[ring] * 62 / 100 : 6200;
                bonds.push_back({k, atoms.size(), 1});
                atoms.push_back({atoms[k].x + dx, atoms[k].y + dy, " H "});
            }
        const std::uint32_t odd = rng() % 24;
        for (Atom& a : atoms) {
            a.x += static_cast<int>(rng() % 12 == 0);
            a.y -= static_cast<int>(rng() % 12 == 0);
        }
        if (odd == 0)
            atoms.back().x = 3999999;
        if (odd == 1)
            atoms.back().x = -900000;
        char line[128];
        std::snprintf(line, sizeof line, "%zu", 100 + n * 3);
        out += line + end + "  -Drawn-" + end + end;
        std::snprintf(line, sizeof line, "%3zu%3zu  0     0  0  0  0  0  0999 V2000", atoms.size(), bonds.size() + (odd == 2 ? 1 : 0));
        out += line + end;
        for (std::size_t k = 0; k < atoms.size(); ++k) {
            const Atom& a = atoms[k];
            const bool minus = a.y == 0 && rng() % 5 == 0;
            std::string y;
            std::snprintf(line, sizeof line, "%s%d.%04d", a.y < 0 || minus ? "-" : "", std::abs(a.y) / 10000, std::abs(a.y) % 10000);
            y = line;
            y.insert(0, 10 - y.size(), ' ');
            std::string x;
            std::snprintf(line, sizeof line, "%s%d.%04d", a.x < 0 ? "-" : "", std::abs(a.x) / 10000, std::abs(a.x) % 10000);
            x = line;
            x.insert(0, 10 - x.size(), ' ');
            out += x + y + (odd == 3 && k == 1 ? "    0.5000" : "    0.0000") + " " + a.kind + "  0  0  0  0  0  0  0  0  0  0  0  0" + end;
        }
        for (const Bond& b : bonds) {
            std::snprintf(line, sizeof line, "%3zu%3zu%3d  0  0  0  0", b.a + 1, b.b + 1, b.order);
            out += line + end;
        }
        out += "M  END" + end + ">  <WEIGHT>" + end;
        std::snprintf(line, sizeof line, "%u", static_cast<unsigned>(rng() % 500));
        out += line + end + end + "$$$$" + end;
    }
    return out;
}

// Tables of molecules, taken out of a text and put back: exact, with lines
// that end either way, atoms far off and tables that are no drawing left in
// the text; nothing taken from a text that holds the mark's byte or few
// tables; no damaged code read as more than a refusal or another text.
void test_molecule_coding()
{
    namespace d = flz::detail;
    namespace m = d::molecule_detail;
    const auto bytes_of = [](const std::string& s) { return Bytes(s.begin(), s.end()); };
    // Angles come back from vectors, and roots from squares.
    for (std::uint32_t k = 0; k < 4000; ++k) {
        const std::uint32_t angle = k * 1073747u;
        const m::Vec v = m::along(angle, 10000 * m::kOne);
        const auto off = static_cast<std::int32_t>(m::angle_of(v) - angle);
        if (std::abs(off) > 4000 || std::abs(m::square_root(v.x * v.x + v.y * v.y) - 10000 * m::kOne) > 2) {
            CHECK(!"angles and lengths come back");
            break;
        }
    }
    for (std::uint32_t q = 0; q < m::kTurns; ++q)
        CHECK(m::nearest_turn(m::turn_angle(q)) == q);
    CHECK(m::square_root(0) == 0 && m::square_root(99) == 9 && m::square_root(100) == 10);
    // Numbers as they are written.
    {
        std::string line;
        for (const auto& [v, minus] : {std::pair{0, false}, {0, true}, {5, false}, {-5, false}, {123456, false}, {-4000000, false}, {4000000, false}})
            m::put_coordinate(line, v, minus);
        CHECK(line == "    0.0000   -0.0000    0.0005   -0.0005   12.3456 -400.0000  400.0000");
        for (std::size_t k = 0; k < line.size(); k += 10) {
            int v = 1;
            bool minus = false;
            std::string again;
            CHECK(m::coordinate_at(line.data() + k, v, minus));
            m::put_coordinate(again, v, minus);
            CHECK(again == line.substr(k, 10));
        }
        int v = 0;
        bool minus = false;
        CHECK(!m::coordinate_at("    0,0000", v, minus) && !m::coordinate_at("  400.0001", v, minus) && !m::coordinate_at("    0. 000", v, minus));
        CHECK(m::count_at(" 12") == 12 && m::count_at("  0") == 0 && m::count_at("255") == 255 && m::count_at("   ") == -1 && m::count_at("1 2") == -1 && m::count_at("-12") == -1);
    }
    const auto put_back = [](const d::MoleculeTransform& t, std::size_t size, Bytes& back) {
        Bytes table;
        d::write_molecule_table(table, t);
        d::MoleculeTable read;
        d::MoleculeText text;
        std::size_t at = 0;
        back.assign(size, 0);
        return d::read_molecule_table(table, at, size, read) && at == table.size() && d::decode_molecules(read, size, text) && d::put_molecules(text, t.rest, back);
    };
    for (const bool crlf : {false, true}) {
        const Bytes file = bytes_of(generated_molecules(300, 21, crlf));
        const std::uint64_t half = std::string(file.begin(), file.end()).find(crlf ? "$$$$\r\n" : "$$$$\n", file.size() / 2) + (crlf ? 6 : 5);
        const d::MoleculeTransform t = d::take_molecules(file, {0, half});
        Bytes back;
        CHECK(t.count > 260 && t.count < 300 && t.bytes > file.size() / 2 && t.kinds[1] == 2 && put_back(t, file.size(), back) && back == file);
        CHECK(t.code.size() * 25 < t.bytes);
        // The joined files' starts: the first, and one after as many marks as tables before it.
        CHECK(t.member_starts.size() == 2 && t.member_starts[0] == 0);
        if (t.member_starts.size() == 2) {
            const auto cut = static_cast<std::ptrdiff_t>(t.member_starts[1]);
            CHECK(cut >= 6 && t.rest[static_cast<std::size_t>(cut) - (crlf ? 3 : 2)] == '$' && t.rest[static_cast<std::size_t>(cut) - 1] == '\n');
        }
    }
    // Atoms with many bonds, an atom bound twice to another, all of them one kind of plain hydrogen, no bonds at all.
    {
        std::string star = "\n\n\n 13 16  0     0  0  0  0  0  0999 V2000\n";
        for (int k = 0; k < 13; ++k) {
            char line[96];
            std::snprintf(line, sizeof line, "%10.4f%10.4f    0.0000 C   0\n", 3 + k % 4 * 1.25, k / 4 * 0.75);
            star += line;
        }
        for (int k = 1; k < 13; ++k) {
            char line[32];
            std::snprintf(line, sizeof line, "  1%3d  1  0\n", k + 1);
            star += line;
        }
        star += "  3  1  2  0\n 13 12  1  0\n 12 13  1  0\n  2  9  1  0\n";
        const std::string lone = "\n\n\n  2  0  0     0  0  0  0  0  0999 V2000\n    7.0000    7.0000    0.0000 H   0  0\n   -7.0000  300.0000    0.0000 H   0  0\n";
        const Bytes file = bytes_of(star + lone + star);
        const d::MoleculeTransform t = d::take_molecules(file, {});
        Bytes back;
        CHECK(t.count == 3 && put_back(t, file.size(), back) && back == file);
    }
    const Bytes file = bytes_of(generated_molecules(120, 22, false));
    const d::MoleculeTransform t = d::take_molecules(file, {});
    {
        Bytes marked = file;
        marked[2] = m::kMark;
        CHECK(d::take_molecules(marked, {}).count == 0);
        Bytes little = generated_text(file.size() * 5, 4);
        little.insert(little.end(), file.begin(), file.end());
        CHECK(d::take_molecules(little, {}).count == 0 && d::take_molecules({}, {}).count == 0 && d::take_molecules(bytes_of("V2000\n"), {}).count == 0);
        const Bytes cut(file.begin(), file.begin() + static_cast<std::ptrdiff_t>(file.size() - 700));
        Bytes back;
        const d::MoleculeTransform part = d::take_molecules(cut, {});
        CHECK(part.count >= t.count - 1 && put_back(part, cut.size(), back) && back == cut);
    }
    // Damage.
    for (std::size_t at = 0; at < t.code.size(); at += at < 40 ? 3 : 211) {
        d::MoleculeTransform bad = t;
        bad.code[at] = static_cast<std::uint8_t>(bad.code[at] ^ 0x25);
        Bytes back;
        CHECK(!put_back(bad, file.size(), back) || back != file);
        bad = t;
        bad.code.resize(at);
        CHECK(!put_back(bad, file.size(), back) || back != file);
    }
    {
        Bytes back;
        for (const int part : {0, 1, 2})
            for (const int more : {-1, 1}) {
                d::MoleculeTransform bad = t;
                bad.kinds[static_cast<std::size_t>(part)] = static_cast<std::size_t>(static_cast<int>(bad.kinds[static_cast<std::size_t>(part)]) + more);
                CHECK(!put_back(bad, file.size(), back) || back != file);
            }
        d::MoleculeTransform bad = t;
        ++bad.count;
        CHECK(!put_back(bad, file.size(), back));
        bad = t;
        bad.rest.push_back(m::kMark);
        CHECK(!put_back(bad, file.size(), back) && !put_back(t, file.size() - 1, back) && !put_back(t, file.size() + 1, back));
    }
    // In the codings that unpack slowly, far smaller than without; within limits; joined with other files.
    flz::CompressOptions slowest;
    slowest.level = flz::kMaxLevel;
    slowest.context_model = true;
    flz::CompressOptions quicker = slowest;
    quicker.level = 3;
    const Bytes packed = flz::compress(file, slowest), plainly = flz::compress(file, quicker);
    CHECK(flz::decompress(packed) == file && flz::decompress(plainly) == file && packed.size() * 3 < plainly.size() * 2);
    CHECK(flz::describe(packed).find("molecules") != std::string::npos && flz::describe(plainly).find("molecules") == std::string::npos);
    check_damage(packed, file, 120, 41);
    flz::CompressOptions held;
    held.xz_speed = true;
    held.time_allowed = flz::kNoTimeLimit;
    held.memory_allowed = std::uint64_t{40} << 20;
    const Bytes small = flz::compress(file, held);
    CHECK(flz::decompress(small) == file && flz::describe(small).find("molecules") != std::string::npos);
    held.memory_allowed = std::uint64_t{8} << 20;
    const Bytes least = flz::compress(file, held);
    CHECK(flz::decompress(least) == file && flz::describe(least).find("molecules") == std::string::npos);
}

// Sums, products and quotients in whole numbers give the bits that the
// processor gives, and so do the nearest numbers of 32 bits and whole ones.
void test_soft_double()
{
    using flz::detail::SoftDouble;
    std::mt19937_64 rng(19);
    const auto soft = [](double v) { return SoftDouble::from_bits(std::bit_cast<std::uint64_t>(v), 64); };
    const auto draw = [&] {
        const std::uint64_t kind = rng(), bits = rng();
        if (kind % 8 == 0)
            return static_cast<double>(static_cast<std::int64_t>(bits % 4001) - 2000);
        const std::uint64_t cut = kind % 3 == 0 ? ~std::uint64_t{0} << (kind >> 8) % 52 : ~std::uint64_t{0};
        return std::bit_cast<double>((bits & 0x800FFFFFFFFFFFFF & (cut | std::uint64_t{1} << 63)) | (std::uint64_t{963} + (kind >> 16) % 120) << 52);
    };
    std::size_t wrong = 0;
    for (int k = 0; k < 300000; ++k) {
        const double a = draw(), near = 1 + static_cast<double>(static_cast<int>(rng() % 9) - 4) / 4503599627370496.0;
        const double other = draw();
        volatile double b = k % 3 == 0 ? a * near : other;
        if (a == 0 || b == 0)
            continue;
        const SoftDouble x = *soft(a), y = *soft(b);
        volatile double sum = a + b, difference = a - b, product = a * b, quotient = a / b;
        volatile float brief = static_cast<float>(a);
        const auto same = [](const SoftDouble& r, double v) { return v == 0 ? r.zero() : r.bits(64) == std::bit_cast<std::uint64_t>(v); };
        wrong += !same(x + y, sum) || !same(x - y, difference) || !same(x * y, product) || !same(x / y, quotient) || x.bits(32) != std::bit_cast<std::uint32_t>(static_cast<float>(brief));
        wrong += std::fabs(a) < 1e15 && x.nearest() != std::llround(a);
        wrong += smaller(x, y) != (std::fabs(a) < std::fabs(static_cast<double>(b)));
    }
    CHECK(wrong == 0);
    const double inf = std::numeric_limits<double>::infinity(), tiny = std::numeric_limits<double>::denorm_min();
    CHECK(!soft(inf) && !soft(-inf) && !soft(std::numeric_limits<double>::quiet_NaN()) && !soft(tiny) && soft(-0.0)->minus() && soft(-0.0)->zero());
    CHECK(!soft(1e300)->bits(32) && !soft(1e-300)->bits(32) && !(*soft(1e300) * *soft(1e300)).bits(64) && !(*soft(1e-300) * *soft(1e-300)).bits(64) && !soft(1e300)->nearest());
    CHECK(SoftDouble(-3).bits(64) == std::bit_cast<std::uint64_t>(-3.0) && SoftDouble(0).bits(64) == 0u);
}

template <class T> void put_bytes(Bytes& out, T v, bool high_first = false)
{
    std::array<std::uint8_t, sizeof(T)> bytes;
    std::memcpy(bytes.data(), &v, sizeof v);
    if (high_first)
        std::reverse(bytes.begin(), bytes.end());
    out.insert(out.end(), bytes.begin(), bytes.end());
}

// A catalogue of stars as programs write them: places in the sky in radians,
// which came from hours, degrees, minutes and seconds in one number each, how
// they move in floats, a class of two letters and a brightness; a few numbers fit no rule.
Bytes generated_stars(std::size_t count, std::uint32_t seed, bool high_first)
{
    std::mt19937 rng(seed);
    Bytes out(28, 7);
    std::int64_t time = 4000;
    const auto turned = [](std::int64_t k, std::int64_t parts) {
        const std::int64_t minute = 60 * parts, degree = 60 * minute;
        volatile double d = static_cast<double>(k / degree), m = static_cast<double>(k / minute % 60), s = static_cast<double>(k % minute);
        s = s / static_cast<double>(parts);
        volatile double a = m / 100;
        a = d + a;
        volatile double b = s / 10000;
        volatile double packed = a + b;
        s = (packed - d) * 100;
        s = (s - m) * 100;
        a = m / 60;
        a = d + a;
        b = s / 3600;
        a = a + b;
        a = a * 0.0174532925199433;
        return static_cast<double>(a);
    };
    for (std::size_t n = 0; n < count; ++n) {
        time += rng() % 700;
        volatile double hours = turned(time, 1000);
        hours = hours * 15;
        const std::int64_t north = static_cast<std::int64_t>(rng() % 9000000) - 1000000;
        const double height = north < 0 ? -turned(-north, 100) : turned(north, 100);
        put_bytes(out, n == 777 ? 0.123456789012345 : static_cast<double>(hours), high_first);
        put_bytes(out, n == 1234 ? std::numeric_limits<double>::quiet_NaN() : height, high_first);
        out.push_back(static_cast<std::uint8_t>("OBAFGKM"[rng() % 7]));
        out.push_back(static_cast<std::uint8_t>('0' + rng() % 10));
        put_bytes(out, static_cast<std::int16_t>(300 + rng() % 700), high_first);
        for (int k = 0; k < 2; ++k) {
            const int by = static_cast<int>(rng() % 401) - 200;
            volatile float moves = static_cast<float>(by * 7.27220521664304e-9);
            put_bytes(out, by == 0 && n % 2 == 0 ? -0.0f : static_cast<float>(moves), high_first);
        }
    }
    out.insert(out.end(), 11, std::uint8_t{9});
    return out;
}

// `v` in an order that follows from `rng` alone (std::shuffle takes its
// numbers differently in every library).
template <class T>
void shuffle(std::vector<T>& v, std::mt19937& rng)
{
    for (std::size_t k = v.size(); k > 1; --k)
        std::swap(v[k - 1], v[rng() % k]);
}

// Rows of a table as a database sends them: the bytes 60 02, a key from a
// shuffled list, a number from another whose steps are not whole, texts after
// their lengths and numbers between them.
Bytes generated_rows(std::size_t count, std::uint32_t seed)
{
    std::mt19937 rng(seed);
    std::vector<std::uint32_t> keys, others;
    for (std::uint32_t k = 0; keys.size() < count; ++k)
        if (k % 97 != 5)
            keys.push_back(k + 2);
    for (std::uint32_t k = 0; others.size() < count; ++k)
        if (k % 89 != 7)
            others.push_back(static_cast<std::uint32_t>(10001 + (std::uint64_t{k} * 100001) / 10) + (k % 61 == 3 ? 1 : 0));
    shuffle(keys, rng);
    shuffle(others, rng);
    constexpr std::array<const char*, 6> kNames = {"North Quay", "Mill Lane 4", "Old Harbour Road", "Elm", "", "St. Anne"};
    Bytes out{3, 0, 0x60};
    const auto text = [&](const std::string& t) {
        out.push_back(static_cast<std::uint8_t>(t.size()));
        out.insert(out.end(), t.begin(), t.end());
    };
    for (std::size_t n = 0; n < count; ++n) {
        out.insert(out.end(), {0, 0x4f, 1, 0x60, 2});
        put_bytes(out, keys[n]);
        put_bytes(out, others[n]);
        put_bytes(out, static_cast<std::uint16_t>(rng() % 50));
        text(kNames[rng() % kNames.size()]);
        out.push_back(static_cast<std::uint8_t>(rng() % 4));
        out.push_back(static_cast<std::uint8_t>(200 + rng() % 3));
        const std::uint32_t day = 1 + rng() % 28;
        text(std::to_string(day) + "/" + std::to_string(1 + day % 12) + "/19" + std::to_string(10 + rng() % 90));
        put_bytes(out, static_cast<std::uint32_t>(rng() % 5 * 1000));
        if (n == count / 2)
            out.insert(out.end(), {0x60, 2, 1, 2, 3, 4, 5, 6, 7, 8, 9, 9, 9, 9, 9});  // looks like a start, and is none
    }
    return out;
}

// Numbers that follow a rule: every kind of unit found and every table and
// list put back exactly, what fits no rule too, nothing found in random
// numbers, no damage read as more than a refusal or other numbers.
void test_rule_coding()
{
    namespace d = flz::detail;
    namespace r = d::rule_detail;
    const auto put_back = [](const d::RuleTransform& t, std::size_t size, Bytes& back) {
        Bytes table;
        d::write_rule_table(table, t);
        d::RuleTable read;
        std::vector<std::vector<std::uint32_t>> lists;
        std::size_t at = 0;
        back.assign(size, 0);
        return d::read_rule_table(table, at, size, read) && at == table.size() && read.rest_size == t.rest.size() && read.numbers == t.numbers && d::decode_lists(read, lists) &&
               d::put_rules(read, lists, t.rest, back);
    };
    // The unit of each kind.
    {
        std::mt19937 rng(8);
        const auto found = [&](auto number) {
            std::vector<std::uint64_t> bits;
            for (int k = 0; k < 2000; ++k) {
                const auto v = number(static_cast<std::int64_t>(rng() % 60000));
                if constexpr (sizeof v == 8)
                    bits.push_back(std::bit_cast<std::uint64_t>(v));
                else
                    bits.push_back(std::bit_cast<std::uint32_t>(v));
            }
            return r::find_rule(bits, sizeof(number(std::int64_t{1})) * 8);
        };
        const auto cents = found([](std::int64_t k) { return static_cast<double>(k) / 100; });
        CHECK(cents && cents->form == r::Form::kDecimal && cents->digits == 2 && cents->exact == 2000);
        const auto fives = found([](std::int64_t k) { return static_cast<double>(20000000 + 5 * k) / 1000; });
        CHECK(fives && fives->form == r::Form::kDecimal && fives->digits == 3 && fives->unit.bits(64) == std::bit_cast<std::uint64_t>(5.0) && fives->exact == 2000);
        const auto odd = found([](std::int64_t k) { return static_cast<double>(k) * 0.0312345678901; });
        CHECK(odd && odd->form == r::Form::kProduct && odd->unit.bits(64) == std::bit_cast<std::uint64_t>(0.0312345678901) && odd->exact == 2000);
        const auto brief = found([](std::int64_t k) { return static_cast<float>(static_cast<double>(k) * 0.0312345678901); });
        CHECK(brief && brief->exact > 1990);
        // The unit does not depend on the order of the samples, though many of them allow it up to the same bound.
        for (std::uint32_t seed = 0; seed < 40; ++seed) {
            std::mt19937 draw(seed);
            const double unit = 0.001 + static_cast<double>(draw()) * 1e-10;
            std::vector<std::uint64_t> bits;
            for (int k = 0; k < 2000; ++k) {
                const auto times = static_cast<double>(1 + draw() % 1000);
                const std::uint32_t off = draw() % 5 == 0 ? 1 : 0;
                bits.push_back(std::bit_cast<std::uint32_t>(static_cast<float>(times * unit)) + off);
            }
            const auto forward = r::find_rule(bits, 32);
            std::reverse(bits.begin(), bits.end());
            const auto backward = r::find_rule(bits, 32);
            CHECK(forward && backward && forward->unit.bits(64) == backward->unit.bits(64) && forward->exact == backward->exact);
        }
        CHECK(!found([&](std::int64_t k) { return static_cast<double>(k) * 0.01 + static_cast<double>(rng()) * 1e-13; }));
        CHECK(!found([&](std::int64_t k) { return static_cast<float>(static_cast<double>(k) + static_cast<double>(rng() % 100000) * 1e-5); }));
    }
    for (const bool high_first : {false, true}) {
        const Bytes stars = generated_stars(5000, 31, high_first);
        const std::uint64_t middle = 28 + 2500 * 28;
        const d::RuleTransform t = d::take_rules(stars, {}, std::vector<std::uint64_t>{0, middle});
        Bytes back;
        CHECK(t.tables.size() == 1 && t.tables[0].length == 28 && t.tables[0].columns.size() == 4 && t.tables[0].rows >= 4999 && put_back(t, stars.size(), back) && back == stars);
        if (t.tables.size() != 1 || t.tables[0].columns.size() != 4)
            continue;
        CHECK(t.member_starts.size() == 2 && t.member_starts[0] == 0 && t.member_starts[1] > t.rest.size() / 3 && t.member_starts[1] < t.rest.size() * 2 / 3);
        std::size_t hours = 0, degrees = 0;
        for (const r::Column& c : t.tables[0].columns) {
            CHECK(c.high_first == high_first);
            hours += c.form == r::Form::kHours && c.digits == 3 && c.steps && !c.errors;
            degrees += c.form == r::Form::kDegrees && c.digits == 2 && !c.errors;
        }
        CHECK(hours == 1 && degrees == 1 && t.tables[0].listed.size() >= 2 && t.tables[0].listed.size() < 8 && t.tables[0].short_length() <= 19);
    }
    const Bytes rows = generated_rows(9000, 32);
    const std::array<std::uint32_t, 2> markers = {0x1234, 0x6002};
    const d::RuleTransform lists = d::take_rules(rows, markers, std::vector<std::uint64_t>{0, rows.size() / 2});
    {
        Bytes back;
        CHECK(lists.rows && lists.rows->marker == 0x6002 && lists.rows->lists.size() == 2 && lists.rows->count == 9000 && lists.rows->others.size() == 1 && put_back(lists, rows.size(), back) && back == rows);
        CHECK(lists.member_starts[1] < rows.size() / 2 && lists.rest.size() == rows.size() - 9000 * 8);
        // The order of n numbers takes the logarithm of 1 * 2 ... * n: 13,000 bytes, and which they are hardly any.
        CHECK(lists.rows && lists.rows->lists[0].code.size() < 13600 && lists.rows->lists[1].code.size() < 13600);
        // Both kinds at once, and a start with nothing after it.
        Bytes both = generated_stars(3000, 33, false);
        both.insert(both.end(), rows.begin(), rows.end());
        both.insert(both.end(), {0x60, 2});
        const d::RuleTransform t = d::take_rules(both, markers, {});
        CHECK(t.tables.size() == 1 && t.rows && put_back(t, both.size(), back) && back == both);
        // Random numbers, small inputs, text.
        const Bytes text = generated_text(100000, 3);
        CHECK(d::take_rules(text, markers, {}).numbers == 0 && d::take_rules({}, markers, {}).numbers == 0 && d::take_rules(Bytes(100, 1), {}, {}).numbers == 0);
        std::mt19937 rng(9);
        Bytes noise;
        std::normal_distribution<double> normal;
        for (int k = 0; k < 20000; ++k)
            put_bytes(noise, normal(rng));
        CHECK(d::take_rules(noise, markers, {}).numbers == 0);
    }
    // Damage.
    const Bytes stars = generated_stars(2000, 34, false);
    const d::RuleTransform table = d::take_rules(stars, {}, {});
    for (const auto& [input, t] : {std::pair{&rows, &lists}, std::pair{&stars, &table}}) {
        Bytes written;
        d::write_rule_table(written, *t);
        for (std::size_t at = 0; at < written.size(); at += at < 120 ? 1 : 997)
            for (const int with : {0x01, 0x80, 0xff}) {
                Bytes bad = written;
                bad[at] = static_cast<std::uint8_t>(bad[at] ^ with);
                d::RuleTable read;
                std::vector<std::vector<std::uint32_t>> numbers;
                std::size_t from = 0;
                Bytes back(input->size());
                if (d::read_rule_table(bad, from, input->size(), read) && read.rest_size == t->rest.size() && d::decode_lists(read, numbers))
                    CHECK(!d::put_rules(read, numbers, t->rest, back) || back != *input || from != bad.size() || bad[at] != written[at]);
                bad.resize(at);
                from = 0;
                d::RuleTable part;
                CHECK(!d::read_rule_table(bad, from, input->size(), part));
            }
    }
    // Through the program: smaller by far, and within limits.
    flz::CompressOptions slowest;
    slowest.level = flz::kMaxLevel;
    slowest.context_model = true;
    flz::CompressOptions quicker = slowest;
    quicker.level = 3;
    for (const Bytes* const input : {&rows, &stars}) {
        const Bytes packed = flz::compress(*input, slowest), plainly = flz::compress(*input, quicker);
        CHECK(flz::decompress(packed) == *input && packed.size() * 10 < plainly.size() * 9);
        CHECK(flz::describe(packed).find("numbers by rules") != std::string::npos && flz::describe(plainly).find("numbers by rules") == std::string::npos);
        check_damage(packed, *input, 60, 42);
        flz::CompressOptions held;
        held.xz_speed = true;
        held.time_allowed = 100000;
        held.memory_allowed = std::uint64_t{64} << 20;
        const Bytes within = flz::compress(*input, held);
        CHECK(flz::decompress(within) == *input && flz::describe(within).find("numbers by rules") != std::string::npos);
        held.time_allowed = 100;
        CHECK(flz::decompress(flz::compress(*input, held)) == *input);
    }
}

// Rows of a test table: the bytes 60 02, a number, a text after its length,
// a field of `values` values that `generator` wrote from a seed, letters that
// no generator wrote and a number. The seeds are a shuffled list whose steps
// are not whole, or random numbers of 31 bits.
Bytes generated_strings(std::size_t count, std::uint32_t seed, const flz::detail::generated_detail::Generator& generator, std::size_t values, bool listed)
{
    namespace g = flz::detail::generated_detail;
    std::mt19937 rng(seed);
    std::vector<std::uint32_t> seeds, sorted;
    for (std::uint32_t k = 0; seeds.size() < count; ++k) {
        const std::uint32_t s = listed ? static_cast<std::uint32_t>(10001 + (std::uint64_t{k} * 100001) / 10) : static_cast<std::uint32_t>(rng() & 0x7fffffffu);
        const auto at = std::lower_bound(sorted.begin(), sorted.end(), s);
        if (s == 0 || s >= g::kModulus || (at != sorted.end() && *at == s))
            continue;
        sorted.insert(at, s);
        seeds.push_back(s);
    }
    shuffle(seeds, rng);
    Bytes out, field(values * g::kDigits);
    for (std::size_t n = 0; n < count; ++n) {
        out.insert(out.end(), {0x60, 2});
        put_bytes(out, static_cast<std::uint32_t>(n * 3 + 7));
        const std::string label = "item " + std::to_string(rng() % 1000);
        out.push_back(static_cast<std::uint8_t>(label.size()));
        out.insert(out.end(), label.begin(), label.end());
        g::write_field(generator, values, seeds[n], field.data());
        out.insert(out.end(), field.begin(), field.end());
        const std::size_t letters = rng() % 4;
        for (std::size_t k = 0; k < letters; ++k)
            out.push_back(generator.symbols[rng() % 62]);
        put_bytes(out, static_cast<std::uint16_t>(rng() % 5000));
    }
    return out;
}

// A table of 64 characters from blocks of the classes of characters.
flz::detail::generated_detail::Generator string_generator(bool larger, bool highest_first, const std::string& symbols)
{
    flz::detail::generated_detail::Generator g;
    g.larger = larger;
    g.highest_first = highest_first;
    for (std::size_t k = 0; k < g.symbols.size(); ++k)
        g.symbols[k] = static_cast<std::uint8_t>(symbols.at(k));
    return g;
}

// Strings that a generator of random numbers wrote: found under tables of
// several shapes, with both multipliers and both orders of the digits, in
// fields of two to four values, their seeds as a list and as they are, and put
// back exactly, alone and through the library; nothing taken where no
// generator wrote, where the seeds repeat or across the start of a joined
// file; no damage read as more than a refusal.
void test_generated_coding(const fs::path& dir)
{
    namespace d = flz::detail;
    namespace g = flz::detail::generated_detail;
    const std::string digits = "0123456789", small = "abcdefghijklmnopqrstuvwxyz", capital = "ABCDEFGHIJKLMNOPQRSTUVWXYZ";
    std::string pairs;
    for (std::size_t k = 0; k < 26; ++k)
        pairs += std::string{small[k], capital[k]};
    const auto rebuilt = [](const Bytes& input, const d::GeneratedTransform& t) {
        Bytes table;
        d::write_generated_table(table, t);
        std::size_t at = 0;
        d::GeneratedTable read;
        std::vector<std::uint32_t> seeds;
        if (!d::read_generated_table(table, at, input.size(), read) || at != table.size() || !d::generated_seeds(read, seeds))
            return false;
        Bytes out = t.rest;
        return d::put_generated(read, seeds, out) && out == input;
    };
    struct Case {
        g::Generator generator;
        std::size_t values;
        bool listed;
    };
    const std::array<Case, 4> cases{{
        {string_generator(false, false, pairs + digits + ":."), 2, true},
        {string_generator(true, true, capital + small + digits + "+/"), 2, false},
        {string_generator(false, true, "./" + digits + capital + small), 3, true},
        {string_generator(true, false, digits + capital + small + "-_"), 4, true},
    }};
    std::uint32_t seed = 90;
    for (const Case& c : cases) {
        const Bytes rows = generated_strings(3000, seed++, c.generator, c.values, c.listed);
        const d::GeneratedTransform t = d::take_generated(rows, {});
        CHECK(t.fields.size() == 3000 && t.values == c.values && t.as_list == c.listed && t.generator.symbols == c.generator.symbols);
        CHECK(t.generator.larger == c.generator.larger && t.generator.highest_first == c.generator.highest_first);
        CHECK(t.rest.size() == rows.size() && rebuilt(rows, t));
        // Not across the start of a joined file.
        const std::vector<std::uint64_t> starts{t.fields[100] + 3};
        const d::GeneratedTransform joined = d::take_generated(rows, starts);
        CHECK(joined.fields.size() == 2999 && std::find(joined.fields.begin(), joined.fields.end(), t.fields[100]) == joined.fields.end() && rebuilt(rows, joined));
    }
    // Nothing where no generator wrote: the same rows with letters drawn at
    // random, rows whose seeds are each there twice, a text.
    {
        Bytes rows = generated_strings(3000, 97, cases[0].generator, 2, true);
        const d::GeneratedTransform t = d::take_generated(rows, {});
        std::mt19937 rng(98);
        for (const std::size_t at : t.fields)
            for (std::size_t k = 0; k < 10; ++k)
                rows[at + k] = cases[0].generator.symbols[rng() % 64];
        CHECK(d::take_generated(rows, {}).fields.empty());
        Bytes twice = generated_strings(1500, 99, cases[0].generator, 2, true);
        twice.insert(twice.end(), twice.begin(), twice.end());
        CHECK(d::take_generated(twice, {}).fields.empty());
        CHECK(d::take_generated(read_file(dir / "sample.txt"), {}).fields.empty());
    }
    // Through the library: every coding takes the strings out, and packs the
    // rows far smaller for it than rows whose letters no generator wrote.
    const Bytes rows = generated_strings(3000, 100, cases[0].generator, 2, true);
    Bytes random = rows;
    {
        std::mt19937 rng(101);
        for (const std::size_t at : d::take_generated(rows, {}).fields)
            for (std::size_t k = 0; k < 10; ++k)
                random[at + k] = cases[0].generator.symbols[rng() % 64];
    }
    for (int coding = 1; coding < 5; ++coding) {
        flz::CompressOptions options;
        options.context_model = coding == 1 || coding == 4;
        options.byte_codes = coding == 2;
        options.token_cells = coding == 3;
        if (coding == 4)
            options.level = flz::kMaxLevel;
        const Bytes packed = flz::compress(rows, options);
        CHECK(flz::decompress(packed) == rows && flz::compress(rows, options) == packed);
        CHECK(region_kinds(packed, rows.size()) == std::vector<d::CodeKind>{d::CodeKind::kGenerated});
        CHECK(flz::describe(packed).find("generated strings (3000) > ") == 0);
        const std::size_t without = flz::compress(random, options).size();
        if (packed.size() * 10 >= without * 8) {
            std::fprintf(stderr, "generated strings do not pay: %zu vs %zu\n", packed.size(), without);
            ++g_failures;
        }
        if (coding == 2)
            check_damage(packed, rows, 600, 102);
    }
    // Tables no encoder writes: too many fields, a character twice, a seed of 0.
    {
        const d::GeneratedTransform t = d::take_generated(rows, {});
        Bytes table;
        d::write_generated_table(table, t);
        std::size_t at = 0;
        d::GeneratedTable read;
        CHECK(d::read_generated_table(table, at, rows.size(), read));
        at = 0;
        CHECK(!d::read_generated_table(table, at, t.fields.size() * 10 - 1, read));
        Bytes twice = table;
        twice[3] = twice[2];
        at = 0;
        CHECK(!d::read_generated_table(twice, at, rows.size(), read));
        d::GeneratedTransform plain = t;
        plain.as_list = false;
        plain.seeds[5] = 0;
        Bytes zero;
        d::write_generated_table(zero, plain);
        at = 0;
        std::vector<std::uint32_t> seeds;
        CHECK(d::read_generated_table(zero, at, rows.size(), read) && !d::generated_seeds(read, seeds));
        // A rest with a field more, or one less, than there are seeds.
        at = 0;
        CHECK(d::read_generated_table(table, at, rows.size(), read) && d::generated_seeds(read, seeds));
        Bytes more = t.rest;
        more.insert(more.end(), 10, t.filler);
        CHECK(!d::put_generated(read, seeds, more));
        Bytes less = t.rest;
        less[t.fields.back()] = static_cast<std::uint8_t>(t.filler + 1);
        CHECK(!d::put_generated(read, seeds, less));
    }
    // A table of generated strings inside another is no packed file of ours.
    {
        flz::CompressOptions options;
        options.byte_codes = true;
        const d::GeneratedTransform t = d::take_generated(rows, {});
        Bytes nested(8);
        nested.push_back(d::kByteCodes | d::kCodeRegions);
        d::write_code_regions(nested, {d::CodeRegion{0, rows.size(), d::CodeKind::kGenerated}});
        d::write_generated_table(nested, t);
        const Bytes inner = flz::compress(t.rest, options), again = flz::compress(rows, options);
        Bytes good = nested;
        good.insert(good.end(), inner.begin() + 8, inner.end());
        nested.insert(nested.end(), again.begin() + 8, again.end());
        for (Bytes* file : {&good, &nested}) {
            d::store_le32(file->data(), static_cast<std::uint32_t>(rows.size()));
            d::store_le32(file->data() + 4, static_cast<std::uint32_t>(file->size() - 8));
        }
        CHECK(flz::decompress(good) == rows);
        bool refused = false;
        try {
            (void)flz::decompress(nested);
        } catch (const flz::Error& e) {
            refused = std::string(e.what()).find("bad table of generated strings") != std::string::npos;
        }
        CHECK(refused);
    }
    // An archive kept as it was written: every later version reads it.
    CHECK(flz::describe(read_file(dir / "generated_m4x.flz")).find("generated strings (3000) > ") == 0);
    CHECK(flz::decompress(read_file(dir / "generated_m4x.flz")) == rows);
}

// Rows with texts of any length in them: the places of their lengths are
// found, the rows are smaller for it, and come back, damaged ones as other data.
void test_rows_with_texts()
{
    namespace d = flz::detail;
    const Bytes rows = generated_rows(6000, 35);
    const std::span<const std::uint8_t> all = rows;
    const d::RecordLayout plain{d::LayoutKind::kAfterPair, 0, 0x6002};
    const std::optional<d::RecordLayout> found = d::record_detail::with_texts(plain, std::span(&all, 1));
    CHECK(found && found->count == 2 && found->texts[0] == 10 && found->texts[1] == 10 + 1 + found->room + 2);
    if (!found)
        return;
    const int bits = d::record_detail::table_bits(rows.size());
    const Bytes with = d::encode_records(rows, *found, bits, false), without = d::encode_records(rows, plain, bits, false), wide = d::encode_records(rows, *found, bits, true);
    CHECK(with.size() < without.size());
    CHECK(d::describe_records(with) == "records after 60 02 with 2 texts");
    Bytes back(rows.size());
    CHECK(d::decode_records(with, back) && back == rows);
    std::fill(back.begin(), back.end(), std::uint8_t{0});
    CHECK(d::decode_records(wide, back) && back == rows);
    for (std::size_t at = 0; at < with.size(); at += at < 16 ? 1 : 4001) {
        Bytes bad = with;
        bad[at] = static_cast<std::uint8_t>(bad[at] ^ 0x15);
        CHECK(!d::decode_records(bad, back) || back != rows);
        bad.resize(at);
        CHECK(!d::decode_records(bad, back) || back != rows);
    }
    // Texts longer than the rows, with columns past the last one kept.
    Bytes noise(20000);
    std::mt19937 rng(5);
    for (std::uint8_t& v : noise)
        v = static_cast<std::uint8_t>(rng());
    d::RecordLayout any{d::LayoutKind::kAfterByte, 0, 7};
    any.kind = d::LayoutKind::kAfterPairTexts;
    any.marker = static_cast<std::uint32_t>(noise[100] << 8 | noise[101]);
    any.room = 255;
    any.count = 3;
    any.texts = {0, 1, 255};
    const Bytes code = d::encode_records(noise, any, d::record_detail::kMinTableBits, false);
    Bytes again(noise.size());
    CHECK(d::decode_records(code, again) && again == noise);
    const Bytes text = generated_text(100000, 6);
    const std::span<const std::uint8_t> words = text;
    CHECK(!d::record_detail::with_texts({d::LayoutKind::kAfterPair, 0, static_cast<std::uint32_t>('e' << 8 | ' ')}, std::span(&words, 1)));
}

// The quick picture coder (quick_picture.hpp): pictures of one to four
// channels and mosaics, of 2 to 16 bits, of every shape down to one pixel,
// smooth, noisy, flat and with extreme steps, come back exactly; their rows
// come in order. Codes read with another layout or damaged are refused or
// give some samples, all within their range.
void test_quick_pictures()
{
    namespace d = flz::detail;
    namespace qd = flz::detail::quick_detail;
    std::mt19937 rng(701);
    // The solver: numbers with exponents, and weights that make each group's add up.
    {
        const auto value = [](qd::Number x) { return x.e >= 0 ? x.m * (std::int64_t{1} << x.e) : x.m / (std::int64_t{1} << -x.e); };
        CHECK(value(qd::number(12345)) == 12345 && value(qd::number(-7)) == -7 && qd::number(0).m == 0);
        CHECK(value(qd::number(1000) * qd::number(-1000)) == -1000000);
        CHECK(value(qd::number(1 << 20) / qd::number(1 << 8)) == 1 << 12);
        CHECK(value(qd::number(5) - qd::number(8)) == -3 && value(qd::number(5) - qd::number(0)) == 5 && value(qd::number(0) - qd::number(5)) == -5);
        CHECK(value(qd::number(std::int64_t{1} << 60) - qd::number(1)) == std::int64_t{1} << 60);
    }
    enum Kind { kSmooth, kNoise, kFlat, kSteps, kKinds };
    const auto samples_of = [&](const d::QuickLayout& l, int kind) {
        const std::int32_t range = std::int32_t{1} << l.bits, half = range / 2;
        std::vector<std::int16_t> s;
        for (std::uint32_t y = 0; y < l.height; ++y)
            for (std::uint32_t x = 0; x < l.width; ++x)
                for (int c = 0; c < l.channels; ++c) {
                    std::int64_t v = 0;
                    if (kind == kSmooth)
                        v = (std::int64_t{x} * (3 + c) + y * 5) * range / 2048 + (l.mosaic ? static_cast<std::int64_t>((y & 1) * 2 + static_cast<std::uint32_t>(c)) * range / 16 : 0) +
                            static_cast<std::int64_t>(rng() % static_cast<std::uint32_t>(range / 64 + 1));
                    else if (kind == kNoise)
                        v = rng() % static_cast<std::uint32_t>(range);
                    else if (kind == kFlat)
                        v = 1;
                    else
                        v = (x / 7 + y / 5) % 2 == 0 ? 0 : range - 1;
                    s.push_back(static_cast<std::int16_t>(v % range - half));
                }
        return s;
    };
    const auto code_of = [&](const std::vector<std::int16_t>& s, const d::QuickLayout& l) {
        const std::size_t line = std::size_t{l.width} * static_cast<std::size_t>(l.channels);
        return d::encode_quick(l, [&](std::size_t y, std::int16_t* row) { std::copy_n(s.begin() + static_cast<std::ptrdiff_t>(y * line), line, row); });
    };
    const auto decodes = [&](std::span<const std::uint8_t> code, const d::QuickLayout& l, std::vector<std::int16_t>& out) {
        const std::size_t line = std::size_t{l.width} * static_cast<std::size_t>(l.channels);
        out.clear();
        std::size_t rows = 0;
        const bool good = d::decode_quick(code, l, [&](std::size_t y, const std::int16_t* row) {
            CHECK(y == rows++);
            out.insert(out.end(), row, row + line);
        });
        const std::int32_t half = std::int32_t{1} << (l.bits - 1);
        CHECK(std::all_of(out.begin(), out.end(), [&](std::int16_t v) { return v >= -half && v < half; }));
        return good;
    };
    std::vector<d::QuickLayout> layouts;
    for (const int channels : {1, 2, 3, 4})
        for (const int bits : {2, 5, 8, 12, 16}) {
            layouts.push_back({97, 61, channels, bits});
            if (channels == 2)
                layouts.push_back({97, 62, 2, bits, true});
        }
    for (const std::uint32_t w : {1u, 2u, 3u, 40u})
        for (const std::uint32_t h : {1u, 2u, 3u, 4u}) {
            layouts.push_back({w, h, 3, 8});
            layouts.push_back({w, h, 1, 16});
            layouts.push_back({w, h, 2, 14, true});
        }
    std::vector<std::int16_t> back;
    for (const d::QuickLayout& l : layouts)
        for (int kind = 0; kind < kKinds; ++kind) {
            CHECK(d::quick_takes(l));
            const std::vector<std::int16_t> s = samples_of(l, kind);
            const Bytes code = code_of(s, l);
            if (!decodes(code, l, back) || back != s) {
                std::fprintf(stderr, "quick coder does not restore %ux%u, %d channels, %d bits, mosaic %d, kind %d\n", l.width, l.height, l.channels, l.bits, l.mosaic, kind);
                ++g_failures;
                continue;
            }
            if (l.width < 90)
                continue;
            const std::size_t plain = s.size() * static_cast<std::size_t>(l.bits) / 8;
            if (kind == kNoise)
                CHECK(code.size() < plain + plain / 10 + 700);
            else if (l.bits >= 8)
                CHECK(code.size() < plain * 3 / 4 + 600);
            // Another layout, code after the end, a code cut short, bits changed.
            d::QuickLayout other = l;
            other.height += 1;
            CHECK(!decodes(code, other, back));
            other = l;
            other.channels = l.channels % 4 + 1;
            other.mosaic = false;
            CHECK(!decodes(code, other, back) || back != s);
            Bytes longer = code;
            longer.push_back(0);
            CHECK(!decodes(longer, l, back));
            for (int trial = 0; trial < 12; ++trial) {
                Bytes bad = code;
                if (trial % 3 == 0) {
                    bad.resize(rng() % bad.size());
                    CHECK(!decodes(bad, l, back));
                    continue;
                }
                for (int n = 0; n < 3; ++n)
                    bad[rng() % (trial % 3 == 1 ? std::min<std::size_t>(bad.size(), 200) : bad.size())] ^= static_cast<std::uint8_t>(1u << (rng() % 8));
                (void)decodes(bad, l, back);
            }
        }
    CHECK(!d::quick_takes(d::QuickLayout{0, 5, 3, 8}) && !d::quick_takes(d::QuickLayout{5, 5, 5, 8}) && !d::quick_takes(d::QuickLayout{5, 5, 3, 17}) &&
          !d::quick_takes(d::QuickLayout{5, 5, 3, 8, true}) && !d::quick_takes(d::QuickLayout{5, 5, 1, 1}));
    // The mosaic shape is what makes sensor data small: as a picture of two
    // channels the same samples pack worse.
    {
        d::QuickLayout l{200, 160, 2, 12, true};
        const std::vector<std::int16_t> s = samples_of(l, kSmooth);
        const std::size_t mosaic = code_of(s, l).size();
        l.mosaic = false;
        CHECK(mosaic < code_of(s, l).size());
    }
}

// The coding that unpacks no slower than xz (CompressOptions::xz_speed):
// what it makes of every kind of input comes back, always the same bytes;
// uncompressed pictures go to the quick coder, sound to the sample coder,
// Bayer sensor data to the quick coder's mosaics; random data is kept as it
// is; time left over by inputs before lets slower coders in. Its archives in
// tests/data unpack and are made again byte for byte.
// CompressOptions::progress: told by one thread at a time, never going back,
// from 0 to 1 at most, and without any effect on what is packed. An archive's
// Position ends with every byte and every file.
void test_progress(const fs::path& dir)
{
    using O = flz::CompressOptions;
    const std::vector<O> ways{{.token_cells = true}, {.byte_codes = true}, {.context_model = true}, {.level = flz::kMaxLevel, .context_model = true},
                              {.xz_speed = true, .time_allowed = 100000}, {}};
    for (const char* name : {"sample.txt", "sample.bin", "numbers_sample.txt", "pdf_sample.pdf", "progressive_gray.jpg", "samples_sample.bin", "database_older.db"}) {
        const Bytes input = read_file(dir / name);
        CHECK(!input.empty());
        for (O options : ways) {
            const Bytes quiet = flz::compress(input, options);
            std::atomic<int> inside{0};
            int calls = 0;
            double last = 0;
            bool good = true;
            options.progress = [&](double fraction) {
                good = good && ++inside == 1 && fraction >= last && fraction <= 1;
                last = fraction;
                ++calls;
                --inside;
            };
            CHECK(flz::compress(input, options) == quiet);
            CHECK(good);
            CHECK(calls > 0);
        }
    }

    // Parts of one work: each counts by its size, and none goes back.
    std::vector<double> told;
    const flz::detail::ProgressShares shares([&](double fraction) { told.push_back(fraction); }, {1, 3});
    shares[1](0.5);
    shares[1](0.25);
    shares.finish(0);
    shares.finish(1);
    CHECK((told == std::vector<double>{0.375, 0.375, 0.625, 1.0}));
    CHECK(!flz::detail::ProgressShares({}, {1, 3})[0]);

    const fs::path base = fs::temp_directory_path() / ("flz_progress_test_" + std::to_string(process_id()));
    fs::create_directories(base / "in" / "folder");
    std::uint64_t bytes = 0;
    for (const char* name : {"sample.txt", "sample.bin", "numbers_sample.txt"}) {
        fs::copy_file(dir / name, base / "in" / "folder" / name);
        bytes += fs::file_size(dir / name);
    }
    std::ofstream(base / "in" / "nothing").close();
    flz_files::make_link("nothing", base / "in" / "link");
    flz_archive::Position last;
    bool good = true;
    const auto position = [&](const flz_archive::Position& p) {
        good = good && p.bytes >= last.bytes && p.files >= last.files && p.bytes <= p.all_bytes && p.files <= p.all_files && p.all_bytes == bytes && p.all_files == 4;
        last = p;
    };
    const auto whole = [&](const flz_archive::Position& p) { return p.bytes == bytes && p.files == 4 && last.bytes == bytes && last.files == 4; };
    flz_archive::PackOptions packing;
    packing.piece_size = packing.slow_piece_size = 64 * 1024;
    packing.position = position;
    CHECK(whole(flz_archive::pack_directory(base / "in", base / "a.flza", packing)));
    last = {};
    flz_archive::UnpackOptions unpacking;
    unpacking.position = position;
    CHECK(whole(flz_archive::unpack_archive(base / "a.flza", base / "out", unpacking)));
    CHECK(good);

    // A file is no terminal, and its lines count as 80 characters.
    std::FILE* const file = std::tmpfile();
    if (file != nullptr) {
        CHECK(!flz_files::is_terminal(file) && flz_files::columns_of(file) == 80);
        std::fclose(file);
    }
    fs::remove_all(base);
}

// How long unpacking may take with xz_speed (CompressOptions::time_allowed):
// 100 packs as xz_speed alone does, and values outside the range as the
// nearest end. With more time, text and binary data never pack larger and
// always come back; text packs smaller with time over, and with the most
// gets a coder slower than byte codes. The text of a PDF document is taken
// out once the time allows it.
void test_time_allowed(const fs::path& dir)
{
    namespace d = flz::detail;
    flz::CompressOptions options;
    options.xz_speed = true;
    const Bytes text = generated_text(1500000, 731), records = generated_records(30000, 732);
    for (const Bytes* data : {&text, &records}) {
        options.time_allowed = 100;
        const Bytes at_xz = flz::compress(*data, options);
        options.time_allowed = 0;
        CHECK(flz::compress(*data, options) == at_xz);
        std::size_t last = at_xz.size();
        for (const std::uint32_t allowed : {150u, 1000u, 3000u, 10000u, 100000u, 10000000u}) {
            options.time_allowed = allowed;
            const Bytes packed = flz::compress(*data, options);
            CHECK(flz::decompress(packed) == *data);
            if (packed.size() > last)
                std::fprintf(stderr, "time allowed %u packs larger than less time: %zu > %zu\n", allowed, packed.size(), last);
            CHECK(packed.size() <= last);
            last = packed.size();
        }
        CHECK(data == &records || last < at_xz.size());
        options.time_allowed = 4000000000u;
        CHECK(flz::compress(*data, options).size() == last);
    }
    // With the most time, text gets a slower coder than byte codes: the
    // context models or the word code.
    options.time_allowed = 10000000;
    const Bytes slowest = flz::compress(text, options);
    CHECK(((slowest[8] & 8) != 0 && (slowest[8] & 16) == 0) ||
          region_kinds(slowest, text.size()) == std::vector<d::CodeKind>{d::CodeKind::kWords});
    // A PDF document: its streams opened at xz's time, and with sixteen
    // times as much its text coded by the context models too, smaller.
    const Bytes pdf = read_file(dir / "pdf_sample.pdf");
    options.time_allowed = 100;
    const Bytes at_xz = flz::compress(pdf, options);
    options.time_allowed = 1600;
    const Bytes more = flz::compress(pdf, options);
    CHECK(flz::decompress(more) == pdf && more.size() < at_xz.size());
    CHECK(flz::describe(more).find("text: context models") != std::string::npos);
}

// How much memory unpacking may take with xz_speed (memory_allowed): with
// all the time, text gets the word code with its tables as large as the
// limit lets them be, and the output never shrinks as the limit does; with
// a limit of one MiB only byte codes are left. A ZIP file keeps its members
// opened only where the limit holds them. Everything comes back. An
// archive whose word code has tables smaller than the first sizes (the
// fifth version) still unpacks.
void test_memory_allowed(const fs::path& dir)
{
    namespace d = flz::detail;
    flz::CompressOptions options;
    options.xz_speed = true;
    options.time_allowed = 10000000;
    const Bytes text = generated_prose(400000, 741, true);
    const Bytes unlimited = flz::compress(text, options);
    CHECK(region_kinds(unlimited, text.size()) == std::vector<d::CodeKind>{d::CodeKind::kWords});
    std::size_t last = unlimited.size();
    for (const std::uint64_t mib : {256u, 64u, 52u, 16u, 1u}) {
        options.memory_allowed = std::uint64_t{mib} << 20;
        const Bytes packed = flz::compress(text, options);
        CHECK(flz::decompress(packed) == text);
        // Less memory never packs better, but for the few bytes that smaller
        // tables may save on a text of so few different words.
        CHECK(packed.size() * 1000 >= last * 999);
        last = packed.size();
        if (mib == 1)
            CHECK(packed[8] == d::kByteCodes || packed[8] == (d::kByteCodes | d::kCodeRegions));
    }
    const Bytes zip = read_file(dir / "zip_sample.zip");
    options.time_allowed = 1600;
    options.memory_allowed = 0;
    CHECK(region_kinds(flz::compress(zip, options), zip.size()) == std::vector<d::CodeKind>{d::CodeKind::kZip});
    options.memory_allowed = std::uint64_t{8} << 20;
    const Bytes small = flz::compress(zip, options);
    CHECK(flz::decompress(small) == zip && region_kinds(small, zip.size()) != std::vector<d::CodeKind>{d::CodeKind::kZip});
    CHECK(flz::decompress(read_file(dir / "words_v5.flz")) == generated_prose(60000, 742, true));
    // With room for byte codes alone: machine code keeps no branch or field
    // streams, 32-bit code is filtered in place, and source text keeps its
    // indents; unpacking holds none of them whole besides the output.
    const auto split = [](const std::vector<d::CodeKind>& kinds) {
        return std::any_of(kinds.begin(), kinds.end(), [](d::CodeKind k) {
            return k == d::CodeKind::kX86Split || k == d::CodeKind::kX86Fields || k == d::CodeKind::kX86_64Fields || k == d::CodeKind::kSource;
        });
    };
    const Bytes source = generated_source(300000, 51);
    std::vector<std::pair<std::string, Bytes>> held{{"source text", source}};
    for (const auto& [name, data] : executables())
        if (name == "x86 ELF" || name == "x86-64 ELF with data references")
            held.emplace_back(name, data);
    for (const auto& [name, data] : held) {
        options.memory_allowed = 0;
        const Bytes whole = flz::compress(data, options);
        options.memory_allowed = d::unpack_memory::kByteCodes + 1;
        const Bytes packed = flz::compress(data, options);
        if (!split(region_kinds(whole, data.size())) || split(region_kinds(packed, data.size())) || flz::decompress(packed) != data) {
            std::fprintf(stderr, "memory allowed: %s\n", name.c_str());
            ++g_failures;
        }
    }
}

// Without a limit on the time: no input comes out larger than by the coding
// with context models at the highest level with the slowest coders, nor by
// more than a trifle than by the paced coding at the largest time; with a
// memory limit it comes out as the paced coding alone, byte for byte. Input
// that packs over kMaxExpansion times smaller comes back with every paced
// setting.
void test_no_time_limit(const fs::path& dir)
{
    flz::CompressOptions most, top, models;
    most.xz_speed = top.xz_speed = true;
    most.time_allowed = flz::kNoTimeLimit;
    top.time_allowed = 10000000;
    models.context_model = true;
    models.level = flz::kMaxLevel;
    models.time_allowed = flz::kNoTimeLimit;
    std::vector<std::pair<std::string, Bytes>> inputs{{"prose", generated_prose(300000, 743, false)},
                                                      {"ZIP file", read_file(dir / "zip_sample.zip")},
                                                      {"PNG image", read_file(dir / "png_pillow_rgb.png")},
                                                      {"SQLite database", read_file(dir / "database_curves.db")}};
    for (const auto& [name, data] : executables())
        if (name == "x86 ELF")
            inputs.emplace_back(name, data);
    for (const auto& [name, data] : inputs) {
        most.memory_allowed = top.memory_allowed = 0;
        const Bytes smallest = flz::compress(data, most), paced = flz::compress(data, top), other = flz::compress(data, models);
        most.memory_allowed = top.memory_allowed = std::uint64_t{64} << 20;
        // Never larger than without a pace; and the slow coders, which work
        // there alone, make it hardly larger than the longest time does.
        if (smallest.size() > other.size() || smallest.size() > paced.size() + paced.size() / 1000 + 16 || flz::decompress(smallest) != data ||
            flz::compress(data, most) != flz::compress(data, top)) {
            std::fprintf(stderr, "no time limit: %s\n", name.c_str());
            ++g_failures;
        }
    }
    const Bytes zeros(std::size_t{4} << 20, 0);
    for (const std::uint32_t time : {100u, 1600u, flz::kNoTimeLimit}) {
        flz::CompressOptions options;
        options.xz_speed = true;
        options.time_allowed = time;
        CHECK(flz::decompress(flz::compress(zeros, options)) == zeros);
        options.raw_speed = true;
        CHECK(flz::decompress(flz::compress(zeros, options)) == zeros);
    }
}

void test_xz_speed(const fs::path& dir)
{
    namespace d = flz::detail;
    std::mt19937 rng(711);
    flz::CompressOptions options;
    options.xz_speed = true;
    const auto comes_back = [&](const Bytes& data, const char* what) {
        const Bytes packed = flz::compress(data, options);
        if (flz::decompress(packed) != data) {
            std::fprintf(stderr, "xz speed: %s does not come back\n", what);
            ++g_failures;
        }
        return packed;
    };
    // The stretches of a stream whose arrays are taken out.
    const auto stretches_of = [](const Bytes& packed, std::size_t size) {
        d::SampleTable table;
        const std::vector<d::CodeKind> kinds = region_kinds(packed, size);
        if (kinds == std::vector<d::CodeKind>{d::CodeKind::kSamples}) {
            // After the container's sizes: byte 0, one region (its gap, size and kind).
            std::size_t at = 9;
            std::uint64_t unused = 0;
            CHECK(d::read_varint(packed, at, unused));
            at += 1;
            CHECK(d::read_varint(packed, at, unused) && d::read_varint(packed, at, unused));
            CHECK(d::read_sample_table(packed, at, size, table));
        }
        return table.stretches;
    };
    for (const std::size_t size : {0u, 1u, 7u, 300u, 70000u}) {
        Bytes noise(size);
        for (std::uint8_t& b : noise)
            b = static_cast<std::uint8_t>(rng());
        (void)comes_back(noise, "short noise");
        (void)comes_back(Bytes(size, 5), "one byte again and again");
    }
    // Random data of whole blocks, and among text: kept as it is; not where
    // it comes again, which byte codes find.
    {
        Bytes noise(1 << 20);
        for (std::uint8_t& b : noise)
            b = static_cast<std::uint8_t>(rng());
        const Bytes packed = comes_back(noise, "noise");
        CHECK(packed.size() > noise.size() && packed.size() < noise.size() + 64);
        CHECK(region_kinds(packed, noise.size()) == std::vector<d::CodeKind>{d::CodeKind::kStored});
        Bytes mixed = generated_text(200000, 712);
        mixed.insert(mixed.end(), noise.begin(), noise.end());
        CHECK(region_kinds(comes_back(mixed, "text and noise"), mixed.size()) == std::vector<d::CodeKind>{d::CodeKind::kStored});
        Bytes twice = noise;
        twice.insert(twice.end(), noise.begin(), noise.end());
        CHECK(comes_back(twice, "noise twice").size() < noise.size() + noise.size() / 50);
    }
    // Text goes to byte codes, the same bytes as with those asked for.
    {
        const Bytes text = read_file(dir / "sample.txt");
        flz::CompressOptions codes;
        codes.byte_codes = true;
        CHECK(flz::compress(text, options) == flz::compress(text, codes));
    }
    // Pictures of 8 and 16 bits and sound, each behind a header, and all of
    // them joined.
    const auto picture = [&](std::uint32_t width, std::uint32_t height, int bytes) {
        Bytes b = generated_text(90, 713), spots(65521);
        for (std::uint8_t& s : spots)
            s = static_cast<std::uint8_t>(rng() % 24);
        for (std::uint32_t y = 0; y < height; ++y)
            for (std::uint32_t x = 0; x < width; ++x) {
                const std::uint32_t grain = spots[(y / 4 * 331 + x / 3) % spots.size()];  // the same in every channel of a pixel
                for (std::uint32_t c = 0; c < 3; ++c) {
                    const std::uint32_t far = ((x > 250 ? x - 250 : 250 - x) * (x > 250 ? x - 250 : 250 - x) + (y > 180 ? y - 180 : 180 - y) * (y > 180 ? y - 180 : 180 - y)) / 5000;
                    const std::uint32_t v = 15 + 60 * c + far + grain + rng() % 2 + (x / 40 % 3 == 1 && y / 30 % 4 == 2 ? 50 : 0);
                    if (bytes == 1) {
                        b.push_back(static_cast<std::uint8_t>(v));
                    } else {
                        const std::uint32_t w = v * 200 + rng() % 90;
                        b.push_back(static_cast<std::uint8_t>(w));
                        b.push_back(static_cast<std::uint8_t>(w >> 8));
                    }
                }
            }
        return b;
    };
    Bytes sound_made = generated_text(44, 714);
    for (std::int32_t k = 0, level = 0, step = 0; k < 400000; ++k) {
        step += static_cast<std::int32_t>(rng() % 41) - 20 - level / 400;
        step = std::clamp(step, -300, 300);
        level = std::clamp(level + step, -30000, 30000);
        sound_made.push_back(static_cast<std::uint8_t>(level));
        sound_made.push_back(static_cast<std::uint8_t>(level >> 8));
    }
    const Bytes sound = std::move(sound_made);
    const Bytes eight = picture(700, 500, 1), sixteen = picture(500, 400, 2);
    Bytes joined;
    const Bytes between = generated_text(60000, 716);
    for (const Bytes* part : {&eight, &between, &sound, &between, &sixteen})
        joined.insert(joined.end(), part->begin(), part->end());
    const Bytes all = std::move(joined);
    const std::vector<std::pair<const Bytes*, const char*>> arrays = {{&eight, "a picture of 8 bits"}, {&sixteen, "a picture of 16 bits"}, {&sound, "sound"}, {&all, "all joined"}};
    for (const auto& [data, what] : arrays) {
        const Bytes packed = comes_back(*data, what);
        CHECK(packed == flz::compress(*data, options));
        const std::vector<d::sample_detail::Stretch> stretches = stretches_of(packed, data->size());
        const auto quick = std::count_if(stretches.begin(), stretches.end(), [](const auto& s) { return s.quick(); });
        const auto lanes = std::count_if(stretches.begin(), stretches.end(), [](const auto& s) { return !s.picture; });
        const bool right = data == &sound ? quick == 0 && lanes > 0 : data == &all ? quick >= 2 && lanes > 0 : quick > 0 && lanes == 0;
        if (!right) {
            std::fprintf(stderr, "xz speed: %s has %zu stretches, %td of them quick\n", what, stretches.size(), quick);
            ++g_failures;
        }
        CHECK(std::none_of(stretches.begin(), stretches.end(), [](const auto& s) { return s.picture && !s.own; }));
        // Damaged tables and codes are refused or give some bytes.
        for (int trial = 0; trial < 40; ++trial) {
            Bytes bad = packed;
            for (int n = 0; n < 2; ++n)
                bad[8 + rng() % (trial % 2 == 0 ? std::min<std::size_t>(bad.size() - 8, 300) : bad.size() - 8)] ^= static_cast<std::uint8_t>(1u << (rng() % 8));
            try {
                (void)flz::decompress(bad);
            } catch (const flz::Error&) {
            }
        }
    }
    // Raw photographs: Bayer data plain, packed and compressed by the camera.
    for (const CodecRaw kind : {CodecRaw::kSony, CodecRaw::kPanasonic})
        (void)comes_back(generated_codec_raw(small_codec_raw(kind)), "a raw photograph compressed by the camera");
    const Bytes raw = generated_raw(small_raw());
    const Bytes packed_raw = comes_back(raw, "a raw photograph");
    CHECK(region_kinds(packed_raw, raw.size()) == std::vector<d::CodeKind>{d::CodeKind::kSensor});
    (void)comes_back(generated_raf(small_raf(), true, false), "an X-Trans photograph");
    for (const char* name : {"sample.bin", "pdf_sample.pdf", "zip_sample.zip", "png_zlib6f_rgba.png", "progressive_libjpeg.jpg", "video_x264.mp4", "numbers_sample.txt", "samples_sample.bin"})
        (void)comes_back(read_file(dir / name), name);
    // Sensor data by the quick coder, whatever the time: plain, with an odd
    // number of rows, of few bits; other layouts are not taken.
    for (const auto& [width, height, top] : {std::tuple{256u, 200u, 16383u}, std::tuple{64u, 31u, 4095u}, std::tuple{2u, 1u, 65535u}, std::tuple{1400u, 1601u, 1023u}}) {
        d::SensorLayout layout;
        layout.width = width;
        layout.height = height;
        layout.quick = true;
        CHECK(d::quick_takes(layout));
        std::vector<std::uint16_t> samples, back;
        for (std::uint32_t y = 0; y < height; ++y)
            for (std::uint32_t x = 0; x < width; ++x)
                samples.push_back(static_cast<std::uint16_t>(((x / 2 + y / 2) * 3 + (x & 1) * 200 + (y & 1) * 90 + rng() % 16) % (top + 1)));
        const Bytes code = d::encode_samples(samples, layout);
        CHECK(d::decode_samples(code, layout, back) && back == samples);
        CHECK(!d::decode_samples(Bytes(code.begin(), code.end() - 1), layout, back));
        Bytes bad = code;
        bad[0] = 1;
        CHECK(!d::decode_samples(bad, layout, back));
        bad[0] = 17;
        CHECK(!d::decode_samples(bad, layout, back));
        layout.width += 1;
        CHECK(!d::quick_takes(layout) && !d::decode_samples(code, layout, back));
        layout.width -= 1;
        layout.pattern = true;
        CHECK(!d::quick_takes(layout));
    }
    // A PNG file's pixels by the quick coder, 8 bits and 16.
    for (const char* name : {"png_zlib1_rgb.png", "png_zlib6_rgb16.png", "png_zlib9_gray.png", "png_zlib6f_rgba.png"}) {
        const Bytes file = read_file(dir / name);
        const std::vector<d::PngRegion> found = d::find_png_regions(file, {});
        CHECK(found.size() == 1);
        if (found.size() != 1)
            continue;
        const std::span<const std::uint8_t> region = std::span(file).subspan(found[0].offset, found[0].size);
        const Bytes code = d::encode_png(region, found[0].header, true);
        Bytes back(region.size());
        CHECK(!code.empty() && d::decode_png(code, back) && std::equal(back.begin(), back.end(), region.begin()));
        // The flags byte follows the size (varints), the depth and the colour type.
        std::size_t at = 0;
        std::uint64_t unused = 0;
        CHECK(d::read_varint(code, at, unused) && d::read_varint(code, at, unused) && (code[at + 2] & 56) == 32);
        for (const std::uint8_t flag : {std::uint8_t{8}, std::uint8_t{16}, std::uint8_t{64}}) {
            Bytes bad = code;
            bad[at + 2] |= flag;
            CHECK(!d::decode_png(bad, back));
        }
    }
    // Time left over by an input before: text leaves some, a PNG file uses it.
    {
        std::int64_t time = 0;
        flz::CompressOptions sharing = options;
        sharing.spare_time = &time;
        const Bytes text = generated_text(3000000, 715), png = read_file(dir / "png_imageio_rgb.png");
        CHECK(flz::decompress(flz::compress(text, sharing)) == text);
        CHECK(time > 0);
        const std::int64_t before = time;
        const Bytes alone = flz::compress(png, options), helped = flz::compress(png, sharing);
        CHECK(flz::decompress(helped) == png && flz::decompress(alone) == png);
        CHECK(helped.size() < alone.size() && time < before);
        time = 0;
        CHECK(flz::compress(png, sharing) == alone);
    }
    for (const auto& [archive, data] : {std::pair{"samples_speed.flz", read_file(dir / "samples_sample.bin")}, std::pair{"raw_speed.flz", raw}}) {
        const Bytes made = flz::compress(data, options);
        const Bytes golden = read_file(dir / archive);
        CHECK(flz::decompress(golden) == data);
        CHECK(made == golden);
    }
}

// Arrays of binary samples coded as samples (sample_coding.hpp). The whole
// number logarithm and the entropy built on it; floats taken apart into a
// value and the bits it leaves out, and put together again. The sample
// file's three arrays (a 16-bit stereo sound, an 8-bit picture of three
// channels, a sound of 32-bit floats made from 16-bit numbers) are found
// with their kinds, the picture for the picture coder and the floats without
// their eight low bits, taken out and put back; joined files start at the
// right places of the rest; ranges to skip are left alone; every coding
// packs the file as one region of kind kSamples, smaller, and the same each
// time. Stretches of every width, byte order, sign, number of channels and
// row, with and without low bits left out, of floats with special ones
// among them, and of pictures, are coded and decoded exactly, with samples
// at both ends of their range. Tables that break a rule are refused, damaged
// ones are refused or give some bytes, and a code cut short is refused.
// Text, noise and small inputs keep all their bytes; an executable keeps its
// arrays; an array inside a ZIP member is taken from the decompressed
// member, and numerals in what an array leaves behind are still coded as
// numbers.
void test_sample_coding(const fs::path& dir)
{
    namespace d = flz::detail;
    namespace sd = flz::detail::sample_detail;
    // The rows of a 16-bit picture that is mostly dark and full of noise, of
    // which few places say how long a row is.
    {
        constexpr std::uint32_t kWidth = 512, kHeight = 600;
        std::mt19937 rng(811);
        std::vector<std::uint8_t> picture;
        std::array<std::array<int, 4>, 8> spots{};  // row, column, size, brightness
        for (auto& spot : spots)
            spot = {static_cast<int>(rng() % kHeight), static_cast<int>(128 + rng() % 256), static_cast<int>(16 + rng() % 48), static_cast<int>(100 + rng() % 400)};
        for (std::uint32_t y = 0; y < kHeight; ++y)
            for (std::uint32_t x = 0; x < kWidth; ++x) {
                int value = static_cast<int>(rng() % 14);
                for (const auto& [row, column, size, light] : spots) {
                    const int far = std::abs(static_cast<int>(y) - row) + std::abs(static_cast<int>(x) - column);
                    if (far < size)
                        value += light * (size - far) / size;
                }
                picture.push_back(static_cast<std::uint8_t>(value));
                picture.push_back(static_cast<std::uint8_t>(value >> 8));
            }
        sd::Stretch s;
        s.width = 2;
        s.channels = 1;
        CHECK(sd::find_stride(picture.data(), picture.size() / 2, s) == kWidth);
    }
    std::mt19937 rng(501);
    for (std::uint32_t n = 0; n < 32; ++n)
        CHECK(sd::log2_16(std::uint32_t{1} << n) == n << 16);
    CHECK(sd::log2_16(3) == 103872 && sd::log2_16(10) == 217705 && sd::log2_16(1000) == 653117 && sd::log2_16(0xFFFFFFFFu) == 2097151);
    for (std::uint32_t x = 1; x < 70000; ++x)
        CHECK(sd::log2_16(x) <= sd::log2_16(x + 1));
    {
        Bytes every;
        for (int k = 0; k < 4096; ++k)
            every.push_back(static_cast<std::uint8_t>(k));
        CHECK(sd::byte_cost(every.data(), every.size()) == 8 * 64);
        const Bytes one(4096, 7);
        CHECK(sd::byte_cost(one.data(), one.size()) == 0);
        Bytes two = one;
        std::fill(two.begin(), two.begin() + 2048, std::uint8_t{9});
        CHECK(sd::byte_cost(two.data(), two.size()) == 64);
    }
    // Floats: 1, a half, minus three quarters, 3; every exponent taken, with
    // fractions at random and at both ends; and the special ones: zeros,
    // numbers too small and too large, infinity, bits that are no number.
    {
        const auto parts_of = [](std::uint32_t word) { return sd::split_float(word); };
        CHECK(parts_of(0x3F800000).value == 1 << 23 && parts_of(0x3F800000).spare_bits == 0 && !parts_of(0x3F800000).special);
        CHECK(parts_of(0x3F000000).value == 1 << 22 && parts_of(0x3F000000).spare_bits == 1 && parts_of(0x3F000000).spare == 0);
        CHECK(parts_of(0xBF400000).value == -6291456 && parts_of(0x40400000).value == 25165824);
        for (std::uint32_t exponent = 104; exponent <= 128; ++exponent)
            for (int trial = 0; trial < 200; ++trial) {
                const std::uint32_t fraction = trial == 0 ? 0 : trial == 1 ? 0x7FFFFF : rng() & 0x7FFFFF;
                const std::uint32_t word = (rng() & 1) << 31 | exponent << 23 | fraction;
                const sd::FloatParts parts = parts_of(word);
                std::uint32_t back = 0;
                CHECK(!parts.special && parts.value != 0 && (parts.value < 0) == (word >> 31 != 0) && parts.value > -(1 << 25) && parts.value < 1 << 25);
                CHECK(parts.spare_bits == sd::spare_bits_of(parts.value) && parts.spare >> parts.spare_bits == 0);
                CHECK(sd::join_float(parts.value, parts.spare, back) && back == word);
            }
        for (const std::uint32_t word : {0u, 0x80000000u, 1u, 0x337FFFFFu, 0x40800000u, 0xC0800000u, 0x7F800000u, 0x7FC00000u, 0xFFFFFFFFu})
            CHECK(parts_of(word).special && parts_of(word).value == 0);
        std::uint32_t back = 0;
        CHECK(!sd::join_float(1 << 25, 0, back) && !sd::join_float(-(1 << 25), 0, back) && !sd::join_float((1 << 24) + 1, 0, back));
    }

    // The classic coding stands in for the general coder: it takes no arrays
    // out itself.
    const d::GeneralSize general = [](std::span<const std::uint8_t> part) { return flz::compress(part).size(); };
    const Bytes sample = read_file(dir / "samples_sample.bin");
    const auto same_stretch = [](const sd::Stretch& a, const sd::Stretch& b) {
        return a.begin == b.begin && a.frames == b.frames && a.width == b.width && a.big == b.big && a.is_signed == b.is_signed &&
               a.channels == b.channels && a.row == b.row && a.picture == b.picture && a.is_float == b.is_float && a.shift == b.shift;
    };
    // `t` written as a table, read again and put back into `data`.
    const auto restores = [&](const d::SampleTransform& t, const Bytes& data) {
        Bytes table;
        d::write_sample_table(table, t);
        d::SampleTable read;
        std::size_t at = 0;
        if (!d::read_sample_table(table, at, data.size(), read) || at != table.size() || read.rest_size != t.rest.size() ||
            read.stretches.size() != t.stretches.size())
            return false;
        for (std::size_t k = 0; k < t.stretches.size(); ++k)
            if (!same_stretch(read.stretches[k], t.stretches[k]))
                return false;
        Bytes back(data.size());
        return d::restore_samples(read, t.rest, back) && back == data;
    };
    const d::SampleTransform whole = d::transform_samples(sample, {}, {}, general);
    CHECK(whole.stretches.size() == 3);
    if (whole.stretches.size() == 3) {
        const sd::Stretch& sound = whole.stretches[0];
        const sd::Stretch& picture = whole.stretches[1];
        const sd::Stretch& floats = whole.stretches[2];
        // The sound is bytes 2000 to 98000 of the sample, the picture bytes
        // 98700 to 185100, the floats bytes 185400 to 281400: each is found
        // to within 512 bytes.
        const std::uint64_t sound_end = sound.begin + sound.bytes(), picture_end = picture.begin + picture.bytes(),
                            floats_end = floats.begin + floats.bytes();
        const auto near = [](std::uint64_t found, std::uint64_t place) { return found + 512 > place && found < place + 512; };
        CHECK(sound.width == 2 && !sound.big && sound.is_signed && sound.channels == 2 && sound.row == 0 && !sound.picture && !sound.is_float &&
              sound.shift == 0 && sound.own && !sound.follows);
        CHECK(near(sound.begin, 2000) && near(sound_end, 98000));
        CHECK(picture.width == 1 && !picture.is_signed && picture.channels == 3 && picture.row == 240 && picture.picture && picture.shift == 0 &&
              picture.frames % 240 == 0);
        CHECK(near(picture.begin, 98700) && near(picture_end, 185100));
        CHECK(floats.width == 4 && !floats.big && floats.is_float && floats.is_signed && floats.channels == 1 && floats.shift == 8 && !floats.picture);
        CHECK(near(floats.begin, 185400) && near(floats_end, 281400));
        CHECK(whole.rest.size() == sample.size() - sound.bytes() - picture.bytes() - floats.bytes());
        // Each has a code of its own, and no code is shared.
        CHECK(whole.codes.size() == 3 && !whole.codes[0].empty() && !whole.codes[1].empty() && !whole.codes[2].empty() && whole.code.empty() &&
              !picture.own && floats.own);
        CHECK((whole.codes[0].size() + whole.codes[1].size() + whole.codes[2].size()) * 2 < sample.size());
        CHECK(restores(whole, sample));
        // Joined files: at the start, inside each array, between two of
        // them, in the bytes left and at the end.
        const d::SampleTransform joined = d::transform_samples(
            sample, {0, 50000, sound_end + 7, picture.begin + 100, floats.begin + 40, floats_end + 3, sample.size()}, {}, general);
        const std::uint64_t first_two = sound.bytes() + picture.bytes();
        CHECK(sound_end + 7 < picture.begin &&
              joined.member_starts == std::vector<std::uint64_t>({0, sound.begin, sound.begin + 7, picture.begin - sound.bytes(), floats.begin - first_two,
                                                                  floats_end + 3 - first_two - floats.bytes(), whole.rest.size()}) &&
              joined.rest == whole.rest && joined.code == whole.code && joined.codes == whole.codes);
        // The sound barred: the picture and the floats, behind a rest that holds the sound.
        const std::uint64_t bar = picture.begin / sd::kSampleBlock * sd::kSampleBlock;
        const d::SampleTransform barred = d::transform_samples(sample, {}, {{0, bar}}, general);
        CHECK(barred.stretches.size() == 2 && barred.stretches[0].picture && barred.stretches[0].begin >= bar && barred.stretches[1].is_float &&
              barred.rest.size() > 96000);
        CHECK(restores(barred, sample));
        CHECK(d::transform_samples(sample, {}, {{0, sample.size()}}, general).stretches.empty());
        CHECK(d::transform_samples(sample, {}, {{sample.size() - 5, sample.size()}}, general).stretches.size() == 3);
    }
    for (int coding = 1; coding < 4; ++coding) {
        flz::CompressOptions options;
        options.context_model = coding == 1;
        options.byte_codes = coding == 2;
        options.token_cells = coding == 3;
        const Bytes packed = flz::compress(sample, options);
        CHECK(flz::decompress(packed) == sample);
        CHECK(region_kinds(packed, sample.size()) == std::vector<d::CodeKind>{d::CodeKind::kSamples});
        CHECK(flz::compress(sample, options) == packed);
        if (packed.size() * 2 >= sample.size()) {
            std::fprintf(stderr, "sample coding does not pay%s: %zu of %zu\n", kCodings[static_cast<std::size_t>(coding)], packed.size(), sample.size());
            ++g_failures;
        }
    }
    CHECK(flz::decompress(flz::compress(sample)) == sample);
    CHECK(region_kinds(flz::compress(sample), sample.size()).empty());

    // One stretch of each kind between other bytes, coded here and put back.
    // The values wander, jump to the ends of their range now and then, and
    // in a picture follow the row above; with a shift they are multiples of
    // a power of two.
    const auto wander = [&](int bits, bool is_signed, int channels, std::uint32_t row, std::uint64_t frames, int shift) {
        const std::int64_t full = std::int64_t{1} << bits, lowest = is_signed ? -full / 2 : 0, unit = std::int64_t{1} << shift;
        std::vector<std::int64_t> values(static_cast<std::size_t>(frames) * static_cast<std::size_t>(channels));
        for (std::size_t k = 0; k < values.size(); ++k) {
            const std::size_t frame = k / static_cast<std::size_t>(channels);
            const std::int64_t before = k >= static_cast<std::size_t>(channels) ? values[k - static_cast<std::size_t>(channels)] : lowest + full / 2;
            const std::int64_t above = row != 0 && frame >= row ? values[k - row * static_cast<std::size_t>(channels)] : before;
            std::int64_t v = (before + above) / 2 + (static_cast<std::int64_t>(rng() % 31) - 15) * unit + static_cast<std::int64_t>(frame % 50) * (full >> 12);
            if (rng() % 97 == 0)
                v = rng() % 2 ? lowest : lowest + full - 1;
            if (rng() % 211 == 0)
                v = lowest + static_cast<std::int64_t>(rng() % static_cast<std::uint32_t>(full));
            v = std::clamp<std::int64_t>(v, lowest, lowest + full - 1);
            values[k] = v - ((v % unit) + unit) % unit;
        }
        return values;
    };
    // The stretch `s` of `data` coded as `t` holds it, with the bytes before and after as the rest.
    const auto around = [&](const Bytes& data, const sd::Stretch& s) {
        d::SampleTransform t;
        t.stretches = {s};
        t.rest.assign(data.begin(), data.begin() + static_cast<std::ptrdiff_t>(s.begin));
        t.rest.insert(t.rest.end(), data.begin() + static_cast<std::ptrdiff_t>(s.begin + s.bytes()), data.end());
        t.codes.emplace_back();
        if (s.picture) {
            t.codes[0] = sd::code_picture(data.data() + s.begin, s);
        } else {
            d::RangeEncoder coder;
            sd::Model model;
            CHECK(sd::code_stretch(coder, model, data.data() + s.begin, nullptr, s));
            t.code = coder.finish();
        }
        return t;
    };
    const auto noise_around = [&](const sd::Stretch& s) {
        Bytes data(static_cast<std::size_t>(s.begin + s.bytes()) + 3 + rng() % 9);
        for (std::uint8_t& b : data)
            b = static_cast<std::uint8_t>(rng());
        return data;
    };
    for (int width = 1; width <= sd::kMaxWidth; ++width)
        for (int big = 0; big < (width > 1 ? 2 : 1); ++big)
            for (int is_signed = 0; is_signed < 2; ++is_signed)
                for (int channels = 1; channels <= sd::kMaxChannels; ++channels)
                    for (const std::uint32_t row : {std::uint32_t{0}, sd::kMinRow, std::uint32_t{37}})
                        for (const int shift : {0, 3}) {
                            sd::Stretch s;
                            s.begin = 5 + rng() % 9;
                            s.frames = 500 + rng() % 700;
                            s.width = width;
                            s.big = big != 0;
                            s.is_signed = is_signed != 0;
                            s.channels = channels;
                            s.row = row;
                            s.shift = shift;
                            const std::vector<std::int64_t> values = wander(sd::value_bits(width, false), s.is_signed, channels, row, s.frames, shift);
                            Bytes data = noise_around(s);
                            // Of four bytes the value is the top three; the last one is 0 in every other stretch.
                            for (std::size_t k = 0; k < values.size(); ++k) {
                                std::uint8_t* p = data.data() + s.begin + k * static_cast<std::size_t>(width);
                                if (width == 4)
                                    sd::write_word(p, s.big, static_cast<std::uint32_t>(values[k]) << 8 | (row == 0 ? rng() & 255 : 0));
                                else
                                    sd::write_sample(p, width, s.big, static_cast<std::int32_t>(values[k]));
                            }
                            CHECK(restores(around(data, s), data));
                            CHECK(sd::read_sample(data.data() + s.begin, width, s.big, s.is_signed) == values[0]);
                        }
    // Floats: values that wander, with the bits they leave out at random or
    // all 0, and special ones among them.
    for (int big = 0; big < 2; ++big)
        for (int channels = 1; channels <= sd::kMaxChannels; ++channels)
            for (const std::uint32_t row : {std::uint32_t{0}, std::uint32_t{19}})
                for (const int shift : {0, 5}) {
                    sd::Stretch s;
                    s.begin = 5 + rng() % 9;
                    s.frames = 500 + rng() % 700;
                    s.width = 4;
                    s.big = big != 0;
                    s.is_signed = true;
                    s.is_float = true;
                    s.channels = channels;
                    s.row = row;
                    s.shift = shift;
                    const std::vector<std::int64_t> values = wander(26, true, channels, row, s.frames, shift);
                    Bytes data = noise_around(s);
                    for (std::size_t k = 0; k < values.size(); ++k) {
                        // A value at the end of the range has no float: one step inside. Bits are left out at random in one stretch of two.
                        std::int32_t value = static_cast<std::int32_t>(std::clamp<std::int64_t>(values[k], -(1 << 25) + 64, (1 << 25) - 64));
                        if (sd::bit_length(sd::size_of(value)) == 25)
                            value &= ~1;
                        std::uint32_t word = 0;
                        if (value != 0) {
                            const std::uint32_t spare = channels % 2 ? rng() & ((std::uint32_t{1} << sd::spare_bits_of(value)) - 1) : 0;
                            CHECK(sd::join_float(value, spare, word));
                        }
                        if (rng() % 61 == 0)
                            word = std::array<std::uint32_t, 8>{0, 0x80000000u, 1, 0x00800000u, 0x40800000u, 0x7F800000u, 0x7FC00001u, 0xFFFFFFFFu}[rng() % 8];
                        sd::write_word(data.data() + s.begin + 4 * k, s.big, word);
                    }
                    CHECK(restores(around(data, s), data));
                }
    // Pictures for the picture coder: samples of one and two bytes.
    for (int width = 1; width <= 2; ++width)
        for (int big = 0; big < (width > 1 ? 2 : 1); ++big)
            for (int is_signed = 0; is_signed < 2; ++is_signed)
                for (int channels = 1; channels <= sd::kMaxChannels; ++channels)
                    for (const std::uint32_t row : {sd::kMinRow, std::uint32_t{37}}) {
                        sd::Stretch s;
                        s.begin = 5 + rng() % 9;
                        s.frames = static_cast<std::uint64_t>(row) * (9 + rng() % 30);
                        s.width = width;
                        s.big = big != 0;
                        s.is_signed = is_signed != 0;
                        s.channels = channels;
                        s.row = row;
                        s.picture = true;
                        const std::vector<std::int64_t> values = wander(8 * width, s.is_signed, channels, row, s.frames, 0);
                        Bytes data = noise_around(s);
                        for (std::size_t k = 0; k < values.size(); ++k)
                            sd::write_sample(data.data() + s.begin + k * static_cast<std::size_t>(width), width, s.big, static_cast<std::int32_t>(values[k]));
                        CHECK(restores(around(data, s), data));
                    }

    // An array of several pieces: a 16-bit stereo sound of 3 MiB is cut
    // into three, each with a code of its own, the second and the third
    // starting from what the first had learned; the pieces put together by
    // hand the same way give the same codes, and following the first costs
    // less than starting afresh.
    {
        sd::Stretch s;
        s.width = 2;
        s.is_signed = true;
        s.channels = 2;
        s.frames = (std::size_t{3} << 20) / 4;
        const std::vector<std::int64_t> values = wander(16, true, 2, 0, s.frames, 0);
        Bytes data = generated_text(70000, 504);
        s.begin = data.size();
        data.resize(data.size() + static_cast<std::size_t>(s.bytes()));
        for (std::size_t k = 0; k < values.size(); ++k)
            sd::write_sample(data.data() + s.begin + 2 * k, 2, false, static_cast<std::int32_t>(values[k]));
        const Bytes tail = generated_text(70000, 505);
        data.insert(data.end(), tail.begin(), tail.end());
        const d::SampleTransform t = d::transform_samples(data, {}, {}, general);
        CHECK(t.stretches.size() == 3 && t.code.empty());
        if (t.stretches.size() == 3) {
            CHECK(t.stretches[0].own && !t.stretches[0].follows && t.stretches[1].own && t.stretches[1].follows && t.stretches[2].follows);
            CHECK(t.stretches[1].begin == t.stretches[0].begin + t.stretches[0].bytes() && t.stretches[2].begin == t.stretches[1].begin + t.stretches[1].bytes());
            CHECK(restores(t, data));
            d::RangeEncoder first, second, afresh;
            sd::Model model, cold;
            std::vector<sd::Lane> learned;
            sd::code_stretch(first, model, data.data() + t.stretches[0].begin, nullptr, t.stretches[0], nullptr, &learned);
            CHECK(first.finish() == t.codes[0]);
            sd::Model warm = model;
            sd::code_stretch(second, warm, data.data() + t.stretches[1].begin, nullptr, t.stretches[1], &learned);
            sd::code_stretch(afresh, cold, data.data() + t.stretches[1].begin, nullptr, t.stretches[1]);
            CHECK(second.finish() == t.codes[1] && t.codes[1].size() < afresh.finish().size());
            // A piece that follows needs the piece it follows: without its code, nothing is restored.
            d::SampleTransform cut = t;
            cut.codes[0].resize(cut.codes[0].size() / 2);
            CHECK(!restores(cut, data));
        }
        CHECK(flz::decompress(flz::compress(data, [] {
            flz::CompressOptions o;
            o.byte_codes = true;
            return o;
        }())) == data);
    }

    // Tables that break a rule, each made from a good one of three stretches.
    {
        const Bytes data(8000, 0);
        // Rest size, count; per stretch gap, frames, flags, shift, row and for a picture the size of its code;
        // then the size of the code of the others.
        const auto reads = [&](const std::vector<std::uint64_t>& fields) {
            Bytes table;
            d::write_varint(table, fields[0]);
            d::write_varint(table, fields[1]);
            std::size_t k = 2;
            for (std::uint64_t stretch = 0; stretch < 3 && k + 5 <= fields.size(); ++stretch) {
                d::write_varint(table, fields[k]);
                d::write_varint(table, fields[k + 1]);
                table.push_back(static_cast<std::uint8_t>(fields[k + 2]));
                table.push_back(static_cast<std::uint8_t>(fields[k + 3]));
                d::write_varint(table, fields[k + 4]);
                k += 5;
                if (fields[k - 3] & 64)
                    d::write_varint(table, fields[k++]);
            }
            for (; k < fields.size(); ++k)
                d::write_varint(table, fields[k]);
            table.insert(table.end(), 40, 0);
            d::SampleTable t;
            std::size_t at = 0;
            return d::read_sample_table(table, at, data.size(), t);
        };
        // 800 frames of two signed 16-bit channels without their two low bits; 400 frames of one 8-bit channel in
        // rows of 20 for the picture coder, its code of 9 bytes; 500 frames of two channels of floats; 400 bytes left.
        const std::vector<std::uint64_t> good = {400, 3, 100, 800, 1 | 8 | 1 << 4, 2, 0, 50, 400, 64, 0, 20, 9, 0, 500, 3 | 8 | 1 << 4 | 128, 0, 0, 16};
        CHECK(reads(good));
        const auto with = [&](std::size_t field, std::uint64_t value) {
            std::vector<std::uint64_t> fields = good;
            fields[field] = value;
            return reads(fields);
        };
        CHECK(!with(0, 399) && !with(0, 401) && !with(0, 8001));                 // the rest and the stretches do not make up the input
        CHECK(!with(1, 0) && !with(1, 4) && !with(1, 1000000));                  // no stretch, more stretches than the table holds
        CHECK(!with(2, 4801) && !with(7, 5000));                                 // a stretch that starts beyond the input
        CHECK(!with(3, 0) && !with(3, 1976) && !with(14, 0) && !with(14, 1000)); // no frames, frames beyond the input
        CHECK(!with(4, 4 | 3 << 4));                                             // a byte order for samples of one byte
        CHECK(with(4, 1 | 4 | 8 | 1 << 4) && with(4, 3 << 4) && with(4, 3));     // most significant byte first; four 8-bit channels; four bytes
        CHECK(!with(5, 16) && !with(5, 63) && with(5, 15) && with(5, 0));        // every bit of a value left out
        // A code of its own (128), and following another (64): only after a stretch of the same kind with a
        // code of its own, never for a picture. A picture with a code of its own is the quick coder's, which takes
        // samples of two bits or more.
        CHECK(!with(5, 2 | 64) && !with(5, 2 | 64 | 128) && !with(10, 64 | 128) && !with(16, 64 | 128));
        CHECK(with(10, 128) && with(10, 128 | 6) && !with(10, 128 | 7) && !with(10, 6));
        CHECK(!with(6, 7) && !with(6, 801) && !with(6, sd::kMaxRow + 1) && with(6, 800) && with(6, sd::kMinRow));
        // A picture: of samples of one or two bytes, all their bits, whole rows.
        CHECK(!with(10, 1) && !with(11, 0) && !with(11, 21) && !with(11, 7) && with(11, 40) && with(11, 400) && !with(12, 41));
        CHECK(!with(9, 64 | 2) && with(8, 200) == false);
        // Floats: signed samples of four bytes, of 26 bits.
        CHECK(!with(15, 3 | 1 << 4 | 128) && !with(15, 2 | 8 | 1 << 4 | 128) && with(15, 3 | 8 | 4 | 1 << 4 | 128) && !with(16, 26) && with(16, 25));
        CHECK(!with(15, 3 | 8 | 1 << 4 | 128 | 64));                             // no floats for the picture coder
        CHECK(!with(18, 32));                                                    // a code that ends beyond the table
    }
    // The sample's table and code damaged at random: refused, or some bytes.
    if (whole.stretches.size() == 3) {
        Bytes table;
        d::write_sample_table(table, whole);
        std::size_t refused = 0, other = 0;
        for (int trial = 0; trial < 300; ++trial) {
            Bytes bad = table;
            const std::size_t at = trial < 100 ? static_cast<std::size_t>(trial) % 24 : rng() % bad.size();
            if (trial % 3 == 2)
                bad.resize(std::max<std::size_t>(at, 1));
            else
                bad[at] ^= static_cast<std::uint8_t>(1 + rng() % 255);
            d::SampleTable read;
            std::size_t end = 0;
            Bytes back(sample.size());
            if (!d::read_sample_table(bad, end, sample.size(), read) || read.rest_size != whole.rest.size() || !d::restore_samples(read, whole.rest, back))
                ++refused;
            else
                other += back != sample;
        }
        CHECK(refused > 50 && refused + other >= 295);
        // A code cut short is refused: the decoder reads beyond its end. So
        // is a picture code cut short.
        for (std::size_t k = 0; k < 3; ++k) {
            d::SampleTransform cut = whole;
            cut.codes[k].resize(cut.codes[k].size() - 8);
            CHECK(!restores(cut, sample));
        }
        // A rest of another size does not fit.
        d::SampleTransform longer = whole;
        longer.rest.push_back(0);
        Bytes good_table;
        d::write_sample_table(good_table, whole);
        d::SampleTable read;
        std::size_t end = 0;
        Bytes back(sample.size());
        CHECK(d::read_sample_table(good_table, end, sample.size(), read) && !d::restore_samples(read, longer.rest, back));
    }

    // Inputs without arrays keep all their bytes: text, noise, an input
    // shorter than the shortest stretch.
    const Bytes text = generated_text(300000, 502);
    Bytes random_bytes(300000);
    for (std::uint8_t& b : random_bytes)
        b = static_cast<std::uint8_t>(rng());
    const Bytes noise = random_bytes;
    const Bytes brief(sample.begin(), sample.begin() + 60000);
    for (const Bytes* input : {&text, &noise, &brief})
        CHECK(d::transform_samples(*input, {}, {}, general).stretches.empty());
    flz::CompressOptions byte_codes;
    byte_codes.byte_codes = true;
    for (const Bytes* input : {&text, &noise, &brief}) {
        const Bytes packed = flz::compress(*input, byte_codes);
        const std::vector<d::CodeKind> kinds = region_kinds(packed, input->size());
        CHECK(flz::decompress(packed) == *input && std::find(kinds.begin(), kinds.end(), d::CodeKind::kSamples) == kinds.end());
    }
    // An executable keeps its own coding, arrays and all.
    {
        Bytes program = tricky_code_elf(true, 503);
        program.insert(program.end(), sample.begin(), sample.end());
        const Bytes packed = flz::compress(program, byte_codes);
        const std::vector<d::CodeKind> kinds = region_kinds(packed, program.size());
        CHECK(flz::decompress(packed) == program && !kinds.empty() && std::find(kinds.begin(), kinds.end(), d::CodeKind::kSamples) == kinds.end());
    }
    // The sample as a deflated member of a ZIP file: taken from the member
    // decompressed.
    {
        namespace dd = flz::detail::deflate_detail;
        std::vector<std::size_t> offsets;
        const Bytes zip = zip_file({{"sample.bin", sample, deflate_stream(sample, {6, 8, 15, dd::kDefault}, 0, 16383, rng)}}, offsets);
        const Bytes packed = flz::compress(zip, byte_codes);
        CHECK(flz::decompress(packed) == zip);
        std::vector<d::CodeRegion> regions;
        std::vector<d::ZipEntry> entries;
        std::uint64_t transformed = 0;
        std::size_t at = 9;
        CHECK(d::read_code_regions(packed, at, zip.size(), regions) && regions.size() == 1 && regions[0].kind == d::CodeKind::kZip &&
              d::read_zip_table(packed, at, zip.size(), transformed, entries) && at + 2 < packed.size() &&
              packed[at] == (d::kByteCodes | d::kCodeRegions));
        if (at + 2 < packed.size()) {
            std::size_t inner = at + 1;
            regions.clear();
            CHECK(d::read_code_regions(packed, inner, transformed, regions) && regions.size() == 1 && regions[0].kind == d::CodeKind::kSamples);
        }
    }
    // A text of numbers after the sample: the arrays are taken all the same.
    {
        Bytes mixed = sample;
        const Bytes numbers = read_file(dir / "numbers_sample.txt");
        mixed.insert(mixed.end(), numbers.begin(), numbers.end());
        const Bytes packed = flz::compress(mixed, byte_codes);
        CHECK(flz::decompress(packed) == mixed && region_kinds(packed, mixed.size()) == std::vector<d::CodeKind>{d::CodeKind::kSamples});
    }
    // Streams put together here, the sample's sound in the middle of other
    // bytes: the decoder takes numerals coded as numbers in what the array
    // leaves behind, and refuses arrays in what an array leaves behind.
    if (whole.stretches.size() == 3) {
        const Bytes numbers = read_file(dir / "numbers_sample.txt");
        const sd::Stretch found = whole.stretches[0];
        const Bytes sound(sample.begin() + static_cast<std::ptrdiff_t>(found.begin), sample.begin() + static_cast<std::ptrdiff_t>(found.begin + found.bytes()));
        const auto with_sound = [&](const Bytes& rest, std::size_t at) {
            Bytes all(rest.begin(), rest.begin() + static_cast<std::ptrdiff_t>(at));
            all.insert(all.end(), sound.begin(), sound.end());
            all.insert(all.end(), rest.begin() + static_cast<std::ptrdiff_t>(at), rest.end());
            return all;
        };
        const auto stream_of = [&](const Bytes& rest, std::size_t at) {
            d::SampleTransform t;
            sd::Stretch s = found;
            s.begin = at;
            s.own = false;  // its code is the one all such stretches share
            t.stretches = {s};
            t.rest = rest;
            d::RangeEncoder coder;
            sd::Model model;
            sd::code_stretch(coder, model, sound.data(), nullptr, s);
            t.code = coder.finish();
            Bytes stream{static_cast<std::uint8_t>(d::kByteCodes | d::kCodeRegions)};
            d::write_code_regions(stream, {d::CodeRegion{0, rest.size() + sound.size(), d::CodeKind::kSamples}});
            d::write_sample_table(stream, t);
            const Bytes inner = flz::compress(rest, byte_codes);
            stream.insert(stream.end(), inner.begin() + 8, inner.end());
            return stream;
        };
        CHECK(region_kinds(flz::compress(numbers, byte_codes), numbers.size()) == std::vector<d::CodeKind>{d::CodeKind::kNumbers});
        const Bytes mixed = with_sound(numbers, 40000);
        Bytes back(mixed.size());
        flz::decode_stream(stream_of(numbers, 40000), back);
        CHECK(back == mixed);
        CHECK(region_kinds(flz::compress(sample, byte_codes), sample.size()) == std::vector<d::CodeKind>{d::CodeKind::kSamples});
        Bytes twice(sample.size() + sound.size());
        bool threw = false;
        try {
            flz::decode_stream(stream_of(sample, 1000), twice);
        } catch (const flz::Error&) {
            threw = true;
        }
        CHECK(threw);
    }
}

void test_arguments()
{
    flz::CompressOptions bad;
    bad.level = 5;
    bool threw = false;
    try {
        flz::compress(Bytes{1, 2, 3}, bad);
    } catch (const flz::Error&) {
        threw = true;
    }
    CHECK(threw);

    Bytes out(4);
    threw = false;
    try {
        flz::decode_stream({}, out);
    } catch (const flz::Error&) {
        threw = true;
    }
    CHECK(threw);
}

// Damaged input must be rejected with flz::Error or decode to some bytes;
// it must never crash or touch memory outside the buffers (run under the
// address sanitizer to check the latter).
// Text coded as words with classes the encoder chooses (word_coding.hpp):
// the code alone on texts of every shape and on data that is no text, where
// it must stay exact; at the highest level of the context models prose
// takes it and packs smaller than the models alone, lower levels and the
// other codings never take it, and its archives decode.
void test_word_coding(const fs::path& dir)
{
    namespace d = flz::detail;
    const auto text = [](const std::string& s) { return Bytes(s.begin(), s.end()); };
    const auto exact = [](const Bytes& data) {
        const Bytes code = d::encode_words(data);
        Bytes back(data.size());
        return d::decode_words(code, back) && back == data;
    };
    std::mt19937 rng(23);
    std::vector<Bytes> inputs = {
        text("a"), text(" "), text("\n"), text("\r\n"), text(std::string(32, 'a')), text(std::string(33, 'a')), text(std::string(100000, ' ')),
        text("I A AB Ab aB ABc A1 1A McDonald iPhone HTMLParser getFooBar max_len_x __init__ _x_ X_ \xc3\x84rger \xc3\xa4RGER I'm O'Neil U.S.A. a.B\n"),
        text("x@A y@@A z A A A @A@ 0\x00\x00a\x00 \x01\x02A\x03b"),
        text("alpha beta\ngamma delta\ntail \n"),
    };
    {
        std::string all;
        for (int b = 0; b < 256; ++b)
            all += static_cast<char>(b);
        inputs.push_back(text(all + all));
        std::string wrapped;
        for (int line = 0; line < 3000; ++line) {
            std::string l;
            for (std::uint32_t n = 9 + rng() % 4; n > 0; --n)
                l += "word ";
            l.pop_back();
            constexpr std::array<const char*, 6> kEnds{"\r\n", " \r\n", ",\r\n", ".  \r\n", "\n", "\r\n\r\n"};
            wrapped += l + kEnds[rng() % kEnds.size()];
        }
        inputs.push_back(text(wrapped));
    }
    for (const auto& [name, data] : generated_inputs(40000, 24))
        inputs.push_back(data);
    inputs.push_back(generated_text(200000, 25));
    inputs.push_back(generated_source(200000, 26));
    inputs.push_back(generated_xml(200000, 27));
    inputs.push_back(generated_prose(150000, 28, true));
    inputs.push_back(generated_prose(150000, 29, false));
    for (const Bytes& data : inputs)
        CHECK(exact(data));
    // The scale of the tables is written after the flags, and any scale the
    // decoder takes decodes; one above its limit is refused. The code is
    // written in the sixth version, whose scale is a signed byte; scales
    // below zero take less memory the lower they are; a negative scale in the
    // fourth version, or one below kMinScale, is refused. Under a memory
    // limit the scale goes down until unpacking fits, and the code is empty
    // where it never does. The first version of the code, which has no scale
    // and the first spelling, is still read, and so are the second, which
    // has no network, the third, which does not follow the structure of the
    // text, the fourth, which has no scales below zero, and the fifth, which
    // does not recall the tokens before.
    {
        namespace w = d::word_detail;
        const Bytes data = generated_prose(60000, 33, true);
        CHECK(d::encode_words(data)[0] == w::kWordModelVersion && d::encode_words(data)[2] == 0);
        for (const int scale : {1, 2, 4, w::kMaxScale}) {
            const Bytes code = d::encode_words(data, scale);
            CHECK(code[0] == w::kWordModelVersion && code[2] == scale);
            Bytes back(data.size());
            CHECK(d::decode_words(code, back) && back == data);
        }
        std::size_t last = w::Coder<w::Predictor>::table_bytes(1u << 24, 0, w::kWordModelVersion);
        for (const int scale : {-1, -3, w::kMinScale}) {
            const Bytes code = d::encode_words(data, scale);
            CHECK(code[0] == w::kWordModelVersion && static_cast<std::int8_t>(code[2]) == scale);
            Bytes back(data.size());
            CHECK(d::decode_words(code, back) && back == data);
            const std::size_t bytes = w::Coder<w::Predictor>::table_bytes(1u << 24, scale, w::kWordModelVersion);
            CHECK(bytes < last);
            last = bytes;
            Bytes older = code;
            older[0] = w::kFourthVersion;
            CHECK(!d::decode_words(older, back));
        }
        CHECK(w::Coder<w::Predictor>::table_bytes(1u << 24, w::kMinScale, w::kWordModelVersion) * 10 < w::Coder<w::Predictor>::table_bytes(1u << 24, 0, w::kWordModelVersion));
        Bytes lowest = d::encode_words(data, w::kMinScale);
        lowest[2] = static_cast<std::uint8_t>(w::kMinScale - 1);
        Bytes refused(data.size());
        CHECK(!d::decode_words(lowest, refused));
        const std::size_t tokens = w::tokenize(data, true).type.size();
        const std::size_t limit = w::unpack_memory(data.size(), tokens, 0, w::kWordModelVersion) - 1;
        const Bytes fitted = d::encode_words(data, 0, 0, limit);
        CHECK(fitted.size() > 3 && fitted[0] == w::kWordModelVersion && static_cast<std::int8_t>(fitted[2]) < 0);
        CHECK(fitted.size() > 3 && w::unpack_memory(data.size(), tokens, static_cast<std::int8_t>(fitted[2]), w::kWordModelVersion) <= limit);
        Bytes fitted_back(data.size());
        CHECK(d::decode_words(fitted, fitted_back) && fitted_back == data);
        CHECK(d::encode_words(data, 0, 0, 1u << 20).empty());
        Bytes bad = d::encode_words(data, 2);
        Bytes back(data.size());
        bad[2] = static_cast<std::uint8_t>(d::word_detail::kMaxScale + 1);
        CHECK(!d::decode_words(bad, back));
        for (const Bytes& old : {data, generated_source(80000, 34), generated_text(80000, 35)})
            for (const std::uint8_t version : {d::word_detail::kFirstVersion, d::word_detail::kSecondVersion, d::word_detail::kThirdVersion,
                                               d::word_detail::kFourthVersion, d::word_detail::kFifthVersion}) {
                const Bytes code = d::encode_words(old, d::kScaleBySize, version);
                Bytes again(old.size());
                CHECK(code[0] == version && d::decode_words(code, again) && again == old);
            }
    }
    // With the separators recalling theirs too, a flag says so and the code
    // decodes; the code is smaller than with the words alone recalling, and
    // smaller than the fifth version's, which recalls nothing. The flag in a
    // code of the fifth version is refused, and so is one asked for there.
    // The dot products of the recall are the same by the plain loop as by
    // the Arm dot-product instruction.
    {
        namespace w = d::word_detail;
        const Bytes data = generated_source(120000, 36);
        const Bytes words = d::encode_words(data), all = d::encode_words(data, d::kScaleBySize, 0, 0, true);
        const Bytes fifth = d::encode_words(data, d::kScaleBySize, w::kFifthVersion);
        CHECK(words[1] == w::kRenamed && all[1] == (w::kRecallSeparators | w::kRenamed) && fifth[0] == w::kFifthVersion && fifth[1] == 0);
        Bytes back(data.size());
        CHECK(d::decode_words(all, back) && back == data);
        CHECK(all.size() < words.size() && words.size() < fifth.size());
        Bytes flagged = fifth;
        flagged[1] = w::kRecallSeparators;
        CHECK(!d::decode_words(flagged, back));
        CHECK(d::encode_words(data, d::kScaleBySize, w::kFifthVersion, 0, true)[1] == 0);
        std::vector<std::int8_t> keys(w::Recall::kWindow * w::kRecallKey);
        for (std::int8_t& k : keys)
            k = static_cast<std::int8_t>(static_cast<int>(rng() % 255) - 127);
        std::array<std::int8_t, w::kRecallKey> query{};
        for (std::int8_t& q : query)
            q = static_cast<std::int8_t>(static_cast<int>(rng() % 255) - 127);
        for (const std::size_t count : {std::size_t{0}, std::size_t{1}, std::size_t{3}, std::size_t{4}, std::size_t{9}, w::Recall::kWindow}) {
            std::vector<std::int32_t> fast(count + 1, 7), plain(count + 1, 7);
            w::recall_dots(keys.data(), count, query.data(), fast.data());
            w::recall_dots_plain(keys.data(), count, query.data(), plain.data());
            CHECK(fast == plain);
        }
    }
    // A code with a wrong version, flags, count or size is refused.
    {
        const Bytes data = generated_prose(20000, 30, false);
        const Bytes code = d::encode_words(data);
        Bytes back(data.size());
        for (const std::size_t at : {std::size_t{0}, std::size_t{1}, std::size_t{2}}) {
            Bytes bad = code;
            bad[at] = static_cast<std::uint8_t>(bad[at] + 0x40);
            CHECK(!d::decode_words(bad, back));
        }
        Bytes shorter(data.size() - 1), longer(data.size() + 1);
        CHECK(!d::decode_words(code, shorter));
        CHECK(!d::decode_words(code, longer));
    }
    const Bytes prose = generated_prose(300000, 31, true);
    flz::CompressOptions options;
    options.context_model = true;
    options.level = flz::kMaxLevel;
    const Bytes packed = flz::compress(prose, options);
    CHECK(region_kinds(packed, prose.size()) == std::vector<d::CodeKind>{d::CodeKind::kWords});
    CHECK(flz::decompress(packed) == prose);
    CHECK(flz::compress(prose, options) == packed);
    {
        const Bytes models_alone = flz::compress(prose, [] {
            flz::CompressOptions o;
            o.context_model = true;
            o.level = flz::kDefaultLevel;
            return o;
        }());
        CHECK(region_kinds(models_alone, prose.size()).empty());
        if (packed.size() >= models_alone.size()) {
            std::fprintf(stderr, "word coding does not pay: %zu vs %zu\n", packed.size(), models_alone.size());
            ++g_failures;
        }
    }
    // Paced (xz_speed), as the time grows, prose takes the word code first
    // without its recall (version 5), quicker to unpack, then with it, then
    // after the primer, and never the other way round; every one decodes.
    {
        namespace w = d::word_detail;
        const auto version = [&](const Bytes& p) {
            std::vector<d::CodeRegion> regions;
            std::size_t at = 9;
            if (p.size() <= at || (p[8] & 1) == 0 || !d::read_code_regions(p, at, prose.size(), regions) || regions.size() != 1 ||
                regions[0].kind != d::CodeKind::kWords || at >= p.size())
                return 0;
            return static_cast<int>(p[at]);
        };
        flz::CompressOptions paced;
        paced.xz_speed = true;
        std::vector<int> seen;
        for (std::uint32_t time = 2000; time <= 400000 && (seen.empty() || seen.back() != w::kPrimedVersion); time += time / 5) {
            paced.time_allowed = time;
            const Bytes p = flz::compress(prose, paced);
            CHECK(flz::decompress(p) == prose);
            seen.push_back(version(p));
        }
        for (const std::uint8_t v : {w::kFifthVersion, w::kWordModelVersion, w::kPrimedVersion})
            CHECK(std::find(seen.begin(), seen.end(), int{v}) != seen.end());
        CHECK(std::is_sorted(seen.begin(), seen.end()));
    }
    for (int coding = 0; coding < 4; ++coding) {
        flz::CompressOptions o;
        o.context_model = coding == 1;
        o.byte_codes = coding == 2;
        o.token_cells = coding == 3;
        o.level = coding == 1 ? flz::kDefaultLevel : flz::kMaxLevel;
        CHECK(region_kinds(flz::compress(prose, o), prose.size()) != std::vector<d::CodeKind>{d::CodeKind::kWords});
    }
    // Archives fixed when the coding was introduced (the first version of
    // the code) and when it got its second, third, fourth and sixth versions;
    // the sixth with the words alone recalling and with the separators too.
    // The codes of the last two are made again, byte for byte, on every machine.
    CHECK(flz::decompress(read_file(dir / "words_m4x.flz")) == generated_prose(40000, 32, false));
    CHECK(flz::decompress(read_file(dir / "words2_m4x.flz")) == generated_prose(40000, 32, false));
    CHECK(flz::decompress(read_file(dir / "words3_m4x.flz")) == generated_prose(40000, 32, false));
    CHECK(flz::decompress(read_file(dir / "words4_m4x.flz")) == generated_prose(40000, 32, false));
    {
        const Bytes small = generated_prose(40000, 32, false);
        const Bytes six = read_file(dir / "words6_m4x.flz"), six_all = read_file(dir / "words6_all_m4x.flz");
        CHECK(flz::decompress(six) == small && flz::decompress(six_all) == small);
        const auto code_of = [&](const Bytes& p) {
            std::vector<d::CodeRegion> regions;
            std::size_t at = 9;
            CHECK(p.size() > at && d::read_code_regions(p, at, small.size(), regions) && regions.size() == 1 &&
                  regions[0].kind == d::CodeKind::kWords && at < p.size());
            return at < p.size() ? Bytes(p.begin() + static_cast<std::ptrdiff_t>(at), p.end()) : Bytes{};
        };
        CHECK(code_of(six) == d::encode_words(small, d::kScaleBySize, d::word_detail::kWordModelVersion, 0, false, false, true, false));
        CHECK(code_of(six_all) == d::encode_words(small, d::kScaleBySize, d::word_detail::kWordModelVersion, 0, true, false, true, false));
        // Without a limit on the time, never larger than with the words alone recalling.
        flz::CompressOptions slowest = options;
        slowest.time_allowed = flz::kNoTimeLimit;
        const Bytes smallest = flz::compress(small, slowest);
        CHECK(flz::decompress(smallest) == small && smallest.size() <= six_all.size());
    }
    // The renamed repeat (kRenamed): on program text whose pieces come back
    // with their names renamed the code is far smaller with it than without,
    // and both unpack; the flag is refused before kWordModelVersion. An
    // archive fixed when it was introduced is made again byte for byte.
    {
        namespace w = d::word_detail;
        const Bytes data = generated_renamed(100000, 51);
        const Bytes with = d::encode_words(data), without = d::encode_words(data, d::kScaleBySize, 0, 0, false, false, true, false);
        CHECK(with[1] == w::kRenamed && without[1] == 0);
        Bytes back(data.size());
        CHECK(d::decode_words(with, back) && back == data);
        CHECK(d::decode_words(without, back) && back == data);
        CHECK(with.size() * 100 < without.size() * 90);
        Bytes flagged = d::encode_words(data, d::kScaleBySize, w::kFifthVersion);
        CHECK(flagged[1] == 0);
        flagged[1] = w::kRenamed;
        CHECK(!d::decode_words(flagged, back));
        const Bytes fixed = read_file(dir / "renamed_m4x.flz");
        const Bytes code = d::encode_words(data, d::kScaleBySize, w::kFirstPrimedVersion);
        CHECK(flz::decompress(fixed) == data && fixed.size() > code.size() && std::equal(code.begin(), code.end(), fixed.end() - static_cast<std::ptrdiff_t>(code.size())));
        CHECK(flz::compress(data, options).size() < fixed.size() + fixed.size() / 100);
    }
}

// The word code after the primer (word_coding.hpp, kPrimedVersion): exact on
// texts of every shape, at any scale and under a memory limit; short texts
// of English take it at the highest level of the context models and pack
// far smaller than without it; the primer itself never changes.
void test_primed_words(const fs::path& dir)
{
    namespace d = flz::detail;
    namespace w = d::word_detail;
    namespace p = d::word_primer;
    const auto text = [](const std::string& s) { return Bytes(s.begin(), s.end()); };
    const auto exact = [](const Bytes& data, const Bytes& code) {
        Bytes back(data.size());
        return !code.empty() && code[0] == w::kPrimedVersion && d::decode_words(code, back) && back == data;
    };
    // Every byte of the primers and of their classes is part of the format:
    // these are the sums (FNV-1a) of the ones that archives were made with.
    const auto check_primer = [](const w::Primer& primer, std::span<const std::string_view> parts, const std::array<std::span<const std::uint8_t>, 4>& tables,
                                 std::size_t length, std::size_t tokens, std::uint64_t text_sum, std::uint64_t whole_sum) {
        std::uint64_t sum = 14695981039346656037u;
        const auto add = [&](const auto& bytes) {
            for (const auto b : bytes)
                sum = (sum ^ static_cast<std::uint8_t>(b)) * 1099511628211u;
        };
        std::size_t bytes = 0;
        for (const std::string_view part : parts) {
            add(part);
            bytes += part.size();
        }
        CHECK(bytes == length && primer.bytes == length);
        const std::uint64_t of_text = sum;
        for (const std::span<const std::uint8_t> table : tables)
            add(table);
        if (of_text != text_sum || sum != whole_sum) {
            std::fprintf(stderr, "a primer changed: %llu %llu\n", static_cast<unsigned long long>(of_text), static_cast<unsigned long long>(sum));
            ++g_failures;
        }
        CHECK(primer.tokens.type.size() == tokens);
        for (std::size_t k = 0; k < 2; ++k) {
            CHECK(primer.tokens.types[k].text.size() == primer.of_type[k].size() && primer.tree[k].rare >= 0);
            for (const int c : primer.of_type[k])
                CHECK(c >= 0 && static_cast<std::size_t>(c) < primer.tree[k].count);
        }
    };
    check_primer(w::first_primer(), p::first::kText, {p::first::kSeparatorTree, p::first::kSeparatorClasses, p::first::kWordTree, p::first::kWordClasses},
                 p::first::kBytes, p::first::kTokens, 12479097198479879131u, 12218711196359070244u);
    check_primer(w::primer(), p::kText, {p::kSeparatorTree, p::kSeparatorClasses, p::kWordTree, p::kWordClasses}, p::kBytes, p::kTokens, 14647057215486111772u, 10742730819014117202u);
    std::string all;
    for (int b = 0; b < 256; ++b)
        all += static_cast<char>(b);
    std::string whole;
    for (const std::string_view part : p::kText)
        whole += part;
    // Texts of every shape, one that is the primer itself, and data that is no text.
    std::vector<Bytes> inputs = {
        text("a"), text(" "), text("\n"), text("\r\n"), text(std::string(33, 'a')), text(std::string(20000, ' ')), text(all + all), text(whole),
        text("I A AB Ab aB ABc A1 1A McDonald iPhone HTMLParser getFooBar max_len_x __init__ _x_ X_ \xc3\x84rger I'm O'Neil U.S.A. a.B\n"),
        text("the the the The THE of of of zyxgor zyxgor Zyxgor zyxgor\r\n\r\n"),
        generated_text(60000, 40), generated_source(60000, 41), generated_xml(60000, 42), generated_prose(60000, 43, true), generated_prose(60000, 44, false),
    };
    for (const auto& [name, data] : generated_inputs(3000, 45))
        inputs.push_back(data);
    for (const Bytes& data : inputs)
        for (const bool list : {true, false}) {
            const Bytes code = d::encode_words(data, d::kScaleBySize, w::kPrimedVersion, 0, false, false, list);
            CHECK(exact(data, code) && ((code[1] & w::kWordList) != 0) == list);
        }
    // Codes after the first primer, which are no longer written, are read.
    for (const Bytes& data : inputs) {
        const Bytes code = d::encode_words(data, d::kScaleBySize, w::kFirstPrimedVersion);
        Bytes back(data.size());
        CHECK(!code.empty() && code[0] == w::kFirstPrimedVersion && d::decode_words(code, back) && back == data);
    }
    const Bytes source = generated_source(60000, 41);
    for (const int scale : {w::kMinScale, -2, 1, w::kMaxScale})
        CHECK(exact(source, d::encode_words(source, scale, w::kPrimedVersion)));
    CHECK(exact(source, d::encode_words(source, d::kScaleBySize, w::kPrimedVersion, 0, true)));
    {
        const std::size_t tokens = w::tokenize(source, true).type.size();
        const std::size_t limit = w::unpack_memory(source.size(), tokens, 0, w::kPrimedVersion) - 1;
        CHECK(limit > w::unpack_memory(source.size(), tokens, 0, w::kWordModelVersion));
        const Bytes fitted = d::encode_words(source, 0, w::kPrimedVersion, limit);
        CHECK(exact(source, fitted) && static_cast<std::int8_t>(fitted[2]) < 0);
        CHECK(d::encode_words(source, 0, w::kPrimedVersion, 1u << 20).empty());
    }
    // The moves of the primer's words to other classes: what is written is
    // read; a move to a class that takes no words, past the last word, or cut
    // short is refused.
    {
        const w::Primer& primer = w::primer();
        const w::ClassTree& tree = primer.tree[1];
        std::vector<w::ClassMove> moves;
        std::size_t to = 0;
        for (std::uint32_t id = 0; id < primer.of_type[1].size(); id += 1 + id / 7) {
            do
                to = (to + 1) % tree.count;
            while (!w::takes_types(tree, to));
            moves.emplace_back(id, static_cast<int>(to));
        }
        moves.emplace_back(static_cast<std::uint32_t>(primer.of_type[1].size() - 1), static_cast<int>(to));
        const auto read = [&](const Bytes& code, std::vector<int>& classes) {
            std::size_t at = 0;
            classes = primer.of_type[1];
            try {
                w::read_moves(code, at, tree, classes);
            } catch (const w::Damaged&) {
                return false;
            }
            return at == code.size();
        };
        Bytes code;
        w::write_moves(code, moves, tree.count);
        std::vector<int> expected = primer.of_type[1], got;
        for (const auto& [id, c] : moves)
            expected[id] = c;
        CHECK(read(code, got) && got == expected);
        code.pop_back();
        CHECK(!read(code, got));
        Bytes rare, past;
        w::write_moves(rare, {{5, tree.rare}}, tree.count);
        w::write_moves(past, {{static_cast<std::uint32_t>(primer.of_type[1].size()), static_cast<int>(to)}}, tree.count);
        CHECK(!read(rare, got) && !read(past, got));
        CHECK(!read({0xff, 0xff, 0x7f}, got));
    }
    const Bytes letter = text(
        "The harbour master came down to the quay a little before seven, when the fog had begun to lift and the first of the fishing boats could be "
        "seen beyond the wall. He had been awake for most of the night, and he did not like what he had read in the letter that lay in his pocket. "
        "\"You are early,\" said the woman who sold bread at the corner. \"Is there any news of the ship?\"\n\n"
        "\"None that I would call good,\" he answered. \"She should have been here on Tuesday. If the wind had turned, they would have sent word from "
        "the island, and nobody has heard anything at all.\" He bought a loaf, although he was not hungry, and walked on towards the lighthouse.\n\n"
        "It was not the first time that a ship had been late. In the winter of the great storm three of them had been given up for lost, and all "
        "three had come home, one after another, with their sails in rags and their crews half starved. People still talked about it. But that had "
        "been many years ago, when he was a young man and believed that everything would be right in the end. Now he counted the days, as his "
        "father had done before him, and wrote them down in the book which he kept beside the lamp.\n");
    // Short English takes it, far smaller than the context models alone.
    flz::CompressOptions options, models;
    options.context_model = models.context_model = true;
    options.level = flz::kMaxLevel;
    models.level = flz::kDefaultLevel;
    const auto version = [](const Bytes& packed, std::size_t size) {
        std::vector<d::CodeRegion> regions;
        std::size_t at = 9;
        if (packed.size() <= at || (packed[8] & 1) == 0 || !d::read_code_regions(packed, at, size, regions) || regions.size() != 1 ||
            regions[0].kind != d::CodeKind::kWords || at >= packed.size())
            return 0;
        return static_cast<int>(packed[at]);
    };
    const Bytes packed = flz::compress(letter, options);
    CHECK(version(packed, letter.size()) == w::kPrimedVersion && flz::decompress(packed) == letter);
    CHECK(packed.size() * 100 < flz::compress(letter, models).size() * 85);
    // With a memory limit that leaves room for it, too; with less, not.
    flz::CompressOptions limited;
    limited.xz_speed = true;
    limited.time_allowed = flz::kNoTimeLimit;
    for (const std::uint64_t mib : {100u, 40u}) {
        limited.memory_allowed = mib << 20;
        const Bytes held = flz::compress(letter, limited);
        CHECK((version(held, letter.size()) >= w::kPrimedVersion) == (mib == 100) && flz::decompress(held) == letter);
    }
    // Texts of fewer than 512 bytes do not take it, nor do the other codings.
    const Bytes line(letter.begin(), letter.begin() + 511);
    CHECK(version(flz::compress(line, options), line.size()) == 0);
    CHECK(version(flz::compress(letter, models), letter.size()) == 0);
    // Archives fixed when the first primer was introduced, when the first
    // list of words was, when the renamed repeat was, and when the present
    // primer and list were; their codes are made again byte for byte on every
    // machine.
    const Bytes fixed = read_file(dir / "words7_m4x.flz"), fixed_list = read_file(dir / "words7_list_m4x.flz"), fixed_renamed = read_file(dir / "words7_renamed_m4x.flz");
    CHECK(flz::decompress(fixed) == letter && flz::decompress(fixed_list) == letter && flz::decompress(fixed_renamed) == letter);
    CHECK(packed == read_file(dir / "words12_m4x.flz"));
    const auto ends_with = [](const Bytes& archive, const Bytes& code) {
        return archive.size() > code.size() && std::equal(code.begin(), code.end(), archive.end() - static_cast<std::ptrdiff_t>(code.size()));
    };
    CHECK(ends_with(fixed_renamed, d::encode_words(letter, d::kScaleBySize, w::kFirstPrimedVersion)));
    CHECK(ends_with(fixed_list, d::encode_words(letter, d::kScaleBySize, w::kFirstPrimedVersion, 0, false, false, true, false)));
    CHECK(ends_with(fixed, d::encode_words(letter, d::kScaleBySize, w::kFirstPrimedVersion, 0, false, false, false, false)));
    const auto primed_size = [&](bool list, bool renamed) { return d::encode_words(letter, d::kScaleBySize, w::kPrimedVersion, 0, false, false, list, renamed).size(); };
    CHECK(primed_size(true, true) * 100 < primed_size(false, false) * 98);
    // A text too long to be coded with and without the primer at the same time.
    {
        std::vector<std::string> words;
        std::string word;
        for (const std::uint8_t b : letter)
            if (b == ' ' || b == '\n') {
                words.push_back(word + static_cast<char>(b));
                word.clear();
            } else {
                word += static_cast<char>(b);
            }
        std::mt19937 rng(77);
        Bytes text;
        while (text.size() < (std::size_t{2} << 20) + 5000) {
            const std::size_t from = rng() % (words.size() - 8);
            for (std::size_t k = 0; k < 8; ++k)
                text.insert(text.end(), words[from + k].begin(), words[from + k].end());
        }
        flz::CompressOptions models;
        models.context_model = true;
        models.level = 4;
        const Bytes code = flz::compress(text, models);
        CHECK(code.size() * 8 < text.size() && flz::decompress(code) == text);
    }
    // Any byte of the code changed: refused or other text, never a fault.
    const Bytes code = d::encode_words(letter, d::kScaleBySize, w::kPrimedVersion);
    CHECK(exact(letter, code));
    Bytes back(letter.size());
    for (std::size_t at = 0; at < code.size(); at += at < 24 ? 1 : 97) {
        Bytes bad = code;
        bad[at] = static_cast<std::uint8_t>(bad[at] ^ 0x15);
        CHECK(!d::decode_words(bad, back) || back != letter);
        CHECK(!d::decode_words(std::span(code).first(std::min<std::size_t>(at, 12)), back));
    }
    Bytes shorter(letter.size() - 1), longer(letter.size() + 1);
    CHECK(!d::decode_words(code, shorter) && !d::decode_words(code, longer));
}

// The word coder beside the coder of its tokens' bytes (word_coding.hpp,
// kMixedVersion; text_mixing.hpp): exact on texts of every shape, with and
// without the primer, over several blocks, at any scale and under a memory
// limit; smaller than the word coder alone on source text; taken by the
// slowest coding and never by the highest level of the context models.
void test_mixed_words(const fs::path& dir)
{
    namespace d = flz::detail;
    namespace w = d::word_detail;
    namespace m = d::mixing_detail;
    const auto text = [](const std::string& s) { return Bytes(s.begin(), s.end()); };
    // The costs: whole bits are exact, and a cost gives its chance back.
    {
        const m::Costs& costs = m::Costs::get();
        for (int k = 0; k <= 16; ++k)
            CHECK(costs.of(std::uint32_t{65536} >> k) == std::int64_t{k} << 16);
        for (int k = 0; k <= 29; ++k)
            CHECK(costs.chance(std::int64_t{k} << 16) == std::uint64_t{1} << (30 - k));
        CHECK(costs.chance(std::int64_t{30} << 16) == 0);
        bool close = true, falls = true;
        for (std::uint32_t p = 1; p < 65536; ++p) {
            const std::uint64_t back = costs.chance(costs.of(p)), exact = std::uint64_t{p} << 14;
            close = close && back + (exact >> 14) + 2 >= exact && back <= exact + (exact >> 14) + 2;
            falls = falls && costs.of(p + 1) <= costs.of(p);
        }
        CHECK(close && falls);
    }
    // The stack gives back what was pushed, last first, and choices that were
    // popped from it while it was filled come back when they are pushed again.
    {
        std::mt19937 rng(61);
        struct Step {
            int bit, choice;
            std::uint32_t chance, prior, posterior;
        };
        std::vector<Step> steps(20000);
        m::Stack stack;
        for (Step& s : steps) {
            s.chance = 1 + rng() % 65535;
            s.prior = 1 + rng() % 65535;
            s.posterior = 1 + rng() % 65535;
            s.bit = static_cast<int>(rng() & 1);
        }
        for (std::size_t i = steps.size(); i-- > 0;) {
            steps[i].choice = stack.pop(steps[i].posterior);
            stack.push(steps[i].bit, steps[i].chance);
            stack.push(steps[i].choice, steps[i].prior);
        }
        Bytes written;
        stack.write(written);
        CHECK(written.size() == stack.bytes());
        m::Stack back(written);
        bool same = true;
        for (const Step& s : steps) {
            same = same && back.pop(s.prior) == s.choice;
            same = same && back.pop(s.chance) == s.bit;
            back.push(s.choice, s.posterior);
        }
        CHECK(same);
    }
    const auto exact = [](const Bytes& data, const Bytes& code) {
        Bytes back(data.size());
        return !code.empty() && d::decode_words(code, back) && back == data;
    };
    const auto mixed = [](const Bytes& data, bool primed, int scale = 0, bool recall = false, bool list = true) {
        return d::encode_words(data, scale, w::kMixedVersion, 0, recall, primed, list);
    };
    std::string all, wrapped;
    for (int b = 0; b < 256; ++b)
        all += static_cast<char>(b);
    {
        std::mt19937 rng(62);
        for (int line = 0; line < 1500; ++line) {
            std::string l;
            for (std::uint32_t n = 9 + rng() % 4; n > 0; --n)
                l += rng() % 5 == 0 ? "Word " : rng() % 7 == 0 ? "WORDS " : "word ";
            l.pop_back();
            constexpr std::array<const char*, 6> kEnds{"\r\n", " \r\n", ",\r\n", ".  \r\n", "\n", "\r\n\r\n"};
            wrapped += l + kEnds[rng() % kEnds.size()];
        }
    }
    std::vector<Bytes> inputs = {
        text("a"), text(" "), text("\n"), text(std::string(32, 'a')), text(std::string(33, 'a')), text(std::string(33, 'A') + std::string(65, ' ')), text(all + all), text(wrapped),
        text("I A AB Ab aB ABc A1 1A McDonald iPhone HTMLParser getFooBar max_len_x __init__ _x_ X_ \xc3\x84rger \xc3\xa4RGER I'm O'Neil U.S.A. a.B\n"),
        text(std::string("x@A y@@A z A A A @A@ 0\0\0a\0 \x01\x02\x7f\x7f A\x03 \xff\x80\x7f", 38)),
        generated_text(50000, 63), generated_source(50000, 64), generated_xml(50000, 65), generated_prose(50000, 66, true), generated_prose(50000, 67, false),
    };
    for (const auto& [name, data] : generated_inputs(3000, 68))
        inputs.push_back(data);
    int kept_mixed = 0;
    for (const Bytes& data : inputs)
        for (const bool primed : {false, true}) {
            const Bytes code = mixed(data, primed);
            CHECK(exact(data, code));
            CHECK(code[0] == (primed ? w::kPrimedMixedVersion : w::kMixedVersion) || (!primed && code[0] == w::kWordModelVersion));
            kept_mixed += code[0] != w::kWordModelVersion;
            CHECK(((code[1] & w::kWordList) != 0) == primed && ((code[1] & w::kAfterPrimer) != 0) == primed);
        }
    // Codes after the first primer, which are no longer written, are read;
    // the version of the present one never comes without its flag.
    for (std::size_t i = 0; i < inputs.size(); i += 3) {
        const Bytes first = w::encode_split(inputs[i], true, {.scale = 0, .version = w::kMixedVersion, .first_primer = true});
        CHECK(exact(inputs[i], first) && first[0] == w::kMixedVersion && (first[1] & w::kAfterPrimer) != 0 && (first[1] & w::kWordList) != 0);
        Bytes code = mixed(inputs[i], true), back(inputs[i].size());
        code[1] = static_cast<std::uint8_t>(code[1] & ~w::kAfterPrimer);
        CHECK(!d::decode_words(code, back));
    }
    for (std::size_t i = 0; i < inputs.size(); i += 4) {
        const Bytes code = mixed(inputs[i], true, 0, false, false);
        CHECK(exact(inputs[i], code) && (code[1] & w::kWordList) == 0);
    }
    CHECK(kept_mixed > static_cast<int>(inputs.size()));
    // Names whole or split, whichever a sample says; both decode.
    const Bytes source = generated_source(60000, 69);
    for (const bool split : {false, true}) {
        const Bytes code = w::encode_split(source, split, {.scale = 0, .version = w::kMixedVersion});
        CHECK(exact(source, code) && (code[0] != w::kMixedVersion || ((code[1] & w::kWholeNames) == 0) == split));
    }
    for (const int scale : {w::kMinScale, -2, 1, 3})
        CHECK(exact(source, mixed(source, false, scale)) && exact(source, mixed(source, true, scale)));
    CHECK(exact(source, mixed(source, false, 0, true)) && exact(source, mixed(source, true, 0, true)));
    // Several blocks: more text than two of them hold.
    {
        Bytes longer;
        for (std::uint32_t part = 0; longer.size() < 2 * m::kBlockBytes + 1000; ++part) {
            const Bytes more = generated_source(40000, 70 + part);
            longer.insert(longer.end(), more.begin(), more.end());
        }
        CHECK(exact(longer, mixed(longer, true)));
    }
    // Under a memory limit the scale goes down until unpacking fits; the
    // coder of the bytes counts.
    {
        const std::size_t tokens = w::tokenize(source, true).type.size();
        for (const bool primed : {false, true}) {
            const std::size_t needs = w::unpack_memory(source.size(), tokens, 0, w::kMixedVersion, primed);
            CHECK(needs > w::unpack_memory(source.size(), tokens, 0, primed ? w::kPrimedVersion : w::kWordModelVersion));
            const Bytes fitted = d::encode_words(source, 0, w::kMixedVersion, needs - 1, false, primed);
            CHECK(exact(source, fitted) && static_cast<std::int8_t>(fitted[2]) < 0);
            CHECK(d::encode_words(source, 0, w::kMixedVersion, 1u << 20, false, primed).empty());
        }
    }
    // Any byte of the code changed: refused or other text, never a fault. The
    // new flags are refused in codes of the versions before.
    const Bytes prose = generated_prose(20000, 71, false);
    for (const bool primed : {false, true}) {
        const Bytes data = primed ? Bytes(prose.begin(), prose.begin() + 5000) : generated_source(50000, 64), code = mixed(data, primed);
        CHECK(code[0] == (primed ? w::kPrimedMixedVersion : w::kMixedVersion));
        Bytes back(data.size());
        for (std::size_t at = 0; at < code.size(); at += primed ? (at < 24 ? 5 : 499) : at < 40 ? 1 : 97) {
            Bytes bad = code;
            bad[at] = static_cast<std::uint8_t>(bad[at] ^ 0x15);
            CHECK(!d::decode_words(bad, back) || back != data);
            CHECK(!d::decode_words(std::span(code).first(std::min<std::size_t>(at, 12)), back));
        }
        Bytes shorter(data.size() - 1), longer(data.size() + 1);
        CHECK(!d::decode_words(code, shorter) && !d::decode_words(code, longer));
    }
    for (const std::uint8_t flag : {w::kWholeNames, w::kAfterPrimer, w::kWordList}) {
        Bytes older = d::encode_words(prose);
        older[1] = static_cast<std::uint8_t>(older[1] | flag);
        Bytes back(prose.size());
        CHECK(!d::decode_words(older, back));
    }
    // Only codes after the primer ask the list of words.
    {
        const Bytes data = generated_source(50000, 64);
        Bytes code = mixed(data, false), back(data.size());
        CHECK(code[0] == w::kMixedVersion && d::decode_words(code, back));
        code[1] = static_cast<std::uint8_t>(code[1] | w::kWordList);
        CHECK(!d::decode_words(code, back));
    }
    // Which codings take it.
    const auto version = [](const Bytes& packed, std::size_t size) {
        std::vector<d::CodeRegion> regions;
        std::size_t at = 9;
        if (packed.size() <= at || (packed[8] & 1) == 0 || !d::read_code_regions(packed, at, size, regions) || regions.size() != 1 ||
            regions[0].kind != d::CodeKind::kWords || at >= packed.size())
            return 0;
        return static_cast<int>(packed[at]);
    };
    flz::CompressOptions highest, slowest;
    highest.context_model = true;
    highest.level = flz::kMaxLevel;
    slowest.xz_speed = true;
    slowest.time_allowed = flz::kNoTimeLimit;
    const Bytes by_level = flz::compress(prose, highest), by_time = flz::compress(prose, slowest);
    const auto two_coders = [](int v) { return v == w::kMixedVersion || v == w::kPrimedMixedVersion; };
    CHECK(version(by_level, prose.size()) != 0 && !two_coders(version(by_level, prose.size())) && flz::decompress(by_level) == prose);
    const int by_time_version = version(by_time, prose.size());
    const bool slowest_version = two_coders(by_time_version) || by_time_version == w::kTableVersion || by_time_version == w::kReadVersion || by_time_version == w::kReadTableVersion;
    CHECK(slowest_version && by_time.size() < by_level.size() && flz::decompress(by_time) == prose);
    // Archives fixed when the first list of words was introduced, and when the
    // renamed repeat was; both still unpack. The slowest coding of the same
    // letter takes the table (test_table_words).
    const Bytes fixed = read_file(dir / "words8_list_slow.flz"), letter = flz::decompress(read_file(dir / "words7_m4x.flz"));
    CHECK(version(fixed, letter.size()) == w::kMixedVersion && flz::decompress(fixed) == letter);
    const Bytes renamed = read_file(dir / "words8_renamed_slow.flz");
    CHECK(version(renamed, letter.size()) == w::kMixedVersion && flz::decompress(renamed) == letter);
}

// A text of rows that a program wrote from a table: areas in two units, a
// density, shares that add up to a hundred, sums. A few rows break the rules.
Bytes generated_districts(std::size_t size, std::uint32_t seed)
{
    std::mt19937 rng(seed);
    std::string out;
    const auto fixed = [](std::uint64_t hundredths) {
        const std::string cents = std::to_string(hundredths % 100);
        return std::to_string(hundredths / 100) + "." + (cents.size() < 2 ? "0" : "") + cents;
    };
    const auto grouped = [](std::uint64_t v) {
        std::string s = std::to_string(v);
        for (std::size_t at = s.size(); at > 3; at -= 3)
            s.insert(at - 3, ",");
        return s;
    };
    for (std::uint32_t row = 0; out.size() < size; ++row) {
        const std::uint64_t square_miles = 200 + rng() % 9000, people = 900 + rng() % 90000, men = people * (45 + rng() % 11) / 100;
        const std::uint64_t kilometres = (square_miles * 2589988 + 500000) / 1000000, share = (men * 10000 + people / 2) / people;
        out += "District " + std::to_string(row) + " covers " + fixed(kilometres) + " square kilometres (" + fixed(square_miles) + " square miles). It has " +
               grouped(people) + " people, " + grouped(men) + " men and " + grouped(people - men) + " women, a share of " + fixed(share) + "% and " +
               fixed(10000 - share) + "%.";
        out += rng() % 16 == 0 ? " Counted again, " + fixed(rng() % 100000) + " square miles.\n" : "\n";
    }
    out.resize(size);
    return Bytes(out.begin(), out.end());
}

// The rules between the numbers of a text (number_rules.hpp, kNumberRules):
// only a text with numbers enough is coded with them; the code is exact,
// flagged, smaller than without, beside the table too, within the memory
// counted for it, the same as it was written on every machine, and never read
// as more than a refusal or another text when damaged.
void test_number_rules(const fs::path& dir)
{
    namespace d = flz::detail;
    namespace w = d::word_detail;
    const auto text = [](const std::string& s) { return Bytes(s.begin(), s.end()); };
    const Bytes rows = generated_districts(120000, 101), prose = generated_prose(120000, 102, false);
    {
        std::string many;
        for (std::size_t k = 0; k < w::kLeastNumbers; ++k)
            many += "1.5 ";
        CHECK(w::has_numbers(rows) && !w::has_numbers(prose) && !w::has_numbers({}) && !w::has_numbers(text("1.5")));
        CHECK(w::has_numbers(text(many)) && !w::has_numbers(text(many.substr(4))) && !w::has_numbers(text(many + std::string(w::kLeastNumbers * w::kNumberEvery, 'x'))));
    }
    const auto exact = [](const Bytes& data, const Bytes& code) {
        Bytes back(data.size());
        return !code.empty() && d::decode_words(code, back) && back == data;
    };
    const auto flagged = [](const Bytes& code, std::uint8_t version) { return code.size() > 2 && code[0] == version && (code[1] & w::kNumberRules) != 0; };
    const Bytes with = w::encode_split(rows, true, {.scale = 0, .version = w::kMixedVersion});
    const Bytes without = w::encode_split(rows, true, {.scale = 0, .version = w::kMixedVersion, .numbers = false});
    CHECK(flagged(with, w::kMixedVersion) && exact(rows, with));
    CHECK(without.size() > 2 && without[0] == w::kMixedVersion && !flagged(without, w::kMixedVersion) && exact(rows, without));
    CHECK(with.size() * 10 < without.size() * 9);
    // A text without numbers is coded as before, and only the code of two coders may have the flag.
    CHECK(w::encode_split(prose, true, {.scale = 0, .version = w::kMixedVersion}) == w::encode_split(prose, true, {.scale = 0, .version = w::kMixedVersion, .numbers = false}));
    for (const std::uint8_t version : {w::kWordModelVersion, w::kPrimedVersion}) {
        Bytes one = d::encode_words(rows, 0, version), back(rows.size());
        CHECK(one.size() > 2 && one[0] == version && (one[1] & w::kNumberRules) == 0);
        one[1] |= w::kNumberRules;
        CHECK(!d::decode_words(one, back));
    }
    // Beside the table, whose pass also writes the code without it; after the primer that is the code of the two coders.
    const Bytes few = generated_districts(20000, 103);
    for (const bool primed : {false, true}) {
        Bytes twin;
        const Bytes tabled = w::encode_split(few, true, {.scale = 0, .version = w::kTableVersion, .primed = primed, .without_table = &twin});
        CHECK(flagged(tabled, w::kTableVersion) && exact(few, tabled) && flagged(twin, primed ? w::kPrimedMixedVersion : w::kMixedVersion));
        CHECK(!primed || twin == w::encode_split(few, true, {.scale = 0, .version = w::kMixedVersion, .primed = true}));
    }
    // The memory counted, and a limit that a lower scale fits.
    {
        const std::size_t tokens = w::tokenize(rows, true).type.size(), needs = w::unpack_memory(rows.size(), tokens, 0, w::kMixedVersion, false, true, true);
        CHECK(needs == w::unpack_memory(rows.size(), tokens, 0, w::kMixedVersion) + d::number_rules::Rules::bytes(d::number_rules::Rules::table_bits(rows.size())));
        CHECK(w::encode_split(rows, true, {.scale = 0, .version = w::kMixedVersion, .memory = needs}) == with);
        const Bytes lower = w::encode_split(rows, true, {.scale = 0, .version = w::kMixedVersion, .memory = needs - 1});
        CHECK(flagged(lower, w::kMixedVersion) && static_cast<std::int8_t>(lower[2]) < 0 && exact(rows, lower));
    }
    // Damage: a changed bit is read without harm, and a code cut short is no code of the text.
    {
        const Bytes code = w::encode_split(few, true, {.scale = 0, .version = w::kMixedVersion});
        std::mt19937 rng(104);
        Bytes back(few.size());
        std::size_t refused = 0;
        for (int k = 0; k < 60; ++k) {
            Bytes bad = code;
            const std::size_t at = k < 20 ? static_cast<std::size_t>(k) : rng() % bad.size();
            const auto bit = static_cast<std::uint8_t>(1u << (rng() % 8));
            bad[at] ^= bit;
            refused += !d::decode_words(bad, back) || back != few ? 1 : 0;
            bad = code;
            bad.resize(at);
            CHECK(!d::decode_words(bad, back) || back != few);
        }
        CHECK(refused > 50);
    }
    // Through the library, where nothing limits unpacking; and an archive kept as it was written, made again byte for byte.
    flz::CompressOptions slowest;
    slowest.xz_speed = true;
    slowest.time_allowed = flz::kNoTimeLimit;
    const Bytes small = generated_districts(60000, 105), packed = flz::compress(small, slowest), kept = read_file(dir / "number_rules_slow.flz");
    CHECK(flz::describe(packed).find("words, version ") != std::string::npos && flz::decompress(packed) == small);
    CHECK(flz::decompress(kept) == small && packed == kept);
}

// The memories of the text (token_memory.hpp; word_coding.hpp, kMemoryVersion
// and kMemoryTableVersion): the same chances with the learning on a thread of
// its own as without; codes of both versions are exact on prose, source code
// and XML, after the primer too, and are written only where they are asked
// for (CompressOptions::text_memory); in a text where the word coder's memory
// saves too little it is switched off, and the code is exact.
void test_text_memory(const fs::path&)
{
    namespace d = flz::detail;
    namespace w = d::word_detail;
    {
        auto beside = std::make_unique<w::TokenMemory>(true), alone = std::make_unique<w::TokenMemory>(false);
        std::mt19937_64 rng(7);
        bool same = true, asked = false;
        for (int i = 0; i < 6000; ++i) {
            const std::uint64_t s = rng();
            const std::array<std::uint64_t, w::TokenMemory::kInputs> in{s % 700, (s >> 11) % 700, (s >> 22) % 300, (s >> 33) % 300, static_cast<std::uint64_t>(i & 1), s % 5000};
            beside->begin_token(in);
            alone->begin_token(in);
            for (int k = 0; k < 4; ++k) {
                const int p = static_cast<int>(1 + (s >> (8 * k)) % 65535);
                const std::uint64_t key = (s >> 44) % 900 + static_cast<std::uint64_t>(k);
                const std::size_t set = static_cast<std::size_t>(k) % w::TokenMemory::kSets;
                const int a = beside->ask(p, key, set), b = alone->ask(p, key, set);
                same = same && a == b;
                asked = asked || a != p;
                const int bit = static_cast<int>((s >> (40 + k)) & 1);
                beside->learn(bit);
                alone->learn(bit);
            }
        }
        CHECK(same && asked);
    }
    const auto exact = [](const Bytes& data, const Bytes& code) {
        Bytes back(data.size());
        return !code.empty() && d::decode_words(code, back) && back == data;
    };
    const auto reading = [](const Bytes& data, std::uint8_t version, bool primed, bool remembers = true) {
        return d::encode_words(data, 0, version, 0, true, primed, true, true, nullptr, {}, true, remembers);
    };
    for (const Bytes& data : {generated_prose(300000, 3, false), generated_source(200000, 5), generated_xml(200000, 9)}) {
        const Bytes mixed = reading(data, w::kMixedVersion, false), table = reading(data, w::kTableVersion, false);
        CHECK(!mixed.empty() && mixed[0] == w::kMemoryVersion && exact(data, mixed));
        CHECK(!table.empty() && table[0] == w::kMemoryTableVersion && exact(data, table));
    }
    const Bytes small = generated_prose(20000, 11, true), primed = reading(small, w::kMixedVersion, true);
    CHECK(!primed.empty() && primed[0] == w::kMemoryVersion && (primed[1] & w::kAfterPrimer) != 0 && exact(small, primed));
    const Bytes unasked = reading(small, w::kMixedVersion, true, false);
    CHECK(!unasked.empty() && unasked[0] == w::kReadVersion && exact(small, unasked));
    // Lines of one pattern with random names, each written twice: the coder
    // of bytes has the second, nothing can foresee the first, and after its
    // trial of 262,144 tokens the memory, which saved nearly nothing, is
    // asked no more, on both sides alike.
    std::string lines;
    std::mt19937 rng(17);
    while (lines.size() < 1200000) {
        char name[16];
        std::snprintf(name, sizeof name, "%08x", static_cast<unsigned>(rng()));
        lines += std::string("key_") + name + " = key_" + name + ";\n";
    }
    const Bytes named(lines.begin(), lines.end()), code = reading(named, w::kMixedVersion, false);
    CHECK(!code.empty() && code[0] == w::kMemoryVersion && exact(named, code));
}

// The word code with the table (word_table.hpp, kTableVersion): the table
// never changes and is read as it was counted; codes with it are exact on
// texts of every shape, with and without the primer; the code without the
// table that the same pass writes is, after the primer, the mixed version's
// code byte for byte; a code is refused whole when its hash is not that of
// the table, and damage is refused or makes other text, never a fault;
// unpacking counts the table and the voice; and the slowest coding takes
// the table only where it makes the output smaller.
void test_table_words(const fs::path& dir)
{
    namespace d = flz::detail;
    namespace w = d::word_detail;
    namespace t = d::word_table;
    const auto text = [](const std::string& s) { return Bytes(s.begin(), s.end()); };
    // Every byte of the table is part of the format: its size, its hash and
    // its sum are those that archives were made with.
    {
        std::uint64_t sum = 14695981039346656037u;
        Bytes bytes;
        for (std::size_t i = 0; i < t::kBytes; ++i)
            bytes.push_back(static_cast<std::uint8_t>(t::kPacked[i / 8] >> (8 * (i % 8))));
        for (const std::uint8_t b : bytes)
            sum = (sum ^ b) * 1099511628211u;
        CHECK(t::kBytes == 2530397 && t::kHash == 0xfae23dc6u && t::fnv1a(bytes.data(), bytes.size()) == t::kHash);
        if (sum != 13447082848182754886u) {
            std::fprintf(stderr, "the table changed: %llu\n", static_cast<unsigned long long>(sum));
            ++g_failures;
        }
        for (std::size_t i = t::kBytes; i < t::kPacked.size() * 8; ++i)
            CHECK((t::kPacked[i / 8] >> (8 * (i % 8)) & 255) == 0);
        const t::Table& table = t::table();
        CHECK(table.items() == 200000 && table.hash() == t::kHash && &table == &t::table());
        // Words and marks are found by their spellings; what follows "of the" is known.
        const std::uint32_t of = table.find("of"), the = table.find("the"), house = table.find("house"), comma = table.find("\x01,");
        CHECK(of != 0 && the != 0 && house != 0 && comma != 0 && table.find("zzqxjv") == 0 && table.find("") == 0);
        CHECK(table.spelling(the) == "the" && table.spelling(comma) == "\x01," && table.cased(the) && !table.cased(comma));
        t::View after;
        std::uint32_t at = 0;
        CHECK(table.plain().two(of, the, after) && table.plain().locate(after, house, at) && table.plain().id_at(after, at) == house);
    }
    const auto exact = [](const Bytes& data, const Bytes& code) {
        Bytes back(data.size());
        return !code.empty() && d::decode_words(code, back) && back == data;
    };
    const auto with_table = [](const Bytes& data, bool primed, Bytes* without = nullptr, int scale = 0, bool recall = false, std::size_t memory = 0) {
        return d::encode_words(data, scale, w::kTableVersion, memory, recall, primed, true, true, without);
    };
    std::string all;
    for (int b = 0; b < 256; ++b)
        all += static_cast<char>(b);
    std::vector<Bytes> inputs = {
        text("a"), text(" "), text("\n"), text("The"), text(std::string(33, 'a')), text(all + all),
        text("I A AB Ab aB ABc A1 1A McDonald iPhone HTMLParser getFooBar max_len_x __init__ _x_ X_ \xc3\x84rger I'm O'Neil U.S.A. a.B\n"),
        text("the the the The THE of of of zyxgor zyxgor Zyxgor zyxgor\r\n\r\n"),
        text("It was the best of times, it was the worst of times.\n\nIt was the age of wisdom; it was the age of foolishness."),
        generated_text(30000, 81), generated_source(30000, 82), generated_xml(30000, 83), generated_prose(30000, 84, true), generated_prose(60000, 85, false),
    };
    for (const auto& [name, data] : generated_inputs(2000, 86))
        inputs.push_back(data);
    int kept_table = 0;
    for (const Bytes& data : inputs)
        for (const bool primed : {false, true}) {
            Bytes without;
            const Bytes code = with_table(data, primed, &without);
            CHECK(exact(data, code));
            CHECK(code[0] == w::kTableVersion || (!primed && code[0] == w::kWordModelVersion));
            if (code[0] != w::kTableVersion) {
                CHECK(without.empty());
                continue;
            }
            ++kept_table;
            CHECK((code[1] & w::kWordList) != 0 && ((code[1] & w::kAfterPrimer) != 0) == primed);
            // The code without the table: after the primer the mixed version's own.
            CHECK(without.size() > 0 && without[0] == (primed ? w::kPrimedMixedVersion : w::kMixedVersion));
            if (primed)
                CHECK(without == d::encode_words(data, 0, w::kMixedVersion, 0, false, true));
        }
    CHECK(kept_table > static_cast<int>(inputs.size()));
    // Codes at other scales, with the separators' recall, and in several blocks.
    const Bytes prose = generated_prose(40000, 87, false);
    for (const int scale : {w::kMinScale, 1})
        CHECK(exact(prose, with_table(prose, false, nullptr, scale)) && exact(prose, with_table(prose, true, nullptr, scale)));
    CHECK(exact(prose, with_table(prose, false, nullptr, 0, true)) && exact(prose, with_table(prose, true, nullptr, 0, true)));
    {
        Bytes longer;
        for (std::uint32_t part = 0; longer.size() < 2 * d::mixing_detail::kBlockBytes + 1000; ++part) {
            const Bytes more = generated_prose(40000, 90 + part, part % 2 == 0);
            longer.insert(longer.end(), more.begin(), more.end());
        }
        Bytes without;
        const Bytes code = with_table(longer, false, &without);
        CHECK(code[0] == w::kTableVersion && exact(longer, code) && exact(longer, with_table(longer, true)));
    }
    // The table and the voice count when unpacking; under a limit the scale goes down.
    {
        const std::size_t tokens = w::tokenize(prose, true).type.size();
        for (const bool primed : {false, true}) {
            const std::size_t needs = w::unpack_memory(prose.size(), tokens, 0, w::kTableVersion, primed);
            CHECK(needs >= w::unpack_memory(prose.size(), tokens, 0, w::kMixedVersion, primed) + d::unpack_memory::kWordTable + d::unpack_memory::table_voice(prose.size()));
            const Bytes fitted = with_table(prose, primed, nullptr, 0, false, needs - 1);
            CHECK(exact(prose, fitted) && fitted[0] == w::kTableVersion && static_cast<std::int8_t>(fitted[2]) < 0);
            CHECK(with_table(prose, primed, nullptr, 0, false, std::size_t{100} << 20).empty());
        }
        // Where the table's memory lowers the scale below the one the mixed
        // version takes by itself, the code without the table is not
        // written; where the two scales agree, after the primer it is the
        // mixed version's code under the same limit.
        const Bytes note(prose.begin(), prose.begin() + 8000);
        const std::size_t few = w::tokenize(note, true).type.size();
        for (const bool primed : {false, true}) {
            const std::size_t table0 = w::unpack_memory(note.size(), few, 0, w::kTableVersion, primed);
            CHECK(table0 - 1 >= w::unpack_memory(note.size(), few, 0, w::kMixedVersion, primed));
            Bytes without = text("x");
            const Bytes lowered = with_table(note, primed, &without, 0, false, table0 - 1);
            CHECK(without.empty() && (lowered.empty() || (exact(note, lowered) && lowered[0] == w::kTableVersion && static_cast<std::int8_t>(lowered[2]) < 0)));
            CHECK(!primed || !lowered.empty());
            const Bytes level = with_table(note, primed, &without, 0, false, table0);
            CHECK(exact(note, level) && level[0] == w::kTableVersion && level[2] == 0 && !without.empty());
            if (primed)
                CHECK(without == d::encode_words(note, 0, w::kMixedVersion, table0, false, true));
        }
    }
    // Damage: refused or other text, never a fault; a code cut short is
    // refused; every byte of the hash and every version that is not this one
    // are refused before anything is decoded; the mixed version never takes
    // the list without the primer.
    for (const bool primed : {false, true}) {
        const Bytes data = primed ? Bytes(prose.begin(), prose.begin() + 6000) : prose, code = with_table(data, primed);
        CHECK(code[0] == w::kTableVersion);
        Bytes back(data.size());
        for (std::size_t at = 0; at < code.size(); at += at < 24 ? 1 : 397) {
            Bytes bad = code;
            bad[at] = static_cast<std::uint8_t>(bad[at] ^ 0x15);
            CHECK(!d::decode_words(bad, back) || back != data);
            CHECK(!d::decode_words(std::span(code).first(std::min<std::size_t>(at, 14)), back));
        }
        std::size_t hash_at = 3;
        while (code[hash_at] & 0x80)
            ++hash_at;
        ++hash_at;
        CHECK(code[hash_at] == (t::kHash & 255) && code[hash_at + 3] == (t::kHash >> 24));
        for (std::size_t k = 0; k < 4; ++k)
            for (const std::uint8_t bit : {1, 128}) {
                Bytes bad = code;
                bad[hash_at + k] = static_cast<std::uint8_t>(bad[hash_at + k] ^ bit);
                CHECK(!d::decode_words(bad, back));
            }
        for (const std::uint8_t version : {std::uint8_t{8}, std::uint8_t{9}, std::uint8_t{11}, std::uint8_t{12}, std::uint8_t{13}, std::uint8_t{14}, std::uint8_t{255}}) {
            Bytes bad = code;
            bad[0] = version;
            CHECK(!d::decode_words(bad, back) || back != data);
        }
        Bytes flagged = code;
        flagged[1] = static_cast<std::uint8_t>(flagged[1] ^ w::kNumberRules);
        // This text has no numbers to follow, so it is read the same; the primer has some.
        CHECK((d::decode_words(flagged, back) && back == data) == !primed);
        Bytes shorter(data.size() - 1), longer(data.size() + 1);
        CHECK(!d::decode_words(code, shorter) && !d::decode_words(code, longer));
    }
    {
        const Bytes source = generated_source(50000, 64);
        Bytes plain = d::encode_words(source, 0, w::kMixedVersion, 0, false, false), back(source.size());
        CHECK(plain[0] == w::kMixedVersion && d::decode_words(plain, back));
        plain[1] = static_cast<std::uint8_t>(plain[1] | w::kWordList);
        CHECK(!d::decode_words(plain, back));
    }
    // The slowest coding takes the table for English and keeps the plain way's
    // code byte for byte where the table does not make it smaller.
    const auto word_code = [](const Bytes& packed, std::size_t size) {
        std::vector<d::CodeRegion> regions;
        std::size_t at = 9;
        if (packed.size() <= at || (packed[8] & 1) == 0 || !d::read_code_regions(packed, at, size, regions) || regions.size() != 1 ||
            regions[0].kind != d::CodeKind::kWords || at >= packed.size())
            return Bytes{};
        return Bytes(packed.begin() + static_cast<std::ptrdiff_t>(at), packed.end());
    };
    flz::CompressOptions slowest;
    slowest.xz_speed = true;
    slowest.time_allowed = flz::kNoTimeLimit;
    {
        const Bytes letter = text("Dear Sir,\n\nI write to you because the house by the river has been empty for many years, and the people of the town have "
                                  "begun to ask what will become of it. It was once the finest house in the county, and my father, who knew the family well, "
                                  "used to say that there was no better garden on this side of the hills. Now the windows are broken, the roof lets in the "
                                  "rain, and the children of the village tell each other stories about the old man who lived there alone. I should be glad "
                                  "to know whether you would sell it, and at what price, before the winter comes.\n\nYours faithfully,\nThomas Hale\n");
        const Bytes packed = flz::compress(letter, slowest), code = word_code(packed, letter.size());
        // The slowest coding writes the table's version whose coder of bytes reads the text, and asked
        // for them, with the memories of the text (token_memory.hpp).
        CHECK(code.size() > 0 && code[0] == w::kReadTableVersion && flz::decompress(packed) == letter);
        CHECK(code.size() < d::encode_words(letter, 0, w::kMixedVersion, 0, true, true).size());
        CHECK(flz::describe(packed).find("words, version 14, with the books table") != std::string::npos);
        flz::CompressOptions remembering = slowest;
        remembering.text_memory = true;
        const Bytes remembered = flz::compress(letter, remembering);
        CHECK(word_code(remembered, letter.size()).at(0) == w::kMemoryTableVersion && flz::decompress(remembered) == letter);
        CHECK(flz::describe(remembered).find("words, version 16, with the books table, with the memory") != std::string::npos);
    }
    {
        // Words the table does not know, coded at the highest level of the
        // context models without a limit on the time, where the word code is
        // made by itself: the plain way's code, the smaller of the two codes
        // without the table, the one without the primer if they are as small.
        flz::CompressOptions models;
        models.context_model = true;
        models.level = flz::kMaxLevel;
        models.time_allowed = flz::kNoTimeLimit;
        std::mt19937 rng(88);
        std::string foreign;
        const std::array<const char*, 12> words{"zdravo", "kak", "dela", "spasibo", "khorosho", "segodnya", "pogoda", "vecherom", "budet", "dozhd", "ochen", "zhal"};
        while (foreign.size() < 30000) {
            foreign += words[rng() % words.size()];
            foreign += rng() % 9 == 0 ? ".\n" : " ";
        }
        const Bytes data = text(foreign), packed = flz::compress(data, models), code = word_code(packed, data.size());
        CHECK(flz::decompress(packed) == data);
        if (!code.empty() && code[0] != w::kTableVersion) {
            const Bytes alone = d::encode_words(data, d::kScaleBySize, w::kMixedVersion, 0, true), primed = d::encode_words(data, d::kScaleBySize, w::kMixedVersion, 0, true, true);
            CHECK(code == (primed.size() < alone.size() ? primed : alone));
        }
    }
    // The archive fixed when the table was introduced still unpacks; those of
    // the slowest coding as it is now, without and with the memories of the
    // text, are made again byte for byte on every machine: the letter of
    // words7_m4x.flz after the primer.
    const Bytes letter = flz::decompress(read_file(dir / "words7_m4x.flz"));
    const Bytes fixed = read_file(dir / "words10_table_slow.flz"), fixed14 = read_file(dir / "words14_read_slow.flz"), fixed16 = read_file(dir / "words16_memory_slow.flz");
    CHECK(word_code(fixed, letter.size()).at(0) == w::kTableVersion && flz::decompress(fixed) == letter);
    CHECK(word_code(fixed14, letter.size()).at(0) == w::kReadTableVersion && flz::decompress(fixed14) == letter && flz::compress(letter, slowest) == fixed14);
    flz::CompressOptions remembering = slowest;
    remembering.text_memory = true;
    CHECK(word_code(fixed16, letter.size()).at(0) == w::kMemoryTableVersion && flz::decompress(fixed16) == letter && flz::compress(letter, remembering) == fixed16);
    {
        // Under a limit on the time (here 100,000 times xz's) the table is
        // tried only where the time the input leaves over goes to nothing
        // after it; where an input after it takes that time, the code and
        // the time left over are those without the table.
        flz::CompressOptions paced;
        paced.xz_speed = true;
        paced.time_allowed = 10000000;
        std::int64_t spare = 0;
        paced.spare_time = &spare;
        const Bytes before = flz::compress(letter, paced), before_code = word_code(before, letter.size());
        const std::int64_t left_before = spare;
        CHECK(flz::decompress(before) == letter && before_code.size() > 0 && before_code[0] == w::kPrimedMixedVersion);
        CHECK(before == read_file(dir / "words13_slow.flz"));
        spare = 0;
        paced.last_input = true;
        const Bytes last = flz::compress(letter, paced), last_code = word_code(last, letter.size());
        CHECK(flz::decompress(last) == letter && last_code.size() > 0 && last_code[0] == w::kTableVersion && last.size() < before.size() && spare < left_before);
        paced.spare_time = nullptr;
        paced.last_input = false;
        CHECK(flz::compress(letter, paced) == last);
    }
    const Bytes alone = read_file(dir / "words10_table_alone.flz"), story = generated_prose(20000, 71, false);
    {
        const Bytes code = word_code(alone, story.size());
        CHECK(code.at(0) == w::kTableVersion && (code[1] & w::kAfterPrimer) == 0 && flz::decompress(alone) == story);
        CHECK(code == with_table(story, false, nullptr, d::kScaleBySize, true));
    }
}

// The lists of English words (word_list.hpp): they never change; a tree is
// read as it was written; a word is struck off once, and what is left of the
// list says what may come next.
void test_word_list()
{
    namespace d = flz::detail;
    namespace l = d::word_list;
    const auto check_list = [](const l::List& list, std::span<const std::uint64_t> packed, std::size_t nodes, std::size_t count, std::uint64_t packed_sum, std::uint64_t whole_sum) {
        std::uint64_t sum = 14695981039346656037u;
        const auto add = [&](std::uint64_t v, int bytes) {
            for (int k = 0; k < bytes; ++k)
                sum = (sum ^ (v >> (8 * k) & 255)) * 1099511628211u;
        };
        for (const std::uint64_t v : packed)
            add(v, 8);
        const std::uint64_t of_packed = sum;
        CHECK(list.tree.letter.size() == nodes && list.tree.nodes[0] == nodes);
        std::vector<std::string> words;
        std::uint32_t weight = 0;
        std::string path;
        std::vector<std::size_t> ends;
        for (std::size_t i = 1; i < nodes; ++i) {
            while (!ends.empty() && i >= ends.back()) {
                ends.pop_back();
                path.pop_back();
            }
            path += static_cast<char>('a' - 1 + list.tree.letter[i]);
            ends.push_back(i + list.tree.nodes[i]);
            add(list.tree.letter[i], 1);
            add(list.tree.level[i], 1);
            if (list.tree.level[i] != 0)
                words.push_back(path);
            weight += l::kWeights[list.tree.level[i]];
        }
        if (of_packed != packed_sum || sum != whole_sum) {
            std::fprintf(stderr, "a list of words changed: %llu %llu\n", static_cast<unsigned long long>(of_packed), static_cast<unsigned long long>(sum));
            ++g_failures;
        }
        CHECK(words.size() == count && std::is_sorted(words.begin(), words.end()) && std::adjacent_find(words.begin(), words.end()) == words.end());
        CHECK(list.sums[0] == weight);
        for (const char* word : {"the", "of", "harbour", "lighthouse"})
            CHECK(std::binary_search(words.begin(), words.end(), word));
        CHECK(!std::binary_search(words.begin(), words.end(), "zyxgor"));
        return words;
    };
    check_list(l::first_list(), l::first::kPacked, l::first::kNodes, l::first::kWords, 1248517134162219650u, 165430683007971488u);
    const std::vector<std::string> words = check_list(l::list(), l::kPacked, l::kNodes, l::kWords, 3425280955981563207u, 14906861721342335466u);
    const l::List& list = l::list();
    // Written and read again.
    {
        Bytes code;
        l::Tree tree = list.tree, back;
        d::word_detail::BitEncoder encoder(code);
        l::walk<false>(tree, tree.letter.size(), [&](int bit, int p) {
            encoder.encode(bit, p);
            return bit;
        });
        encoder.finish();
        d::word_detail::BitDecoder decoder(code);
        l::walk<true>(back, tree.letter.size(), [&](int, int p) { return decoder.decode(p); });
        CHECK(back.letter == tree.letter && back.level == tree.level && back.nodes == tree.nodes);
        CHECK(code.size() <= l::kPacked.size() * 8);
    }
    // Follows `word` (then `end`) as a coder does that finds every bit as
    // likely as the other; `right`: the votes on its last byte that agree.
    l::Unseen unseen;
    CHECK(!unseen.is_set_up() && !unseen.asked());
    unseen.set_up(list);
    int asked = 0, right = 0;
    const auto take = [&](const std::string& word, std::uint32_t end, std::uint32_t capital) {
        asked = right = 0;
        unseen.begin(30000, capital);
        for (std::size_t at = 0; at <= word.size(); ++at) {
            const std::uint32_t value = at < word.size() ? static_cast<std::uint8_t>(word[at]) : end;
            unseen.next(end);
            if (unseen.asked()) {
                std::uint32_t node = 1;
                for (int left = 7; left >= 0; --left) {
                    const l::Unseen::Votes v = unseen.votes(node, left);
                    const int bit = static_cast<int>(value >> left & 1);
                    if (at == word.size() && v.level != 0) {
                        ++asked;
                        right += (v.counted > 0) == (bit != 0);
                    }
                    unseen.learn(bit, 32768);
                    node = node << 1 | static_cast<std::uint32_t>(bit);
                }
            }
            if (at < word.size())
                unseen.follow(value);
        }
        return unseen.strike();
    };
    // Letters that only one word has: its end is certain.
    CHECK(take("lighthouses", 128, 100) && asked == 8 && right == 8);
    CHECK(!take("lighthouses", 128, 100));
    CHECK(take("Lighthouse", 128, 100) && !take("lighthouse", 0, 0));
    CHECK(take("HARBOUR", 128, 1) && !take("Harbour", 128, 255) && take("harbours", 0, 0));
    CHECK(!take("", 128, 100) && !take("", 0, 0) && !take("zyxgor", 128, 100) && !take("th3", 0, 0) && !take("\xff\x80", 0, 0) && !take(std::string(32, 'a'), 128, 100));
    // Once all have come, it says nothing more.
    std::size_t struck = 0;
    for (const std::string& word : words)
        struck += take(word, (struck & 1) != 0 ? 128 : 0, (struck & 1) != 0 ? 128 : 0) ? 1 : 0;
    CHECK(struck == words.size() - 4);
    CHECK(!take("the", 128, 100));
    unseen.begin(30000, 128);
    unseen.next(128);
    CHECK(!unseen.asked());
}

// A signed 64-bit Arm Mach-O program: the image of mach_o() with a signature
// of two lists of page checksums after it, SHA-1 and SHA-256, whose last page
// is not full. `wrong` changes a byte of the last checksum.
Bytes signed_program(std::size_t code, std::uint32_t seed, bool wrong = false)
{
    using flz::detail::program_detail::Checksum;
    std::mt19937 rng(seed);
    Bytes b;
    mach_o(b, 0, true, code, rng);
    put(b, b.size() + 499, 7, 1);  // the last page is not full
    while (b.size() % 16 != 0)
        b.push_back(0);
    const std::size_t place = b.size();
    const std::size_t pages = (place + 4095) / 4096;
    const std::size_t first = 28, second = first + 44 + pages * 20, size = second + 44 + pages * 32;
    put(b, 16, 2, 4);  // one more command
    const std::size_t command = 32 + 72 + 2 * 80;
    put(b, 20, 72 + 2 * 80 + 16, 4);
    put(b, command, 0x1d, 4);
    put(b, command + 4, 16, 4);
    put(b, command + 8, place, 4);
    put(b, command + 12, size, 4);
    put_be(b, place, 0xfade0cc0u);
    put_be(b, place + 4, static_cast<std::uint32_t>(size));
    put_be(b, place + 8, 2);
    put_be(b, place + 16, static_cast<std::uint32_t>(first));
    put_be(b, place + 20, 0x1000);
    put_be(b, place + 24, static_cast<std::uint32_t>(second));
    b.resize(place + size);
    for (const auto& [at, way] : {std::pair{place + first, Checksum::kSha1}, std::pair{place + second, Checksum::kSha256}}) {
        const std::size_t bytes = Checksum::bytes(way);
        put_be(b, at, 0xfade0c02u);
        put_be(b, at + 4, static_cast<std::uint32_t>(44 + pages * bytes));
        put_be(b, at + 8, 0x20100);
        put_be(b, at + 16, 44);
        put_be(b, at + 28, static_cast<std::uint32_t>(pages));
        put_be(b, at + 32, static_cast<std::uint32_t>(place));
        put(b, at + 36, bytes, 1);
        put(b, at + 37, way == Checksum::kSha1 ? 1 : 2, 1);
        put(b, at + 39, 12, 1);
        for (std::size_t k = 0; k < pages; ++k)
            Checksum::write(way, std::span<const std::uint8_t>(b).subspan(k * 4096, std::min<std::size_t>(4096, place - k * 4096)), &b[at + 44 + k * bytes]);
    }
    if (wrong)
        b.back() ^= 1;
    return b;
}

// A file in ECOFF with these sections, one after the other from multiples of
// 16 bytes on, and this global pointer.
struct EcoffSection {
    const char* name;
    const Bytes* bytes;
    std::uint64_t address;
};
Bytes ecoff_file(const std::vector<EcoffSection>& sections, std::uint64_t pointer)
{
    Bytes b;
    put(b, 0, 0x183, 2);
    put(b, 2, sections.size(), 2);
    put(b, 20, 80, 2);
    put(b, 24, 0x107, 2);
    put(b, 24 + 72, pointer, 8);
    std::size_t at = (24 + 80 + 64 * sections.size() + 127) / 128 * 128, header = 24 + 80;
    for (const EcoffSection& s : sections) {
        for (std::size_t k = 0; s.name[k] != 0; ++k)
            put(b, header + k, static_cast<std::uint8_t>(s.name[k]), 1);
        put(b, header + 16, s.address, 8);
        put(b, header + 24, s.bytes->size(), 8);
        put(b, header + 32, at, 8);
        header += 64;
        b.resize(std::max(b.size(), at));
        b.insert(b.end(), s.bytes->begin(), s.bytes->end());
        b.resize((b.size() + 15) / 16 * 16);
        at = b.size();
    }
    return b;
}

// A shared library for Alpha processors in ECOFF: names, symbols, the hash
// tables of the names, relocations, procedures, addresses and code that loads
// them. `odd` spoils the hash tables, which then do not follow from the names.
Bytes alpha_library(std::size_t functions, std::uint32_t seed, bool odd = false, bool two_parts = false)
{
    std::mt19937 rng(seed);
    constexpr std::size_t kGlobals = 5, kBuckets = 37;
    const std::uint64_t text_at = 0x3ff80000000, data_at = 0x3ffc0000000, table_at = data_at + 0x4000, pointer = table_at + 0x8000 - 0x10;
    const auto name_hash = [](const std::string& s) {
        std::uint32_t h = 0;
        for (const char c : s) {
            h = (h << 4) + static_cast<std::uint8_t>(c);
            h ^= (h & 0xf0000000u) >> 24;
            h &= 0x0fffffffu;
        }
        return h;
    };
    const std::size_t words = functions * 24;
    Bytes strings(1, 0), symbols(24, 0), second(8, 0), relocations(16, 0), procedures, unwind, addresses(16, 0), dynamic, code, data;
    std::vector<std::vector<std::uint32_t>> buckets(kBuckets);
    std::vector<std::uint32_t> next(functions + 1);
    for (std::uint32_t i = 1; i <= functions; ++i) {
        const std::string name = "library_function_" + std::to_string(rng() % 100000) + (i % 3 == 0 ? "_init" : "");
        append(symbols, strings.size(), 4);
        append(symbols, 0, 4);
        append(symbols, i % 7 == 0 ? 0 : text_at + 0x1000 + std::uint64_t{i - 1} * 96, 8);
        append(symbols, 96, 4);
        append(symbols, 0x00010012, 4);
        strings.insert(strings.end(), name.begin(), name.end());
        strings.push_back(0);
        const std::uint32_t h = name_hash(name);
        append(second, odd ? h + 1 : h, 4);
        append(second, i * 4 + 1, 4);
        buckets[h % kBuckets].push_back(i);
        if (i >= kGlobals)
            append(addresses, text_at + 0x1000 + std::uint64_t{i - 1} * 96, 8);
        append(relocations, table_at + 8 * std::uint64_t{i}, 8);
        append(relocations, i << 8 | 2, 4);
        append(relocations, 0, 4);
        append(unwind, 0x00080201 + (rng() % 3 << 24), 4);
        append(unwind, 0x04000082, 4);
    }
    Bytes hash(8 + 4 * (kBuckets + functions + 1), 0);
    put(hash, 0, kBuckets, 4);
    put(hash, 4, functions + 1, 4);
    for (std::size_t k = 0; k < kBuckets; ++k)
        for (std::size_t j = 0; j < buckets[k].size(); ++j)
            put(hash, 4 * (j == 0 ? 2 + k : 2 + kBuckets + buckets[k][j - 1]), buckets[k][j], 4);
    if (odd)
        hash.back() ^= 1;
    append(dynamic, 0x7000000a, 8);
    append(dynamic, 2, 8);  // local entries
    append(dynamic, 0x70000013, 8);
    append(dynamic, kGlobals, 8);
    if (two_parts) {  // the later entries are a part of their own, which begins with two local ones
        append(dynamic, 0x7000000a, 8);
        append(dynamic, functions / 2 + 4, 8);
        append(dynamic, 0x70000013, 8);
        append(dynamic, functions / 2 + kGlobals + 2, 8);
    }
    for (std::size_t i = 0; i < words; ++i) {
        const std::uint32_t entry = 2 + rng() % static_cast<std::uint32_t>(functions - kGlobals);
        std::uint32_t w = 0;
        switch (i % 24 == 0 ? 8 : rng() % 8) {
            case 8: w = 0x27bb0000u | 0x2000; break;                                                               // ldah gp
            case 0: w = 0xa77d0000u | (static_cast<std::uint32_t>(table_at + 8 * entry - pointer) & 0xffff); break;  // ldq pv, name(gp)
            case 1: w = 0x6b5b4000u; break;                                                                        // jsr ra, (pv)
            case 2: w = 0xd3400000u | ((24 * (rng() % 20) - static_cast<std::uint32_t>(i) - 1) & 0x1fffff); break;   // bsr
            case 3: w = 0xe4000000u | (rng() % 8) << 21 | (rng() % 12); break;                                      // beq
            case 4: w = 0xa41e0000u | (rng() % 8) << 21 | 8 * (rng() % 8); break;                                   // ldq from the stack
            case 5: w = 0x40000000u | (rng() % 8) << 21 | (rng() % 8) << 16 | 0x20 << 5 | (rng() % 8); break;        // addq
            case 6: w = 0x47ff0400u | (rng() % 8); break;                                                          // clr
            default: w = 0xb41e0000u | (rng() % 8) << 21 | 8 * (rng() % 8); break;                                  // stq
        }
        append(code, w, 4);
    }
    for (int i = 0; i < 3000; ++i)
        data.push_back(static_cast<std::uint8_t>("some data"[i % 9]));
    const std::uint64_t procedures_at = text_at + 0x800000;
    for (std::size_t i = 0; i < functions; ++i) {
        append(procedures, text_at + 0x1000 + 96 * i - procedures_at, 4);
        append(procedures, i % 5 == 4 ? 0 : 0x9000 + 8 * i, 4);
    }
    const Bytes zeros(256, 0);
    return ecoff_file({{".dynamic", &dynamic, text_at + 0x100}, {".hash", &hash, text_at + 0x200},     {".dynsym", &symbols, text_at + 0x300},
                       {".dynstr", &strings, text_at + 0x400},  {".rel.dyn", &relocations, text_at + 0x500}, {".msym", &second, text_at + 0x600},
                       {".text", &code, text_at + 0x1000},      {".pdata", &procedures, procedures_at}, {".xdata", &unwind, data_at},
                       {".data", &data, data_at + 0x1000},      {".got", &addresses, table_at},         {".sdata", &zeros, data_at + 0x9000}},
                      pointer);
}

// A library for Alpha processors whose functions make room on the stack and
// save registers, as the records for the unwinding say, undo that where they
// end, and hold branches forward, near calls and calls through the table of
// addresses with the hints of a linker. The entry of the first function is the
// one number `turned` of that table, which has names for all of them.
Bytes framed_library(std::size_t functions, std::uint32_t seed, std::size_t turned = 0)
{
    std::mt19937 rng(seed);
    const std::uint64_t text_at = 0x3ff80001000, procedures_at = 0x3ff80800000, records_at = 0x3ffc0000000, table_at = 0x3ffc0004000, pointer = table_at + 0x7ff0;
    constexpr std::uint32_t kNothing = 0x47ff041f, kPast = 4;
    std::vector<std::uint32_t> words, starts;
    struct Call {
        std::size_t at;
        std::uint32_t function;
        bool near;
    };
    std::vector<Call> calls;
    Bytes records;
    std::vector<std::size_t> record_of;
    const auto low = [](std::uint64_t v) { return static_cast<std::uint32_t>(v & 0xffff); };
    const auto high = [](std::uint64_t v) { return static_cast<std::uint32_t>((v + 0x8000) >> 16 & 0xffff); };
    const auto address = [&](std::size_t word) { return text_at + 4 * word; };
    for (std::size_t f = 0; f < functions; ++f) {
        while (words.size() % 4 != 0)
            words.push_back(kNothing);
        const std::size_t start = words.size();
        starts.push_back(static_cast<std::uint32_t>(start));
        const std::uint64_t away = pointer - address(start);
        for (const std::uint32_t w : {0x27bb0000u | high(away), kNothing, 0x23bd0000u | low(away), kNothing})
            words.push_back(w);
        const auto any = [&] {  // integer and floating-point sums, loads and a copy
            const std::uint32_t a = 1 + rng() % 7, b = 16 + rng() % 6, c = 1 + rng() % 7, displacement = 8 * (rng() % 16);
            switch (rng() % 5) {
                case 0: words.push_back(0x40000400u | a << 21 | b << 16 | c); break;
                case 1: words.push_back(0xa4000000u | c << 21 | b << 16 | displacement); break;
                case 2: words.push_back(0xb4000000u | a << 21 | b << 16 | displacement); break;
                case 3: words.push_back(0x47e00400u | a << 16 | b); break;
                default: words.push_back(0x5800141fu | (10 + a) << 21 | (10 + c) << 16); break;
            }
        };
        // The instructions that save registers, and those that load them again.
        std::vector<std::uint32_t> saves, loads;
        std::uint32_t bytes = 0;
        if (rng() % 5 != 0) {
            const std::uint32_t first = 2 * (rng() % 5), integers = (1u << rng() % 7) - 1, floats = rng() % 4 == 0 ? 3 : 0;
            std::uint32_t place = 8 * first;
            const auto save = [&](std::uint32_t store, std::uint32_t load, std::uint32_t r) {
                saves.push_back(store << 26 | r << 21 | 30u << 16 | place);
                loads.push_back(load << 26 | r << 21 | 30u << 16 | place);
                place += 8;
            };
            save(0x2d, 0x29, 26);
            for (std::uint32_t k = 0; k < 8; ++k)
                if ((integers >> k & 1) != 0)
                    save(0x2d, 0x29, 8 + k);
            for (std::uint32_t k = 0; k < 8; ++k)
                if ((floats >> k & 1) != 0)
                    save(0x27, 0x23, 2 + k);
            bytes = (place + 15 + 16 * (rng() % 4)) / 16 * 16;
            if (rng() % 3 == 0)
                any();
            const auto room = static_cast<std::uint32_t>(words.size() - start);
            words.push_back(0x23de0000u | ((0 - bytes) & 0xffff));
            for (const std::uint32_t w : saves) {
                if (rng() % 4 == 0)
                    any();
                words.push_back(w);
            }
            record_of.push_back(records.size());
            for (const std::uint32_t v : {0x31u, first, floats, integers, bytes / 8 & 0xff, bytes / 8 >> 8, room, static_cast<std::uint32_t>(words.size() - start)})
                records.push_back(static_cast<std::uint8_t>(v));
        } else {
            record_of.push_back(~std::size_t{0});
        }
        std::vector<std::pair<std::size_t, std::size_t>> open;  // a branch and where it leads to
        const auto close = [&](bool all) {
            for (std::size_t k = open.size(); k-- > 0;)
                if (all || open[k].second <= words.size()) {
                    words[open[k].first] |= static_cast<std::uint32_t>(words.size() - open[k].first - 1);
                    open.erase(open.begin() + static_cast<std::ptrdiff_t>(k));
                }
        };
        for (std::uint32_t left = 2 + rng() % 9; left > 0; --left) {
            for (std::uint32_t n = 1 + rng() % 4; n > 0; --n)
                any();
            close(false);
            const auto other = static_cast<std::uint32_t>(rng() % functions);
            if (rng() % 3 == 0) {
                open.emplace_back(words.size(), words.size() + 2 + rng() % 20);
                words.push_back((0x39u + (rng() % 2) * 4) << 26 | (1 + rng() % 7) << 21);
            } else if (saves.empty()) {
                any();
            } else if (rng() % 2 == 0) {
                calls.push_back({words.size(), other, true});
                words.push_back(0xd3400000u);
            } else {
                words.push_back(0xa77d0000u | low(table_at + 8 * std::uint64_t{(other + turned) % functions} - pointer));
                any();
                calls.push_back({words.size(), other, false});
                words.push_back(0x6b5b4000u);
                const std::uint64_t back = pointer - address(words.size());
                words.push_back(0x27ba0000u | high(back));
                words.push_back(0x23bd0000u | low(back));
            }
        }
        close(true);
        for (const std::uint32_t w : loads)
            words.push_back(w);
        if (bytes != 0)
            words.push_back(0x23de0000u | bytes);
        words.push_back(0x6bfa8001);
    }
    for (const Call& c : calls) {
        const auto next = static_cast<std::uint32_t>(c.at + 1);
        words[c.at] |= c.near ? (starts[c.function] + kPast - next) & 0x1fffff : (starts[c.function] - next) & 0x3fff;
    }
    Bytes code, procedures, addresses, symbols, strings(1, 0);
    for (const std::uint32_t w : words)
        append(code, w, 4);
    for (std::size_t f = 0; f < functions; ++f) {
        const std::size_t named = (f + functions - turned) % functions;
        const std::string name = "library_function_" + std::to_string(named);
        append(addresses, address(starts[named]), 8);
        append(symbols, strings.size(), 4);
        append(symbols, 0, 4);
        append(symbols, address(starts[named]), 8);
        append(symbols, 0, 4);
        append(symbols, 0x00010012, 4);
        strings.insert(strings.end(), name.begin(), name.end());
        strings.push_back(0);
        append(procedures, address(starts[f]) - procedures_at, 4);
        append(procedures, record_of[f] == ~std::size_t{0} ? 0 : records_at + record_of[f] - (procedures_at + 8 * f + 4), 4);
    }
    return ecoff_file({{".dynsym", &symbols, 0x3ff80000400}, {".dynstr", &strings, 0x3ff80000800}, {".text", &code, text_at}, {".pdata", &procedures, procedures_at}, {".xdata", &records, records_at}, {".got", &addresses, table_at}}, pointer);
}

// The fine steps of the wide models: chances of 22 bits that grow with their
// logarithms, stay inside and mirror each other, and the table that corrects
// them, which learns what comes at once and forgets at the pace it says.
void test_fine_steps()
{
    namespace d = flz::detail::word_detail;
    CHECK(d::squash22(0) == 1 << 21);
    for (int x = -d::kWidest; x < d::kWidest; ++x) {
        const int p = d::squash22(x);
        CHECK(p > 0 && p < 1 << 22 && p <= d::squash22(x + 1));
        CHECK(std::abs(p + d::squash22(-x) - (1 << 22)) <= 2);
        CHECK(std::abs(x) > 2000 || std::abs((p >> 6) - d::squash16(x)) < 48);
    }
    CHECK(d::squash22(-d::kWidest) < d::squash22(-2047) / 2);
    d::FineRefiner r;
    r.set_up(3);
    for (const int x : {-d::kFineMost, -900, 0, 1, 777, d::kFineMost})
        CHECK(std::abs(r.refine(x, 1) - d::squash22(x)) < 1 << 14);  // before it learns, about what goes in
    for (const int bit : {1, 0}) {
        int p = 0;
        for (int i = 0; i < 2000; ++i) {
            p = r.refine(128, 2);  // at a step: only the nearest one learns
            r.learn(bit);
        }
        CHECK(bit != 0 ? p > (1 << 22) * 99 / 100 : p < (1 << 22) / 100);
        CHECK(p > 0 && p < 1 << 22);
    }
    CHECK(std::abs(r.refine(128, 0) - d::squash22(128)) < 1 << 14);  // the other contexts learnt nothing
}

// `count` call sites from `at` on, some within others, with landing pads
// before and after them, and with none.
std::vector<flz::detail::CallSite> any_call_sites(std::uint32_t at, std::size_t count, std::mt19937& rng)
{
    std::vector<flz::detail::CallSite> sites;
    for (std::size_t i = 0; i < count; ++i) {
        at += rng() % 9;
        const std::uint32_t size = rng() % 12, pad = rng() % 200;
        sites.push_back({at, at + size, pad < 20 ? flz::detail::CallSite::kNone : at + pad - 60});
    }
    std::sort(sites.begin(), sites.end());
    return sites;
}

// Fields whose expected values are coded at once where they are as good as
// certain (field_model.hpp): exact for every width and however often they
// are wrong, in fewer bytes than bit by bit where they are nearly always right.
void test_values_at_once()
{
    using namespace flz::detail::field_detail;
    static constexpr FieldSettings kBitByBit{.by_choice = true, .fine = true, .first_weight = 1700};
    constexpr FieldSettings kAtOnce = [] {
        FieldSettings s = kBitByBit;
        s.at_once = true;
        return s;
    }();
    struct Item {
        std::size_t field = 0;
        int bits = 0;
        std::uint32_t value = 0, before = 0;
        std::array<Expected, 6> expected{};
    };
    // `wrong`: how many of 1000 values are none of those expected.
    const auto items_of = [](std::uint32_t wrong, std::uint32_t seed) {
        constexpr std::array<int, 6> kWidths{1, 2, 5, 12, 26, 32};
        std::mt19937 rng(seed);
        std::vector<Item> items(40000);
        std::uint32_t before = 0;
        for (Item& i : items) {
            i.field = rng() % kWidths.size();
            i.bits = kWidths[i.field];
            const std::uint32_t mask = static_cast<std::uint32_t>((std::uint64_t{1} << i.bits) - 1), likely = rng() & mask;
            const bool right = rng() % 1000 >= wrong;
            i.value = right ? likely : rng() & mask;
            i.before = before;
            const std::uint32_t what = rng();
            for (std::size_t e = 0; e < i.expected.size(); ++e)
                if ((what >> e & 1) != 0 || e == 1)
                    i.expected[e] = {e == 1 || (what >> (e + 6) & 3) != 0 ? likely : what >> 7 & mask, e == 1 ? 31 : static_cast<int>(what >> (e + 12) & 31)};
            before = i.value;
        }
        return items;
    };
    const auto size_of = [&]<FieldSettings kSettings>(std::integral_constant<FieldSettings, kSettings>, const std::vector<Item>& items) {
        const auto run = [&]<bool kDecode>(std::bool_constant<kDecode>, Bytes* out, std::span<const std::uint8_t> packed) {
            const auto model = std::make_unique<FieldModel<kDecode, kSettings>>(10, out, packed);
            std::size_t wrong = 0;
            for (const Item& i : items) {
                for (std::size_t k = 0; k < model->context.size(); ++k)
                    model->context[k] = flz::detail::word_detail::hash(k, k % 3 == 0 ? i.before : i.field);
                model->expected = i.expected;
                wrong += model->code(i.field, i.bits, kDecode ? 0 : i.value) != i.value ? 1 : 0;
                CHECK(std::equal(i.expected.begin(), i.expected.end(), model->expected.begin(), [](const Expected& a, const Expected& b) { return a.value == b.value && a.trust == b.trust; }));
            }
            if constexpr (!kDecode)
                model->finish();
            return wrong;
        };
        Bytes packed;
        CHECK(run(std::false_type{}, &packed, {}) == 0);
        CHECK(run(std::true_type{}, nullptr, packed) == 0);
        // Damaged codes end as well.
        Bytes bad = packed;
        for (std::size_t k = 50; k < bad.size(); k += 97)
            bad[k] ^= 0x55;
        (void)run(std::true_type{}, nullptr, bad);
        return packed.size();
    };
    for (const std::uint32_t wrong : {0u, 5u, 100u, 700u, 1000u}) {
        const std::vector<Item> items = items_of(wrong, 11 + wrong);
        const std::size_t at_once = size_of(std::integral_constant<FieldSettings, kAtOnce>{}, items), bits = size_of(std::integral_constant<FieldSettings, kBitByBit>{}, items);
        CHECK(wrong <= 5 ? at_once < bits : at_once * 100 < bits * 101);
    }
}

// `count` instructions of Arm of which many are branches: to the next
// instruction and to themselves, back, a little or thousands of instructions
// ahead, more of them open at once than are kept, and beyond the end.
Bytes arm64_branches(std::size_t count, std::uint32_t seed)
{
    std::mt19937 rng(seed);
    Bytes b;
    for (std::size_t i = 0; i < count; ++i) {
        const std::uint32_t r = rng(), any = rng(), crowd = static_cast<std::uint32_t>(i % 5000);
        std::uint32_t distance = 0;
        switch (r % 8) {
            case 0: distance = any % 3; break;
            case 1: distance = 0u - any % 50; break;
            case 2: distance = 2990 + any % 20; break;
            case 3: distance = any; break;
            default: distance = 1 + any % 40; break;
        }
        if (crowd < 700)  // all to one of three places
            distance = 700 + any % 3 - crowd;
        const bool branches = crowd < 700 ? crowd % 2 == 0 : r >> 8 & 1;
        if (!branches)
            append(b, 0x91000000 | (any & 0x3FF), 4);  // ADD X, X, #0
        else if (r >> 9 & 1)
            append(b, 0x54000000 | (distance & 0x7FFFF) << 5 | (any >> 28 & 15), 4);  // B.cond
        else if (r >> 10 & 1)
            append(b, 0xB4000000 | (distance & 0x7FFFF) << 5 | (any >> 28 & 15), 4);  // CBZ
        else if (r >> 11 & 1)
            append(b, 0x36000000 | (distance & 0x3FFF) << 5 | (any >> 28 & 15), 4);  // TBZ
        else
            append(b, 0x14000000 | (distance & 0x3FFFFFF), 4);  // B
    }
    return b;
}

// The coders of instructions alone: code like that of programs, words of
// random bits (every instruction there is), branches and none at all, in one section and
// in several, with the smallest tables and larger ones. Damaged code unpacks
// to some words. `ranked`: by the models that weigh candidates, or by the others.
void test_instruction_coding(bool ranked)
{
    using namespace flz::detail::instruction_detail;
    std::mt19937 rng(71);
    const auto words_of = [](const Bytes& b) {
        std::vector<std::uint32_t> w(b.size() / 4);
        for (std::size_t i = 0; i < w.size(); ++i)
            w[i] = flz::detail::code_detail::load_le(&b[4 * i]);
        return w;
    };
    Bytes likely, any(60000);
    arm64_code(likely, 0, 30000, rng);
    for (std::uint8_t& v : any)
        v = static_cast<std::uint8_t>(rng());
    const Bytes library = alpha_library(1200, 5);
    // The same with every third near call to a place where no function starts, some outside the code.
    Bytes astray(library.begin(), library.begin() + static_cast<std::ptrdiff_t>(library.size() / 8 * 4));
    std::size_t calls_astray = 0;
    for (std::size_t i = 0, met = 0; i < astray.size(); i += 4) {
        const std::uint32_t word = flz::detail::code_detail::load_le(&astray[i]);
        if (word >> 26 != 0x34 || met++ % 3 != 0)
            continue;
        const std::uint32_t distance = calls_astray++ % 2 == 0 ? rng() & 0x1fffffu : (0u - static_cast<std::uint32_t>(i / 4) + rng() % 5000u) & 0x1fffffu;
        flz::detail::code_detail::store_le(&astray[i], (word & 0xffe00000u) | distance);
    }
    CHECK(calls_astray > 100);
    AlphaSection tables;
    tables.address = 0x3ff80001000;
    tables.global_pointer = 0x3ffc000bff0;
    tables.signatures.emplace_back();
    // Entries whose names say something of a function, look so, or are missing.
    const auto any_name = [&rng] {
        static constexpr std::string_view kLetters = "__0123456789QtFPRCUSvicslfdeXabcTM";
        std::string name = rng() % 3 == 0 ? "take__5Books" : "";
        for (std::size_t left = rng() % 40; left > 0; --left)
            name += kLetters[rng() % kLetters.size()];
        return name;
    };
    for (std::uint32_t i = 0; i < 1000; ++i) {
        const std::string name = any_name();
        tables.add_entry((0x8010 + 8 * i) & 0xffff, name, rng() % 70);
    }
    // Functions with frames of all kinds, those that no compiler makes too.
    Bytes entries(9000);
    for (std::uint8_t& v : entries)
        v = static_cast<std::uint8_t>(rng());
    tables.table = entries;
    tables.table_displacement = 0 - std::uint64_t{0x7ff0};
    for (std::uint32_t i = 0; i < 500; ++i) {
        tables.starts.push_back(i * 24);
        AlphaFrame frame;
        frame.size = static_cast<std::uint16_t>(rng() % 5 == 0 ? 0 : rng());
        for (std::uint8_t* const v : {&frame.first, &frame.integers, &frame.floats, &frame.makes_room, &frame.start_ends})
            *v = static_cast<std::uint8_t>(rng() % 4 == 0 ? 255 : rng() % 32);
        tables.frames.push_back(frame);
        tables.functions.push_back(static_cast<std::uint32_t>(rng() % tables.signatures.size()));
    }
    // Data at usual places, over the table, and at the ends of the addresses.
    tables.data = {{0x3ffc0010000, entries}, {0x3ffc000bff8, entries}, {0, entries}, {0 - std::uint64_t{4096}, entries}, {0x3ff80000000, {}}};
    // What a program says of Arm's code: nothing, one function, or many of
    // them, some at addresses outside the code, and strings beside it.
    Bytes strings;
    for (int i = 0; i < 9000; ++i)
        strings.push_back(static_cast<std::uint8_t>(rng() % 9 == 0 ? 0 : 'a'));
    std::vector<std::vector<std::uint32_t>> starts{{}, {0x40001000}, {}};
    for (std::uint32_t i = 0, at = 0x40000F00; i < 900; ++i)
        starts[2].push_back(at += 1 + rng() % 40);
    const std::vector<flz::detail::CallSite> throwing = any_call_sites(0x40000F00, 3000, rng);
    for (const Bytes& input : {likely, any, library, astray, arm64_branches(14000, 5), Bytes(4, 0xFF), Bytes(), Bytes(40000, 0)})
        for (const int bits : {kMinTableBits, 14}) {
            const std::vector<std::uint32_t> words = words_of(input);
            const auto both = [&]<FieldSettings kSettings>(std::integral_constant<FieldSettings, kSettings>) {
                constexpr bool kOfAlpha = kSettings.at_once && !kSettings.taught, kOfArm = kSettings.taught;
                for (std::size_t way = 0; way < 4; ++way) {
                    const bool alpha = way == 3;
                    if (kOfArm ? alpha : kOfAlpha ? !alpha : way == 1 || way == 2)
                        continue;
                    const auto run = [&]<bool kDecode>(std::bool_constant<kDecode>, std::vector<std::uint32_t>& w, Bytes* out, std::span<const std::uint8_t> packed) {
                        const auto model = std::make_unique<FieldModel<kDecode, kSettings>>(bits, out, packed);
                        flz::detail::program_detail::teach(*model);
                        const std::size_t half = w.size() / 2;
                        flz::detail::LiteralOrder literals = way == 0 ? flz::detail::LiteralOrder() : flz::detail::LiteralOrder({{0x100008010, strings, 0}, {0x3ff80006000, strings, 32}});
                        flz::detail::CallSites calls(way == 2 ? std::span<const flz::detail::CallSite>(throwing) : std::span<const flz::detail::CallSite>());
                        const auto sections = [&](auto& coder) {
                            for (const auto& [part, address] : {std::pair{std::span(w).first(half), std::uint64_t{0x100004000}}, std::pair{std::span(w).subspan(half), std::uint64_t{0x3ff80001000}}}) {
                                if constexpr (std::is_same_v<std::decay_t<decltype(coder)>, ArmCoder<kDecode, kSettings>>) {
                                    coder.section(part, address, literals, starts[way], calls);
                                } else {
                                    AlphaSection section = tables;
                                    section.words = part;
                                    coder.section(section);
                                }
                            }
                        };
                        if constexpr (!kOfArm)
                            if (alpha)
                                sections(*std::make_unique<AlphaCoder<kDecode, kSettings>>(*model, w.size()));
                        if constexpr (!kOfAlpha)
                            if (!alpha)
                                sections(*std::make_unique<ArmCoder<kDecode, kSettings>>(*model, w.size()));
                        if constexpr (!kDecode)
                            model->finish();
                    };
                    Bytes packed;
                    std::vector<std::uint32_t> from = words, back(words.size());
                    run(std::false_type{}, from, &packed, {});
                    CHECK(from == words);
                    run(std::true_type{}, back, nullptr, packed);
                    CHECK(back == words);
                    CHECK(packed.size() <= input.size() + input.size() / 16 + 16);
                    for (int trial = 0; trial < 3 && !packed.empty(); ++trial) {
                        packed[rng() % packed.size()] ^= static_cast<std::uint8_t>(1u << rng() % 8);
                        run(std::true_type{}, back, nullptr, trial == 2 ? std::span<const std::uint8_t>(packed).first(packed.size() / 2) : std::span<const std::uint8_t>(packed));
                    }
                }
            };
            if (ranked) {
                both(std::integral_constant<FieldSettings, kWideAlphaSettings>{});
                both(std::integral_constant<FieldSettings, kAlphaSettings>{});
                both(std::integral_constant<FieldSettings, kRankedArmSettings>{});
                both(std::integral_constant<FieldSettings, kWideRankedArmSettings>{});
                continue;
            }
            both(std::integral_constant<FieldSettings, kWideSettings>{});
            both(std::integral_constant<FieldSettings, kInstructionSettings>{});
            both(std::integral_constant<FieldSettings, kFirstSettings>{});
            both(std::integral_constant<FieldSettings, kArmSettings>{});
            both(std::integral_constant<FieldSettings, kWideArmSettings>{});
        }
}

// What the model of Alpha's code takes from the tables beside it: each makes
// the code smaller, and wrong ones only cost a little.
void test_alpha_tables()
{
    namespace d = flz::detail;
    using namespace flz::detail::instruction_detail;
    struct Library {
        Bytes bytes;
        std::vector<std::uint32_t> words;
        AlphaSection tables;
    };
    const auto library = [](std::size_t turned) {
        auto l = std::make_unique<Library>();
        l->bytes = framed_library(500, 31, turned);
        const std::vector<d::AlphaCode> found = d::find_alpha_code(l->bytes, {{0, l->bytes.size()}}, false);
        CHECK(found.size() == 1);
        if (!found.empty()) {
            l->words = d::program_detail::words_of(l->bytes, found);
            l->tables = found[0].section;
        }
        return l;
    };
    // The second has the same code, with the entries of its table of addresses in another order.
    const auto first = library(0), second = library(200);
    const AlphaSection& good = first->tables;
    const std::vector<std::uint32_t>& words = first->words;
    const auto named_entries = [](const AlphaSection& s) { return std::count_if(s.entries.begin(), s.entries.end(), [](const AlphaEntry& e) { return e.name != 0; }); };
    CHECK(good.starts.size() == 500 && good.frames.size() == 500 && good.functions.size() == 500 && named_entries(good) == 500 && named_entries(second->tables) == 500);
    if (good.starts.size() != 500 || good.frames.size() != 500 || second->words.size() != words.size())
        return;
    // The frames say which instructions make room and save the last register.
    std::size_t frames = 0;
    for (std::size_t f = 0; f < good.starts.size(); ++f)
        if (const AlphaFrame& frame = good.frames[f]; frame.size != 0) {
            ++frames;
            CHECK(words[good.starts[f] + frame.makes_room] == (0x23de0000u | ((0 - std::uint32_t{frame.size} * 8) & 0xffff)));
            CHECK((words[good.starts[f] + frame.start_ends - 1] & 0xfc1f0000u) == (frame.floats != 0 ? 0x9c1e0000u : 0xb41e0000u));
        }
    CHECK(frames > 300);
    CHECK(good.entry(0x8010) == good.address && good.entry(0x8010 + 8 * 499) == good.address + 4 * std::uint64_t{good.starts[499]});
    CHECK(good.entry(0x8008) == 0 && good.entry(0x8010 + 8 * 500) == 0 && good.entry(0x7ff0) == 0);
    using Code = std::vector<std::pair<AlphaSection, std::vector<std::uint32_t>>>;
    const auto size = [&]<FieldSettings kSettings>(std::integral_constant<FieldSettings, kSettings>, const Code& code) {
        std::size_t instructions = 0;
        for (const auto& c : code)
            instructions += c.second.size();
        Bytes out;
        const auto run = [&]<bool kDecode>(std::bool_constant<kDecode>) {
            const auto model = std::make_unique<FieldModel<kDecode, kSettings>>(15, kDecode ? nullptr : &out, kDecode ? std::span<const std::uint8_t>(out) : std::span<const std::uint8_t>{});
            const auto coder = std::make_unique<AlphaCoder<kDecode, kSettings>>(*model, instructions);
            for (const auto& [tables, expected] : code) {
                std::vector<std::uint32_t> w = kDecode ? std::vector<std::uint32_t>(expected.size()) : expected;
                AlphaSection section = tables;
                section.words = w;
                coder->section(section);
                CHECK(w == expected);
            }
            if constexpr (!kDecode)
                model->finish();
        };
        run(std::false_type{});
        run(std::true_type{});
        return static_cast<int>(out.size());
    };
    const auto each = [&](auto settings) {
        const int whole = size(settings, {{good, words}});
        AlphaSection other = good;
        other.frames.assign(good.frames.size(), {});
        CHECK(size(settings, {{other, words}}) * 100 > whole * 104);
        other = good;
        other.table = {};
        CHECK(size(settings, {{other, words}}) * 100 > whole * 104);
        other = good;
        other.starts.clear();
        other.frames.clear();
        CHECK(size(settings, {{other, words}}) * 100 > whole * 107);
        other = good;
        std::rotate(other.frames.begin(), other.frames.begin() + 1, other.frames.end());
        const int wrong = size(settings, {{other, words}});
        CHECK(wrong > whole && wrong * 100 < whole * 112);
        // The names say which entries of the second library are those of the first.
        const int named = size(settings, {{good, words}, {second->tables, second->words}});
        AlphaSection unnamed = second->tables;
        other = good;
        for (AlphaSection* const s : {&other, &unnamed})
            for (AlphaEntry& e : s->entries)
                e = {.displacement = e.displacement, .kind = e.kind / 3 * 3};
        CHECK(size(settings, {{other, words}, {unnamed, second->words}}) - whole > 5 * (named - whole));
        return whole;
    };
    const int wide = each(std::integral_constant<FieldSettings, kWideAlphaSettings>{}), narrow = each(std::integral_constant<FieldSettings, kAlphaSettings>{});
    CHECK(wide * 100 < size(std::integral_constant<FieldSettings, kWideSettings>{}, {{good, words}}) * 91);
    CHECK(narrow * 100 < size(std::integral_constant<FieldSettings, kInstructionSettings>{}, {{good, words}}) * 91);
}

// The size of the instructions `w` at 0x100004000, coded by the model with
// these settings, in a program with the constants `literals` whose functions
// start at `starts` and may throw at `sites`.
template <flz::detail::field_detail::FieldSettings kSettings>
int arm_size(std::integral_constant<flz::detail::field_detail::FieldSettings, kSettings>, std::vector<std::uint32_t> w, const std::vector<flz::detail::LiteralSection>& literals = {},
             const std::vector<std::uint32_t>& starts = {}, const std::vector<flz::detail::CallSite>& sites = {})
{
    using namespace flz::detail::instruction_detail;
    Bytes out;
    const auto model = std::make_unique<FieldModel<false, kSettings>>(14, &out, std::span<const std::uint8_t>{});
    flz::detail::program_detail::teach(*model);
    flz::detail::LiteralOrder order(literals);
    flz::detail::CallSites calls(sites);
    std::make_unique<ArmCoder<false, kSettings>>(*model, w.size())->section(w, 0x100004000, order, starts, calls);
    model->finish();
    return static_cast<int>(out.size());
}

// The ranking of candidates: the one that is right goes by a fact of each, and
// after some hundreds of rounds it has nearly all of the chance.
void test_candidate_ranking()
{
    namespace d = flz::detail::field_detail;
    for (std::uint32_t v = 1, last = 0; v < 70000; v += 1 + v / 50) {
        const auto now = static_cast<std::uint32_t>(d::natural_log(v));
        CHECK(now >= last);
        last = now;
    }
    for (std::uint32_t share = 1; share <= 65536; ++share)
        CHECK(d::trust_of(share) >= d::trust_of(share - 1) && d::trust_of(share) < 32);
    std::mt19937 rng(113);
    constexpr std::size_t kFacts = 3, kMost = 20;
    d::Ranking<kFacts, kMost> ranking;
    CHECK(!ranking.full() && decltype(ranking)::bytes() > (std::uint64_t{1} << 18) * 4);
    int good = 0, rounds = 0, second = 0;
    for (int round = 0; round < 4000; ++round) {
        // As many candidates as fit now and then; the values are spread over eight bits.
        const std::size_t count = round % 5 == 0 ? kMost : 2 + rng() % (kMost - 2);
        const std::uint32_t first = rng() % 256;
        const auto value = [&](std::size_t i) { return (first + 37 * static_cast<std::uint32_t>(i)) & 255; };
        const std::size_t right = rng() % count;
        ranking.start(round % 7 == 0 ? 5 : 2000, {1, 2, 3}, 8);
        for (std::size_t i = 0; i < count; ++i) {
            const std::uint32_t age = i == right ? 1 : 2 + rng() % 6, noise = rng() % 50;
            ranking.add(value(i), {age * 0x9E3779B1u, noise * 0x9E3779B1u, 0});
        }
        CHECK(ranking.full() == (count == kMost));
        const d::Votes votes = ranking.vote(d::Voters::kNone);
        CHECK(votes.count == count && votes.bits == 8);
        std::uint64_t all = 0;
        std::size_t best = 0;
        for (std::size_t i = 0; i < count; ++i) {
            CHECK(votes.value[i] == value(i));
            all += votes.share[i];
            best = votes.share[i] > votes.share[best] ? i : best;
        }
        CHECK(all <= 65536 && all > 65000);
        const std::array<d::Expected, 2> two = ranking.best_two();
        CHECK(two[0].value == value(best) && two[0].trust >= two[1].trust && two[1].value != two[0].value);
        if (round >= 1000) {
            ++rounds;
            good += votes.share[right] > 60000 ? 1 : 0;
            // Every bit of the right one is likely where the share is large.
            for (int left = 7; votes.share[right] > 60000 && left >= 0; --left) {
                const std::uint32_t node = (256 | value(right)) >> (left + 1);
                const int odds = votes.at(node, left);
                CHECK((value(right) >> left & 1) != 0 ? odds > 0 : odds < 0);
            }
            // With the best one refused another one has the chance, as nothing else is known.
            const d::Votes others = ranking.vote(value(best));
            CHECK(others.share[best] <= 1100);
            second += others.share[best] == 0 ? 1 : 0;
            (void)ranking.vote(d::Voters::kNone);
        }
        // Now and then it is none of them.
        ranking.learn(round % 50 == 0 ? 256 : value(right));
    }
    CHECK(good * 100 > rounds * 95);
    CHECK(second > 0);
}

// What the model of Arm's instructions follows: the displacement of a load
// goes by which of eight fields the pointer was loaded from. Between the two
// loads the pointer is copied, or stored on the stack and loaded again, and
// numbers are put in other registers. The first version of the narrow model
// takes the loads for something else, and sees next to nothing of it.
void test_instruction_origins()
{
    using namespace flz::detail::instruction_detail;
    std::mt19937 rng(97);
    const auto packed_size = [&](auto settings, const std::vector<std::uint32_t>& w) { return arm_size(settings, w); };
    for (const int way : {0, 1, 2}) {  // the pointer stays in its register, is copied, goes over the stack
        std::vector<std::uint32_t> follows, random;
        for (int i = 0; i < 6000; ++i) {
            const std::uint32_t field = rng() % 8, other = rng() % 8, slot = 8 + rng() % 4, number = rng() % 4096;
            const auto both = [&](std::uint32_t w) {
                follows.push_back(w);
                random.push_back(w);
            };
            both(0xF9400260 | (field + 1) << 10);  // LDR X0, [X19, #8 * (field + 1)]
            if (way == 1)
                both(0xAA0003F4);  // MOV X20, X0
            if (way == 2)
                both(0xF90003E0 | slot << 10);  // STR X0, [SP, #8 * slot]
            both(0x52800009 | number << 5);  // MOV W9, #number
            if (way == 2)
                both(0xF94003F4 | slot << 10);  // LDR X20, [SP, #8 * slot]
            const std::uint32_t load = way == 0 ? 0xF9400001 : 0xF9400281;  // LDR X1, [X0 or X20, #...]
            follows.push_back(load | (20 + field * 5) << 10);
            random.push_back(load | (20 + other * 5) << 10);
        }
        const auto gain = [&](auto settings) { return packed_size(settings, random) - packed_size(settings, follows); };
        // Three bits for each of the 6000 displacements are 2250 bytes.
        CHECK(gain(std::integral_constant<FieldSettings, kArmSettings>{}) > 1500);
        CHECK(gain(std::integral_constant<FieldSettings, kWideArmSettings>{}) > 1500);
        CHECK(gain(std::integral_constant<FieldSettings, kRankedArmSettings>{}) > 1500);
        CHECK(gain(std::integral_constant<FieldSettings, kWideRankedArmSettings>{}) > 1500);
    }
}

// The rest of what the model of Arm's instructions follows, each against the
// same code in which it leads nowhere.
void test_instruction_hints()
{
    using namespace flz::detail::instruction_detail;
    namespace d = flz::detail;
    std::mt19937 rng(101);
    const auto gains = [](auto&& of) {
        return std::array{of(std::integral_constant<FieldSettings, kArmSettings>{}), of(std::integral_constant<FieldSettings, kWideArmSettings>{}),
                          of(std::integral_constant<FieldSettings, kRankedArmSettings>{}), of(std::integral_constant<FieldSettings, kWideRankedArmSettings>{})};
    };
    {
        // The same function again and again, each time with other registers:
        // each stands for one of the first time, or is any.
        std::vector<std::uint32_t> body, renamed, random;
        for (int i = 0; i < 24; ++i) {
            const std::uint32_t r = rng();
            body.push_back((r >> 31 == 0 ? 0x8B000000u : 0xCB000000u) | (r % 8) << 16 | (r >> 8) % 8 << 5 | (r >> 16) % 8);  // ADD or SUB X, X, X
        }
        for (int i = 0; i < 300; ++i) {
            std::vector<std::uint32_t> stands(28);
            for (std::uint32_t r = 0; r < 28; ++r)
                stands[r] = r;
            shuffle(stands, rng);
            for (const std::uint32_t w : body) {
                const std::uint32_t any = rng();
                renamed.push_back((w & 0xFFE0FC00) | stands[w >> 16 & 31] << 16 | stands[w >> 5 & 31] << 5 | stands[w & 31]);
                random.push_back((w & 0xFFE0FC00) | (any % 28) << 16 | (any >> 8) % 28 << 5 | (any >> 16) % 28);
            }
        }
        // Three registers in each of 7200 instructions are 13000 bytes; to
        // name eight of 28 in each of 300 functions, 1400.
        for (const int gain : gains([&](auto s) { return arm_size(s, random) - arm_size(s, renamed); }))
            CHECK(gain > 8000);
    }
    {
        // A pointer is loaded from one of eight fields before a branch, and
        // its register gets something else before the return. Where the branch
        // leads to, the displacement of a load goes by the field.
        std::vector<std::uint32_t> follows, random;
        for (int i = 0; i < 4000; ++i) {
            const std::uint32_t field = rng() % 8, other = rng() % 8, number = rng() % 4096;
            for (const std::uint32_t w : {0xF9400260 | (field + 1) << 10, 0xB4000080u, 0x52800000 | number << 5, 0xAA0003E1u, 0xD65F03C0u}) {
                follows.push_back(w);  // LDR X0, [X19, #...]; CBZ X0, +4; MOV W0, #number; MOV X1, X0; RET
                random.push_back(w);
            }
            follows.push_back(0xF9400001 | (20 + field * 5) << 10);  // LDR X1, [X0, #...]
            random.push_back(0xF9400001 | (20 + other * 5) << 10);
        }
        for (const int gain : gains([&](auto s) { return arm_size(s, random) - arm_size(s, follows); }))
            CHECK(gain > 1000);  // of 1500
    }
    {
        // Strings named in the order in which they lie, and in any other.
        Bytes strings;
        std::vector<std::uint32_t> places;
        for (int i = 0; i < 3000; ++i) {
            places.push_back(static_cast<std::uint32_t>(strings.size()));
            strings.resize(strings.size() + 4 + rng() % 40, 'a');
            strings.push_back(0);
        }
        const std::uint64_t at = 0x100080000;
        const auto names = [&](const std::vector<std::uint32_t>& order) {
            std::vector<std::uint32_t> w;
            for (const std::uint32_t place : order) {
                const std::uint64_t address = at + place, here = 0x100004000 + 4 * w.size();
                const auto page = static_cast<std::uint32_t>((address >> 12) - (here >> 12));
                w.push_back(0x90000000 | (page & 3) << 29 | (page >> 2 & 0x7FFFF) << 5);         // ADRP X0, page
                w.push_back(0x91000000 | static_cast<std::uint32_t>(address & 0xFFF) << 10);  // ADD X0, X0, #low
            }
            return w;
        };
        std::vector<std::uint32_t> any = places;
        shuffle(any, rng);
        const std::vector<d::LiteralSection> literals{{at, strings, 0}};
        for (const int gain : gains([&](auto s) { return arm_size(s, names(places)) - arm_size(s, names(places), literals); }))
            CHECK(gain > 2500);
        for (const int loss : gains([&](auto s) { return arm_size(s, names(any), literals) - arm_size(s, names(any)); }))
            CHECK(loss < 200);  // it learns not to ask
    }
    {
        // Calls of functions, each of which is called for the first time.
        std::vector<std::uint32_t> starts, w;
        for (std::uint32_t i = 0, at = 0x40001000; i < 4000; ++i)
            starts.push_back(at += 4 + rng() % 100);
        std::vector<std::uint32_t> order = starts;
        shuffle(order, rng);
        for (const std::uint32_t to : order)
            w.push_back(0x94000000 | ((to - 0x40001000 - static_cast<std::uint32_t>(w.size())) & 0x3FFFFFF));
        // 12 bits for each and not the 18 of its place.
        for (const int gain : gains([&](auto s) { return arm_size(s, w) - arm_size(s, w, {}, starts); }))
            CHECK(gain > 2000);
    }
    {
        // Functions that save some registers and make room on the stack, and
        // undo that at their ends, or do anything of the kind.
        std::vector<std::uint32_t> follows, random;
        for (int i = 0; i < 3000; ++i) {
            const auto pair = [&](std::uint32_t load) { return 0xA9000000 | load << 22 | 31 << 5; };  // STP or LDP X, X, [SP, #16 * k]
            const std::uint32_t room = 4 + rng() % 16, other = 4 + rng() % 16, number = rng() % 4096;
            std::array<std::uint32_t, 3> saved{}, any{};
            for (std::uint32_t k = 0; k < 3; ++k) {
                const std::uint32_t a = 19 + rng() % 10, b = 19 + rng() % 10;
                saved[k] = (2 * k + 2) << 15 | (a + 1) << 10 | a;
                any[k] = (2 * k + 2) << 15 | (b + 1) << 10 | b;
            }
            const auto both = [&](std::uint32_t w) {
                follows.push_back(w);
                random.push_back(w);
            };
            both(0xD10003FF | 16 * room << 10);  // SUB SP, SP, #16 * room
            for (const std::uint32_t s : saved)
                both(pair(0) | s);
            both(0x52800000 | number << 5);  // MOV W0, #number
            for (std::size_t k = 3; k-- > 0;) {
                follows.push_back(pair(1) | saved[k]);
                random.push_back(pair(1) | any[k]);
            }
            follows.push_back(0x910003FF | 16 * room << 10);  // ADD SP, SP, #16 * room
            random.push_back(0x910003FF | 16 * other << 10);
            both(0xD65F03C0);  // RET
        }
        for (const int gain : gains([&](auto s) { return arm_size(s, random) - arm_size(s, follows); }))
            CHECK(gain > 3000);  // 10 bits and 4 in each of 3000 are 5200
    }
    {
        // The same function again and again, with its room on the stack each
        // time elsewhere, or with any.
        std::vector<std::uint32_t> places(24), follows, random;
        for (std::uint32_t& v : places)
            v = rng() % 12;
        for (int i = 0; i < 300; ++i) {
            const std::uint32_t moved = rng() % 40;
            for (const std::uint32_t place : places) {
                follows.push_back(0xF94003E0 | (place + moved) << 10);  // LDR X0, [SP, #8 * ...]
                random.push_back(0xF94003E0 | (rng() % 52) << 10);
            }
        }
        for (const int gain : gains([&](auto s) { return arm_size(s, random) - arm_size(s, follows); }))
            CHECK(gain > 2500);  // 5.7 bits in each of 7200 are 5100
    }
    {
        // A pointer is loaded from one of eight fields before a call that may
        // throw, and its register gets something else before the return. At
        // the landing pad after that, the displacement of a load goes by the
        // field; with no call site nothing leads there.
        std::vector<std::uint32_t> follows, random;
        std::vector<d::CallSite> sites;
        for (std::uint32_t i = 0; i < 4000; ++i) {
            const std::uint32_t field = rng() % 8, other = rng() % 8, number = rng() % 512, at = 0x40001000 + 5 * i;
            const std::uint32_t call = 0x94000000u | ((0u - 5 * i - 100) & 0x3FFFFFF);
            for (std::vector<std::uint32_t>* const w : {&follows, &random})
                w->insert(w->end(), {0xF9400013u | field << 10, call, 0xF94003F3u | number << 10, 0xD65F03C0u, 0xF9400261u | ((w == &follows ? field : other) + 2) << 10});  // LDR X19, [X0, ...]; BL; LDR X19, [SP, ...]; RET; LDR X1, [X19, ...]
            sites.push_back({at + 1, at + 2, at + 4});
        }
        for (const int gain : gains([&](auto s) { return arm_size(s, random, {}, {}, sites) - arm_size(s, follows, {}, {}, sites); }))
            CHECK(gain > 1000);  // of 1500
        for (const int gain : gains([&](auto s) { return arm_size(s, follows) - arm_size(s, follows, {}, {}, sites); }))
            CHECK(gain > 300);  // the rest is foreseen from the loads before, too
    }
    {
        // Calls that lie anywhere between other instructions, where the call
        // sites say.
        std::vector<std::uint32_t> w;
        std::vector<d::CallSite> sites;
        for (std::uint32_t i = 0; i < 20000; ++i) {
            const bool call = rng() % 4 == 0;
            w.push_back(call ? 0x94000000u | ((0u - i - 100) & 0x3FFFFFF) : 0xAA0003E1u);  // MOV X1, X0
            if (call)
                sites.push_back({0x40001000 + i, 0x40001001 + i, d::CallSite::kNone});
        }
        for (const int gain : gains([&](auto s) { return arm_size(s, w) - arm_size(s, w, {}, {}, sites); }))
            CHECK(gain > 1500);  // 0.8 bits in each of 20000 are 2000
    }
}

// What a function's start did, undone the last thing first.
void test_function_ends()
{
    flz::detail::instruction_detail::Ending<int> e;
    const auto next = [&] { return e.next() == nullptr ? 0 : *e.next(); };
    CHECK(e.empty() && next() == 0 && !e.ends());
    e.clear();
    for (const int step : {1, 2, 3, 2, 4})  // each once
        e.add(step);
    CHECK(!e.empty() && next() == 4);
    e.called();
    e.add(5);  // no part of the start any more
    CHECK(next() == 4);
    e.did(4);
    CHECK(next() == 3 && e.ends());
    e.did_none();
    CHECK(next() == 3 && !e.ends());
    e.did(1);  // leaves out two
    CHECK(next() == 0 && e.ends() && !e.empty());
    e.did(3);  // was before
    CHECK(next() == 0 && !e.ends());
    e.again();
    CHECK(next() == 4);
    e.did_all();
    CHECK(next() == 0 && e.ends());
    e.clear();
    CHECK(e.empty() && !e.ends());
    for (int step = 1; step < 100; ++step)
        e.add(step);
    CHECK(next() == 24);  // no more than it has room for
}

// The next string that no code has named: found within a section and up to
// a few pages ahead, by strings and by objects of one size.
void test_literal_order()
{
    using flz::detail::LiteralOrder;
    const std::string text("one\0two\0\0\0three\0four\0", 21);
    Bytes strings(text.begin(), text.end()), far(10000, 'x');
    far[5000] = far[9000] = 0;
    const Bytes objects(96);
    LiteralOrder order({{0x100001FF8, strings, 0}, {0x200003000, objects, 32}, {0x380000000, far, 0}});
    const auto page_of = [](std::uint64_t address) { return static_cast<std::uint32_t>((address & 0x1FFFFFFFF) >> 12); };
    const auto name = [&](std::uint64_t address) { order.named(page_of(address), static_cast<std::uint32_t>(address & 0xFFF)); };
    const auto next = [&](std::uint64_t address) { return order.in_page(page_of(address)); };
    CHECK(!order.page().second && next(0x100001FF8).section < 0);
    name(0x100001FF8);  // "one"
    CHECK(order.page() == std::pair(page_of(0x100001000), true) && next(0x100001000).section == 0 && next(0x100001000).low == 0xFFC);
    name(0x100001FFC);  // "two": "three" is in the next page
    CHECK(next(0x100001000).section < 0 && next(0x100002000).section == 0 && next(0x100002000).low == 2 && order.page().first == page_of(0x100002000));
    name(0x100002008);  // "four", the last one
    CHECK(!order.page().second && next(0x100002000).section < 0);
    name(0x100001FFC);  // named before: nothing changes
    CHECK(!order.page().second);
    name(0x100001FF9);  // within "one": "two", "three" and "four" follow, of which only "three" is not named
    CHECK(next(0x100002000).low == 2);
    name(0x200003000);
    CHECK(next(0x200003000).section == 1 && next(0x200003000).low == 32 && next(0x100002000).section == 0);
    name(0x200003040);
    CHECK(next(0x200003000).section < 0);
    name(0x380000000);  // its end is too far
    CHECK(!order.page().second);
    name(0x380000000 + 4995);
    CHECK(order.page().second && next(0x380001000).section == 2 && next(0x380001000).low == 5001 - 4096);
    name(0x380000000 + 9995);
    CHECK(!order.page().second);
    name(0x400000000);  // in no section
    CHECK(!order.page().second);
}

// The call sites of a program, as its code passes them.
void test_call_sites()
{
    using flz::detail::CallSite, flz::detail::CallSites;
    const std::vector<CallSite> sites{{100, 105, 180}, {110, 120, 90}, {110, 130, 170}, {140, 141, CallSite::kNone}, {140, 141, 170}};
    CallSites c(sites);
    c.start(50);
    CHECK(c.pad() == 90 && c.distance(50, 14, 8) == 0 && c.distance(92, 14, 8) == 24 && c.distance(99, 14, 8) == 17 && c.distance(100, 14, 8) == 6 && c.distance(100, 3, 8) == 4);
    CHECK(c.pad_of(100) == CallSites::kNone && c.pad_of(105) == 180);
    c.reach(105);
    CHECK(c.pad() == 170 && c.distance(105, 14, 8) == 21 && c.pad_of(120) == CallSites::kNone);  // its pad lies before it
    c.reach(120);
    CHECK(c.distance(120, 14, 8) == 11 && c.pad_of(130) == 170);
    c.reach(171);
    CHECK(c.pad() == 180 && c.distance(171, 14, 8) == 0 && c.pad_of(171) == CallSites::kNone);
    c.reach(181);
    CHECK(c.pad() == CallSites::kNone);
    c.start(120);  // another section
    CHECK(c.pad() == 170 && c.distance(139, 14, 8) == 17);
    CallSites none;
    none.start(0);
    none.reach(7);
    CHECK(none.pad() == CallSites::kNone && none.pad_of(7) == CallSites::kNone && none.distance(7, 14, 8) == 0);
}

// A program of Arm's code, Mach-O or ELF, that says where its functions start
// and which strings it holds: functions that name one string after another and
// call each other and, in Mach-O, stubs and string objects. A third of the
// functions have a table of the calls that may throw.
struct HintedProgram {
    Bytes bytes;
    std::size_t code_words = 0;                // of functions, from the file offset 4096
    std::vector<std::uint32_t> starts;         // as CodeHints has them
    std::size_t header = 0, strings = 0;       // where the headers end, and where the strings are
    std::uint64_t strings_address = 0;
    bool at_end = false;                       // there are headers at the end, too
    std::vector<flz::detail::CallSite> sites;  // as CodeHints has them
    std::size_t tables = 0, tables_end = 0;    // where the tables for exceptions are
};
// A function that may throw, at `at` in the file: where its calls begin, end
// and go on then, as distances from its start; 0: it does not go on.
struct ThrowingFunction {
    std::size_t at, size;
    std::vector<std::array<std::size_t, 3>> calls;
};
// Appends the tables of `functions` to `p`, and what leads to them: frames of
// .eh_frame, or a compact index. `sites` and `index` are where they begin.
struct ExceptionTables {
    std::size_t sites = 0, sites_size = 0, index = 0, index_size = 0;
};
ExceptionTables add_exception_tables(HintedProgram& p, const std::vector<ThrowingFunction>& functions, std::uint64_t base, bool compact, std::uint32_t unit)
{
    ExceptionTables t;
    std::vector<std::size_t> tables;
    p.bytes.resize((p.bytes.size() + 7) / 8 * 8);
    t.sites = p.tables = p.bytes.size();
    for (const ThrowingFunction& f : functions) {
        const bool leb = tables.size() % 4 != 3;  // or numbers of four bytes
        const auto number = [&](Bytes& to, std::size_t v) { leb ? append_leb(to, v) : append(to, v, 4); };
        Bytes calls;
        for (const auto& [begin, end, pad] : f.calls) {
            number(calls, begin);
            number(calls, end - begin);
            number(calls, pad);
            append_leb(calls, pad != 0 && begin % 3 == 0 ? 1 : 0);
            if (pad != 0)
                p.sites.push_back({static_cast<std::uint32_t>((base + f.at + begin) / unit), static_cast<std::uint32_t>((base + f.at + end) / unit), static_cast<std::uint32_t>((base + f.at + pad) / unit)});
        }
        tables.push_back(p.bytes.size());
        append(p.bytes, 0xFF, 1);
        if (tables.size() % 2 == 0) {
            append(p.bytes, 0xFF, 1);
        } else {  // a table of types follows
            append(p.bytes, 0x9B, 1);
            append_leb(p.bytes, calls.size() + 8);
        }
        append(p.bytes, leb ? 1 : 3, 1);
        append_leb(p.bytes, calls.size());
        p.bytes.insert(p.bytes.end(), calls.begin(), calls.end());
        p.bytes.resize((p.bytes.size() + 6 + 3) / 4 * 4);
    }
    t.sites_size = p.bytes.size() - t.sites;
    t.index = p.bytes.size();
    const auto distance = [&](std::size_t to) { append(p.bytes, to - p.bytes.size(), 4); };
    if (compact) {
        const std::size_t pages = 28, list = pages + 24;
        for (const std::size_t v : {std::size_t{1}, pages, std::size_t{0}, pages, std::size_t{0}, pages, std::size_t{2}})
            append(p.bytes, v, 4);
        for (const std::size_t v : {functions.front().at, std::size_t{0}, list, functions.back().at + functions.back().size, std::size_t{0}, list + 8 * functions.size()})
            append(p.bytes, v, 4);
        for (std::size_t i = 0; i < functions.size(); ++i) {
            append(p.bytes, functions[i].at, 4);
            append(p.bytes, tables[i], 4);
        }
    } else {
        p.bytes.insert(p.bytes.end(), {20, 0, 0, 0, 0, 0, 0, 0, 1, 'z', 'L', 'R', 0, 1, 0x78, 0x10, 2, 0x1B, 0x1B, 0x0C, 0x07, 0x08, 0, 0});
        for (std::size_t i = 0; i < functions.size(); ++i) {
            append(p.bytes, 20, 4);
            append(p.bytes, p.bytes.size() - t.index, 4);
            distance(functions[i].at);
            append(p.bytes, functions[i].size, 4);
            append(p.bytes, 4, 1);
            distance(tables[i]);
            append(p.bytes, 0, 3);
        }
        append(p.bytes, 0, 4);
    }
    t.index_size = p.bytes.size() - t.index;
    p.tables_end = p.bytes.size();
    std::sort(p.sites.begin(), p.sites.end());
    return t;
}
// A number of the tables of Windows, in at least `least` bytes, up to five.
void append_packed(Bytes& to, std::uint64_t v, int least)
{
    int more = least - 1;
    while (more < 4 && v >> (7 * (more + 1)) != 0)
        ++more;
    if (more == 4)
        append(to, 0x0F | v << 8, 5);
    else
        append(to, v << (more + 1) | ((1u << more) - 1), more + 1);
}
// The headers of a program whose sections are in its bytes already, at the
// same distances from `base` as in the file.
struct HeaderSection {
    const char *name, *segment;
    std::size_t at, size, flags, each;  // `each`: the size of a stub
};
void add_elf_headers(HintedProgram& p, std::span<const HeaderSection> sections, std::uint64_t base, std::uint64_t machine, bool wide)
{
    p.bytes.resize((p.bytes.size() + 7) / 8 * 8);
    Bytes names;
    const std::size_t headers = p.bytes.size(), count = sections.size(), entry = wide ? 64 : 40, names_at = headers + entry * count;
    const int word = wide ? 8 : 4;
    for (std::size_t i = 0; i < count; ++i) {
        const HeaderSection& s = sections[i];
        const std::string n = s.name;
        std::size_t at = headers + entry * i;
        const auto field = [&](std::uint64_t v, int bytes) {
            put(p.bytes, at, v, bytes);
            at += static_cast<std::size_t>(bytes);
        };
        field(names.size(), 4);
        names.insert(names.end(), n.begin(), n.end());
        names.push_back(0);
        field(i == 0 ? 0 : i + 1 < count ? 1 : 3, 4);
        field(s.flags, word);
        field(s.at == 0 ? 0 : base + s.at, word);
        field(i + 1 < count ? s.at : names_at, word);
        field(i + 1 < count ? s.size : names.size(), word);
        put(p.bytes, headers + entry * i + (wide ? 0x38 : 0x24), s.each, word);
    }
    p.bytes.resize(names_at);
    p.bytes.insert(p.bytes.end(), names.begin(), names.end());
    for (const auto& [at, value, bytes] : {std::tuple{0, std::uint64_t{0x464C457F}, 4}, {4, wide ? 2 : 1, 1}, {5, 1, 1}, {6, 1, 1}, {16, 3, 2}, {18, machine, 2}, {20, 1, 4}, {wide ? 0x28 : 0x20, headers, word}, {wide ? 0x34 : 0x28, wide ? 64 : 52, 2}, {wide ? 0x3A : 0x2E, entry, 2}, {wide ? 0x3C : 0x30, count, 2}, {wide ? 0x3E : 0x32, count - 1, 2}})
        put(p.bytes, static_cast<std::size_t>(at), value, bytes);
    p.header = wide ? 64 : 52;
    p.at_end = true;
}
// `table`: where the function starts are, of `table_size` bytes.
void add_mach_o_headers(HintedProgram& p, std::span<const HeaderSection> sections, std::uint64_t base, bool arm, std::size_t table, std::size_t table_size)
{
    p.bytes.resize((p.bytes.size() + 7) / 8 * 8);
    const std::size_t segment = 72 + 80 * sections.size();
    for (const auto& [at, value, bytes] : {std::tuple{0, std::uint64_t{0xFEEDFACF}, 4}, {4, arm ? 0x0100000C : 0x01000007, 4}, {12, 2, 4}, {16, 2, 4}, {20, segment + 16, 4}, {32, 0x19, 4}, {36, segment, 4}, {56, base, 8}, {64, p.bytes.size(), 8}, {80, p.bytes.size(), 8}, {96, sections.size(), 4}})
        put(p.bytes, static_cast<std::size_t>(at), value, bytes);
    const auto spell = [&](std::size_t at, const char* n) {
        for (; *n != 0; ++n)
            put(p.bytes, at++, static_cast<std::uint8_t>(*n), 1);
    };
    spell(40, "__TEXT");
    for (std::size_t i = 0; i < sections.size(); ++i) {
        const HeaderSection& s = sections[i];
        const std::size_t at = 104 + 80 * i;
        spell(at, s.name);
        spell(at + 16, s.segment);
        put(p.bytes, at + 32, base + s.at, 8);
        put(p.bytes, at + 40, s.size, 8);
        put(p.bytes, at + 48, s.at, 4);
        put(p.bytes, at + 64, s.flags, 4);
        put(p.bytes, at + 72, s.each, 4);
    }
    put(p.bytes, 32 + segment, 0x26, 4);
    put(p.bytes, 36 + segment, 16, 4);
    put(p.bytes, 40 + segment, table, 4);
    put(p.bytes, 44 + segment, table_size, 4);
    p.header = 48 + segment;
}
HintedProgram hinted_program(bool elf, std::size_t functions, std::uint32_t seed)
{
    std::mt19937 rng(seed);
    constexpr std::size_t kStubs = 60, kStubSize = 12;
    HintedProgram p;
    const std::uint64_t base = elf ? 0x40000 : 0x100000000;
    std::vector<std::size_t> starts;  // in the code
    constexpr std::size_t kPadSize = 3;
    const auto throws = [](std::size_t function) { return function % 3 == 0; };
    std::vector<ThrowingFunction> throwing;
    for (std::size_t i = 0; i < functions; ++i) {
        starts.push_back(p.code_words);
        p.code_words += 10 + rng() % 12 + (throws(i) ? kPadSize : 0);
    }
    const std::size_t stubs = p.code_words, code = 4096 + 4 * p.code_words, strings_at = (code + (elf ? 0 : kStubs * kStubSize) + 15) / 16 * 16;
    p.strings = strings_at;
    p.strings_address = base + strings_at;
    Bytes strings, objects, table;
    std::vector<std::size_t> places;
    for (std::size_t i = 0; i < functions; ++i) {
        places.push_back(strings.size());
        const std::string s = "message " + std::to_string(rng() % 100000) + " of the program";
        strings.insert(strings.end(), s.begin(), s.end());
        strings.push_back(0);
    }
    const std::size_t objects_at = (strings_at + strings.size() + 15) / 16 * 16;
    if (!elf)
        for (std::size_t i = 0; i < functions; ++i) {
            append(objects, 0, 8);
            append(objects, 0x7C8, 8);
            append(objects, base + strings_at + places[i], 8);
            append(objects, 20, 8);
        }
    const std::size_t table_at = objects_at + objects.size();
    const auto word = [&](std::size_t at, std::uint32_t w) { put(p.bytes, 4096 + 4 * at, w, 4); };
    const auto name = [&](std::size_t at, std::uint32_t r, std::uint64_t offset) {
        const auto page = static_cast<std::uint32_t>((offset >> 12) - ((4096 + 4 * at) >> 12));
        word(at, 0x90000000u | (page & 3) << 29 | (page >> 2 & 0x7FFFF) << 5 | r);
        word(at + 1, 0x91000000u | static_cast<std::uint32_t>(offset & 0xFFF) << 10 | r << 5 | r);
    };
    for (std::size_t i = 0; i < functions; ++i) {
        const std::size_t whole = i + 1 < functions ? starts[i + 1] : stubs, end = whole - (throws(i) ? kPadSize : 0);
        std::size_t at = starts[i];
        if (throws(i))
            throwing.push_back({4096 + 4 * at, 4 * (whole - at), {}});
        word(at++, 0xA9BF7BFDu);  // STP X29, X30, [SP, #-16]!
        name(at, 0, strings_at + places[i]);
        at += 2;
        if (!elf) {
            name(at, 1, objects_at + 32 * i);
            at += 2;
        }
        while (at + 1 < end) {
            const std::uint32_t what = rng() % 3, number = rng();
            const std::size_t to = elf || number % 4 != 0 ? starts[number / 4 % functions] : stubs + kStubSize / 4 * (number / 4 % kStubs);
            word(at, what == 0 ? 0x94000000u | (static_cast<std::uint32_t>(to - at) & 0x3FFFFFF) : what == 1 ? 0xF9400000u | (number % 16) << 10 | number / 16 % 4 : 0xAA0003E0u | (number % 8) << 16 | number / 16 % 8);
            if (what == 0 && throws(i))
                throwing.back().calls.push_back({4 * (at - starts[i]), 4 * (at + 1 - starts[i]), number % 5 == 0 ? 0 : 4 * (end - starts[i])});
            ++at;
        }
        const std::size_t other = starts[rng() % functions];
        word(at, rng() % 2 == 0 ? 0xD65F03C0u : 0x14000000u | (static_cast<std::uint32_t>(other - at) & 0x3FFFFFF));  // RET, or B to a function
        if (throws(i)) {
            word(end, 0xAA0003F3u);  // MOV X19, X0
            word(end + 1, 0x94000000u | (static_cast<std::uint32_t>(starts[1] - (end + 1)) & 0x3FFFFFF));
            word(end + 2, 0xD4200020u);  // BRK
        }
    }
    for (const std::size_t s : starts)
        p.starts.push_back(static_cast<std::uint32_t>((base + 4096) / 4 + s));
    if (elf) {
        append(table, 0x3B031B01u, 4);
        append(table, 0, 4);
        append(table, functions, 4);
        for (const std::size_t s : starts) {
            append(table, 4096 + 4 * s - table_at, 4);
            append(table, 0, 4);
        }
    } else {
        for (std::size_t i = 0; i < kStubs; ++i) {
            for (const std::uint32_t w : {0xB0000010u, 0xF9400210u | (static_cast<std::uint32_t>(i) << 10), 0xD61F0200u})  // ADRP X16; LDR X16, [X16, #...]; BR X16
                append(p.bytes, w, 4);
            p.starts.push_back(static_cast<std::uint32_t>((base + code + kStubSize * i) / 4));
        }
        append_leb(table, 4096);
        for (std::size_t i = 1; i < functions; ++i)
            append_leb(table, 4 * (starts[i] - starts[i - 1]));
        append_leb(table, 0);
    }
    for (const auto& [at, part] : {std::pair{strings_at, &strings}, std::pair{objects_at, &objects}, std::pair{table_at, &table}}) {
        p.bytes.resize(at);
        p.bytes.insert(p.bytes.end(), part->begin(), part->end());
    }
    const ExceptionTables t = add_exception_tables(p, throwing, base, !elf, 4);
    if (elf) {
        const HeaderSection sections[] = {{"", "", 0, 0, 0, 0}, {".text", "", 4096, 4 * p.code_words, 6, 0}, {".rodata", "", strings_at, strings.size(), 2, 0}, {".eh_frame_hdr", "", table_at, table.size(), 2, 0}, {".eh_frame", "", t.index, t.index_size, 2, 0}, {".gcc_except_table", "", t.sites, t.sites_size, 2, 0}, {".shstrtab", "", 0, 0, 0, 0}};
        add_elf_headers(p, sections, base, 183, true);
    } else {
        const HeaderSection sections[] = {{"__text", "__TEXT", 4096, 4 * p.code_words, 0x80000400u, 0}, {"__stubs", "__TEXT", code, kStubs * kStubSize, 0x80000408u, kStubSize}, {"__cstring", "__TEXT", strings_at, strings.size(), 2, 0}, {"__cfstring", "__TEXT", objects_at, objects.size(), 0, 0}, {"__gcc_except_tab", "__TEXT", t.sites, t.sites_size, 0, 0}, {"__unwind_info", "__TEXT", t.index, t.index_size, 0, 0}};
        add_mach_o_headers(p, sections, base, true, table_at, table.size());
    }
    return p;
}

// The same for Intel processors, Mach-O, ELF of 64 and 32 bits, and for
// Windows. There the table for exceptions names all functions but every
// seventh, which other programs may call; and parts of functions, which are no
// starts. What it says of exceptions is where the state changes.
enum class HintedFormat { kMachO, kElf, kElf32, kWindows };
HintedProgram hinted_x86_program(HintedFormat format, std::size_t functions, std::uint32_t seed)
{
    std::mt19937 rng(seed);
    const bool mach_o = format == HintedFormat::kMachO, windows = format == HintedFormat::kWindows, wide = format != HintedFormat::kElf32;
    const std::uint64_t base = mach_o ? 0x100000000 : windows ? 0x140000000 : wide ? 0x400000 : 0x8048000;
    const std::size_t stubs = windows ? 0 : 40, stub = mach_o ? 6 : 16, name_size = wide ? 7 : 5;
    HintedProgram p;
    std::vector<std::size_t> calls, starts, places;
    std::vector<ThrowingFunction> throwing;
    const std::size_t pad_size = windows ? 0 : wide ? 8 : 7;
    const auto throws = [](std::size_t function) { return function % 3 == 0; };
    std::size_t size = 0;
    Bytes strings, table;
    for (std::size_t i = 0; i < functions; ++i) {
        starts.push_back(size);
        calls.push_back(1 + rng() % 5);
        size = (size + 3 + name_size + 5 * calls.back() + (throws(i) ? pad_size : 0) + 15) / 16 * 16;
        places.push_back(strings.size());
        const std::string s = "message " + std::to_string(rng() % 100000) + " of the program";
        strings.insert(strings.end(), s.begin(), s.end());
        strings.push_back(0);
    }
    const std::size_t stubs_at = 4096 + size, strings_at = (stubs_at + stubs * stub + 15) / 16 * 16, table_at = (strings_at + strings.size() + 15) / 16 * 16;
    p.strings = strings_at;
    p.strings_address = base + strings_at;
    p.bytes.assign(4096, 0);
    for (std::size_t i = 0; i < functions; ++i) {
        const std::size_t start = p.bytes.size(), pad = 3 + name_size + 5 * calls[i];
        if (throws(i))
            throwing.push_back({start, pad + pad_size, {}});
        append(p.bytes, 0x55, 1);  // PUSH RBP
        if (wide) {
            append(p.bytes, 0x3D8D48, 3);  // LEA RDI, [RIP + ...]
            append(p.bytes, strings_at + places[i] - (p.bytes.size() + 4), 4);
        } else {
            append(p.bytes, 0x68, 1);  // PUSH address
            append(p.bytes, base + strings_at + places[i], 4);
        }
        for (std::size_t k = 0; k < calls[i]; ++k) {
            const std::uint32_t number = rng();
            const std::size_t to = stubs == 0 || number % 4 != 0 ? 4096 + starts[number / 4 % functions] : stubs_at + stub * (number / 4 % stubs);
            if (throws(i))
                throwing.back().calls.push_back({p.bytes.size() - start, p.bytes.size() + 5 - start, k % 4 == 3 ? 0 : pad});
            append(p.bytes, 0xE8, 1);
            append(p.bytes, to - (p.bytes.size() + 4), 4);
        }
        append(p.bytes, 0xC35D, 2);  // POP RBP, RET
        if (throws(i) && !windows) {
            append(p.bytes, wide ? 0xC38948 : 0xC389, wide ? 3 : 2);  // MOV RBX, RAX
            append(p.bytes, 0xE8, 1);
            append(p.bytes, 4096 + starts[1] - (p.bytes.size() + 4), 4);
        }
        p.bytes.resize((p.bytes.size() + 15) / 16 * 16, 0xCC);
    }
    for (std::size_t i = 0; i < stubs; ++i) {
        append(p.bytes, 0x25FF, 2);  // JMP through a pointer
        append(p.bytes, wide ? table_at + 8 * i - (p.bytes.size() + 4) : base + table_at + 4 * i, 4);
        p.bytes.resize(stubs_at + stub * (i + 1), 0x90);
    }
    const auto add_start = [&](std::size_t at) { p.starts.push_back(static_cast<std::uint32_t>(base + at)); };
    for (const std::size_t s : starts)
        add_start(4096 + s);
    for (std::size_t i = 0; i < stubs; ++i)
        add_start(stubs_at + stub * i);
    std::size_t exceptions = 0, exports = 0;
    if (mach_o) {
        append_leb(table, 4096);
        for (std::size_t i = 1; i < functions; ++i)
            append_leb(table, starts[i] - starts[i - 1]);
        append_leb(table, 0);
    } else if (windows) {
        append(table, 0x01, 4);  // how to leave a function,
        append(table, 0x21, 4);  // and a part of one that began before
        std::vector<std::size_t> exported;
        std::vector<std::pair<std::size_t, std::size_t>> handled;  // where in the table, and which of the functions that throw
        for (std::size_t i = 0; i < functions; ++i)
            if (i % 7 == 6) {
                exported.push_back(4096 + starts[i]);
            } else {
                for (const auto& [from, how] : {std::pair{starts[i], 0}, std::pair{starts[i] + 5, 4}}) {
                    if (throws(i) && how == 0)
                        handled.emplace_back(table.size(), i / 3);
                    append(table, 4096 + from, 4);
                    append(table, 4096 + from + 5, 4);
                    append(table, table_at + static_cast<std::size_t>(how), 4);
                    ++exceptions;
                }
            }
        exports = table_at + table.size();
        const std::size_t at = table.size();
        exported.push_back(strings_at);  // no code
        table.resize(at + 40);
        put(table, at + 20, exported.size(), 4);
        put(table, at + 28, exports + 40, 4);
        for (const std::size_t to : exported)
            append(table, to, 4);
        p.tables = table_at + table.size();
        for (const auto& [entry, which] : handled) {
            const ThrowingFunction& f = throwing[which];
            const std::size_t kind = which % 5, info = table_at + table.size();
            put(table, entry + 4, f.at + f.size, 4);
            put(table, entry + 8, info, 4);
            append(table, 0x50010001'0119, 8);  // a handler, and one step of the unwinding, up to a multiple of 4
            append(table, 4096 + starts[1], 4);
            append(table, info + 16, 4);
            // The state changes at each call and after the last.
            std::vector<std::size_t> changes;
            for (const auto& c : f.calls)
                changes.push_back(f.at + c[0]);
            changes.push_back(f.at + f.calls.back()[1]);
            if (kind == 0) {
                for (const std::size_t v : {std::size_t{0x19930522}, changes.size(), std::size_t{0}, std::size_t{0}, std::size_t{0}, changes.size(), info + 16 + 40, std::size_t{0}, std::size_t{0}, std::size_t{1}})
                    append(table, v, 4);
                for (const std::size_t to : changes) {
                    append(table, to, 4);
                    append(table, to % 7, 4);
                }
            } else {
                // Which fields there are: counts, ways to unwind, tries; or
                // the function lies in several parts, which is not read.
                static constexpr std::size_t kFields[] = {0, 0x08, 0x1C, 0x00, 0x0A};
                const std::size_t fields = kFields[kind];
                append(table, fields, 1);
                if ((fields & 4) != 0)
                    append_packed(table, 1000 * which, 1);
                append(table, 0, ((fields & 8) != 0 ? 4 : 0) + ((fields & 16) != 0 ? 4 : 0));
                append(table, table_at + table.size() + 4, 4);
                append_packed(table, changes.size(), 1);
                std::size_t before = f.at;
                for (const std::size_t to : changes) {
                    append_packed(table, to - before, 1 + static_cast<int>(to % 5));
                    append_packed(table, to % 7, 1);
                    before = to;
                }
            }
            table.resize((table.size() + 3) / 4 * 4);
            changes.push_back(f.at + f.size);
            for (std::size_t k = 0; kind != 4 && k + 1 < changes.size(); ++k)
                p.sites.push_back({static_cast<std::uint32_t>(base + changes[k]), static_cast<std::uint32_t>(base + changes[k + 1]), flz::detail::CallSite::kNone});
        }
        p.tables_end = table_at + table.size();
        std::sort(p.sites.begin(), p.sites.end());
    } else {
        append(table, 0x3B031B01u, 4);
        append(table, 0, 4);
        append(table, functions, 4);
        for (const std::size_t s : starts) {
            append(table, 4096 + s - table_at, 4);
            append(table, 0, 4);
        }
    }
    for (const auto& [at, part] : {std::pair{strings_at, &strings}, std::pair{table_at, &table}}) {
        p.bytes.resize(at);
        p.bytes.insert(p.bytes.end(), part->begin(), part->end());
    }
    const ExceptionTables t = windows ? ExceptionTables{} : add_exception_tables(p, throwing, base, mach_o, 1);
    if (mach_o) {
        const HeaderSection sections[] = {{"__text", "__TEXT", 4096, size, 0x80000400u, 0}, {"__stubs", "__TEXT", stubs_at, stubs * stub, 0x80000408u, stub}, {"__cstring", "__TEXT", strings_at, strings.size(), 2, 0}, {"__gcc_except_tab", "__TEXT", t.sites, t.sites_size, 0, 0}, {"__unwind_info", "__TEXT", t.index, t.index_size, 0, 0}};
        add_mach_o_headers(p, sections, base, false, table_at, table.size());
    } else if (windows) {
        const std::size_t header = 0x80, options = header + 24, options_size = 112 + 128;
        const HeaderSection sections[] = {{".text", "", 4096, size, 0x60000020, 0}, {".rdata", "", strings_at, p.bytes.size() - strings_at, 0x40000040, 0}};
        for (const auto& [at, value, bytes] : {std::tuple{std::size_t{0}, std::uint64_t{0x5A4D}, 2}, {0x3C, header, 4}, {header, 0x00004550, 4}, {header + 4, 0x8664, 2}, {header + 6, std::size(sections), 2}, {header + 20, options_size, 2}, {options, 0x20B, 2}, {options + 24, base, 8}, {options + 56, p.bytes.size() + 0x1000, 4}, {options + 112, exports, 4}, {options + 112 + 24, table_at + 8, 4}, {options + 112 + 28, exceptions * 12, 4}})
            put(p.bytes, at, value, bytes);
        std::size_t at = options + options_size;
        for (const HeaderSection& s : sections) {
            for (std::size_t k = 0; s.name[k] != 0; ++k)
                put(p.bytes, at + k, static_cast<std::uint8_t>(s.name[k]), 1);
            for (const auto& [field, value] : {std::pair{8, s.size}, {12, s.at}, {16, s.size}, {20, s.at}, {36, s.flags}})
                put(p.bytes, at + static_cast<std::size_t>(field), value, 4);
            at += 40;
        }
        p.header = at;
    } else {
        const HeaderSection sections[] = {{"", "", 0, 0, 0, 0}, {".text", "", 4096, size, 6, 0}, {".plt", "", stubs_at, stubs * stub, 6, stub}, {".rodata", "", strings_at, strings.size(), 2, 0}, {".eh_frame_hdr", "", table_at, table.size(), 2, 0}, {".eh_frame", "", t.index, t.index_size, 2, 0}, {".gcc_except_table", "", t.sites, t.sites_size, 2, 0}, {".shstrtab", "", 0, 0, 0, 0}};
        add_elf_headers(p, sections, base, wide ? 62 : 3, wide);
    }
    return p;
}

// A program with `classes` tables of functions, each like that of an earlier
// one but for a few, and what else names functions: a table of symbols in ELF
// files, distances in the read-only part of Mach-O files. `numbers` lie among
// the tables. `addresses`: how many functions are named.
struct AddressedProgram {
    Bytes bytes;
    std::size_t addresses = 0;
};
AddressedProgram addressed_program(HintedProgram p, HintedFormat format, bool arm, std::size_t classes, std::uint32_t seed, const std::vector<std::uint32_t>& numbers = {})
{
    std::mt19937 rng(seed);
    AddressedProgram a;
    const std::uint32_t unit = arm ? 4 : 1;
    const bool elf = format != HintedFormat::kMachO, wide = format != HintedFormat::kElf32;
    const auto function = [&](std::size_t i) { return p.starts[i % p.starts.size()] * unit; };
    p.bytes.resize((p.bytes.size() + 7) / 8 * 8);
    const std::size_t data = p.bytes.size();
    const auto number = [&](std::uint64_t v) { append(p.bytes, v, wide ? 8 : 4); };
    std::vector<std::vector<std::uint32_t>> tables;
    std::size_t next = 0;
    for (std::size_t c = 0; c < classes; ++c) {
        std::vector<std::uint32_t> t;
        if (c != 0)
            t = tables[rng() % c];
        for (std::uint32_t& f : t)
            if (rng() % 5 == 0)
                f = function(next++);
        for (std::uint32_t more = 1 + rng() % 4; more > 0; --more)
            t.push_back(function(next++));
        number(0);
        number(c < numbers.size() ? numbers[c] : 2 * c);
        for (const std::uint32_t f : t) {
            // Of a Mach-O file, with how far the next such place is.
            const std::uint64_t link = elf ? 0 : 2 + rng() % 9;
            number(link << 51 | f);
        }
        a.addresses += t.size();
        tables.push_back(t);
    }
    if (elf && classes != 0) {
        // Symbols of every second function, and the headers with a section for them.
        p.bytes.resize((p.bytes.size() + 7) / 8 * 8);
        const std::size_t symbols = p.bytes.size();
        for (std::size_t i = 0; i + 1 < p.starts.size(); i += 2) {
            const std::uint32_t size = (p.starts[i + 1] - p.starts[i]) * unit;
            append(p.bytes, 7 * i, 4);
            if (wide)
                append(p.bytes, 0x10012, 4);
            number(function(i));
            number(size);
            if (!wide)
                append(p.bytes, 0x10012, 4);
            ++a.addresses;
        }
        const std::size_t size = p.bytes.size() - symbols, entry = wide ? 64 : 40, count = p.bytes[wide ? 0x3C : 0x30], headers = p.bytes.size();
        const std::size_t old = flz::detail::code_detail::load_le(p.bytes.data() + (wide ? 0x28 : 0x20));
        const Bytes copy(p.bytes.begin() + static_cast<std::ptrdiff_t>(old), p.bytes.begin() + static_cast<std::ptrdiff_t>(old + entry * count));
        p.bytes.insert(p.bytes.end(), copy.begin(), copy.end());
        p.bytes.resize(p.bytes.size() + entry);
        const std::size_t section = headers + entry * count;
        put(p.bytes, section + 4, 2, 4);
        put(p.bytes, section + (wide ? 0x18 : 0x10), symbols, 4);
        put(p.bytes, section + (wide ? 0x20 : 0x14), size, 4);
        put(p.bytes, wide ? 0x28 : 0x20, headers, 4);
        put(p.bytes, wide ? 0x3C : 0x30, count + 1, 2);
    } else if (!elf) {
        // The tables are a segment of their own, and distances lie behind the headers.
        const std::size_t size = p.bytes.size() - data;
        for (const auto& [at, value, bytes] : {std::tuple{std::size_t{0}, std::uint64_t{0x19}, 4}, {4, 72, 4}, {24, 0x100000000 + data, 8}, {32, size, 8}, {40, data, 8}, {48, size, 8}})
            put(p.bytes, p.header + at, value, bytes);
        for (std::size_t i = 0; const char c : std::string("__DATA"))
            put(p.bytes, p.header + 8 + i++, static_cast<std::uint8_t>(c), 1);
        put(p.bytes, 16, p.bytes[16] + 1u, 4);
        put(p.bytes, 20, flz::detail::code_detail::load_le(p.bytes.data() + 20) + 72, 4);
        for (std::size_t at = (p.header + 72 + 15) / 16 * 16; classes != 0 && at + 12 <= 4096; at += 12) {
            put(p.bytes, at, at, 4);
            put(p.bytes, at + 8, function(next) - static_cast<std::uint32_t>(at + 8), 4);
            next += 1 + rng() % 2;
            ++a.addresses;
        }
    }
    a.bytes = std::move(p.bytes);
    return a;
}

// The addresses of functions in the data of programs (address_coding.hpp):
// found, taken out and put back exactly, the marks in their places different
// from all that stands there; few of them are left alone; and damaged codes.
void test_address_coding()
{
    namespace d = flz::detail;
    std::mt19937 rng(107);
    const auto without_code = [](Bytes bytes) {
        for (const auto& sections : d::find_code_sections(bytes, d::find_programs(bytes)))
            for (const d::CodeSection& s : sections)
                std::fill_n(bytes.begin() + static_cast<std::ptrdiff_t>(s.offset), s.size, std::uint8_t{0});
        return bytes;
    };
    const auto value = [](const Bytes& b, std::size_t at) { return d::code_detail::load_le(b.data() + at); };
    struct Kind {
        HintedFormat format;
        bool arm;
    };
    const auto program_of = [](const Kind& k, std::uint32_t seed) { return k.arm ? hinted_program(k.format == HintedFormat::kElf, 500, seed) : hinted_x86_program(k.format, 500, seed); };
    for (const Kind& k : {Kind{HintedFormat::kElf, true}, Kind{HintedFormat::kMachO, true}, Kind{HintedFormat::kElf, false}, Kind{HintedFormat::kElf32, false}, Kind{HintedFormat::kMachO, false}}) {
        const AddressedProgram program = addressed_program(program_of(k, 21), k.format, k.arm, 90, 22);
        const Bytes rest = without_code(program.bytes);
        const std::vector<d::CodeHints> hints = d::find_code_hints(rest);
        CHECK(hints.size() == 1);
        Bytes marked = rest;
        d::AddressTable table;
        const std::size_t count = d::take_addresses(marked, hints, table);
        CHECK(count >= program.addresses && count < program.addresses + program.addresses / 8);
        CHECK(table.code.size() * 2 < count);
        std::size_t marks = 0;
        for (std::size_t at = 0; at + 4 <= marked.size(); at += 4)
            marks += value(marked, at) == table.marks[0] || value(marked, at) == table.marks[1] ? 1 : 0;
        CHECK(marks == count);
        CHECK(d::same_code_places(hints, d::find_code_hints(marked)));
        Bytes back = marked;
        CHECK(d::restore_addresses(table.code, table.marks, d::find_code_hints(marked), back) && back == rest);
        // Codes that are damaged or cut short, and marks where none was.
        for (int trial = 0; trial < 60; ++trial) {
            Bytes code = table.code, bad = marked;
            if (trial % 3 == 0)
                code.resize(rng() % code.size());
            else
                code[rng() % code.size()] ^= static_cast<std::uint8_t>(1u << rng() % 8);
            for (int n = 0; trial % 4 == 0 && n < 50; ++n) {
                const std::size_t at = rng() % (bad.size() / 4) * 4;
                put(bad, at, table.marks[rng() % 2], 4);
            }
            (void)d::restore_addresses(code, table.marks, d::find_code_hints(bad), bad);
            CHECK(bad.size() == marked.size());
        }
        // The first numbers tried for marks stand in the tables.
        const AddressedProgram taken = addressed_program(program_of(k, 21), k.format, k.arm, 90, 22, {0x01010101, 0x01010102, 0x01010104});
        marked = without_code(taken.bytes);
        CHECK(d::take_addresses(marked, d::find_code_hints(marked), table) == count);
        CHECK(table.marks[0] == 0x01010103 && table.marks[1] == 0x01010105);
        CHECK(flz::decompress(flz::compress(taken.bytes, {.level = flz::kMaxLevel, .context_model = true})) == taken.bytes);
        // All of them stand there.
        std::vector<std::uint32_t> all;
        for (std::uint32_t v = 0; v < 256; ++v)
            all.push_back(0x01010100 + v);
        const Bytes full = without_code(addressed_program(program_of(k, 21), k.format, k.arm, 256, 22, all).bytes);
        marked = full;
        CHECK(d::take_addresses(marked, d::find_code_hints(marked), table) == 0 && table.empty() && marked == full);
        // Few addresses.
        const Bytes few = without_code(addressed_program(program_of(k, 21), k.format, k.arm, 0, 22).bytes);
        marked = few;
        CHECK(d::take_addresses(marked, d::find_code_hints(marked), table) == 0 && table.empty() && marked == few);
        // Whole programs, one alone and two in one input, at every pace that has time for it.
        Bytes two = program.bytes;
        two.resize((two.size() + 15) / 16 * 16);
        two.insert(two.end(), taken.bytes.begin(), taken.bytes.end());
        flz::CompressOptions narrow, unhurried;
        narrow.context_model = true;
        narrow.level = flz::kMaxLevel;
        unhurried.byte_codes = unhurried.xz_speed = true;
        unhurried.time_allowed = flz::kNoTimeLimit;
        for (const Bytes* input : std::initializer_list<const Bytes*>{&program.bytes, &two})
            for (const flz::CompressOptions& o : {narrow, unhurried}) {
                const Bytes packed = flz::compress(*input, o);
                CHECK(flz::decompress(packed) == *input);
                CHECK(flz::describe(packed).find(", function addresses") != std::string::npos);
            }
    }
}

// What the headers of programs say of their code (code_hints.hpp): read as
// they were written, inside the input whatever they say, and the same from
// the packed input, also where a header lies in the code that is taken out.
void test_code_hints()
{
    namespace d = flz::detail;
    std::mt19937 rng(103);
    flz::CompressOptions narrow, wide;
    narrow.context_model = true;
    narrow.level = flz::kMaxLevel;
    wide.byte_codes = wide.xz_speed = true;
    wide.time_allowed = flz::kNoTimeLimit;
    const auto check = [&](const Bytes& input, const char* holds = "Arm code (") {
        for (const flz::CompressOptions& o : {narrow, wide}) {
            const Bytes packed = flz::compress(input, o);
            CHECK(flz::decompress(packed) == input);
            CHECK(flz::describe(packed).find(holds) != std::string::npos);
        }
    };
    const HintedProgram programs[] = {hinted_program(false, 900, 1),
                                      hinted_program(true, 900, 2),
                                      hinted_x86_program(HintedFormat::kMachO, 900, 3),
                                      hinted_x86_program(HintedFormat::kElf, 900, 4),
                                      hinted_x86_program(HintedFormat::kElf32, 900, 5),
                                      hinted_x86_program(HintedFormat::kWindows, 900, 6)};
    for (const HintedProgram& p : programs) {
        const bool objects = &p == &programs[0];
        const d::Machine machine = &p < &programs[2] ? d::Machine::kArm : &p == &programs[4] ? d::Machine::kX86 : d::Machine::kX86_64;
        const char* const holds = machine == d::Machine::kArm ? "Arm code (" : machine == d::Machine::kX86 ? "x86 code as instructions (" : "x86-64 code as instructions (";
        const std::vector<d::CodeHints> hints = d::find_code_hints(p.bytes);
        CHECK(hints.size() == 1 && hints[0].starts == p.starts && hints[0].literals.size() == (objects ? 2 : 1));
        if (hints.empty() || hints[0].literals.empty())
            continue;
        CHECK(hints[0].literals[0].bytes.data() == p.bytes.data() + p.strings && hints[0].literals[0].address == p.strings_address);
        CHECK(!objects || hints[0].literals.back().step == 32);
        CHECK(p.sites.size() > 400 && hints[0].sites == p.sites);
        CHECK(d::same_code_hints(hints, d::find_code_hints(p.bytes)));
        Bytes other = p.bytes;
        other[p.strings] ^= 1;
        CHECK(!d::same_code_hints(hints, d::find_code_hints(other)));
        std::vector<d::CodeHints> no_sites = hints;
        no_sites[0].sites.clear();
        CHECK(!d::same_code_hints(hints, no_sites));
        check(p.bytes, holds);
        {
            // The same code in a program that says nothing of it takes more.
            d::MachineCode m;
            m.sections = d::find_code_sections(p.bytes, d::find_programs(p.bytes))[static_cast<std::size_t>(machine)];
            m.bits = 14;
            Bytes code;
            for (const d::CodeSection& s : m.sections)
                code.insert(code.end(), p.bytes.begin() + static_cast<std::ptrdiff_t>(s.offset), p.bytes.begin() + static_cast<std::ptrdiff_t>(s.offset + s.size));
            const std::size_t size = d::encode_machine_code(machine, m, code, hints).size();
            CHECK(size * 10 < d::encode_machine_code(machine, m, code, {}).size() * 9);
            CHECK(size < d::encode_machine_code(machine, m, code, no_sites).size());
        }
        // Damaged tables for exceptions.
        for (int trial = 0; trial < 1000; ++trial) {
            Bytes bad = p.bytes;
            for (int k = 0; k < 1 + trial % 40; ++k) {
                const std::uint32_t at = rng(), v = rng();
                bad[p.tables + at % (p.tables_end - p.tables)] = static_cast<std::uint8_t>(v % 3 == 0 ? 0xFF : v >> 8);
            }
            if (trial % 5 == 0)
                bad.resize(p.tables + rng() % (bad.size() - p.tables));
            for (const d::CodeHints& h : d::find_code_hints(bad))
                CHECK(h.sites.size() <= bad.size() / 4 && std::adjacent_find(h.sites.begin(), h.sites.end(), std::greater_equal<>()) == h.sites.end());
            if (trial % 250 == 1)
                CHECK(flz::decompress(flz::compress(bad, narrow)) == bad);
        }
        // Damaged headers.
        for (int trial = 0; trial < 2000; ++trial) {
            Bytes bad = p.bytes;
            for (int k = 0; k < 4; ++k) {
                const std::size_t at = p.at_end && k % 2 == 0 ? bad.size() - 1 - rng() % 360 : 4 + rng() % (p.header - 4);
                bad[at] = static_cast<std::uint8_t>(rng() % 3 == 0 ? 0xFF : rng());
            }
            if (trial % 5 == 0)
                bad.resize(rng() % bad.size());
            for (const d::CodeHints& h : d::find_code_hints(bad)) {
                CHECK(h.range.end <= bad.size() && h.starts.size() <= bad.size() / 4 && std::adjacent_find(h.starts.begin(), h.starts.end(), std::greater_equal<>()) == h.starts.end());
                std::size_t total = 0;
                for (const d::LiteralSection& s : h.literals)
                    total += s.bytes.size();
                CHECK(total <= bad.size());
            }
            if (trial % 250 == 0 && bad.size() > 64)
                CHECK(flz::decompress(flz::compress(bad, narrow)) == bad);
        }
    }
    {
        // A compressed file before the strings was unpacked in its place: what
        // follows has moved, as far as the program is longer than it says.
        const HintedProgram& p = programs[0];
        const Bytes added(40000, 0x55);
        Bytes moved = p.bytes;
        moved.insert(moved.begin() + static_cast<std::ptrdiff_t>(p.strings), added.begin(), added.end());
        const std::vector<d::CodeHints> before = d::find_code_hints(p.bytes), after = d::find_code_hints(moved);
        CHECK(after.size() == 1 && after[0].starts == p.starts && after[0].literals.size() == 2 && after[0].sites == p.sites);
        CHECK(!after.empty() && std::ranges::equal(after[0].literals[0].bytes, before[0].literals[0].bytes));
        check(moved);
        // With more after it, how far is not known: only the stubs are.
        moved.insert(moved.end(), added.begin(), added.end());
        const std::vector<d::CodeHints> unknown = d::find_code_hints(moved);
        CHECK(unknown.size() == 1 && unknown[0].starts.size() == 60);
        check(moved);
        // A table that ends early, or leads out of the program.
        for (const std::uint8_t v : {std::uint8_t{0}, std::uint8_t{0xFF}}) {
            Bytes bad = p.bytes;
            bad[p.tables - 200] = bad[p.tables - 199] = v;
            const std::vector<d::CodeHints> hints = d::find_code_hints(bad);
            CHECK(hints.size() == 1 && hints[0].starts.size() == 60);
        }
    }
    {
        // Headers that call the whole file stubs of four bytes, 700 times.
        Bytes many(60000);
        const std::size_t count = 700;
        for (const auto& [at, value, bytes] : {std::tuple{0, std::uint64_t{0xFEEDFACF}, 4}, {4, 0x0100000C, 4}, {16, 1, 4}, {20, 72 + 80 * count, 4}, {32, 0x19, 4}, {36, 72 + 80 * count, 4}, {96, count, 4}})
            put(many, static_cast<std::size_t>(at), value, bytes);
        for (std::size_t i = 0; i < count; ++i) {
            const std::size_t s = 104 + 80 * i;
            put(many, s + 32, 0x100000000 + i * 0x100000, 8);
            put(many, s + 40, many.size() - 4, 8);
            put(many, s + 48, 4, 4);
            put(many, s + 64, i % 2 == 0 ? 8 : 2, 4);
            put(many, s + 72, 4, 4);
        }
        const std::vector<d::CodeHints> hints = d::find_code_hints(many);
        CHECK(hints.size() == 1 && hints[0].starts.size() == many.size() / 4 && hints[0].literals.size() == 32);
    }
    {
        // Two programs and an x86 one before them whose code holds its own
        // header. Without that code, what is found first is a file that spans
        // all the rest. The code is the same noise again and again, which is
        // smaller as it is, so it stays in the input.
        Bytes first;
        mach_o(first, 0, false, 60000, rng);
        const std::size_t code = 104;
        put(first, code + 40, 64000, 8);
        put(first, code + 48, 4, 4);
        Bytes noise(9000);
        for (std::uint8_t& v : noise)
            v = static_cast<std::uint8_t>(rng());
        for (std::size_t at = 400; at + noise.size() < 64000; at += noise.size())
            std::copy(noise.begin(), noise.end(), first.begin() + static_cast<std::ptrdiff_t>(at));
        put(first, 64100, 0x464C457F, 4);  // an ELF file of any length
        put(first, 64104, 0x0102, 2);
        put(first, 64100 + 0x20, 64, 8);
        put(first, 64100 + 0x36, 56, 2);
        put(first, 64100 + 0x38, 1, 2);
        put(first, 64100 + 64 + 32, 1u << 30, 8);
        Bytes input = first;
        for (const HintedProgram& p : std::span(programs).first(2))
            input.insert(input.end(), p.bytes.begin(), p.bytes.end());
        CHECK(d::find_code_hints(input).size() == 3);  // the first one's are strings
        Bytes without = input;
        std::fill(without.begin() + 4, without.begin() + 64004, std::uint8_t{0});
        CHECK(d::find_code_hints(without).empty());
        check(input);
        CHECK(flz::describe(flz::compress(input, narrow)).find("x86-64 code") == std::string::npos);
    }
    {
        // Programs of every kind in one input, one after another.
        Bytes input;
        for (const HintedProgram& p : programs)
            input.insert(input.end(), p.bytes.begin(), p.bytes.end());
        CHECK(d::find_code_hints(input).size() == std::size(programs));
        check(input, "Arm code (3), x86 code as instructions (2), x86-64 code as instructions (5) > ");
    }
}

// A program whose code, as its header has it, holds the header of another one
// that spans the programs behind it. That code repeats noise, so it is left in
// the input, and what the input says of the other programs changes with it:
// their code is coded again, by whatever version of the model the time is for.
void test_header_in_code()
{
    std::mt19937 rng(103);
    Bytes input, noise(3000);
    constexpr std::size_t kCode = 20000, kSection = 104;
    mach_o(input, 0, false, kCode - 4000, rng);
    put(input, kSection + 40, kCode, 8);
    put(input, kSection + 48, 4, 4);  // it begins in the header of its own file
    for (std::uint8_t& v : noise)
        v = static_cast<std::uint8_t>(rng());
    for (std::size_t at = 400; at + noise.size() < kCode; at += noise.size())
        std::copy(noise.begin(), noise.end(), input.begin() + static_cast<std::ptrdiff_t>(at));
    constexpr std::size_t kInner = kCode + 100;
    put(input, kInner, 0x464C457F, 4);  // an ELF file with one segment, as long as one can be
    put(input, kInner + 4, 0x0102, 2);
    put(input, kInner + 0x20, 64, 8);
    put(input, kInner + 0x36, 56, 2);
    put(input, kInner + 0x38, 1, 2);
    put(input, kInner + 64 + 32, 1u << 30, 8);
    for (const HintedProgram& p : {hinted_program(false, 900, 1), hinted_program(true, 900, 2)})
        input.insert(input.end(), p.bytes.begin(), p.bytes.end());
    // How often Arm's code alone was coded by the version that weighs candidates, the plain and the light one.
    std::array<int, 3> coded{};
    for (const std::uint32_t time : {20000u, 60000u})
        for (const std::uint64_t mib : {0u, 32u, 17u, 13u}) {
            flz::CompressOptions options;
            options.xz_speed = true;
            options.time_allowed = time;
            options.memory_allowed = mib << 20;
            const Bytes packed = flz::compress(input, options);
            CHECK(flz::decompress(packed) == input);
            if (region_kinds(packed, input.size()) != std::vector<flz::detail::CodeKind>{flz::detail::CodeKind::kMachineCode})
                continue;
            std::vector<flz::detail::CodeRegion> regions;
            flz::detail::ProgramTable table;
            std::size_t at = 9;
            CHECK(flz::detail::read_code_regions(packed, at, input.size(), regions) && flz::detail::read_program_table(packed, at, input.size(), false, table));
            const flz::detail::MachineCode& arm = table.machines[static_cast<std::size_t>(flz::detail::Machine::kArm)];
            if (!arm.sections.empty() && table.machines[static_cast<std::size_t>(flz::detail::Machine::kX86_64)].sections.empty())
                ++coded[arm.light ? 2 : arm.ranked ? 0 : 1];
        }
    CHECK(std::find(coded.begin(), coded.end(), 0) == coded.end());
}

// The weights that the models of Arm's instructions start from are what
// every archive made since was written with: they hold to their sum, name each
// set once, in order, and are in the range that teaching reads.
template <std::size_t kRows, std::size_t kPlaces, std::size_t kRow, std::size_t kWideRow, std::size_t kLastRow>
void check_lesson(const std::uint16_t (&sets)[kRows], const char (&weights)[kRows][kRow], const char (&last)[kPlaces][kLastRow], const char (&wide_weights)[kRows][kWideRow],
                  const char (&wide_last)[kPlaces][kLastRow], std::uint64_t expected)
{
    std::uint64_t sum = 0;
    const auto add = [&](const auto& rows) {
        for (const auto& row : rows) {
            CHECK(row[std::size(row) - 1] == 0);
            for (std::size_t i = 0; i + 1 < std::size(row); ++i) {
                CHECK(row[i] >= ' ' && row[i] <= '~');
                sum = (sum + static_cast<std::uint64_t>(row[i])) * 0x9E3779B97F4A7C15ULL;
            }
        }
    };
    for (std::size_t i = 0; i < kRows; ++i) {
        CHECK(i == 0 || sets[i - 1] < sets[i]);
        CHECK((i < kPlaces) == (sets[i] < 1024));
        sum = (sum + sets[i]) * 0x9E3779B97F4A7C15ULL;
    }
    add(weights);
    add(last);
    add(wide_weights);
    add(wide_last);
    if (sum != expected) {
        std::fprintf(stderr, "starting weights: the sum is %016llx\n", static_cast<unsigned long long>(sum));
        ++g_failures;
    }
}
void test_instruction_lesson()
{
    namespace arm = flz::detail::instruction_lesson;
    namespace x86 = flz::detail::x86_lesson;
    check_lesson(arm::kSets, arm::kWeights, arm::kLast, arm::kWideWeights, arm::kWideLast, 0x57a69c0095c1ddc2);
    check_lesson(x86::kSets, x86::kWeights, x86::kLast, x86::kWideWeights, x86::kWideLast, 0xb2730919f91bb4e8);
    // Those of the models that weigh candidates.
    namespace ranked_arm = flz::detail::ranked_instruction_lesson;
    namespace ranked_x86 = flz::detail::x86_ranked_lesson;
    check_lesson(ranked_arm::kSets, ranked_arm::kWeights, ranked_arm::kLast, ranked_arm::kWideWeights, ranked_arm::kWideLast, 0xfad6ec91653ba10f);
    check_lesson(ranked_x86::kSets, ranked_x86::kWeights, ranked_x86::kLast, ranked_x86::kWideWeights, ranked_x86::kWideLast, 0xfce40921e36ce8cc);
}

// `count` instructions of Intel's processors of which many are branches, of one
// byte or four, as far as arm64_branches has them, into instructions as well,
// some of which have as many prefixes as there may be.
Bytes x86_branches(std::size_t count, std::uint32_t seed)
{
    std::mt19937 rng(seed);
    Bytes b;
    for (std::size_t i = 0; i < count; ++i) {
        const std::uint32_t r = rng(), any = rng(), crowd = static_cast<std::uint32_t>(i % 4000);
        if (crowd == 0)
            b.resize(b.size() + 5, 0x90);
        std::uint32_t distance = 0;
        switch (r % 8) {
            case 0: distance = any % 3; break;
            case 1: distance = 0u - any % 100; break;
            case 2: distance = 11990 + any % 20; break;
            case 3: distance = any; break;
            default: distance = 1 + any % 127; break;
        }
        if (crowd < 600)  // all to about one place
            distance = 6 * (600 - crowd) + any % 9;
        const bool branches = crowd < 600 || (r >> 8 & 1) != 0;
        if (branches && (crowd < 600 || (r >> 9 & 1) != 0)) {
            append(b, 0x800F | (any >> 28 & 15) << 8, 2);  // Jcc, 4 bytes
            append(b, distance, 4);
        } else if (branches && (r >> 10 & 1) != 0) {
            append(b, 0xE9, 1);  // JMP, 4 bytes
            append(b, distance, 4);
        } else if (branches) {
            append(b, (r >> 11 & 1) != 0 ? 0xEB : 0x70 | (any >> 28 & 15), 1);  // JMP, Jcc, 1 byte
            append(b, distance, 1);
        } else if ((r >> 12 & 7) == 0) {
            b.resize(b.size() + 14, 0x66);  // prefixes
            append(b, 0x2484F7, 3);         // TEST [ESP + ...], ...
            append(b, any, 4);
            append(b, r, 4);
        } else {
            append(b, 0x5589, 2);  // MOV [EBP + ...], EDX
            append(b, any, 1);
        }
    }
    return b;
}

// The coder of Intel's instructions alone, in both modes: code like that of
// programs, branches, prefixes and opcodes of every kind, random bytes, zeros, and code
// cut off within an instruction. Damaged code unpacks to some bytes. `ranked`: as above.
void test_x86_coding(bool ranked)
{
    using namespace flz::detail::x86_detail;
    std::mt19937 rng(83);
    Bytes likely, any(18000), odd;
    x86_code(likely, 0, 18000, rng);
    for (std::uint8_t& v : any)
        v = static_cast<std::uint8_t>(rng());
    // Every opcode of one, two and three bytes under every prefix.
    for (const std::initializer_list<int>& prefix : {std::initializer_list<int>{}, {0x66}, {0xF2}, {0xF3}, {0x67}, {0xF0}, {0x64}, {0x48}, {0x4F}, {0x66, 0x41}, {0x66, 0x66, 0x48}})
        for (int map = 0; map < 7; ++map)
            for (int opcode = 0; opcode < 256; ++opcode) {
                for (const int v : prefix)
                    odd.push_back(static_cast<std::uint8_t>(v));
                static constexpr std::initializer_list<int> kMaps[] = {{}, {0x0F}, {0x0F, 0x38}, {0x0F, 0x3A}, {0xC5, 0xF8}, {0xC4, 0xE2, 0x7D}, {0x62, 0xF1, 0x7C, 0x48}};
                for (const int v : kMaps[map])
                    odd.push_back(static_cast<std::uint8_t>(v));
                append(odd, static_cast<std::uint64_t>(opcode), 1);
                const int more = static_cast<int>(rng() % 5);
                append(odd, rng(), more);
            }
    std::vector<Bytes> inputs{likely, any, odd, x86_branches(9000, 7), Bytes(16000, 0), Bytes(1, 0x48), Bytes()};
    for (std::size_t cut = 1; cut < 20; ++cut)
        inputs.emplace_back(likely.begin() + 100, likely.begin() + 100 + static_cast<std::ptrdiff_t>(cut));
    Bytes strings(20000);
    for (std::uint8_t& v : strings)
        v = static_cast<std::uint8_t>(rng() % 9 == 0 ? 0 : 'a');
    std::vector<std::uint32_t> starts;
    for (std::uint32_t i = 0, at = 0x400F00; i < 900; ++i)
        starts.push_back(at += 1 + rng() % 90);
    const std::vector<flz::detail::CallSite> throwing = any_call_sites(0x400F00, 4000, rng);
    // `known`: with constants, starts of functions and call sites.
    const auto check = [&]<FieldSettings kSettings>(std::integral_constant<FieldSettings, kSettings>, const Bytes& input, bool known) {
        for (const bool wide : {false, true}) {
            const int bits = input.size() > 15000 ? 14 : 10;
            const auto run = [&]<bool kDecode>(std::bool_constant<kDecode>, Bytes& code, Bytes* out, std::span<const std::uint8_t> packed) {
                const auto model = std::make_unique<FieldModel<kDecode, kSettings>>(bits, out, packed);
                flz::detail::program_detail::teach(*model);
                const std::size_t part = code.size() / 3;
                flz::detail::LiteralOrder literals = known ? flz::detail::LiteralOrder({{0x401200, strings, 0}, {0x140002000, strings, 32}}) : flz::detail::LiteralOrder();
                const std::span<const std::uint32_t> functions(starts.data(), known ? starts.size() : 0);
                flz::detail::CallSites calls{std::span(throwing).first(known ? throwing.size() : 0)};
                const auto sections = [&](auto coder) {
                    coder->section(std::span(code).first(part), 0x401000, literals, functions, calls);
                    coder->section(std::span(code).subspan(part), 0x140001003, literals, functions, calls);
                };
                if (wide)
                    sections(std::make_unique<X86Coder<kDecode, true, kSettings>>(*model, code.size()));
                else
                    sections(std::make_unique<X86Coder<kDecode, false, kSettings>>(*model, code.size()));
                if constexpr (!kDecode)
                    model->finish();
            };
            Bytes packed, from = input, back(input.size());
            run(std::false_type{}, from, &packed, {});
            CHECK(from == input);
            run(std::true_type{}, back, nullptr, packed);
            CHECK(back == input);
            CHECK(packed.size() <= input.size() + input.size() / 50 + 500);  // what learning costs, where nothing can be told ahead
            for (int trial = 0; trial < 3; ++trial) {
                packed[rng() % packed.size()] ^= static_cast<std::uint8_t>(1u << rng() % 8);
                run(std::true_type{}, back, nullptr, trial == 2 ? std::span<const std::uint8_t>(packed).first(packed.size() / 2) : std::span<const std::uint8_t>(packed));
            }
        }
    };
    for (const Bytes& input : inputs) {
        for (const bool known : {false, true}) {
            if (ranked) {
                check(std::integral_constant<FieldSettings, kRankedX86Settings>{}, input, known);
                check(std::integral_constant<FieldSettings, kWideRankedX86Settings>{}, input, known);
            } else {
                check(std::integral_constant<FieldSettings, kX86Settings>{}, input, known);
                check(std::integral_constant<FieldSettings, kWideX86Settings>{}, input, known);
            }
        }
        if (ranked)
            continue;
        check(std::integral_constant<FieldSettings, kFirstX86Settings>{}, input, false);
        check(std::integral_constant<FieldSettings, kFirstWideX86Settings>{}, input, false);
    }
}

// The size of the 64-bit code `code` at 0x100004000, coded by the model with
// these settings, in a program with the constants `literals` whose functions
// start at `starts` and may throw at `sites`.
template <flz::detail::field_detail::FieldSettings kSettings>
int x86_size(std::integral_constant<flz::detail::field_detail::FieldSettings, kSettings>, Bytes code, const std::vector<flz::detail::LiteralSection>& literals = {},
             const std::vector<std::uint32_t>& starts = {}, const std::vector<flz::detail::CallSite>& sites = {})
{
    using namespace flz::detail::x86_detail;
    Bytes out;
    const auto model = std::make_unique<FieldModel<false, kSettings>>(14, &out, std::span<const std::uint8_t>{});
    flz::detail::program_detail::teach(*model);
    flz::detail::LiteralOrder order(literals);
    flz::detail::CallSites calls(sites);
    std::make_unique<X86Coder<false, true, kSettings>>(*model, code.size())->section(code, 0x100004000, order, starts, calls);
    model->finish();
    return static_cast<int>(out.size());
}

// Programs with the tables that find a symbol by its name (name_tables.hpp),
// built here the way linkers do. The program of hinted_program gets a table
// of symbols, their names, and what finds them.
enum class NamedFormat { kElf, kElf32, kMachO, kWindows };
// How the tree of a Mach-O file is laid out, by the number of flz::detail::TreeLayout.
enum class TreeOrder { kChildrenFirst = 1, kByAddress, kAsMade, kBySorting };
// What else a Mach-O file has.
enum class NamedExtra {
    kNothing,
    kSameAddresses,  // several names for one address, in the tree in another order than in the table of symbols
    kKinds,          // variables of a thread, numbers that are no addresses, the name of the header
    kOthers,         // names that another library has
    kOthersSpelled,  // and the tree says again what they are called there
    kStripped,       // the table of symbols without the names of the tree
    kOlder           // a tree of two names over the start of the tree of all, which are gone from the table of symbols
};
struct NamedProgram {
    Bytes bytes;
    std::vector<std::pair<std::size_t, std::size_t>> tables;  // left out: where each begins, and its size
    std::size_t kept_tree = 0;                                // where the tree begins that stays, or 0
    std::size_t symbols = 0, names = 0;                       // where these tables begin
};
// Names of functions in families, some the beginning of others.
std::vector<std::string> symbol_names(std::size_t count, std::mt19937& rng)
{
    static constexpr const char* kFamilies[] = {"_archive", "_buffer", "_buffered", "_colour", "_decode", "_draw", "_stream", "_string"};
    static constexpr const char* kActions[] = {"_open", "_open_file", "_read", "_read_all", "_close", "_size", "_set", "_reset", ""};
    std::vector<std::string> out;
    std::unordered_set<std::string> seen;
    while (out.size() < count) {
        std::string n = kFamilies[rng() % 8];
        n += kActions[rng() % 9];
        if (rng() % 4 != 0)
            n += std::to_string(rng() % 400);
        if (seen.insert(n).second)
            out.push_back(n);
    }
    return out;
}
// The tree of the names, written from its description: each node a list of
// strings and nodes, and the order in which the nodes lie in the file.
struct TreeName {
    std::string name;
    std::uint64_t address = 0;
    Bytes ends;  // what the tree says of it
};
Bytes tree_of_names(std::vector<TreeName> names, TreeOrder order)
{
    struct Node {
        std::vector<std::pair<std::string, std::size_t>> children;
        Bytes ends;
        std::size_t place = 0;
    };
    std::vector<Node> nodes(1);
    if (order == TreeOrder::kChildrenFirst)
        std::sort(names.begin(), names.end(), [](const TreeName& x, const TreeName& y) { return x.name < y.name; });
    else if (order == TreeOrder::kByAddress)
        std::stable_sort(names.begin(), names.end(), [](const TreeName& x, const TreeName& y) { return x.address < y.address; });
    // Sorts the names from `begin` to `end`, which are the same up to the
    // letter `at`; the node above them has the first `above` letters. The
    // smaller ones go to the front and the larger ones to the back by swaps.
    const std::function<void(std::size_t, std::size_t, std::size_t, std::size_t, std::size_t)> sort_letters = [&](std::size_t begin, std::size_t end, std::size_t above, std::size_t at, std::size_t node) {
        if (begin == end)
            return;
        const auto letter = [&](std::size_t i) { return at < names[i].name.size() ? names[i].name[at] : '\0'; };
        const char middle = letter(begin + (end - begin) / 2);
        std::size_t low = begin, high = end, i = begin;
        while (i < high) {
            if (letter(i) < middle)
                std::swap(names[low++], names[i++]);
            else if (letter(i) > middle)
                std::swap(names[--high], names[i]);
            else
                ++i;
        }
        const bool ends = middle == '\0', parts = high - low < end - begin;
        if (above != at && (ends || parts)) {
            nodes[node].children.emplace_back(names[low].name.substr(above, at - above), nodes.size());
            node = nodes.size();
            above = at;
            nodes.push_back({});
        }
        if (ends)
            nodes[node].ends = names[low].ends;
        sort_letters(begin, low, above, at, node);
        sort_letters(high, end, above, at, node);
        if (!ends)
            sort_letters(low, high, above, at + 1, node);
    };
    if (order == TreeOrder::kBySorting)
        sort_letters(0, names.size(), 0, 0, 0);
    for (const TreeName& name : names) {
        if (order == TreeOrder::kBySorting)
            break;
        std::string rest = name.name;
        std::size_t on = 0;
        for (bool found = true; found;) {
            found = false;
            // The first child whose string is empty or begins like the rest of
            // the name; what differs in it gets a node of its own.
            for (auto& [part, child] : nodes[on].children) {
                std::size_t same = 0;
                while (same < rest.size() && same < part.size() && rest[same] == part[same])
                    ++same;
                if (same == 0 && !part.empty())
                    continue;
                if (same < part.size()) {
                    const std::size_t old = child;
                    const std::string end = part.substr(same);
                    part = part.substr(0, same);
                    child = nodes.size();
                    on = child;
                    nodes.push_back({{{end, old}}, {}, 0});
                } else {
                    on = child;
                }
                rest = rest.substr(same);
                found = true;
                break;
            }
        }
        nodes[on].children.emplace_back(rest, nodes.size());
        nodes.push_back({{}, name.ends, 0});
    }
    // The nodes along a name: the first child whose string the rest of it begins with.
    const auto way = [&](std::string rest) {
        std::vector<std::size_t> on{0};
        for (bool found = true; found;) {
            found = false;
            for (const auto& [part, child] : nodes[on.back()].children)
                if (rest.compare(0, part.size(), part) == 0) {
                    rest = rest.substr(part.size());
                    on.push_back(child);
                    found = true;
                    break;
                }
        }
        return on;
    };
    std::vector<std::size_t> list;
    if (order == TreeOrder::kChildrenFirst) {
        const std::function<void(std::size_t)> visit = [&](std::size_t n) {
            for (const auto& child : nodes[n].children)
                visit(child.second);
            if (n != 0)
                list.push_back(n);
        };
        visit(0);
    } else if (order == TreeOrder::kByAddress) {
        std::vector<bool> seen(nodes.size());
        for (const auto& name : names)
            for (const std::size_t n : way(name.name))
                if (!seen[n]) {
                    seen[n] = true;
                    list.push_back(n);
                }
    } else {
        for (std::size_t n = 0; n < nodes.size(); ++n)
            list.push_back(n);
    }
    const auto write = [&](const Node& n) {
        Bytes out{static_cast<std::uint8_t>(n.ends.size())};
        out.insert(out.end(), n.ends.begin(), n.ends.end());
        out.push_back(static_cast<std::uint8_t>(n.children.size()));
        for (const auto& [part, child] : n.children) {
            out.insert(out.end(), part.begin(), part.end());
            out.push_back(0);
            append_leb(out, nodes[child].place);
        }
        return out;
    };
    // The root before the nodes that follow their children has 5 bytes for every place.
    std::size_t first = 0;
    if (order == TreeOrder::kChildrenFirst)
        for (const auto& child : nodes[0].children)
            first += child.first.size() + 6;
    first += first != 0 ? 2 : 0;
    Bytes out;
    for (std::size_t size = ~std::size_t{0}; size != out.size();) {
        size = out.size();
        out.assign(first, 0);
        for (const std::size_t n : list) {
            nodes[n].place = out.size();
            const Bytes b = write(nodes[n]);
            out.insert(out.end(), b.begin(), b.end());
        }
    }
    if (first != 0) {
        const Bytes root = write(nodes[0]);
        std::copy(root.begin(), root.end(), out.begin());
    }
    return out;
}
NamedProgram named_program(NamedFormat format, TreeOrder order, std::size_t count, std::uint32_t seed, NamedExtra extra = NamedExtra::kNothing)
{
    std::mt19937 rng(seed);
    const bool elf = format == NamedFormat::kElf || format == NamedFormat::kElf32, mach_o = format == NamedFormat::kMachO, wide = format != NamedFormat::kElf32;
    NamedProgram p;
    const std::vector<std::string> names = symbol_names(count, rng);
    const auto aligned = [&] { p.bytes.resize((p.bytes.size() + 7) / 8 * 8); };
    Bytes strings{0};
    const auto add = [&](const std::string& n) {
        const std::size_t at = strings.size();
        strings.insert(strings.end(), n.begin(), n.end());
        strings.push_back(0);
        return at;
    };
    if (mach_o) {
        HintedProgram h = hinted_program(false, 400, seed);
        p.bytes = h.bytes;
        // Two that no other library sees, then the others by name, and those of other libraries.
        std::vector<std::string> sorted = names;
        std::sort(sorted.begin(), sorted.end());
        if (order == TreeOrder::kBySorting)
            shuffle(sorted, rng);
        const bool gone = extra == NamedExtra::kStripped || extra == NamedExtra::kOlder, others = extra == NamedExtra::kOthers || extra == NamedExtra::kOthersSpelled;
        if (extra == NamedExtra::kKinds)
            sorted.insert(sorted.begin(), "__mh_execute_header");
        std::vector<TreeName> outside;
        Bytes symbols, imports, import_names{0};
        const auto symbol = [&](std::size_t name, std::uint32_t type, std::uint32_t section, std::uint32_t note, std::uint64_t address) {
            append(symbols, name, 4);
            append(symbols, type | section << 8 | note << 16, 4);
            append(symbols, address, 8);
        };
        strings = {' ', 0};
        for (const char* own : {"_local_a", "_local_b"})
            symbol(add(own), 0x0E, 1, 0, 0x100001000);
        std::vector<std::uint32_t> starts(h.starts.begin(), h.starts.end());
        for (std::size_t i = starts.size(); i > 1; --i)
            std::swap(starts[i - 1], starts[rng() % i]);
        constexpr std::uint64_t kBase = 0x100000000;
        constexpr std::uint32_t kThreadSection = 7;
        const auto put_name = [&](const std::string& n, std::uint32_t type, std::uint32_t section, std::uint32_t note, std::uint64_t address, std::uint32_t flags) {
            if (!gone)
                symbol(add(n), type, section, note, address);
            TreeName& t = outside.emplace_back(TreeName{n, address - kBase, {static_cast<std::uint8_t>(flags | (note != 0 ? 4 : 0))}});
            append_leb(t.ends, t.address);
        };
        std::vector<std::pair<std::string, std::uint32_t>> undefined;
        for (std::size_t i = 0; i < sorted.size(); ++i) {
            const std::size_t which = extra == NamedExtra::kSameAddresses ? i % 90 : i;
            const std::uint64_t address = std::uint64_t{starts[which % starts.size()]} * 4 + 4 * (which / starts.size());
            const std::uint32_t note = rng() % 16 == 0 ? 0x80 : 0;
            if (extra == NamedExtra::kKinds && i == 0) {
                put_name(sorted[i], 0x03, 0, 0, kBase, 0);
            } else if (extra == NamedExtra::kKinds && i % 50 == 3) {
                put_name(sorted[i], 0x0F, kThreadSection, note, address, 1);
            } else if (extra == NamedExtra::kKinds && i % 50 == 7) {
                put_name(sorted[i], 0x03, 0, note, kBase + i, 2);
            } else if (others && i % 9 == 4) {
                const auto library = static_cast<std::uint32_t>(1 + i % 3);
                symbol(add(sorted[i]), 0x0B, 0, 0, 0);
                undefined.emplace_back(sorted[i], library << 8 | note);
                TreeName& t = outside.emplace_back(TreeName{sorted[i], 0, {static_cast<std::uint8_t>(note != 0 ? 12 : 8), static_cast<std::uint8_t>(library)}});
                if (extra == NamedExtra::kOthersSpelled)
                    t.ends.insert(t.ends.end(), sorted[i].begin(), sorted[i].end());
                t.ends.push_back(0);
            } else {
                put_name(sorted[i], 0x0F, 1, note, address, 0);
            }
        }
        for (const auto& [n, note] : undefined)
            symbol(add(n), 0x01, 0, note, 0);
        if (extra == NamedExtra::kSameAddresses)
            shuffle(outside, rng);
        for (std::size_t i = 0; i < 40; ++i) {
            const std::string n = "_system_call_" + std::to_string(i * i);
            symbol(add(n), 0x01, 0, 0x100, 0);
            append(imports, 1 | import_names.size() << 9, 4);
            import_names.insert(import_names.end(), n.begin(), n.end());
            import_names.push_back(0);
        }
        Bytes tree = tree_of_names(outside, order);
        if (extra == NamedExtra::kOlder) {
            const Bytes small = tree_of_names({{"__mh_execute_header", 0, {0, 0}}, {"_main", 4096, {0, 0x80, 0x20}}}, order);
            std::copy(small.begin(), small.end(), tree.begin());
        }
        std::size_t command = h.header;
        const auto part = [&](const Bytes& b) {
            aligned();
            const std::size_t at = p.bytes.size();
            p.bytes.insert(p.bytes.end(), b.begin(), b.end());
            return at;
        };
        const auto load = [&](std::initializer_list<std::size_t> words) {
            for (const std::size_t w : words)
                put(p.bytes, command, w, 4), command += 4;
        };
        Bytes fixups;
        for (const std::size_t w : {std::size_t{0}, std::size_t{32}, std::size_t{32}, 32 + imports.size(), imports.size() / 4, std::size_t{1}, std::size_t{0}, std::size_t{0}})
            append(fixups, w, 4);
        fixups.insert(fixups.end(), imports.begin(), imports.end());
        fixups.insert(fixups.end(), import_names.begin(), import_names.end());
        const std::size_t fixups_at = part(fixups);
        load({0x80000034, 16, fixups_at, fixups.size()});
        const std::size_t tree_at = part(tree);
        aligned();
        load({0x80000033, 16, tree_at, p.bytes.size() - tree_at});
        if (gone)
            p.kept_tree = tree_at;
        else
            p.tables.emplace_back(tree_at, p.bytes.size() - tree_at);
        p.symbols = part(symbols);
        p.names = part(strings);
        load({2, 24, p.symbols, symbols.size() / 16, p.names, strings.size()});
        std::size_t commands = 5;
        if (extra == NamedExtra::kKinds) {
            // One more segment, with a section for the variables of a thread.
            constexpr std::size_t kSegment = 72, kSection = 80;
            const std::string segment = "__DATA", section = "__thread_vars";
            put(p.bytes, command, 0x19, 4);
            put(p.bytes, command + 4, kSegment + kSection, 4);
            put(p.bytes, command + 64, 1, 4);
            std::copy(segment.begin(), segment.end(), p.bytes.begin() + static_cast<std::ptrdiff_t>(command + 8));
            std::copy(section.begin(), section.end(), p.bytes.begin() + static_cast<std::ptrdiff_t>(command + kSegment));
            std::copy(segment.begin(), segment.end(), p.bytes.begin() + static_cast<std::ptrdiff_t>(command + kSegment + 16));
            put(p.bytes, command + kSegment + 64, 0x13, 4);
            command += kSegment + kSection;
            ++commands;
        }
        put(p.bytes, 16, commands, 4);
        put(p.bytes, 20, command - 32, 4);
        return p;
    }
    if (elf) {
        const HintedProgram h = wide ? hinted_program(true, 400, seed) : hinted_x86_program(HintedFormat::kElf32, 900, seed);
        p.bytes = h.bytes;
        const std::uint32_t buckets = static_cast<std::uint32_t>(count / 3 + 1), words = 64, shift = 6, word = wide ? 64 : 32;
        const auto hash = [](const std::string& n) {
            std::uint32_t v = 5381;
            for (const char c : n)
                v = (v << 5) + v + static_cast<std::uint8_t>(c);
            return v;
        };
        // The names in another order than the symbols, which are sorted by buckets behind those of other libraries.
        std::vector<std::pair<std::string, std::size_t>> all;
        for (std::size_t i = 0; i < 30; ++i)
            all.emplace_back("system_call_" + std::to_string(i * i), 0);
        for (auto& s : all)
            s.second = add(s.first);
        const std::size_t first = all.size() + 1;
        std::vector<std::pair<std::string, std::size_t>> own;
        for (const std::string& n : names)
            own.emplace_back(n, add(n));
        add("library.so.1");  // no symbol
        std::stable_sort(own.begin(), own.end(), [&](const auto& x, const auto& y) { return hash(x.first) % buckets < hash(y.first) % buckets; });
        // One whose name is the end of another.
        const std::size_t inside = own.size() / 2;
        const std::string shorter = own[inside].first.substr(3);
        std::size_t to = 0;
        while (to < own.size() && hash(own[to].first) % buckets <= hash(shorter) % buckets)
            ++to;
        own.insert(own.begin() + static_cast<std::ptrdiff_t>(to), {shorter, own[inside].second + 3});
        all.insert(all.end(), own.begin(), own.end());
        Bytes symbols(wide ? 24 : 16);
        for (std::size_t i = 0; i < all.size(); ++i) {
            const std::uint64_t address = i + 1 < first ? 0 : std::uint64_t{h.starts[i % h.starts.size()]} * (wide ? 4 : 1), section = i + 1 < first ? 0 : 1, size = 16 + rng() % 90;
            append(symbols, all[i].second, 4);
            if (wide) {
                append(symbols, 0x12 | section << 16, 4);
                append(symbols, address, 8);
                append(symbols, size, 8);
            } else {
                append(symbols, address, 4);
                append(symbols, size, 4);
                append(symbols, 0x12 | section << 16, 4);
            }
        }
        const std::size_t total = all.size() + 1;
        std::vector<std::uint64_t> filter(words);
        std::vector<std::uint32_t> heads(buckets), ends(buckets), chain(total), values;
        for (std::size_t i = first; i < total; ++i) {
            const std::uint32_t v = hash(all[i - 1].first);
            filter[v / word % words] |= std::uint64_t{1} << v % word | std::uint64_t{1} << (v >> shift) % word;
            heads[v % buckets] = heads[v % buckets] == 0 ? static_cast<std::uint32_t>(i) : heads[v % buckets];
            const bool last = i + 1 == total || hash(all[i].first) % buckets != v % buckets;
            values.push_back((v & ~1u) | (last ? 1 : 0));
        }
        Bytes finds;
        for (const std::uint32_t v : {buckets, static_cast<std::uint32_t>(first), words, shift})
            append(finds, v, 4);
        for (const std::uint64_t v : filter)
            append(finds, v, wide ? 8 : 4);
        for (const std::uint32_t v : heads)
            append(finds, v, 4);
        for (const std::uint32_t v : values)
            append(finds, v, 4);
        // The older table: new symbols at the front of their chains, or at the ends.
        const bool front = order == TreeOrder::kChildrenFirst;
        std::fill(heads.begin(), heads.end(), 0);
        for (std::size_t i = 1; i < total; ++i) {
            std::uint32_t v = 0;
            for (const char c : all[i - 1].first) {
                v = (v << 4) + static_cast<std::uint8_t>(c);
                v = (v ^ (v >> 28) << 4) & 0x0FFFFFFF;
            }
            std::uint32_t& head = heads[v % buckets];
            if (front)
                chain[i] = std::exchange(head, static_cast<std::uint32_t>(i));
            else
                (head == 0 ? head : chain[ends[v % buckets]]) = static_cast<std::uint32_t>(i);
            ends[v % buckets] = static_cast<std::uint32_t>(i);
        }
        Bytes old;
        append(old, buckets, 4);
        append(old, total, 4);
        for (const std::uint32_t v : heads)
            append(old, v, 4);
        for (const std::uint32_t v : chain)
            append(old, v, 4);
        // Four more sections behind those there are, whose headers move to the end.
        const std::size_t headers = wide ? 0x28 : 0x20, entry = wide ? 64 : 40, counted = wide ? 0x3C : 0x30;
        const auto number = [&](std::size_t at, int bytes) {
            std::uint64_t v = 0;
            for (int k = bytes; k-- > 0;)
                v = v << 8 | p.bytes[at + static_cast<std::size_t>(k)];
            return static_cast<std::size_t>(v);
        };
        const std::size_t sections = number(counted, 2), from = number(headers, wide ? 8 : 4);
        Bytes table(p.bytes.begin() + static_cast<std::ptrdiff_t>(from), p.bytes.begin() + static_cast<std::ptrdiff_t>(from + sections * entry));
        struct Section {
            const Bytes* bytes;
            std::uint32_t type;
            std::size_t link;
        };
        for (const Section& s : {Section{&symbols, 11, sections + 1}, Section{&strings, 3, 0}, Section{&finds, 0x6ffffff6, sections}, Section{&old, 5, sections}}) {
            aligned();
            const std::size_t at = p.bytes.size(), header = table.size();
            p.bytes.insert(p.bytes.end(), s.bytes->begin(), s.bytes->end());
            table.resize(header + entry);
            put(table, header + 4, s.type, 4);
            put(table, header + (wide ? 0x18 : 0x10), at, 4);
            put(table, header + (wide ? 0x20 : 0x14), s.bytes->size(), 4);
            put(table, header + (wide ? 0x28 : 0x18), s.link, 4);
            if (s.type == 11)
                p.symbols = at;
            else if (s.type == 3)
                p.names = at;
            else
                p.tables.emplace_back(at + (s.type == 5 ? 8 : 16), s.bytes->size() - (s.type == 5 ? 8 : 16));
        }
        aligned();
        put(p.bytes, headers, p.bytes.size(), 4);
        put(p.bytes, counted, sections + 4, 2);
        p.bytes.insert(p.bytes.end(), table.begin(), table.end());
        return p;
    }
    // A section of its own for what a Windows library exports.
    p.bytes = hinted_x86_program(HintedFormat::kWindows, 900, seed).bytes;
    aligned();
    const std::size_t header = p.bytes[0x3C] | static_cast<std::size_t>(p.bytes[0x3D]) << 8, sections = p.bytes[header + 6], at = p.bytes.size(), entry = header + 24 + (p.bytes[header + 20] | static_cast<std::size_t>(p.bytes[header + 21]) << 8) + 40 * sections;
    constexpr std::size_t kAddress = 0x700000;
    std::vector<std::string> sorted = names;
    std::sort(sorted.begin(), sorted.end());
    Bytes exports(40);
    put(exports, 24, count, 4);
    put(exports, 32, kAddress + exports.size(), 4);
    p.symbols = at + exports.size();
    exports.resize(exports.size() + 4 * count);
    p.names = at + exports.size();
    for (std::size_t i = 0; i < count; ++i) {
        put(exports, 40 + 4 * i, kAddress + exports.size(), 4);
        exports.insert(exports.end(), sorted[i].begin(), sorted[i].end());
        exports.push_back(0);
    }
    put(p.bytes, header + 24 + 112, kAddress, 4);
    put(p.bytes, entry + 8, exports.size(), 4);
    put(p.bytes, entry + 12, kAddress, 4);
    put(p.bytes, entry + 16, exports.size(), 4);
    put(p.bytes, entry + 20, at, 4);
    put(p.bytes, header + 6, sections + 1, 2);
    p.bytes.insert(p.bytes.end(), exports.begin(), exports.end());
    return p;
}

// The tables that find a symbol by its name follow from the names: they are
// left out of every kind of program and made again, and the places of the
// names become small differences.
void test_name_tables()
{
    namespace d = flz::detail;
    struct Kind {
        const char* name;
        NamedFormat format;
        TreeOrder order;
        d::NameTables expected;
        NamedExtra extra = NamedExtra::kNothing;
    };
    using enum d::TreeLayout;
    const Kind kinds[] = {
        {"ELF", NamedFormat::kElf, TreeOrder::kChildrenFirst, {.places = true, .gnu_hash = true, .hash = 1}},
        {"ELF, chains in order", NamedFormat::kElf, TreeOrder::kAsMade, {.places = true, .gnu_hash = true, .hash = 2}},
        {"ELF of 32 bits", NamedFormat::kElf32, TreeOrder::kChildrenFirst, {.places = true, .gnu_hash = true, .hash = 1}},
        {"Mach-O, children first", NamedFormat::kMachO, TreeOrder::kChildrenFirst, {.places = true, .tree = kChildrenFirst}},
        {"Mach-O, by address", NamedFormat::kMachO, TreeOrder::kByAddress, {.places = true, .tree = kByAddress}},
        {"Mach-O, as made", NamedFormat::kMachO, TreeOrder::kAsMade, {.places = true, .tree = kAsMade}},
        {"Mach-O, by sorting", NamedFormat::kMachO, TreeOrder::kBySorting, {.places = true, .tree = kBySorting}},
        {"Mach-O, several names for an address", NamedFormat::kMachO, TreeOrder::kByAddress, {.places = true, .tree = kByAddress}, NamedExtra::kSameAddresses},
        {"Mach-O, kinds of names", NamedFormat::kMachO, TreeOrder::kChildrenFirst, {.places = true, .tree = kChildrenFirst}, NamedExtra::kKinds},
        {"Mach-O, names of others", NamedFormat::kMachO, TreeOrder::kChildrenFirst, {.places = true, .tree = kChildrenFirst}, NamedExtra::kOthers},
        {"Mach-O, names of others, spelled", NamedFormat::kMachO, TreeOrder::kAsMade, {.places = true, .tree = kAsMade, .spelled = true}, NamedExtra::kOthersSpelled},
        {"Mach-O, names only in the tree", NamedFormat::kMachO, TreeOrder::kChildrenFirst, {.places = true, .tree = kKept}, NamedExtra::kStripped},
        {"Mach-O, an older tree", NamedFormat::kMachO, TreeOrder::kChildrenFirst, {.places = true, .tree = kKept}, NamedExtra::kOlder},
        {"Windows", NamedFormat::kWindows, TreeOrder::kChildrenFirst, {.places = true}},
    };
    const auto taken = [](Bytes& bytes) {
        std::vector<d::NameTables> t = d::take_name_tables(bytes, d::find_programs(bytes));
        d::take_name_places(bytes, t);
        return t;
    };
    const auto restored = [](Bytes& bytes, const std::vector<d::NameTables>& t) { return d::restore_name_places(bytes, t) && d::restore_name_tables(bytes, t); };
    const auto zeros = [](const Bytes& b, std::size_t at, std::size_t size) { return std::all_of(b.begin() + static_cast<std::ptrdiff_t>(at), b.begin() + static_cast<std::ptrdiff_t>(at + size), [](std::uint8_t v) { return v == 0; }); };
    flz::CompressOptions options;
    options.context_model = true;
    options.level = flz::kMaxLevel;
    std::mt19937 rng(131);
    for (const Kind& k : kinds) {
        const NamedProgram p = named_program(k.format, k.order, 600, 132, k.extra);
        Bytes left = p.bytes;
        const std::vector<d::NameTables> t = taken(left);
        if (t.size() != 1 || t[0].bits() != k.expected.bits()) {
            std::fprintf(stderr, "names, %s: %zu programs, %d and not %d\n", k.name, t.size(), t.empty() ? 0 : t[0].bits(), k.expected.bits());
            ++g_failures;
            continue;
        }
        for (const auto& [at, size] : p.tables) {
            // Only the order of the names that share an address stands there.
            const auto from = left.begin() + static_cast<std::ptrdiff_t>(at);
            const auto others = size - static_cast<std::size_t>(std::count(from, from + static_cast<std::ptrdiff_t>(size), std::uint8_t{0}));
            CHECK(k.extra == NamedExtra::kSameAddresses ? others > 100 && others <= 600 : others == 0);
            CHECK(!zeros(p.bytes, at, size));
        }
        Bytes again = left;
        CHECK(restored(again, t) && again == p.bytes);
        // The bits come back from the byte that holds them.
        d::NameTables read;
        CHECK(read.read(t[0].bits()) && read.bits() == t[0].bits());
        for (const std::uint8_t none : {0x00, 0x0C, 0x60, 0x70, 0x80, 0xD0})
            CHECK(!read.read(none));
        // Behind other bytes, twice in one input.
        Bytes two(100, 7);
        for (int i = 0; i < 2; ++i)
            two.insert(two.end(), p.bytes.begin(), p.bytes.end());
        Bytes both = two;
        const std::vector<d::NameTables> t2 = taken(both);
        CHECK(t2.size() == 2 && t2[0].begin == 100 && t2[1].bits() == k.expected.bits());
        CHECK(restored(both, t2) && both == two);
        // A table with one other bit is no longer what the names say, and stays.
        for (const auto& [at, size] : p.tables) {
            Bytes other = p.bytes;
            other[at + size / 2] ^= 2;
            Bytes o = other;
            const std::vector<d::NameTables> kept = taken(o);
            CHECK(kept.size() == 1 && kept[0].bits() != k.expected.bits());
            CHECK(!zeros(o, at, size));
            CHECK(restored(o, kept) && o == other);
        }
        // Names in no order leave their places as they are.
        if (p.kept_tree == 0) {
            Bytes other = p.bytes;
            const std::size_t step = k.format == NamedFormat::kElf ? 24 : k.format == NamedFormat::kWindows ? 4 : 16;
            for (std::size_t i = 1; i < 500; ++i)
                for (std::size_t j = 0, to = 1 + rng() % 500; j < 4; ++j)
                    std::swap(other[p.symbols + step * i + j], other[p.symbols + step * to + j]);
            Bytes o = other;
            const std::vector<d::NameTables> kept = taken(o);
            // The nodes of a tree may still follow their children.
            CHECK(kept.size() == 1 && !kept[0].places && (!kept[0].made() || kept[0].tree == kKept));
            CHECK(kept[0].made() || o == other);
            CHECK(restored(o, kept) && o == other);
        }
        // Archives: exact, smaller than of a program whose tables stay, and described.
        const Bytes packed = flz::compress(p.bytes, options);
        CHECK(flz::decompress(packed) == p.bytes);
        if (flz::describe(packed).find("tables of names (1)") == std::string::npos) {
            std::fprintf(stderr, "names, %s: packed as %s\n", k.name, flz::describe(packed).c_str());
            ++g_failures;
        }
        if (!p.tables.empty() && k.extra == NamedExtra::kNothing) {
            Bytes other = p.bytes;
            for (const auto& [at, size] : p.tables)
                other[at + size / 2] ^= 2;
            const Bytes more = flz::compress(other, options);
            CHECK(flz::decompress(more) == other);
            CHECK(packed.size() + 600 < more.size());
        }
        if (p.kept_tree != 0) {
            // Without a root nobody finds the nodes.
            Bytes other = p.bytes;
            std::fill_n(other.begin() + static_cast<std::ptrdiff_t>(p.kept_tree), 10, std::uint8_t{0xFF});
            Bytes o = other;
            CHECK(!taken(o)[0].made());
            const Bytes more = flz::compress(other, options);
            CHECK(flz::decompress(more) == other);
            CHECK(packed.size() + 600 < more.size());
        }
        if (k.extra == NamedExtra::kNothing || p.kept_tree != 0) {
            flz::CompressOptions slow;
            slow.byte_codes = slow.xz_speed = true;
            slow.time_allowed = flz::kNoTimeLimit;
            CHECK(flz::decompress(flz::compress(p.bytes, slow)) == p.bytes);
        }
        // What is damaged is refused, or gives some bytes: the names, the
        // symbols and the headers, a few bytes or many.
        for (int trial = 0; trial < 600; ++trial) {
            Bytes bad = left;
            const std::size_t begin = trial % 3 == 0 ? p.symbols : trial % 3 == 1 ? p.names : bad.size() - 900;
            for (int n = trial % 2 == 0 ? 2 : 200; n > 0; --n) {
                const std::size_t at = trial % 9 == 0 ? rng() % 600 : begin + rng() % (bad.size() - begin);
                bad[at] = static_cast<std::uint8_t>(trial % 4 < 2 ? 0 : rng());
            }
            if (trial % 7 == 0)
                bad.resize(1 + rng() % bad.size());
            std::vector<d::NameTables> any(1);
            const bool stands = any[0].read(static_cast<std::uint8_t>(1 + rng() % 255));
            (void)restored(bad, trial % 5 == 0 && stands ? any : t);
        }
    }
    // Symbols whose names all lie inside one long name: refused before that takes long.
    for (const NamedFormat format : {NamedFormat::kElf, NamedFormat::kMachO}) {
        NamedProgram p = named_program(format, TreeOrder::kAsMade, 20000, 133);
        std::vector<d::NameTables> t = taken(p.bytes);
        CHECK(t.size() == 1);
        std::fill_n(p.bytes.begin() + static_cast<std::ptrdiff_t>(p.names), 200000, static_cast<std::uint8_t>('a'));
        const std::size_t step = format == NamedFormat::kElf ? 24 : 16;
        for (std::size_t i = 0; i < 20000; ++i)
            put(p.bytes, p.symbols + step * i, i + 1, 4);
        t[0].places = false;
        CHECK(!restored(p.bytes, t));
    }
}

// Branches coded where they end. One leads past the same 24 instructions each
// time, between which others are put here and there: its distance is another
// one each time, but the instruction that it leads to comes after the same
// ones. So it costs little more than an instruction that is always the same.
void test_branch_ends()
{
    using flz::detail::field_detail::FieldSettings;
    constexpr std::uint32_t kRounds = 4000, kLength = 24;
    std::mt19937 rng(109);
    std::vector<std::uint32_t> arm, arm_without;
    Bytes x86, x86_without;
    for (std::uint32_t i = 0; i < kRounds; ++i) {
        const std::uint32_t more = rng() & rng() & rng() & ((1u << kLength) - 1), distance = kLength + static_cast<std::uint32_t>(std::popcount(more));
        arm.push_back(0xB4000003 | (distance + 1) << 5);  // CBZ X3, past them
        arm_without.push_back(0xAA0303E3);                // MOV X3, X3
        append(x86, 0x74 | (3 * distance) << 8, 2);       // JE past them
        append(x86_without, 0xC031, 2);                   // XOR EAX, EAX
        for (std::uint32_t k = 0; k < kLength; ++k)
            for (const bool put : {false, true}) {
                if (put && (more >> k & 1) == 0)
                    continue;
                const std::uint32_t a = put ? 0xAA0203E1 : 0x91000000 | (4 * k + 1) << 10 | 1 << 5 | 1;  // MOV X1, X2; ADD X1, X1, #...
                const std::uint32_t x = put ? 0xD18948 : 0x5089 | (4 * k + 1) << 16;                    // MOV RCX, RDX; MOV [RAX + ...], EDX
                arm.push_back(a);
                arm_without.push_back(a);
                append(x86, x, 3);
                append(x86_without, x, 3);
            }
    }
    const auto check = [](const char* what, int with, int without) {
        // The distances alone, coded by themselves, are 2.7 bits each: 1300 bytes.
        if (with - without > 200) {
            std::fprintf(stderr, "ends of branches, %s: %d bytes, and %d without the branches\n", what, with, without);
            ++g_failures;
        }
    };
    const auto both = [&]<FieldSettings kArm, FieldSettings kX86>() {
        check("Arm", arm_size(std::integral_constant<FieldSettings, kArm>{}, arm), arm_size(std::integral_constant<FieldSettings, kArm>{}, arm_without));
        check("x86", x86_size(std::integral_constant<FieldSettings, kX86>{}, x86), x86_size(std::integral_constant<FieldSettings, kX86>{}, x86_without));
    };
    both.template operator()<flz::detail::instruction_detail::kArmSettings, flz::detail::x86_detail::kX86Settings>();
    both.template operator()<flz::detail::instruction_detail::kWideArmSettings, flz::detail::x86_detail::kWideX86Settings>();
    both.template operator()<flz::detail::instruction_detail::kRankedArmSettings, flz::detail::x86_detail::kRankedX86Settings>();
    both.template operator()<flz::detail::instruction_detail::kWideRankedArmSettings, flz::detail::x86_detail::kWideRankedX86Settings>();

    // Branches that all cross, with 100 to 250 of them open at a time: the
    // versions that weigh candidates leave no more open once they passed too
    // many, and what they pack is unpacked by the same rule.
    using flz::detail::Machine;
    using flz::detail::MachineCode;
    std::vector<std::uint32_t> crossing;
    Bytes crossing_x86;
    for (std::uint32_t i = 0; i < 6000; ++i) {
        const std::uint32_t distance = 100 + rng() % 150, further = 200 + rng() % 200;
        crossing.push_back(0xB4000003 | distance << 5);  // CBZ X3, some way ahead
        append(crossing_x86, 0x840F | static_cast<std::uint64_t>(6 * (further - 100)) << 16, 6);  // JE, the same
    }
    Bytes crossing_arm;
    for (const std::uint32_t w : crossing)
        append(crossing_arm, w, 4);
    for (const Machine machine : {Machine::kArm, Machine::kX86, Machine::kX86_64})
        for (const bool wide : {false, true}) {
            const Bytes& code = machine == Machine::kArm ? crossing_arm : crossing_x86;
            flz::detail::ProgramTable t;
            MachineCode& m = t.machines[static_cast<std::size_t>(machine)];
            m.ranked = true, m.wide = wide, m.bits = 14;
            m.sections = {{.offset = 0, .size = code.size(), .address = 0x4000}};
            const Bytes packed = flz::detail::encode_machine_code(machine, m, code, {});
            m.packed = packed;
            CHECK(flz::detail::decode_machine_code(t, machine, {}) == code);
        }
    using flz::detail::instruction_detail::few_passed;
    CHECK(few_passed(65536, 0) && !few_passed(65537, 0) && few_passed(65536 + 400, 100) && !few_passed(65536 + 401, 100));
}

// What the model of Intel's instructions follows, each against the same code
// in which it leads nowhere.
void test_x86_hints()
{
    using namespace flz::detail::x86_detail;
    namespace d = flz::detail;
    std::mt19937 rng(107);
    using Sizes = std::array<int, 4>;  // of each model
    const auto sizes = [](const Bytes& code, const std::vector<d::LiteralSection>& literals = {}, const std::vector<std::uint32_t>& starts = {}, const std::vector<d::CallSite>& sites = {}) {
        const auto of = [&](auto settings) { return x86_size(settings, code, literals, starts, sites); };
        return Sizes{of(std::integral_constant<FieldSettings, kX86Settings>{}), of(std::integral_constant<FieldSettings, kWideX86Settings>{}),
                     of(std::integral_constant<FieldSettings, kRankedX86Settings>{}), of(std::integral_constant<FieldSettings, kWideRankedX86Settings>{})};
    };
    // Whether all models make `follows` smaller than `other` by more than `bytes`.
    const auto gains = [](const char* what, const Sizes& other, const Sizes& follows, int bytes) {
        for (std::size_t i = 0; i < std::tuple_size_v<Sizes>; ++i)
            if (other[i] - follows[i] <= bytes) {
                std::fprintf(stderr, "x86 code, %s: %d bytes and not %d\n", what, follows[i], other[i]);
                ++g_failures;
            }
    };
    // Appends to two pieces of code: the same bytes, and a value in each.
    Bytes follows, random;
    const auto both = [&](std::uint64_t v, int bytes) {
        append(follows, v, bytes);
        append(random, v, bytes);
    };
    const auto each = [&](std::uint64_t a, std::uint64_t b, int bytes) {
        append(follows, a, bytes);
        append(random, b, bytes);
    };
    const auto clear = [&] {
        follows.clear();
        random.clear();
    };
    {
        // The same function again and again, each time with other registers:
        // each stands for one of the first time, or is any.
        const auto add = [](Bytes& to, bool subtracts, std::uint32_t reg, std::uint32_t rm) {
            append(to, 0x48 | (reg >> 3) << 2 | rm >> 3, 1);
            append(to, subtracts ? 0x29 : 0x01, 1);
            append(to, 0xC0 | (reg & 7) << 3 | (rm & 7), 1);
        };
        static constexpr std::uint32_t kRegisters[] = {0, 1, 2, 3, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15};
        std::vector<std::uint32_t> body(24);
        for (std::uint32_t& v : body)
            v = rng();
        for (int i = 0; i < 300; ++i) {
            std::vector<std::uint32_t> stands(std::begin(kRegisters), std::end(kRegisters));
            shuffle(stands, rng);
            for (const std::uint32_t v : body) {
                const std::uint32_t any = rng();
                add(follows, v >> 31 != 0, stands[v % 7], stands[v / 7 % 7]);
                add(random, v >> 31 != 0, kRegisters[any % 14], kRegisters[any / 14 % 14]);
            }
        }
        // Two registers in each of 7200 instructions are 6850 bytes; to name
        // seven of 14 in each of 300 functions, 900.
        gains("renamed functions", sizes(random), sizes(follows), 4000);
    }
    {
        // A pointer is loaded from one of eight fields before a branch, and
        // its register gets something else before the return. Where the branch
        // leads to, the displacement of a load goes by the field.
        clear();
        for (int i = 0; i < 4000; ++i) {
            const std::uint32_t field = rng() % 8, other = rng() % 8, number = rng() % 4096;
            both(0x438B48 | (8 + 8 * field) << 24, 4);  // MOV RAX, [RBX + ...]
            both(0xC08548, 3);                          // TEST RAX, RAX
            both(0x0674, 2);                            // JE +6
            both(0xB8, 1);                              // MOV EAX, number
            both(number, 4);
            both(0xC3, 1);
            each(0x488B48 | (16 + 8 * field) << 24, 0x488B48 | (16 + 8 * other) << 24, 4);  // MOV RCX, [RAX + ...]
        }
        gains("registers at a branch", sizes(random), sizes(follows), 1000);  // of 1500
    }
    {
        // The same function again and again, with its room on the stack each
        // time elsewhere, or with any.
        clear();
        std::vector<std::uint32_t> places(24);
        for (std::uint32_t& v : places)
            v = rng() % 12;
        for (int i = 0; i < 300; ++i) {
            const std::uint32_t moved = rng() % 40;
            for (const std::uint32_t place : places) {
                const std::uint32_t any = rng() % 52;
                each(0x24848B48 | std::uint64_t{8 * (place + moved)} << 32, 0x24848B48 | std::uint64_t{8 * any} << 32, 8);  // MOV RAX, [RSP + ...]
            }
        }
        gains("moved places on the stack", sizes(random), sizes(follows), 2500);  // 5.7 bits in each of 7200 are 5100
    }
    {
        // Functions that save some registers and make room, and undo that at
        // their ends, or do anything of the kind.
        clear();
        static constexpr std::uint32_t kSaved[] = {3, 5, 12, 13, 14, 15};
        const auto push_or_pop = [](std::uint32_t opcode, std::uint32_t r) { return r >= 8 ? 0x41 | (opcode | (r & 7)) << 8 : opcode | r; };
        const auto size = [](std::uint32_t r) { return r >= 8 ? 2 : 1; };
        for (int i = 0; i < 3000; ++i) {
            std::vector<std::uint32_t> saved(std::begin(kSaved), std::end(kSaved)), any = saved;
            shuffle(saved, rng);
            shuffle(any, rng);
            const std::uint32_t room = 8 + 8 * (rng() % 14), other = 8 + 8 * (rng() % 14), number = rng() % 256;
            for (std::size_t k = 0; k < 4; ++k)
                both(push_or_pop(0x50, saved[k]), size(saved[k]));
            both(0xEC8348 | room << 24, 4);  // SUB RSP, room
            both(0xB8, 1);                   // MOV EAX, number
            both(number, 4);
            each(0xC48348 | room << 24, 0xC48348 | other << 24, 4);  // ADD RSP, room
            for (std::size_t k = 4; k-- > 0;) {
                append(follows, push_or_pop(0x58, saved[k]), size(saved[k]));
                append(random, push_or_pop(0x58, any[k]), size(any[k]));
            }
            both(0xC3, 1);
        }
        gains("ends of functions", sizes(random), sizes(follows), 3500);  // 3.8 bits and 8.5 in each of 3000 are 4600
        // An end that follows from its start takes next to nothing.
        Bytes starts_only;
        for (std::size_t at = 0; at < follows.size();) {
            const std::size_t end = static_cast<std::size_t>(std::find(follows.begin() + static_cast<std::ptrdiff_t>(at), follows.end(), std::uint8_t{0xB8}) - follows.begin()) + 5;
            starts_only.insert(starts_only.end(), follows.begin() + static_cast<std::ptrdiff_t>(at), follows.begin() + static_cast<std::ptrdiff_t>(std::min(end, follows.size())));
            starts_only.push_back(0xC3);
            at = static_cast<std::size_t>(std::find(follows.begin() + static_cast<std::ptrdiff_t>(std::min(end, follows.size())), follows.end(), std::uint8_t{0xC3}) - follows.begin()) + 1;
        }
        const Sizes whole = sizes(follows), part = sizes(starts_only);
        for (std::size_t i = 0; i < std::tuple_size_v<Sizes>; ++i)
            CHECK(whole[i] < part[i] + part[i] / 8);
    }
    {
        // Strings named in the order in which they lie, and in any other.
        Bytes strings;
        std::vector<std::uint32_t> places;
        for (int i = 0; i < 3000; ++i) {
            places.push_back(static_cast<std::uint32_t>(strings.size()));
            strings.resize(strings.size() + 4 + rng() % 40, 'a');
            strings.push_back(0);
        }
        const std::uint64_t at = 0x100080000;
        const auto names = [&](const std::vector<std::uint32_t>& order) {
            Bytes code;
            for (const std::uint32_t place : order) {
                append(code, 0x3D8D48, 3);  // LEA RDI, [RIP + ...]
                append(code, at + place - (0x100004000 + code.size() + 4), 4);
            }
            return code;
        };
        std::vector<std::uint32_t> any = places;
        shuffle(any, rng);
        const std::vector<d::LiteralSection> literals{{at, strings, 0}};
        gains("strings in order", sizes(names(places)), sizes(names(places), literals), 2400);
        gains("strings in any order", sizes(names(any)), sizes(names(any), literals), -200);  // it learns not to ask
    }
    {
        // Calls of functions, each of which is called for the first time.
        std::vector<std::uint32_t> starts;
        for (std::uint32_t i = 0, at = 0x4000; i < 4000; ++i)
            starts.push_back(at += 16 + rng() % 400);
        std::vector<std::uint32_t> order = starts;
        shuffle(order, rng);
        Bytes code;
        for (const std::uint32_t to : order) {
            append(code, 0xE8, 1);
            append(code, to - (0x4000 + code.size() + 4), 4);
        }
        // 12 bits for each and not the 20 of its place.
        gains("function starts", sizes(code), sizes(code, {}, starts), 2500);
    }
    {
        // A pointer is loaded from one of eight fields before a call that may
        // throw. At its landing pad, after the return, the displacement of a
        // load goes by the field; with no call site nothing leads there.
        clear();
        std::vector<d::CallSite> sites;
        const auto here = [&] { return static_cast<std::uint32_t>(0x4000 + follows.size()); };
        for (int i = 0; i < 4000; ++i) {
            const std::uint32_t field = rng() % 8, other = rng() % 8, number = rng() % 4096;
            both(0x5F8B48 | (8 + 8 * field) << 24, 4);  // MOV RBX, [RDI + ...]
            const std::uint32_t call = here();
            both(0xE8, 1);
            both(0x1000 - (here() + 4), 4);
            both(0xB8, 1);  // MOV EAX, number
            both(number, 4);
            both(0xC3, 1);
            sites.push_back({call, call + 5, here()});
            each(0x4B8B48 | (16 + 8 * field) << 24, 0x4B8B48 | (16 + 8 * other) << 24, 4);  // MOV RCX, [RBX + ...]
        }
        gains("registers at a landing pad", sizes(random, {}, {}, sites), sizes(follows, {}, {}, sites), 1000);  // of 1500
        gains("call sites", sizes(follows), sizes(follows, {}, {}, sites), 700);  // the ranking of registers foresees some of it
    }
    {
        // Calls that lie anywhere between other instructions, where the call
        // sites say.
        Bytes code;
        std::vector<d::CallSite> sites;
        for (int i = 0; i < 20000; ++i)
            if (const std::uint32_t v = rng(); v % 4 == 0) {
                const auto at = static_cast<std::uint32_t>(0x4000 + code.size());
                sites.push_back({at, at + 5, d::CallSite::kNone});
                append(code, 0xE8, 1);
                append(code, 0x1000 - (at + 5), 4);
            } else {
                append(code, 0xC08548, 3);  // TEST RAX, RAX
            }
        gains("places of calls", sizes(code), sizes(code, {}, {}, sites), 1500);  // 0.8 bits in each of 20000 are 2000
    }
}

// A Windows program, 32-bit or 64-bit: code that calls its functions and
// names its data by their addresses, data with tables of addresses, and the
// relocation table of all of them. `odd`: a place in the table that holds no
// address.
Bytes windows_program(bool wide, std::size_t code_size, std::uint32_t seed, bool odd = false)
{
    std::mt19937 rng(seed);
    const std::uint64_t base = wide ? 0x140000000 : 0x400000, code_at = 0x1000, data_at = 0x1000 + (code_size + 0xFFF) / 0x1000 * 0x1000;
    Bytes code, data;
    std::vector<std::uint64_t> places;
    while (code.size() < code_size) {
        const std::uint64_t here = code_at + code.size(), target = 0x1000 + 64 * (rng() % 40), name = base + data_at + 8 * (rng() % 60);
        switch (rng() % 7) {
            case 0:  // a function begins
                append(code, wide ? 0xE5894855 : 0x90E58955, 4);
                break;
            case 1:
            case 2:
                append(code, 0xE8, 1);
                append(code, target - (here + 5), 4);
                break;
            case 3:  // a value in memory by its address, or by its distance
                if (wide) {
                    append(code, 0x058B48, 3);
                    append(code, name - base - (here + 7), 4);
                } else {
                    append(code, 0xA1, 1);
                    places.push_back(here + 1);
                    append(code, name, 4);
                }
                break;
            case 4:
                append(code, 0x75C085 | (rng() % 40) << 24, 4);  // TEST, JNE
                break;
            case 5:
                append(code, 0x458B | (0xF0 - 4 * (rng() % 6)) << 16, 3);  // MOV from the stack
                break;
            default:
                append(code, 0xC35D, 2);
                break;
        }
    }
    code.resize(code_size, 0xCC);
    std::erase_if(places, [&](std::uint64_t p) { return p + 4 > code_at + code_size; });
    for (int i = 0; i < 900; ++i) {
        if (i % 9 < 5)
            places.push_back(data_at + data.size());
        append(data, i % 9 < 5 ? base + 0x1000 + 64 * (rng() % 40) : rng() % 300, wide ? 8 : 4);
    }
    if (odd)
        places.push_back(data_at + data.size() - 8);
    const Bytes table = flz::detail::relocation_detail::write_table(places, wide ? 10 : 3);
    struct Section {
        const char* name;
        const Bytes* bytes;
        std::uint64_t address;
        std::uint32_t flags;
    };
    const std::uint64_t table_at = data_at + 0x4000;
    const Section sections[] = {{".text", &code, code_at, 0x60000020}, {".data", &data, data_at, 0xC0000040}, {".reloc", &table, table_at, 0x42000040}};
    Bytes b;
    const std::size_t header = 0x80, optional = header + 24, optional_size = (wide ? 112 : 96) + 128;
    put(b, 0, 0x5A4D, 2);
    put(b, 0x3C, header, 4);
    put(b, header, 0x00004550, 4);
    put(b, header + 4, wide ? 0x8664 : 0x14C, 2);
    put(b, header + 6, std::size(sections), 2);
    put(b, header + 20, optional_size, 2);
    put(b, optional, wide ? 0x20B : 0x10B, 2);
    put(b, optional + (wide ? 24 : 28), base, wide ? 8 : 4);
    put(b, optional + 56, table_at + 0x4000, 4);
    put(b, optional + (wide ? 112 : 96) + 40, table_at, 4);
    put(b, optional + (wide ? 112 : 96) + 44, table.size(), 4);
    std::size_t at = 0x400, entry = optional + optional_size;
    b.resize(at);
    for (const Section& s : sections) {
        for (std::size_t k = 0; s.name[k] != 0; ++k)
            put(b, entry + k, static_cast<std::uint8_t>(s.name[k]), 1);
        const std::size_t in_file = (s.bytes->size() + 511) / 512 * 512;
        put(b, entry + 8, s.bytes->size(), 4);
        put(b, entry + 12, s.address, 4);
        put(b, entry + 16, in_file, 4);
        put(b, entry + 20, at, 4);
        put(b, entry + 36, s.flags, 4);
        entry += 40;
        b.insert(b.end(), s.bytes->begin(), s.bytes->end());
        at += in_file;
        b.resize(at);
    }
    return b;
}

// Relocation tables: found again from programs of both kinds, several in one
// input; left as they are where a place holds no address or the table is not
// as linkers write it; damaged headers and code are read inside the input.
void test_relocation_coding()
{
    namespace d = flz::detail;
    std::mt19937 rng(89);
    const Bytes narrow = windows_program(false, 30000, 1), wide = windows_program(true, 30000, 2), odd = windows_program(false, 30000, 3, true);
    Bytes many(333, 0x77);
    for (const Bytes* b : std::initializer_list<const Bytes*>{&narrow, &odd, &wide, &narrow})
        many.insert(many.end(), b->begin(), b->end());
    const auto check = [&](const Bytes& input, std::size_t found_files, std::size_t kept_files) {
        std::vector<d::FileRange> files = d::find_relocations(input, d::find_programs(input));
        CHECK(files.size() == found_files);
        const Bytes code = d::encode_relocations(input, files);
        CHECK(files.size() == kept_files);
        Bytes back = input;
        std::size_t bytes = 0;
        for (const d::FileRange& f : files) {
            const d::FileRange table = d::relocation_table(input, f);
            bytes += table.end - table.begin;
            std::fill(back.begin() + static_cast<std::ptrdiff_t>(table.begin), back.begin() + static_cast<std::ptrdiff_t>(table.end), std::uint8_t{0});
        }
        const Bytes emptied = back;
        CHECK(files.empty() || (d::decode_relocations(code, files, back) && back == input && code.size() * 8 < bytes));
        for (int trial = 0; trial < 60 && !files.empty(); ++trial) {
            Bytes bad = code;
            bad[rng() % bad.size()] ^= static_cast<std::uint8_t>(1u << rng() % 8);
            back = emptied;
            if (trial % 2 == 0)  // the headers
                for (int k = 0; k < 3; ++k)
                    back[static_cast<std::size_t>(files[0].begin) + 0x80 + rng() % 400] = static_cast<std::uint8_t>(rng());
            (void)d::decode_relocations(trial % 3 == 0 ? std::span<const std::uint8_t>(bad).first(bad.size() / 2) : std::span<const std::uint8_t>(bad), files, back);
        }
    };
    check(narrow, 1, 1);
    check(wide, 1, 1);
    check(odd, 1, 0);
    check(many, 4, 3);
    // A table that is not as linkers write it: entries out of order.
    Bytes swapped = narrow;
    const d::FileRange table = d::relocation_table(narrow, {0, narrow.size()});
    std::swap(swapped[static_cast<std::size_t>(table.begin) + 8], swapped[static_cast<std::size_t>(table.begin) + 10]);
    std::swap(swapped[static_cast<std::size_t>(table.begin) + 9], swapped[static_cast<std::size_t>(table.begin) + 11]);
    check(swapped, 1, 0);
}

// Records of a table: numbers that grow, a few names, bytes that are random.
Bytes table_of_records(std::size_t count, std::size_t length, std::uint32_t seed)
{
    std::mt19937 rng(seed);
    Bytes b;
    std::uint32_t number = 1000;
    for (std::size_t i = 0; i < count; ++i) {
        const std::size_t end = b.size() + length;
        append(b, number += rng() % 9, 4);
        append(b, 0x3F80 + rng() % 5, 2);
        append(b, rng(), 2);
        for (const char c : std::string(std::array{"north", "south", "east", "west"}[rng() % 4]))
            b.push_back(static_cast<std::uint8_t>(c));
        b.resize(end, static_cast<std::uint8_t>(0xF0 + i % 2));
    }
    return b;
}
// Rows of differing lengths that all begin after the same two bytes.
Bytes marked_rows(std::size_t count, std::uint32_t seed)
{
    std::mt19937 rng(seed);
    Bytes b;
    for (std::size_t i = 0; i < count; ++i) {
        append(b, 0x02E0, 2);
        append(b, i, 4);
        append(b, 0x81 + rng() % 3, 1);
        append(b, rng(), 4);
        append(b, rng(), 2);
        for (std::size_t k = 3 + rng() % 9; k > 0; --k)
            b.push_back(static_cast<std::uint8_t>('a' + rng() % 20));
    }
    return b;
}

// A library with a table that turns the characters of one set into those of
// another, one for the way back, one from a second set into the same, and one
// without its empty places, with the list of ranges that says which keys it
// has; words and records around them.
Bytes conversion_tables(bool big, unsigned seed)
{
    std::mt19937 rng(seed);
    Bytes out;
    const auto pair = [&](std::uint32_t v) {
        out.push_back(static_cast<std::uint8_t>(big ? v >> 8 : v));
        out.push_back(static_cast<std::uint8_t>(big ? v : v >> 8));
    };
    // 3,000 characters in an order of their own, with gaps between their values.
    std::vector<std::uint32_t> values;
    for (std::uint32_t v = 0x4E00; values.size() < 3000; v += 1 + rng() % 5)
        values.push_back(v);
    for (std::size_t i = values.size(); i-- > 1;)
        std::swap(values[i], values[rng() % (i + 1)]);
    std::vector<std::uint32_t> places(values.size() + 1000, 0xFFFF);  // about 1 in 6 has nothing
    std::vector<std::uint32_t> of_value(65536, 0xFFFF);
    for (std::size_t i = 0, next = 0; i < places.size() && next < values.size(); ++i)
        if (rng() % 6 != 5) {
            places[i] = values[next++];
            of_value[places[i]] = static_cast<std::uint32_t>(0x2100 + i);
        }
    const Bytes records = table_of_records(300, 12, seed + 1);
    out.insert(out.end(), records.begin(), records.end());
    for (const std::uint32_t v : places)
        pair(v);
    out.insert(out.end(), 640, 0);
    const Bytes between = table_of_records(150, 12, seed + 2);  // two tables side by side are taken for one
    out.insert(out.end(), between.begin(), between.end());
    const std::size_t first = 0x4E00, last = *std::max_element(values.begin(), values.end());
    for (std::size_t v = first; v <= last; ++v)
        pair(of_value[v]);
    // The same without what is empty: ranges, then the numbers of their keys.
    std::vector<std::uint32_t> packed;
    for (std::size_t v = first; v <= last;) {
        if (of_value[v] == 0xFFFF) {
            ++v;
            continue;
        }
        const std::size_t begin = v, place = packed.size();
        for (; v <= last && of_value[v] != 0xFFFF; ++v)
            packed.push_back(of_value[v] + 0x100);
        pair(static_cast<std::uint32_t>(begin));
        pair(static_cast<std::uint32_t>(v - 1));
        pair(static_cast<std::uint32_t>(place));
    }
    for (const std::uint32_t v : packed)
        pair(v);
    out.insert(out.end(), records.begin(), records.begin() + 1001);
    return out;
}

// Data coded as tables of numbers: what the encoder finds, plans of any kind
// over inputs of any size, plans that the format does not allow, and libraries
// with tables that follow from each other through the slowest coding, whole and
// damaged.
void test_number_tables(const fs::path& dir)
{
    namespace d = flz::detail;
    using d::NumberKind;
    std::mt19937 rng(98);
    Bytes noise(5001);
    for (std::uint8_t& v : noise)
        v = static_cast<std::uint8_t>(rng());
    Bytes sparse = noise;
    sparse.insert(sparse.end(), 9000, 0);
    sparse.insert(sparse.end(), noise.begin(), noise.begin() + 777);
    const Bytes tables = conversion_tables(false, 3);
    const int bits = d::record_detail::kMinTableBits;
    for (const Bytes& input : {Bytes(1, 0), Bytes(1, 200), Bytes(2, 7), Bytes(3, 7), Bytes(5000, 0), noise, sparse, generated_text(3000, 5), tables}) {
        std::vector<d::TablePlan> plans(1);
        plans[0].stretches.push_back({});
        // Stretches of every kind that cut numbers, runs and ranges.
        d::TablePlan many;
        for (std::uint64_t at = 0, k = 0; at < input.size(); at += 1 + rng() % 700, ++k) {
            constexpr std::array<std::uint8_t, 6> kLengths{0, 2, 7, 12, 128, 255};
            many.stretches.push_back({at, kLengths[k % 6], static_cast<NumberKind>(k % (d::kLastNumberKind + 1u))});
        }
        plans.push_back(many);
        const std::uint64_t numbers = input.size() / 2;
        if (numbers > 1000)
            for (const bool same : {false, true}) {
                d::TablePlan with = many;
                // A run begins with a whole number.
                const auto pairs_at = [&with](std::uint64_t begin) {
                    std::erase_if(with.stretches, [&](const d::TableStretch& s) { return s.begin == begin; });
                    const auto behind = std::find_if(with.stretches.begin(), with.stretches.end(), [&](const d::TableStretch& s) { return s.begin > begin; });
                    with.stretches.insert(behind, {begin, 2, NumberKind::kPairs});
                };
                for (const std::uint64_t at : {500, 720, 900})
                    pairs_at(2 * at);
                d::TableRun run;
                run.from = 10 + rng() % 90;
                run.size = 300;
                run.at = 500;
                run.count = 200;
                run.same_places = same;
                run.empty = 0xFFFF;
                with.runs.push_back(run);
                run.at = 720;
                run.count = 100;
                run.goes_on = true;
                with.runs.push_back(run);
                run.at = 900;
                run.count = 60;
                run.goes_on = false;
                run.big = true;
                run.keys = {rng() % 700, 50, 880};
                run.earlier_keys = {rng() % 10, 60, 12};
                with.runs.push_back(run);
                with.once.push_back({100, 300, static_cast<std::uint32_t>(rng() % 300), 40000});
                with.once.push_back({400, 100, 0, 65535});
                plans.push_back(with);
            }
        for (const d::TablePlan& plan : plans) {
            const Bytes code = d::encode_number_tables(input, plan, bits);
            Bytes back(input.size(), 0x55);
            CHECK(!code.empty() && d::decode_number_tables(code, back) && back == input);
            CHECK(code == d::encode_number_tables(input, plan, bits));
            for (int trial = 0; trial < 12 && !code.empty(); ++trial) {
                Bytes bad = code;
                bad[rng() % std::min<std::size_t>(bad.size(), trial < 8 ? 40 : bad.size())] ^= static_cast<std::uint8_t>(1u << rng() % 8);
                if (trial % 4 == 3)
                    bad.resize(rng() % bad.size());
                (void)d::decode_number_tables(bad, back);
            }
        }
    }
    {
        // Plans that look at what is not known yet, or lie outside the data.
        const auto refused = [&](const auto& change) {
            d::TablePlan plan;
            plan.stretches.push_back({});
            plan.runs.push_back({});
            plan.runs[0].at = 500;
            plan.runs[0].count = 100;
            plan.runs[0].size = 400;
            plan.once.push_back({10, 20, 0, 100});
            CHECK(!d::encode_number_tables(tables, plan, bits).empty());
            change(plan);
            return d::encode_number_tables(tables, plan, bits).empty();
        };
        CHECK(refused([](d::TablePlan& p) { p.stretches.clear(); }));
        CHECK(refused([](d::TablePlan& p) { p.stretches[0].begin = 1; }));
        CHECK(refused([](d::TablePlan& p) { p.stretches[0].length = 256; }));
        CHECK(refused([](d::TablePlan& p) { p.stretches[0].length = 1; }));
        // The run begins in the middle of a number, which the rest of the code would know only in part.
        CHECK(refused([](d::TablePlan& p) { p.stretches.push_back({999, 2, NumberKind::kPairs}); }));
        CHECK(refused([](d::TablePlan& p) { p.stretches.push_back({998, 4, NumberKind::kFours}); }));
        CHECK(!refused([](d::TablePlan& p) { p.stretches.push_back({996, 4, NumberKind::kFours}); }));
        CHECK(!refused([](d::TablePlan& p) { p.stretches.push_back({998, 2, NumberKind::kPairs}); }));
        CHECK(refused([](d::TablePlan& p) { p.stretches.push_back({}); }));
        CHECK(refused([](d::TablePlan& p) { p.runs[0].from = 101; }));
        CHECK(refused([](d::TablePlan& p) { p.runs[0].count = 0; }));
        CHECK(refused([](d::TablePlan& p) { p.runs[0].count = ~std::uint64_t{0} - 100; }));
        CHECK(refused([](d::TablePlan& p) { p.runs[0].goes_on = true; }));
        CHECK(refused([](d::TablePlan& p) { p.runs[0].keys = {450, 17, 501}; }));
        CHECK(!refused([](d::TablePlan& p) { p.runs[0].keys = {440, 17, 501}; }));
        // A table before its own list, a list behind the table that it is of, and a run that goes on with another table.
        CHECK(refused([](d::TablePlan& p) { p.runs[0].keys = {440, 17, 0}; }));
        CHECK(refused([](d::TablePlan& p) { p.runs[0].earlier_keys = {100, 17, 160}; }));
        for (const std::uint64_t size : {std::uint64_t{400}, std::uint64_t{399}}) {
            const bool no = refused([&](d::TablePlan& p) {
                d::TableRun next = p.runs[0];
                next.at = 700;
                next.size = size;
                next.goes_on = true;
                p.runs.push_back(next);
            });
            CHECK(no == (size != 400));
        }
        CHECK(refused([](d::TablePlan& p) { p.runs.push_back(p.runs[0]); }));
        CHECK(refused([](d::TablePlan& p) { p.once[0].least = 101; }));
        CHECK(refused([](d::TablePlan& p) { p.once[0].most = 65536; }));
        CHECK(refused([](d::TablePlan& p) { p.once[0].at = ~std::uint64_t{0}; }));
    }
    {
        // Plans of every kind, drawn at random: each is refused, or its code unpacks to the input.
        std::size_t sound = 0;
        for (int trial = 0; trial < 900; ++trial) {
            Bytes input(900 + rng() % 900);
            const std::uint32_t values = trial % 3 == 0 ? 300 : 7;
            for (std::uint8_t& v : input)
                v = static_cast<std::uint8_t>(rng() % values);
            if (trial % 2 == 0)
                std::fill_n(input.begin() + 200 + static_cast<std::ptrdiff_t>(rng() % 300), 64 + rng() % 200, std::uint8_t{0});
            const std::uint64_t numbers = input.size() / 2;
            d::TablePlan plan;
            const bool even = trial % 4 != 0;  // the stretches begin where runs may, so that more plans hold
            for (std::uint64_t at = 0; at < input.size(); at += even ? 8 * (1 + rng() % 60) : 1 + rng() % 300) {
                constexpr std::array<std::uint8_t, 6> kLengths{0, 2, 3, 6, 8, 40};
                const std::uint8_t length = kLengths[rng() % 6];
                plan.stretches.push_back({at, length, static_cast<NumberKind>(rng() % (d::kLastNumberKind + 1u))});
            }
            for (std::uint64_t at = 20 + rng() % 200; at + 40 < numbers; at += rng() % 150) {
                d::TableRun run;
                run.at = at;
                run.count = 1 + rng() % 40;
                run.size = 1 + rng() % std::min<std::uint64_t>(at, 100);
                run.from = rng() % (at - run.size + 1);
                run.same_places = rng() % 2 != 0;
                run.big = rng() % 2 != 0;
                run.goes_on = !plan.runs.empty() && rng() % 4 == 0;
                run.empty = 0;
                const auto list_before = [&](std::uint64_t end) {
                    const std::uint64_t place = rng() % end;
                    return d::RangeList{place, 1 + rng() % 10, place + rng() % 40};
                };
                if (rng() % 3 == 0 && at > 60)
                    run.keys = list_before(at - 30);
                if (rng() % 3 == 0 && at > 60)
                    run.earlier_keys = list_before(run.from + 1);
                if (run.goes_on) {
                    // It has the tables of the run before it; now and then not, and is refused.
                    const d::TableRun& before = plan.runs.back();
                    run.from = before.from;
                    run.size = before.size + (rng() % 50 == 0 ? 1 : 0);
                    run.keys = before.keys;
                    run.earlier_keys = before.earlier_keys;
                }
                plan.runs.push_back(run);
                at += run.count;
            }
            if (rng() % 2 != 0)
                plan.once.push_back({rng() % 300, 1 + rng() % 100, 0, static_cast<std::uint32_t>(400 + rng() % 65000)});
            const Bytes code = d::encode_number_tables(input, plan, bits);
            if (code.empty())
                continue;
            ++sound;
            Bytes back(input.size(), 0x55);
            CHECK(d::decode_number_tables(code, back) && back == input);
        }
        CHECK(sound > 100);
    }
    {
        // Of more than the format has room for, the runs that foresee most are left, with those that go on with them.
        std::vector<d::TableRun> runs;
        std::vector<d::OnceTable> once;
        std::vector<bool> big_once;
        const std::uint64_t size = 1000000;
        d::TablePlan plan;
        plan.stretches.push_back({});
        std::uint64_t foreseen = 0;
        for (std::uint64_t k = 0; k < 2000; ++k) {
            d::TableRun run;
            run.at = 1000 + k * 200;
            run.count = 10 + (k * 7919) % 100;
            run.size = 300;
            run.goes_on = k % 5 == 4;
            runs.push_back(run);
            once.push_back({run.at + 150, 20 + k % 20, 0, 1000});
            big_once.push_back(k % 3 == 0);
        }
        runs[7].size = runs[7].at = (std::uint64_t{1} << 17) + 1;  // too large, and out of order
        runs.erase(runs.begin() + 7);
        d::TableRun large;
        large.at = large.size = 450000;
        large.count = 40000;
        runs.push_back(large);
        plan.runs = runs;
        plan.once = once;
        CHECK(!d::number_table_detail::is_sound(plan, {}, size));
        d::number_table_detail::keep_to_rules(runs, once, big_once, size);
        plan.runs = runs;
        plan.once = once;
        CHECK(d::number_table_detail::is_sound(plan, {}, size) && runs.size() > 100 && once.size() == big_once.size());
        for (const d::TableRun& run : runs) {
            CHECK(run.size == 300);
            foreseen += run.count;
        }
        CHECK(foreseen > 70 * runs.size());
        const std::vector<d::TableRun> before = runs;
        d::number_table_detail::keep_to_rules(runs, once, big_once, size);
        CHECK(runs == before);
        runs.clear();
        once.clear();
        big_once.clear();
        d::number_table_detail::keep_to_rules(runs, once, big_once, 0);
        CHECK(runs.empty() && once.empty());
    }
    // An archive of this kind as it was first written: every later version reads it.
    CHECK(flz::decompress(read_file(dir / "tables_m4x.flz")) == conversion_tables(false, 4));
    flz::CompressOptions smallest;
    smallest.context_model = true;
    smallest.level = flz::kMaxLevel;
    for (const bool big : {false, true}) {
        const Bytes input = conversion_tables(big, big ? 5 : 4);
        const d::FoundTables found = d::find_number_tables(input);
        std::uint64_t foreseen = 0;
        for (const d::TableRun& run : found.runs) {
            CHECK(run.big == big);
            foreseen += run.count;
        }
        CHECK(found.runs.size() == 2 && foreseen > 11000);
        const Bytes packed = flz::compress(input, smallest);
        CHECK(flz::decompress(packed) == input && flz::compress(input, smallest) == packed);
        CHECK(flz::describe(packed) == "tables of numbers");
        for (int trial = 0; trial < 20; ++trial) {
            Bytes bad = packed;
            bad[8 + rng() % (trial % 2 == 0 ? 20 : bad.size() - 8)] ^= static_cast<std::uint8_t>(1u << rng() % 8);
            try {
                (void)flz::decompress(bad);
            } catch (const flz::Error&) {
            }
        }
    }
}

// Maps of the parts of data coded by records: parts with rows of their own
// are found and make the code smaller; any map comes back, whatever it says of
// whatever data, and damaged ones are refused or give other data.
void test_record_maps()
{
    namespace d = flz::detail;
    using d::LayoutKind;
    using d::RecordLayout;
    using d::RecordMap;
    using d::RecordPart;
    std::mt19937 rng(83);
    // Tables with records of different lengths, one behind the other, and a picture with long rows.
    Bytes mixed = table_of_records(1500, 24, 1);
    const std::size_t second = mixed.size();
    for (const Bytes& part : {table_of_records(4000, 7, 2), table_of_records(1200, 24, 3)})
        mixed.insert(mixed.end(), part.begin(), part.end());
    const std::size_t picture = mixed.size();
    Bytes above(300);  // a picture that only its rows foresee
    for (std::uint8_t& v : above)
        v = static_cast<std::uint8_t>(rng());
    for (std::uint32_t y = 0; y < 100; ++y)
        for (std::uint8_t& v : above)
            mixed.push_back(v = static_cast<std::uint8_t>(v + rng() % 2));
    const std::size_t words = mixed.size();
    const Bytes text = generated_text(20000, 9);
    mixed.insert(mixed.end(), text.begin(), text.end());
    const int bits = d::record_detail::table_bits(mixed.size());
    const RecordLayout base{LayoutKind::kFixed, 24, 0};
    const d::record_detail::RowCosts costs = d::record_detail::row_costs(mixed, 24);
    const RecordMap rows = d::record_detail::cheapest_rows(costs), some_plain = d::record_detail::with_plain_parts(rows, costs, 24);
    const auto part_at = [](const RecordMap& map, std::size_t place) {
        const auto after = std::find_if(map.begin(), map.end(), [&](const RecordPart& p) { return p.begin > place; });
        return after == map.begin() ? RecordPart{} : *(after - 1);
    };
    CHECK(part_at(rows, second / 2).row % 24 == 0 && part_at(rows, second + 14000).row % 7 == 0 && part_at(rows, picture + 15000).row % 300 == 0);
    CHECK(!part_at(some_plain, second / 2).plain && part_at(some_plain, words + 10000).plain);
    const Bytes without = d::encode_records(mixed, base, bits, false), with = d::encode_records(mixed, base, bits, false, rows);
    CHECK(with.size() * 100 < without.size() * 97);
    CHECK(d::describe_records(without) == "records of 24 bytes" && d::describe_records(with) == "records of 24 bytes, in parts");
    const auto comes_back = [](const Bytes& input, const Bytes& code) {
        Bytes back(input.size(), 0x55);
        return d::decode_records(code, back) && back == input;
    };
    // What the encoder does not find, too: any parts over any data.
    Bytes sparse(mixed.begin(), mixed.begin() + 9000);
    sparse.insert(sparse.begin() + 5000, 3000, 0);
    for (const Bytes& input : {Bytes(1, 7), Bytes(3, 0), Bytes(sparse), generated_text(9000, 5)})
        for (int trial = 0; trial < 12; ++trial) {
            RecordMap map;
            for (std::size_t at = trial % 3 == 0 ? 0 : rng() % input.size(); at < input.size(); at += 1 + rng() % (trial % 2 == 0 ? 2000 : 40)) {
                constexpr std::array<std::uint32_t, 8> kRows{0, 0, 1, 2, 7, 300, 5000, d::record_detail::kMaxRow};
                map.push_back({.begin = at, .row = kRows[rng() % 8], .kind = trial == 5 ? d::record_detail::kMaxKinds - 1 : rng() % 4, .picture = rng() % 2 == 0, .block = rng() % 2 == 0, .plain = rng() % 2 == 0});
            }
            const Bytes written = d::encode_map(map);
            RecordMap read;
            std::size_t at = 0;
            CHECK(d::decode_map(written, at, input.size(), read) && at == written.size() && read == map);
            const RecordLayout layout = trial % 4 == 0 ? RecordLayout{} : trial % 4 == 1 ? RecordLayout{LayoutKind::kAfterByte, 0, 10} : base;
            const Bytes code = d::encode_records(input, layout, d::record_detail::kMinTableBits, trial % 2 == 0, map);
            CHECK(comes_back(input, code));
            for (int damage = 0; damage < 6; ++damage) {
                Bytes bad = code;
                bad[rng() % std::min<std::size_t>(bad.size(), damage < 4 ? 40 : bad.size())] ^= static_cast<std::uint8_t>(1u << rng() % 8);
                if (damage == 5)
                    bad.resize(rng() % bad.size());
                Bytes back(input.size());
                (void)d::decode_records(bad, back);
            }
        }
    for (std::size_t at = 0; at < with.size(); at += at < 80 ? 1 : 2003) {
        Bytes bad(with.begin(), with.begin() + static_cast<std::ptrdiff_t>(at)), back(mixed.size());
        CHECK(!d::decode_records(bad, back) || back != mixed);
    }
    // No map within a map.
    {
        const Bytes list = d::encode_map(rows);
        Bytes nested = d::encode_records(list, {}, d::record_detail::kMinTableBits, false, {RecordPart{.begin = 0, .row = 2, .kind = 1}}), out;
        d::write_varint(out, list.size());
        d::write_varint(out, nested.size());
        out.insert(out.end(), nested.begin(), nested.end());
        RecordMap read;
        std::size_t at = 0;
        CHECK(!d::decode_map(out, at, mixed.size(), read));
    }
    flz::CompressOptions smallest;
    smallest.xz_speed = true;
    smallest.time_allowed = flz::kNoTimeLimit;
    const Bytes packed = flz::compress(mixed, smallest);
    CHECK(flz::decompress(packed) == mixed && flz::compress(mixed, smallest) == packed);
    CHECK(flz::describe(packed).ends_with("in parts") || flz::describe(packed) == "tables of numbers");
    check_damage(packed, mixed, 60, 43);
}

// Data coded by its place in records: the layouts found, every layout over
// inputs of any size and kind, runs of zeros left out, and tables of records
// through the slowest coding, whole and damaged.
void test_record_coding(const fs::path& dir)
{
    namespace d = flz::detail;
    using d::LayoutKind;
    using d::RecordLayout;
    std::mt19937 rng(97);
    const Bytes records = table_of_records(1500, 24, 1), rows = marked_rows(2500, 2);
    const auto found = [](const Bytes& input) {
        const std::vector<std::span<const std::uint8_t>> parts{std::span(input).first(30000), std::span(input).last(30000)};
        return d::record_detail::find_layouts(parts);
    };
    const auto has = [](const std::vector<RecordLayout>& layouts, const RecordLayout& layout) { return std::find(layouts.begin(), layouts.end(), layout) != layouts.end(); };
    CHECK(has(found(records), {LayoutKind::kFixed, 24, 0}) && has(found(records), {}));
    CHECK(has(found(rows), {LayoutKind::kAfterPair, 0, 0xE002}));
    {
        Bytes gaps(100, 5);
        for (const std::size_t zeros : {511u, 512u, 513u, 3000u, 100u, 256u}) {
            gaps.insert(gaps.end(), zeros, 0);
            gaps.push_back(7);
        }
        gaps.insert(gaps.end(), 700, 0);
        const std::vector<d::SampleRange> runs = d::record_detail::zero_runs(gaps);
        CHECK(runs.size() == 4 && runs[0].begin == 612 && runs[0].end == 1124 && runs[2].end - runs[2].begin == 3000 && runs[3].end == gaps.size());
        CHECK(d::record_detail::zero_runs(Bytes(511, 0)).empty() && d::record_detail::zero_runs(Bytes(512, 0)).size() == 1 && d::record_detail::zero_runs(Bytes()).empty());
    }
    std::vector<Bytes> inputs{records, rows, Bytes(1, 0), Bytes(1, 200), Bytes(5000, 0), generated_text(9000, 5)};
    Bytes noise(5000);
    for (std::uint8_t& v : noise)
        v = static_cast<std::uint8_t>(rng());
    Bytes sparse = noise;
    sparse.insert(sparse.end(), 9000, 0);
    sparse.insert(sparse.end(), records.begin(), records.begin() + 5000);
    sparse.insert(sparse.end(), 600, 0);
    inputs.push_back(noise);
    inputs.push_back(sparse);
    for (const Bytes& input : inputs)
        for (const RecordLayout& layout : {RecordLayout{}, RecordLayout{LayoutKind::kFixed, 2, 0}, RecordLayout{LayoutKind::kFixed, 24, 0}, RecordLayout{LayoutKind::kFixed, 256, 0},
                                           RecordLayout{LayoutKind::kAfterByte, 0, 10}, RecordLayout{LayoutKind::kAfterPair, 0, 0xE002}, RecordLayout{LayoutKind::kAfterPair, 0, 0}})
            for (const bool wide : {false, true}) {
                const Bytes code = d::encode_records(input, layout, d::record_detail::kMinTableBits, wide);
                Bytes back(input.size(), 0x55);
                CHECK(d::decode_records(code, back) && back == input);
                CHECK(code.size() <= input.size() + input.size() / 50 + 900);  // what learning costs, where nothing can be told ahead
                for (int trial = 0; trial < 3; ++trial) {
                    Bytes bad = code;
                    bad[rng() % std::min<std::size_t>(bad.size(), trial < 2 ? 12 : bad.size())] ^= static_cast<std::uint8_t>(1u << rng() % 8);
                    if (trial == 2)
                        bad.resize(rng() % bad.size());
                    (void)d::decode_records(bad, back);
                }
            }
    flz::CompressOptions smallest;
    smallest.context_model = true;
    smallest.level = flz::kMaxLevel;
    // As tables of numbers, records of one length may take less.
    const auto as_records = [](const Bytes& packed, const std::string& name) {
        const std::string how = flz::describe(packed);
        if (how != name && how != name + ", in parts" && how != "tables of numbers") {
            std::fprintf(stderr, "a table is packed as \"%s\", not \"%s\"\n", how.c_str(), name.c_str());
            return false;
        }
        return true;
    };
    for (const auto& [input, name] : {std::pair{&records, "records of 24 bytes"}, std::pair{&rows, "records after e0 02"}}) {
        const Bytes packed = flz::compress(*input, smallest);
        CHECK(flz::decompress(packed) == *input && flz::compress(*input, smallest) == packed);
        CHECK(as_records(packed, name));
        for (int trial = 0; trial < 20; ++trial) {
            Bytes bad = packed;
            bad[8 + rng() % (trial % 2 == 0 ? 20 : bad.size() - 8)] ^= static_cast<std::uint8_t>(1u << rng() % 8);
            try {
                (void)flz::decompress(bad);
            } catch (const flz::Error&) {
            }
        }
    }
    // A larger table is tried in parts; under limits of time and memory, where they allow it.
    const Bytes large = table_of_records(55000, 20, 4);
    flz::CompressOptions paced;
    paced.byte_codes = paced.xz_speed = true;
    paced.time_allowed = 100000;
    paced.memory_allowed = 40u << 20;
    for (const flz::CompressOptions& options : {smallest, paced}) {
        const Bytes packed = flz::compress(large, options);
        CHECK(flz::decompress(packed) == large);
        CHECK(as_records(packed, "records of 20 bytes"));
    }
    paced.memory_allowed = 5u << 20;
    CHECK(region_kinds(flz::compress(large, paced), large.size()).empty());
    for (const char* name : {"records_m4x.flz", "records2_m4x.flz"}) {
        CHECK(flz::decompress(read_file(dir / name)) == table_of_records(1500, 24, 6));
        CHECK(flz::describe(read_file(dir / name)) == "records of 24 bytes");
    }
}

// Text packed apart from other data: the stretches found, their table, and
// inputs of both through the slowest coding, whole and damaged.
void test_text_split(const fs::path& dir)
{
    namespace d = flz::detail;
    std::mt19937 rng(101);
    const auto mixed = [](std::size_t parts, std::uint32_t seed) {
        Bytes b;
        for (std::uint32_t i = 0; i < parts; ++i) {
            const Bytes text = generated_prose(40000 + 777 * i, seed + i, false), table = table_of_records(1500 + 10 * i, 24, seed + 50 + i);
            b.insert(b.end(), table.begin(), table.end());
            b.insert(b.end(), text.begin(), text.end());
        }
        return b;
    };
    const Bytes input = mixed(3, 7);
    const auto printable = [](std::span<const std::uint8_t> block) {
        return static_cast<std::size_t>(std::count_if(block.begin(), block.end(), [](std::uint8_t v) { return (v >= 32 && v < 127) || v == '\n' || v == '\t' || v == '\r'; }));
    };
    const std::vector<d::SampleRange> stretches = d::find_text_stretches(input, printable);
    // Drawn back to whole blocks from what lies partly in them, and only from that.
    std::vector<d::SampleRange> drawn{{1024, 8192}, {10240, 20480}, {30720, 31744}};
    d::keep_apart(drawn, {{0, 1100}, {3000, 3100}, {8000, 9000}, {20480, 21000}, {30000, 40000}});
    CHECK(drawn.size() == 2 && drawn[0].begin == 1536 && drawn[0].end == 7680 && drawn[1].begin == 10240 && drawn[1].end == 20480);
    CHECK(stretches.size() == 3 && stretches.back().end == input.size());
    const Bytes text = d::text_of(input, stretches);
    Bytes other = d::without_text(input, stretches);
    CHECK(d::repeats_of_text(text, other) * 100 < other.size());
    Bytes copies = other;
    copies.insert(copies.end(), text.begin(), text.begin() + 20000);
    CHECK(d::repeats_of_text(text, copies) > 15000 && d::repeats_of_text(text, copies) < 25000);
    d::put_text(text, stretches, other);
    CHECK(other == input);
    Bytes table;
    d::write_text_table(table, stretches, 5);
    table.insert(table.end(), 6, 0);
    d::TextTable read;
    std::size_t at = 0;
    CHECK(d::read_text_table(table, at, input.size(), read) && at + 6 == table.size() && read.text == text.size() && read.packed_text == 5 && read.stretches.size() == 3 &&
          read.stretches.back().end == input.size());
    for (std::size_t cut = 0; cut < table.size() - 6; ++cut) {
        d::TextTable none;
        at = 0;
        CHECK(!d::read_text_table(std::span(table).first(cut), at, input.size(), none));
    }
    flz::CompressOptions smallest;
    smallest.context_model = true;
    smallest.level = flz::kMaxLevel;
    flz::CompressOptions paced;
    paced.byte_codes = paced.xz_speed = true;
    paced.time_allowed = 400000;
    for (const flz::CompressOptions& options : {smallest, paced}) {
        const Bytes packed = flz::compress(input, options);
        CHECK(flz::decompress(packed) == input && flz::compress(input, options) == packed);
        CHECK(region_kinds(packed, input.size()) == std::vector<d::CodeKind>{d::CodeKind::kTextApart});
        CHECK(flz::describe(packed).find("text apart (3) > text: words, version") == 0 && flz::describe(packed).find("; rest: records ") != std::string::npos);
    }
    // Where there is less of either, both ways are tried: a table of numbers
    // beside a text packs smaller apart from it. Not where there is very little.
    const auto small = [](std::size_t text_size, std::size_t rows) {
        Bytes b = table_of_records(rows, 24, 58);
        const Bytes prose = generated_prose(text_size, 59, false);
        b.insert(b.end(), prose.begin(), prose.end());
        return b;
    };
    const auto apart = [](const Bytes& of, const flz::CompressOptions& options) {
        const Bytes packed = flz::compress(of, options);
        CHECK(flz::decompress(packed) == of && flz::compress(of, options) == packed);
        return region_kinds(packed, of.size()) == std::vector<d::CodeKind>{d::CodeKind::kTextApart};
    };
    for (const flz::CompressOptions& options : {smallest, paced}) {
        CHECK(apart(small(50000, 800), options));
        CHECK(!apart(small(6000, 800), options));
        CHECK(!apart(small(50000, 200), options));
    }
    const Bytes good = read_file(dir / "mixed_m4x.flz");
    CHECK(flz::decompress(good) == mixed(2, 9));
    for (int trial = 0; trial < 30; ++trial) {
        Bytes bad = good;
        bad[8 + rng() % (trial % 3 != 0 ? 30 : bad.size() - 8)] ^= static_cast<std::uint8_t>(1u << rng() % 8);
        try {
            (void)flz::decompress(bad);
        } catch (const flz::Error&) {
        }
    }
}

// Programs: checksums of known messages; programs found at odd places and
// among damaged headers; lists of checksums left out where all of them follow
// from the pages; Alpha files taken apart and joined; and all of it through
// every coding, a time and a memory limit, whole and damaged.
void test_program_coding(const fs::path& dir)
{
    namespace d = flz::detail;
    using d::program_detail::Checksum;
    std::mt19937 rng(73);
    {
        const auto sum = [](std::uint8_t way, const std::string& message) {
            std::array<std::uint8_t, 32> to{};
            Checksum::write(way, std::span(reinterpret_cast<const std::uint8_t*>(message.data()), message.size()), to.data());
            std::string hex;
            for (std::size_t i = 0; i < Checksum::bytes(way); ++i)
                for (const int v : {to[i] >> 4, to[i] & 15})
                    hex.push_back("0123456789abcdef"[v]);
            return hex;
        };
        // The examples of FIPS 180-4.
        const std::string two = "abcdbcdecdefdefgefghfghighijhijkijkljklmklmnlmnomnopnopq";
        CHECK(sum(Checksum::kSha256, "abc") == "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad");
        CHECK(sum(Checksum::kSha256, "") == "e3b0c44298fc1c149afbf4c8996fb92427ae41e4649b934ca495991b7852b855");
        CHECK(sum(Checksum::kSha256, two) == "248d6a61d20638b8e5c026930c3e6039a33ce45964ff2167f6ecedd419db06c1");
        CHECK(sum(Checksum::kSha256, std::string(1000000, 'a')) == "cdc76e5c9914fb9281a1c7e284d73e67f1809a48a497200e046d39ccc7112cd0");
        CHECK(sum(Checksum::kSha256Short, "abc") == "ba7816bf8f01cfea414140de5dae2223b00361a3");
        CHECK(sum(Checksum::kSha1, "abc") == "a9993e364706816aba3e25717850c26c9cd0d89d");
        CHECK(sum(Checksum::kSha1, two) == "84983e441c3bd26ebaae4aa1f95129e5e54670f1");
        CHECK(sum(Checksum::kSha1, std::string(1000000, 'a')) == "34aa973cd4c4daa4f61eeb2bdbad27316534016f");
    }
    const Bytes program = signed_program(60000, 1), library = alpha_library(1500, 2), odd = alpha_library(700, 3, true), windows = windows_program(false, 30000, 5), windows64 = windows_program(true, 30000, 6), framed = framed_library(400, 7);
    // Several programs in noise.
    Bytes many(777);
    for (std::uint8_t& v : many)
        v = static_cast<std::uint8_t>(rng());
    std::vector<std::size_t> places;
    for (const Bytes* b : std::initializer_list<const Bytes*>{&program, &library, &odd, &program, &library}) {
        places.push_back(many.size());
        many.insert(many.end(), b->begin(), b->end());
        many.resize(many.size() + 1 + rng() % 90, 0x5A);
    }
    {
        const std::vector<d::ProgramFile> found = d::find_programs(many);
        CHECK(found.size() == places.size());
        for (std::size_t i = 0; i < std::min(found.size(), places.size()); ++i)
            CHECK(found[i].range.begin == places[i] && found[i].format == (i % 3 == 0 ? d::ProgramFormat::kMachO : d::ProgramFormat::kEcoff));
        CHECK(d::find_page_sums(many, found).size() == 4);
        CHECK(d::find_page_sums(signed_program(60000, 1, true), d::find_programs(signed_program(60000, 1, true))).size() == 1);
        const std::optional<d::ObjectStreams> streams = d::split_objects(many, found);
        Bytes back(many.size());
        CHECK(streams && d::join_objects(*streams, back) && back == many);
        // The tables of names are kept only where they do not follow from the names.
        if (streams)
            CHECK((*streams)[static_cast<std::size_t>(d::ObjectStream::kHash)].size() == 2 * 4 + 8 + 4 * (37 + 701));
        Bytes small(many.size() - 1);
        CHECK(!streams || !d::join_objects(*streams, small));
        for (int trial = 0; streams && trial < 400; ++trial) {
            d::ObjectStreams bad = *streams;
            Bytes& s = bad[trial % 2 == 0 ? static_cast<std::size_t>(d::ObjectStream::kLayout) : rng() % d::kObjectStreams];
            if (s.empty())
                continue;
            if (trial % 8 == 7)
                s.resize(rng() % s.size());
            else
                s[rng() % s.size()] ^= static_cast<std::uint8_t>(1u << rng() % 8);
            (void)d::join_objects(bad, back);
        }
    }
    // Damaged headers are read inside the input.
    for (int trial = 0; trial < 3000; ++trial) {
        Bytes bad = trial % 3 == 0 ? program : trial % 3 == 1 ? library : windows;
        for (int k = 0; k < 6; ++k)
            bad[4 + rng() % 900] = static_cast<std::uint8_t>(rng() % 3 == 0 ? 0xFF : rng());
        if (trial % 5 == 0)
            bad.resize(rng() % 2000);
        std::vector<d::FileRange> files;
        const std::vector<d::ProgramFile> found = d::find_programs(bad);
        for (const d::ProgramFile& f : found) {
            CHECK(f.range.begin < f.range.end && f.range.end <= bad.size());
            if (f.format == d::ProgramFormat::kEcoff)
                files.push_back(f.range);
        }
        for (const auto& sections : d::find_code_sections(bad, found))
            for (const d::CodeSection& c : sections)
                CHECK(c.offset + c.size <= bad.size());
        (void)d::find_relocations(bad, found);
        if (trial % 10 == 0)
            (void)d::find_page_sums(bad, found);
        for (const d::AlphaCode& c : d::find_alpha_code(bad, files, false))
            CHECK(c.offset + c.size <= bad.size());
    }
    struct Way {
        const char* name;
        flz::CompressOptions options;
        std::vector<d::CodeKind> many_kinds, program_kinds;
    };
    std::vector<Way> ways(6);
    ways[0].name = "context models at the highest level";
    ways[0].options.context_model = true;
    ways[0].options.level = flz::kMaxLevel;
    ways[1].name = "context models";
    ways[1].options.context_model = true;
    ways[2].name = "byte codes";
    ways[2].options.byte_codes = true;
    ways[3].name = "token cells";
    ways[3].options.token_cells = true;
    ways[4].name = "no time limit";
    ways[4].options.byte_codes = ways[4].options.xz_speed = true;
    ways[4].options.time_allowed = flz::kNoTimeLimit;
    ways[5].name = "a memory limit";
    ways[5].options = ways[4].options;
    ways[5].options.memory_allowed = 24u << 20;
    for (const Way& w : ways)
        for (const Bytes* input : std::initializer_list<const Bytes*>{&many, &program, &library, &odd, &framed, &windows, &windows64}) {
            const Bytes packed = flz::compress(*input, w.options);
            CHECK(flz::decompress(packed) == *input);
            const std::vector<d::CodeKind> kinds = region_kinds(packed, input->size());
            const bool sections_only = (input == &library || input == &odd || input == &framed) && (&w == &ways[1] || &w == &ways[2] || &w == &ways[3]);
            if (kinds != std::vector<d::CodeKind>{sections_only ? d::CodeKind::kObjects : d::CodeKind::kMachineCode}) {
                std::fprintf(stderr, "programs of %zu bytes are not coded as such with %s\n", input->size(), w.name);
                ++g_failures;
            }
            if (&w == &ways[0])
                CHECK(flz::compress(*input, w.options) == packed);
        }
    // Archives fixed when the coding was introduced: a signed program and an
    // Alpha library, with the instructions coded as such and without.
    for (const char* mode : {"_m4x.flz", "_m3y.flz"}) {
        CHECK(flz::decompress(read_file(dir / (std::string("programs") + mode))) == signed_program(20000, 9));
        CHECK(flz::decompress(read_file(dir / (std::string("alpha") + mode))) == alpha_library(300, 10));
    }
    CHECK(flz::describe(read_file(dir / "programs_m4x.flz")).find("Arm code (1), page checksums (2) > ") != std::string::npos);
    CHECK(flz::describe(read_file(dir / "alpha_m4x.flz")).find("Alpha code (1) > Alpha sections") != std::string::npos);
    // A database beside an Alpha program is opened as well.
    {
        const Bytes database = read_file(dir / "database_places.db");
        Bytes both = alpha_library(300, 10);
        flz::CompressOptions options;
        options.context_model = true;
        options.level = flz::kMaxLevel;
        const std::size_t alone = flz::compress(both, options).size();
        both.insert(both.end(), database.begin(), database.end());
        const Bytes packed = flz::compress(both, options);
        CHECK(flz::decompress(packed) == both && packed.size() < alone + database.size() / 7);
    }
    // The same with the models that code for every machine shares, and
    // Windows programs.
    CHECK(flz::decompress(read_file(dir / "programs2_m4x.flz")) == signed_program(20000, 9));
    CHECK(flz::decompress(read_file(dir / "alpha2_m4x.flz")) == alpha_library(300, 10));
    // Alpha code by the model that knows what each function does with the stack.
    CHECK(flz::decompress(read_file(dir / "framed_m4x.flz")) == framed_library(300, 57));
    CHECK(flz::decompress(read_file(dir / "alpha_parts_m4x.flz")) == alpha_library(1500, 9, false, true));  // the light version, and a table of addresses with two parts
    CHECK(flz::describe(read_file(dir / "framed_m4x.flz")).find("Alpha code (1) > Alpha sections") != std::string::npos);
    // The second version of the model of Arm's code.
    CHECK(flz::decompress(read_file(dir / "programs3_m4x.flz")) == signed_program(20000, 9));
    CHECK(flz::describe(read_file(dir / "programs3_m4x.flz")).find("Arm code (1), page checksums (2) > ") == 0);
    CHECK(flz::decompress(read_file(dir / "hinted_m4x.flz")) == hinted_program(false, 400, 13).bytes);
    CHECK(flz::decompress(read_file(dir / "hinted_elf_m4x.flz")) == hinted_program(true, 400, 14).bytes);
    for (const bool elf : {false, true}) {
        const Bytes good = read_file(dir / (elf ? "addresses_elf_m4x.flz" : "addresses_m4x.flz"));
        CHECK(flz::decompress(good) == addressed_program(hinted_program(elf, 400, elf ? 61 : 60), elf ? HintedFormat::kElf : HintedFormat::kMachO, true, 60, 62).bytes);
        CHECK(flz::describe(good).find(elf ? "Arm code (1), function addresses > " : "Arm code (2), function addresses > ") == 0);
    }
    CHECK(flz::decompress(read_file(dir / "names_elf_m4x.flz")) == named_program(NamedFormat::kElf, TreeOrder::kChildrenFirst, 300, 63).bytes);
    CHECK(flz::decompress(read_file(dir / "names_m4x.flz")) == named_program(NamedFormat::kMachO, TreeOrder::kByAddress, 300, 64, NamedExtra::kSameAddresses).bytes);
    CHECK(flz::decompress(read_file(dir / "names_sorted_m4x.flz")) == named_program(NamedFormat::kMachO, TreeOrder::kBySorting, 300, 65, NamedExtra::kKinds).bytes);
    CHECK(flz::decompress(read_file(dir / "names_others_m4x.flz")) == named_program(NamedFormat::kMachO, TreeOrder::kChildrenFirst, 300, 66, NamedExtra::kOthersSpelled).bytes);
    CHECK(flz::decompress(read_file(dir / "names_older_m4x.flz")) == named_program(NamedFormat::kMachO, TreeOrder::kChildrenFirst, 300, 67, NamedExtra::kOlder).bytes);
    for (const char* name : {"names_elf_m4x.flz", "names_m4x.flz", "names_sorted_m4x.flz", "names_others_m4x.flz", "names_older_m4x.flz"})
        CHECK(flz::describe(read_file(dir / name)).find(", tables of names (1) > ") != std::string::npos);
    CHECK(flz::decompress(read_file(dir / "windows_m4x.flz")) == windows_program(false, 20000, 11));
    CHECK(flz::decompress(read_file(dir / "windows64_m4x.flz")) == windows_program(true, 20000, 12));
    CHECK(flz::describe(read_file(dir / "windows_m4x.flz")).find("x86 code as instructions (1), relocation tables (1) > ") == 0);
    CHECK(flz::describe(read_file(dir / "windows64_m4x.flz")).find("x86-64 code as instructions (1), relocation tables (1) > ") == 0);
    // The second version of the models of x86 code.
    CHECK(flz::decompress(read_file(dir / "windows2_m4x.flz")) == windows_program(false, 20000, 11));
    CHECK(flz::decompress(read_file(dir / "windows2_64_m4x.flz")) == windows_program(true, 20000, 12));
    CHECK(flz::decompress(read_file(dir / "hinted_x86_64_m4x.flz")) == hinted_x86_program(HintedFormat::kMachO, 900, 15).bytes);
    CHECK(flz::decompress(read_file(dir / "hinted_x86_m4x.flz")) == hinted_x86_program(HintedFormat::kElf32, 900, 16).bytes);
    CHECK(flz::describe(read_file(dir / "hinted_x86_64_m4x.flz")).find("x86-64 code as instructions (2) > ") == 0);
    CHECK(flz::describe(read_file(dir / "hinted_x86_m4x.flz")).find("x86 code as instructions (2) > ") == 0);
    CHECK(flz::describe(read_file(dir / "windows2_m4x.flz")).find("x86 code as instructions (1), relocation tables (1) > ") == 0);
    CHECK(flz::describe(read_file(dir / "windows2_64_m4x.flz")).find("x86-64 code as instructions (1), relocation tables (1) > ") == 0);
    // The third version of the models of Arm's and of x86 code, which weigh the candidates for registers and places.
    CHECK(flz::decompress(read_file(dir / "programs4_m4x.flz")) == signed_program(20000, 9));
    CHECK(flz::decompress(read_file(dir / "hinted2_m4x.flz")) == hinted_program(false, 400, 13).bytes);
    CHECK(flz::decompress(read_file(dir / "windows3_m4x.flz")) == windows_program(false, 20000, 11));
    CHECK(flz::decompress(read_file(dir / "windows3_64_m4x.flz")) == windows_program(true, 20000, 12));
    CHECK(flz::decompress(read_file(dir / "hinted2_x86_64_m4x.flz")) == hinted_x86_program(HintedFormat::kMachO, 900, 15).bytes);
    CHECK(flz::decompress(read_file(dir / "hinted2_x86_m4x.flz")) == hinted_x86_program(HintedFormat::kElf32, 900, 16).bytes);
    CHECK(flz::describe(read_file(dir / "programs4_m4x.flz")).find("Arm code (1), page checksums (2) > ") == 0);
    CHECK(flz::describe(read_file(dir / "windows3_m4x.flz")).find("x86 code as instructions (1), relocation tables (1) > ") == 0);
    CHECK(flz::describe(read_file(dir / "windows3_64_m4x.flz")).find("x86-64 code as instructions (1), relocation tables (1) > ") == 0);
    // Damaged archives of programs are refused or give some bytes.
    for (const Way* w : {&ways[0], &ways[2]}) {
        const Bytes small = [&] {
            Bytes b = signed_program(20000, 9);
            for (const Bytes& more : {alpha_library(300, 10), windows_program(false, 17000, 11), windows_program(true, 17000, 12)})
                b.insert(b.end(), more.begin(), more.end());
            return b;
        }();
        const Bytes good = flz::compress(small, w->options);
        for (int trial = 0; trial < 400; ++trial) {
            Bytes bad = good;
            if (trial % 4 == 3)
                bad.resize(8 + rng() % (bad.size() - 8));
            else
                bad[8 + rng() % (trial % 2 == 0 ? 90 : bad.size() - 8)] ^= static_cast<std::uint8_t>(1u << rng() % 8);
            try {
                (void)flz::decompress(bad);
            } catch (const flz::Error&) {
            }
        }
    }
}

// Lists in a pool of pages hold what lists of their own memory hold, while
// they grow, shrink, are copied and are thrown away in any order.
void test_page_pool()
{
    using namespace flz::detail;
    using List = PoolVector<std::uint32_t>;
    std::mt19937 rng(77);
    PagePool pool;
    std::vector<List> lists(300, List(PoolAllocator<std::uint32_t>(pool)));
    std::vector<std::vector<std::uint32_t>> expected(lists.size());
    std::size_t largest = 0;
    for (int round = 0; round < 20000; ++round) {
        // The first lists grow past a page.
        const std::size_t i = rng() % 4 == 0 ? rng() % 3 : rng() % lists.size();
        const std::uint32_t action = rng() % 64;
        if (action == 0) {
            lists[i] = List(PoolAllocator<std::uint32_t>(pool));
            expected[i] = {};
        } else if (action < 4) {
            const std::size_t gone = expected[i].size() / (1 + rng() % 5);
            lists[i].erase(lists[i].begin(), lists[i].begin() + static_cast<std::ptrdiff_t>(gone));
            expected[i].erase(expected[i].begin(), expected[i].begin() + static_cast<std::ptrdiff_t>(gone));
        } else if (action == 4) {
            const std::size_t from = rng() % lists.size();
            lists[i] = lists[from];
            expected[i] = expected[from];
        } else {
            for (std::uint32_t n = rng() % (i < 3 ? 20000 : 40); n > 0; --n) {
                const std::uint32_t value = rng();
                lists[i].push_back(value);
                expected[i].push_back(value);
            }
        }
        largest = std::max(largest, lists[i].capacity());
    }
    for (std::size_t i = 0; i < lists.size(); ++i)
        CHECK(std::equal(lists[i].begin(), lists[i].end(), expected[i].begin(), expected[i].end()));
    CHECK(largest * sizeof(std::uint32_t) >= std::size_t{1} << 20);
}

// The code of a program is unpacked after the rest: each may take all the
// memory, so a limit that is enough for either costs little; and less than
// the models need goes to their light versions.
void test_memory_for_programs(const fs::path& dir)
{
    namespace d = flz::detail;
    const Bytes programs[] = {hinted_program(false, 900, 78).bytes, hinted_x86_program(HintedFormat::kElf32, 900, 80).bytes, hinted_x86_program(HintedFormat::kMachO, 900, 81).bytes, framed_library(900, 82)};
    const char* const names[] = {"light_arm.flz", "light_x86.flz", "light_x86_64.flz", "light_alpha.flz"};
    const Bytes rows = table_of_records(6000, 24, 79);
    for (std::size_t k = 0; k <= d::kMachines; ++k) {  // the last one is Alpha's
        Bytes program = programs[k];
        program.insert(program.end(), rows.begin(), rows.end());
        flz::CompressOptions options;
        options.xz_speed = true;
        options.time_allowed = flz::kNoTimeLimit;
        std::size_t last = 0, light = 0, full = 0;
        const std::size_t least = flz::compress(program, options).size();
        for (const std::uint64_t mib : {192u, 128u, 96u, 48u, 32u, 24u, 16u, 14u, 12u}) {
            options.memory_allowed = std::uint64_t{mib} << 20;
            const Bytes packed = flz::compress(program, options);
            CHECK(flz::decompress(packed) == program);
            CHECK(packed.size() * 100 >= last * 99);  // so little code is not always larger with smaller tables
            last = packed.size();
            if (region_kinds(packed, program.size()) != std::vector<d::CodeKind>{d::CodeKind::kMachineCode})
                continue;
            std::vector<d::CodeRegion> regions;
            d::ProgramTable table;
            std::size_t at = 9;  // after the size and the byte with the way of packing
            CHECK(d::read_code_regions(packed, at, program.size(), regions) && d::read_program_table(packed, at, program.size(), false, table));
            bool is_light = table.alpha_light;
            std::uint64_t memory = 0;
            if (k == d::kMachines) {
                CHECK(!table.alpha.empty());
                memory = d::alpha_memory(d::find_alpha_code(program, table.alpha, is_light)[0].size, table.alpha_bits, table.alpha_wide, is_light);
            } else {
                const d::MachineCode& m = table.machines[k];
                CHECK(table.asks() && !m.sections.empty() && !m.first);
                is_light = m.light;
                memory = d::code_memory(static_cast<d::Machine>(k), m, m.bytes());
            }
            CHECK(packed.size() * 100 < least * (is_light ? 200u : 110u));
            CHECK(memory + (std::uint64_t{4} << 20) <= options.memory_allowed);
            ++(is_light ? light : full);
        }
        CHECK(full != 0 && light != 0);
        // Where the time is too short for the version that weighs candidates, the plain one is taken.
        options.memory_allowed = flz::CompressOptions{}.memory_allowed;
        std::size_t plain = 0, ranked = 0;
        for (std::uint32_t time = 3200; k < d::kMachines && time <= 40000; time += time / 4) {
            options.time_allowed = time;
            const Bytes packed = flz::compress(program, options);
            CHECK(flz::decompress(packed) == program);
            if (region_kinds(packed, program.size()) != std::vector<d::CodeKind>{d::CodeKind::kMachineCode})
                continue;
            std::vector<d::CodeRegion> regions;
            d::ProgramTable table;
            std::size_t at = 9;
            CHECK(d::read_code_regions(packed, at, program.size(), regions) && d::read_program_table(packed, at, program.size(), false, table));
            CHECK(!table.machines[k].light);
            ++(table.machines[k].ranked ? ranked : plain);
        }
        CHECK(k == d::kMachines || (plain != 0 && ranked != 0));
        // Archives of the light versions, which every later version reads.
        CHECK(flz::decompress(read_file(dir / names[k])) == programs[k]);
    }
    // Code for two machines: neither goes without a model for the sake of the other's while there is room for both.
    {
        Bytes both = programs[0];
        both.insert(both.end(), programs[2].begin(), programs[2].end());
        flz::CompressOptions options;
        options.xz_speed = true;
        options.time_allowed = flz::kNoTimeLimit;
        std::size_t last = 0;
        for (const std::uint64_t mib : {0u, 128u, 96u, 80u, 64u, 56u, 48u}) {
            options.memory_allowed = mib << 20;
            const Bytes packed = flz::compress(both, options);
            CHECK(flz::decompress(packed) == both);
            CHECK(packed.size() * 100 >= last * 99);
            last = packed.size();
            std::vector<d::CodeRegion> regions;
            d::ProgramTable table;
            std::size_t at = 9;
            CHECK(d::read_code_regions(packed, at, both.size(), regions) && d::read_program_table(packed, at, both.size(), false, table));
            const d::MachineCode &arm = table.machines[0], &x86 = table.machines[2];
            CHECK(!arm.sections.empty() && !x86.sections.empty());
            CHECK(mib == 0 || d::code_memory(d::Machine::kArm, arm, arm.bytes()) + d::code_memory(d::Machine::kX86_64, x86, x86.bytes()) <= options.memory_allowed);
        }
    }
    // The light version for Alpha's code where the table of addresses has two parts.
    {
        const Bytes program = alpha_library(1500, 9, false, true);
        flz::CompressOptions options;
        options.xz_speed = true;
        options.time_allowed = flz::kNoTimeLimit;
        std::size_t light = 0;
        for (const std::uint64_t mib : {0u, 48u, 32u, 24u}) {
            options.memory_allowed = mib << 20;
            const Bytes packed = flz::compress(program, options);
            CHECK(flz::decompress(packed) == program);
            std::vector<d::CodeRegion> regions;
            d::ProgramTable table;
            std::size_t at = 9;
            if (d::read_code_regions(packed, at, program.size(), regions) && !regions.empty() && regions[0].kind == d::CodeKind::kMachineCode && d::read_program_table(packed, at, program.size(), false, table))
                light += !table.alpha.empty() && table.alpha_light;
        }
        CHECK(light != 0);
    }
    // Code with more instructions than any program has in as many bytes takes
    // more memory than is reckoned for it at first: under a limit it is taken only where there is enough.
    std::mt19937 rng(83);
    for (std::size_t k = 1; k <= 2; ++k) {
        Bytes program = programs[k];
        const auto sections = d::find_code_sections(program, d::find_programs(program))[k];
        CHECK(!sections.empty());
        for (const d::CodeSection& s : sections)
            for (std::uint64_t i = s.size / 2; i < s.size; ++i)
                program[static_cast<std::size_t>(s.offset + i)] = static_cast<std::uint8_t>(0x50 + rng() % 16);  // PUSH and POP
        std::size_t taken = 0;
        for (const std::uint64_t mib : {0u, 64u, 32u, 28u, 24u, 22u, 20u, 18u, 16u}) {
            flz::CompressOptions options;
            options.xz_speed = true;
            options.time_allowed = flz::kNoTimeLimit;
            options.memory_allowed = mib << 20;
            const Bytes packed = flz::compress(program, options);
            CHECK(flz::decompress(packed) == program);
            if (region_kinds(packed, program.size()) != std::vector<d::CodeKind>{d::CodeKind::kMachineCode})
                continue;
            std::vector<d::CodeRegion> regions;
            d::ProgramTable table;
            std::size_t at = 9;
            CHECK(d::read_code_regions(packed, at, program.size(), regions) && d::read_program_table(packed, at, program.size(), false, table));
            const auto machine = static_cast<d::Machine>(k);
            const d::MachineCode& m = table.machines[k];
            Bytes code;
            for (const d::CodeSection& s : m.sections)
                code.insert(code.end(), program.begin() + static_cast<std::ptrdiff_t>(s.offset), program.begin() + static_cast<std::ptrdiff_t>(s.offset + s.size));
            const std::size_t size = code.size();
            std::uint64_t instructions = 0;
            d::encode_machine_code(machine, m, std::move(code), {}, {}, &instructions);
            CHECK(instructions * 2 > size && d::code_memory(machine, m, size, instructions) > d::code_memory(machine, m, size));
            CHECK(mib == 0 || d::code_memory(machine, m, size, instructions) + (std::uint64_t{4} << 20) <= options.memory_allowed);
            ++taken;
        }
        CHECK(taken > 1 && taken < 9);
    }
}

void test_corrupt_input(const fs::path& dir)
{
    std::atomic<std::size_t> rejected{0}, decoded{0}, next{0};
    std::vector<Bytes> archives;
    for (const char* name : {"sample_txt_m3.flz", "sample_bin_m3.flz", "sample_bin_m0.flz", "sample_txt_m3x.flz", "sample_bin_m3x.flz", "sample_txt_m4x.flz", "sample_txt_m3xh.flz", "sample_bin_m3xh.flz", "sample_txt_m3y.flz", "sample_bin_m3y.flz", "exe_arm64_m3x.flz", "exe_x86_64_m3x.flz", "sample_txt_m4z.flz", "exe_x86_m3x.flz", "exe_x86_m3y.flz", "xml_m3x.flz", "xml_m3y.flz", "source_m3x.flz", "source_m3y.flz", "source_m3z.flz", "raw_m3x.flz", "raw_m3y.flz", "raw_xtrans_m3x.flz", "raw_fuji_m3x.flz", "raw_xtrans_net_m3x.flz", "raw_fuji_net_m3x.flz", "raw_xtrans_r.flz", "raw_fuji_r.flz", "raw_jpeg_m3x.flz", "raw_ljpeg_m3x.flz",
                             "raw_nikon_m3x.flz", "raw_packed_m3y.flz", "raw_olympus_m3x.flz", "raw_sony_m3x.flz",
                             "raw_panasonic_m3x.flz", "raw_phase_one_m3x.flz", "raw_net_m3x.flz", "raw_nikon_net_m3x.flz", "jpeg_progressive_m3x.flz", "png_pillow_m3x.flz",
                             "png_rgb16_m3y.flz", "png_pillow_net_m3x.flz", "png_rgba_net_m3x.flz", "pdf_m3y.flz", "pdf_m3x.flz",
                             "video_m3y.flz", "video_m3x.flz", "zip_m3y.flz", "zip_m3x.flz", "numbers_m3y.flz", "numbers_m3x.flz",
                             "samples_m3y.flz", "samples_m3x.flz", "samples_shared_m3y.flz", "samples_shared_m3x.flz", "samples_speed.flz", "records_m3y.flz", "columns_m3y.flz", "kinds_m3y.flz", "words_v5.flz",
                             "words_m4x.flz", "words2_m4x.flz", "words3_m4x.flz", "words4_m4x.flz", "words6_m4x.flz", "words6_all_m4x.flz", "pdf_text_m3x.flz", "pdf_text_followed_m3x.flz", "gif_m3x.flz",
                             "databases_m3y.flz", "programs_m3y.flz", "alpha_m3y.flz",
                             "raw_speed.flz"})
        archives.push_back(read_file(dir / name));
    // Token cells in several blocks, with repeats, with small tables, and
    // with limits that are reached.
    {
        const Bytes text = generated_text(400000, 8);
        for (const flz::detail::TokenLimits& limits : {flz::detail::TokenLimits{10, 22, 22}, flz::detail::TokenLimits{10, 6, 6}}) {
            const Bytes stream = flz::detail::encode_token_cells(text, flz::kDefaultLevel, limits);
            Bytes container(8);
            flz::detail::store_le32(container.data(), static_cast<std::uint32_t>(text.size()));
            flz::detail::store_le32(container.data() + 4, static_cast<std::uint32_t>(stream.size()));
            container.insert(container.end(), stream.begin(), stream.end());
            CHECK(flz::decompress(container) == text);
            archives.push_back(container);
        }
    }
    // An archive with camera data kept as it is.
    {
        flz::CompressOptions options;
        options.context_model = true;
        archives.push_back(flz::compress(opaque_raw(true), options));
    }
    // Archives with code region tables.
    for (const auto& [name, data] : executables()) {
        if (name != "universal Mach-O" && name != "x86 ELF" && name != "x86-64 ELF with unwind tables" && name != "Arm ELF with unwind tables")
            continue;
        flz::CompressOptions options;
        options.context_model = true;
        archives.push_back(flz::compress(data, options));
        options.context_model = false;
        options.byte_codes = true;
        archives.push_back(flz::compress(data, options));
    }
    // A trial of a text coded after the primer reads the primer first, and one
    // of data coded by the slower models takes about as long, a tenth of a
    // second: fewer of them.
    const std::size_t slower = archives.size();
    for (const char* name : {"words7_m4x.flz", "words7_list_m4x.flz", "words8_list_slow.flz", "renamed_m4x.flz", "words7_renamed_m4x.flz", "words8_renamed_slow.flz",
                             "words10_table_slow.flz", "words10_table_alone.flz", "words12_m4x.flz", "words13_slow.flz", "number_rules_slow.flz", "programs_m4x.flz", "alpha_m4x.flz", "programs2_m4x.flz", "programs3_m4x.flz", "windows2_m4x.flz", "windows2_64_m4x.flz", "alpha2_m4x.flz", "framed_m4x.flz", "windows_m4x.flz", "windows64_m4x.flz", "gif_m4x.flz", "gif2_m4x.flz", "databases_m4x.flz", "records_m4x.flz", "records2_m4x.flz", "mixed_m4x.flz",
                             "slow_molecules.flz", "slow_stars.flz", "slow_rows.flz", "slow_text.flz", "slow_scan.flz", "slow_arm.flz", "slow_arm2.flz", "slow_x86.flz", "slow_x86_64.flz", "slow_x86_2.flz", "slow_x86_64_2.flz",
                             "slow_alpha.flz", "slow_framed.flz", "slow_gif.flz", "slow_gif2.flz", "slow_records.flz", "slow_records2.flz"})
        archives.push_back(read_file(dir / name));
    const std::size_t slowest = archives.size();
    for (const char* name : {"slow_hinted.flz", "slow_hinted_windows.flz", "slow_addresses.flz", "addresses_m4x.flz", "addresses_elf_m4x.flz", "names_m4x.flz", "names_elf_m4x.flz", "names_sorted_m4x.flz", "names_others_m4x.flz", "names_older_m4x.flz", "bitmaps_m4x.flz"})
        archives.push_back(read_file(dir / name));
    const auto damage = [&](std::size_t a) {
        const Bytes& good = archives[a];
        std::mt19937 rng(static_cast<std::uint32_t>(a + 1));
        for (int trial = 0; trial < (a >= slowest ? 20 : a >= slower ? 200 : 3000); ++trial) {
            Bytes bad = good;
            switch (trial % 4) {
                case 0:  // a few flipped bits
                    for (int k = 0; k < 1 + trial % 3; ++k)
                        bad[8 + rng() % (bad.size() - 8)] ^= static_cast<std::uint8_t>(1u << (rng() % 8));
                    break;
                case 1:  // truncated
                    bad.resize(rng() % bad.size());
                    break;
                case 2:  // random bytes after the header
                    for (std::size_t k = 9; k < bad.size(); ++k)
                        bad[k] = static_cast<std::uint8_t>(rng());
                    break;
                default:  // wrong sizes in the container header
                    bad[rng() % 8] = static_cast<std::uint8_t>(rng());
                    break;
            }
            try {
                (void)flz::decompress(bad);
                ++decoded;
            } catch (const flz::Error&) {
                ++rejected;
            } catch (const std::bad_alloc&) {
                ++rejected;  // a damaged size field may ask for more memory than exists
            }
        }
    };
    std::vector<std::future<void>> workers;
    for (int k = 0; k < 4; ++k)
        workers.push_back(std::async(std::launch::async, [&] {
            for (std::size_t a; (a = next++) < archives.size();)
                damage(a);
        }));
    for (std::future<void>& w : workers)
        w.get();
    CHECK(rejected > 0);
    std::printf("  corrupt input: %zu rejected, %zu decoded to garbage\n", rejected.load(), decoded.load());
}


// ---- Archives of directories (tools/archive.hpp) -------------------------

void test_half_floats()
{
    using namespace flz_archive;
    // Every 16-bit number comes back from its 32-bit value.
    int wrong = 0;
    for (std::uint32_t h = 0; h < 0x10000; ++h) {
        if (((h >> 10) & 0x1F) == 31 && (h & 0x3FF) != 0)
            continue;  // NaN payloads are not kept
        wrong += half_of(single_of(static_cast<std::uint16_t>(h))) != h;
    }
    CHECK(wrong == 0);
#if defined(__FLT16_MAX__)
    // Rounding agrees with the compiler's own conversion (ties to even).
    std::mt19937 rng(7);
    std::vector<std::uint32_t> words = {0, 0x80000000u, 0x00000001u, 0x33000000u, 0x33000001u, 0x337FFFFFu, 0x33800000u,
                                        0x387FFFFFu, 0x387FE000u, 0x387FF000u, 0x38800000u, 0x3F800000u, 0x3F801000u,
                                        0x3F803000u, 0x477FE000u, 0x477FEFFFu, 0x477FF000u, 0x7F7FFFFFu, 0x7F800000u};
    for (int i = 0; i < 2000000; ++i)
        words.push_back(static_cast<std::uint32_t>(rng()));
    for (std::uint32_t u = 0x33000000u; u < 0x39000000u; u += 0x1FFFu)
        words.push_back(u);  // across the 16-bit subnormals
    wrong = 0;
    for (std::uint32_t u : words) {
        const float f = std::bit_cast<float>(u);
        if (f != f)
            continue;
        if (half_of(u) != std::bit_cast<std::uint16_t>(static_cast<_Float16>(f)) && wrong++ == 0)
            std::fprintf(stderr, "half_of(0x%08X) = 0x%04X\n", u, half_of(u));
    }
    CHECK(wrong == 0);
#endif
}

// Little-endian 32-bit floats around zero, like the weights of a network,
// with zeros, values too small or too large for 16 bits, infinities and NaNs.
Bytes network_weights(std::size_t count, std::uint32_t seed)
{
    std::mt19937 rng(seed);
    Bytes out;
    for (std::size_t i = 0; i < count; ++i) {
        // About normal with a standard deviation of 0.05: a sum of four
        // uniform 32-bit draws, whose standard deviation is 2^32 / sqrt(3).
        const std::int64_t sum = static_cast<std::int64_t>(rng()) + static_cast<std::int64_t>(rng()) +
                                 static_cast<std::int64_t>(rng()) + static_cast<std::int64_t>(rng()) - (std::int64_t{1} << 33);
        float w = static_cast<float>(sum) * 2.0163725e-11f;
        const std::uint32_t pick = static_cast<std::uint32_t>(rng() % 1000);
        if (pick < 10)
            w = 0.0f;
        else if (pick < 15)
            w *= 1e-4f;  // below the 16-bit normal range
        else if (pick == 15)
            w = 70000.0f;
        else if (pick == 16)
            w = std::bit_cast<float>(0x7F800000u);
        else if (pick == 17)
            w = std::bit_cast<float>(0x7FC12345u);
        const std::uint32_t u = std::bit_cast<std::uint32_t>(w);
        for (int k = 0; k < 4; ++k)
            out.push_back(static_cast<std::uint8_t>(u >> (8 * k)));
    }
    return out;
}

void test_float_runs()
{
    using namespace flz_archive;
    Bytes data(3001, 0xFF);  // all ones: not a number at any alignment
    const Bytes weights = network_weights(5000, 3);
    data.insert(data.end(), weights.begin(), weights.end());
    data.insert(data.end(), 2000, 0xFF);
    const std::vector<FloatRun> runs = find_float_runs(data);
    CHECK(runs.size() == 1);
    if (runs.size() == 1) {
        CHECK(runs[0].offset % 4 == 3001 % 4);
        CHECK(runs[0].offset >= 3001 && runs[0].offset <= 3001 + 64);
        CHECK(runs[0].offset + 4 * runs[0].words >= 3001 + weights.size() - 256);
        CHECK(runs[0].offset + 4 * runs[0].words <= 3001 + weights.size());
    }
    Bytes split = data;
    const std::vector<FloatException> exceptions = split_runs(split, runs);
    CHECK(split != data);
    CHECK(!exceptions.empty() && exceptions.size() < 200);
    Bytes back = split;
    join_runs(back, runs, exceptions);
    CHECK(back == data);
    // The roundings are the 16-bit values, in order.
    bool same = !runs.empty();
    for (std::uint64_t i = 0; same && i < runs[0].words; ++i) {
        const std::uint32_t u = load32(data.data() + runs[0].offset + 4 * i);
        same = (split[runs[0].offset + 2 * i] | split[runs[0].offset + 2 * i + 1] << 8) == half_of(u);
    }
    CHECK(same);
    // Damage is caught.
    Bytes bad = split;
    if (!runs.empty()) {
        bad[runs[0].offset + 3 * runs[0].words + 5] = 0xFF;  // a remainder far out of range
        bool threw = false;
        try {
            join_runs(bad, runs, exceptions);
        } catch (const std::runtime_error&) {
            threw = true;
        }
        CHECK(threw);
    }
    std::vector<FloatException> missing = exceptions;
    missing.pop_back();
    bool threw = false;
    try {
        Bytes again = split;
        join_runs(again, runs, missing);
    } catch (const std::runtime_error&) {
        threw = true;
    }
    CHECK(threw);
}

void test_anchors()
{
    using namespace flz_archive;
    // The same bytes give the same anchors whatever came before them, 0xFF
    // and zero bytes included.
    std::mt19937 rng(5);
    Bytes body(200000);
    for (std::size_t i = 0; i < body.size(); ++i)
        body[i] = i % 97 < 5 ? 0xFF : i % 89 < 5 ? 0 : static_cast<std::uint8_t>(rng());
    const auto anchors_after = [&](const Bytes& before) {
        std::vector<std::pair<std::size_t, std::uint64_t>> found;
        AnchorHash hash;
        for (std::uint8_t b : before)
            hash.feed(b, [](std::uint64_t) {});
        for (std::size_t i = 0; i < body.size(); ++i)
            hash.feed(body[i], [&](std::uint64_t a) {
                if (i >= kAnchorBytes)
                    found.push_back({i, a});
            });
        return found;
    };
    const auto plain = anchors_after({});
    CHECK(plain.size() > 10);
    CHECK(anchors_after(Bytes(1000, 0xFF)) == plain);
    CHECK(anchors_after(Bytes(777, 0x00)) == plain);
    Bytes noise(5000);
    for (auto& b : noise)
        b = static_cast<std::uint8_t>(rng());
    CHECK(anchors_after(noise) == plain);
}

void write_bytes(const fs::path& p, const Bytes& data)
{
    fs::create_directories(p.parent_path());
    std::ofstream out(p, std::ios::binary | std::ios::trunc);
    out.write(reinterpret_cast<const char*>(data.data()), static_cast<std::streamsize>(data.size()));
}

// Whether two trees hold the same entries: types, bytes, link targets,
// permissions and modification times, as the system keeps them.
bool same_tree(const fs::path& a, const fs::path& b)
{
    std::vector<std::string> left, right;
    for (const auto& e : fs::recursive_directory_iterator(a))
        left.push_back(flz_files::text(fs::relative(e.path(), a)));
    for (const auto& e : fs::recursive_directory_iterator(b))
        right.push_back(flz_files::text(fs::relative(e.path(), b)));
    std::sort(left.begin(), left.end());
    std::sort(right.begin(), right.end());
    if (left != right)
        return false;
    left.push_back("");
    for (const std::string& rel : left) {
        const fs::path pa = rel.empty() ? a : a / flz_files::path_of(rel), pb = rel.empty() ? b : b / flz_files::path_of(rel);
        const flz_files::Details da = flz_files::details_of(pa), db = flz_files::details_of(pb);
        if (da.type != db.type || da.seconds != db.seconds || da.nanoseconds != db.nanoseconds)
            return false;
        if (da.type == flz_files::Type::kLink) {
            if (flz_files::link_target(pa) != flz_files::link_target(pb))
                return false;
            continue;
        }
        if (da.mode != db.mode)
            return false;
        if (da.type == flz_files::Type::kFile && read_file(pa) != read_file(pb))
            return false;
    }
    return true;
}

// A scanned page of one bit a pixel: rows of 216 bytes, each much like the one above.
Bytes generated_scan(std::size_t rows, std::uint32_t seed)
{
    std::mt19937 rng(seed);
    Bytes out, row(216, 0);
    for (std::size_t y = 0; y < rows; ++y) {
        const std::uint32_t changes = rng() % 4;
        for (std::uint32_t k = 0; k < changes; ++k) {
            const std::uint32_t at = rng() % 216, bit = rng() % 8;
            row[at] ^= static_cast<std::uint8_t>(0xFFu << bit);
        }
        out.insert(out.end(), row.begin(), row.end());
    }
    return out;
}

// A table of records of 14 bytes: a number that counts, one that wanders, and a kind.
Bytes generated_table(std::size_t records, std::uint32_t seed)
{
    std::mt19937 rng(seed);
    Bytes out;
    std::uint32_t count = 1000 * seed, level = 1u << 20;
    for (std::size_t i = 0; i < records; ++i) {
        ++count;
        level += rng() % 512;
        level -= 255;
        const std::uint32_t kind = rng() % 5;
        for (int k = 0; k < 4; ++k)
            out.push_back(static_cast<std::uint8_t>(count >> (8 * k)));
        for (int k = 0; k < 4; ++k)
            out.push_back(static_cast<std::uint8_t>(level >> (8 * k)));
        out.insert(out.end(), {static_cast<std::uint8_t>(kind), 0, 9, static_cast<std::uint8_t>(kind * 3), 0, 0xFF});
    }
    return out;
}

// Binary files that have little in common are packed in pieces of their own,
// files of a kind in one, and neither way makes an archive larger.
void test_archive_parts()
{
    const fs::path base = fs::temp_directory_path() / ("flz_archive_parts_" + std::to_string(process_id()));
    fs::remove_all(base);
    const fs::path unlike = base / "unlike", alike = base / "alike";
    const Bytes scan = generated_scan(1200, 3), table = generated_table(12000, 5);
    Bytes noise(20000);
    std::mt19937 rng(41);
    for (std::uint8_t& b : noise)
        b = static_cast<std::uint8_t>(rng() % 11 * 23);
    write_bytes(unlike / "page", scan);
    write_bytes(unlike / "rows", table);
    write_bytes(unlike / "tiny", Bytes{1, 2, 3, 0, 0, 7});
    write_bytes(unlike / "values", noise);
    write_bytes(unlike / "nothing", {});
    for (std::uint32_t k = 0; k < 24; ++k)
        write_bytes(alike / ("table" + std::to_string(k) + ".tab"), generated_table(500, 100 + k));
    struct Packed {
        std::uintmax_t size = 0;
        std::size_t pieces = 0, files = 0;
    };
    int round = 0;
    const auto pack = [&](const fs::path& dir, const flz_archive::PackOptions& how) {
        Packed p;
        flz_archive::PackOptions options = how;
        options.report = [&p](const std::string& line) {
            p.pieces += line.find("binary, piece") != std::string::npos ? 1 : 0;
            p.files += line.rfind("  ", 0) == 0 && line.rfind("  coding", 0) != 0 ? 1 : 0;
        };
        const std::string name = "round" + std::to_string(round++);
        flz_archive::pack_directory(dir, base / (name + ".flza"), options);
        flz_archive::unpack_archive(base / (name + ".flza"), base / name);
        CHECK(same_tree(dir, base / name));
        p.size = fs::file_size(base / (name + ".flza"));
        return p;
    };
    flz_archive::PackOptions usual, models, fast, slowest, spread;
    models.smallest = true;
    models.level = 4;
    slowest = models;
    slowest.xz_speed = true;
    slowest.time_allowed = flz::kNoTimeLimit;
    fast.xz_speed = true;
    // The coders that follow one length of records gain by the cuts, unless a
    // map tells them of the parts; byte codes lose by them on these files. The
    // smaller is kept.
    Bytes joined = scan;
    joined.insert(joined.end(), {1, 2, 3, 0, 0, 7});
    joined.insert(joined.end(), table.begin(), table.end());
    joined.insert(joined.end(), noise.begin(), noise.end());
    for (const flz_archive::PackOptions& options : {usual, models, fast, slowest}) {
        const bool cut = options.smallest;
        flz::CompressOptions whole;
        whole.level = options.level;
        whole.context_model = options.smallest;
        whole.byte_codes = !options.smallest;
        whole.xz_speed = options.xz_speed;
        whole.time_allowed = options.time_allowed;
        const std::size_t as_one = flz::compress(joined, whole).size();
        const Packed apart = pack(unlike, options), together = pack(alike, options);
        CHECK(apart.pieces >= (cut ? 2u : 1u) && apart.pieces <= 4 && apart.files == 4);
        CHECK(apart.size < as_one + 300);  // an archive holds the names too
        CHECK(together.pieces == 1 && together.files == 24);
    }
    // Levels for speed join them; pieces shorter than the files hold up too.
    flz_archive::PackOptions quick;
    quick.level = 1;
    CHECK(pack(unlike, quick).pieces == 1);
    spread.piece_size = 64 * 1024;
    const Packed short_pieces = pack(unlike, spread);
    CHECK(short_pieces.pieces >= 7 && short_pieces.files == 4);
    // The same files make the same archive.
    (void)pack(unlike, usual);
    CHECK(read_file(base / ("round" + std::to_string(round - 1) + ".flza")) == read_file(base / "round0.flza"));
    fs::remove_all(base);
}

bool unpack_fails(const fs::path& archive)
{
    try {
        flz_archive::unpack_archive(archive, {});
    } catch (const flz::Error&) {
        return true;
    }
    return false;
}

void test_archive()
{
    const fs::path base = fs::temp_directory_path() / ("flz_archive_test_" + std::to_string(process_id()));
    fs::remove_all(base);
    const fs::path src = base / "src";
    fs::create_directories(src / "empty folder");
    write_bytes(src / "docs" / "notes.txt", generated_text(300000, 5));
    write_bytes(src / "docs" / "page.xml", generated_xml(40000, 9));
    for (const auto& [name, data] : executables()) {
        std::string file = name;
        std::replace(file.begin(), file.end(), ' ', '_');
        write_bytes(src / "bin" / file, data);
    }
    // 32-bit weights and their 16-bit twin, each behind a header of its own.
    const Bytes weights = network_weights(600000, 21);  // twin over 1 MiB: a large file
    Bytes w32(97, 0x5A), w16(64, 0xA5);
    w32.insert(w32.end(), weights.begin(), weights.end());
    for (std::size_t i = 0; i + 4 <= weights.size(); i += 4) {
        const std::uint16_t h = flz_archive::half_of(flz_archive::load32(weights.data() + i));
        w16.push_back(static_cast<std::uint8_t>(h));
        w16.push_back(static_cast<std::uint8_t>(h >> 8));
    }
    w32.insert(w32.end(), 50, 0x11);
    write_bytes(src / "models" / "net.w32", w32);
    write_bytes(src / "models" / "half" / "net.w16", w16);
    Bytes photo{0xFF, 0xD8, 0xFF, 0xE0};
    std::mt19937 rng(17);
    for (int i = 0; i < 100000; ++i)
        photo.push_back(static_cast<std::uint8_t>(rng()));
    write_bytes(src / "photo.jpg", photo);
    Bytes small(3000);
    for (auto& b : small)
        b = static_cast<std::uint8_t>(rng() % 7);
    write_bytes(src / "small.bin", small);
    write_bytes(src / "empty.dat", {});
    flz_files::make_link("docs/notes.txt", src / "notes link");
    flz_files::make_link("/nowhere/at/all", src / "dangling");
    // Raw photographs: in small pieces they run on into the next piece and
    // are coded as they are; in whole pieces each one's sensor data is found.
    const Bytes raw_bayer = generated_raw(small_raw()), raw_xtrans = generated_raf(small_raf(), true, false),
                raw_fuji = generated_raf(small_fuji_raf(), true, false);
    write_bytes(src / "photos" / "a.arw", raw_bayer);
    write_bytes(src / "photos" / "b.raf", raw_xtrans);
    write_bytes(src / "photos" / "c.raf", raw_fuji);
    // JPEG files, one with a thumbnail and restart markers.
    JpegSpec picture;
    picture.width = 640;
    picture.height = 480;
    picture.seed = 140;
    const Bytes jpeg_a = generated_jpeg(picture);
    picture.seed = 141;
    picture.thumbnail = true;
    picture.restart = 4;
    const Bytes jpeg_b = generated_jpeg(picture);
    write_bytes(src / "photos" / "d.jpg", jpeg_a);
    write_bytes(src / "photos" / "e.jpg", jpeg_b);
    flz_files::set_mode(src / "docs" / "notes.txt", 0640);
    flz_files::set_mode(src / "bin", 0750);
    for (const char* name : {"docs/notes.txt", "notes link", "empty folder"})
        flz_files::set_time(src / flz_files::path_of(name), 1500000000, 123456789);

    // Small pieces: files span pieces and executables are aligned in them.
    // The third round packs to unpack as fast as xz.
    for (const int round : {0, 1, 2}) {
        const bool smallest = round == 1;
        flz_archive::PackOptions options;
        options.xz_speed = round == 2;
        options.piece_size = 64 * 1024;
        options.slow_piece_size = 16 * 1024;
        options.smallest = smallest;
        const std::string suffix = round == 0 ? "" : round == 1 ? "_x" : "_s";
        const fs::path archive = base / ("small" + suffix + ".flza");
        flz_archive::pack_directory(src, archive, options);
        const fs::path out = base / ("out" + suffix);
        flz_archive::unpack_archive(archive, out);
        CHECK(same_tree(src, out));
        CHECK(!unpack_fails(archive));
        bool refused = false;  // only into a new directory
        try {
            flz_archive::unpack_archive(archive, out);
        } catch (const flz::Error&) {
            refused = true;
        }
        CHECK(refused);
    }

    // Whole pieces: the 32-bit weights are packed against their twin.
    const fs::path archive = base / "whole.flza";
    flz_archive::pack_directory(src, archive, {});
    flz_archive::unpack_archive(archive, base / "out_whole");
    CHECK(same_tree(src, base / "out_whole"));
    // One piece at a time, the low-memory way, unpacks the same.
    flz_archive::UnpackOptions one_at_a_time;
    one_at_a_time.decode_ahead = 0;
    flz_archive::unpack_archive(base / "small.flza", base / "out_low", one_at_a_time);
    CHECK(same_tree(src, base / "out_low"));
    const auto packed_alone = [&](const fs::path& file) {
        const fs::path dir = base / ("alone_" + file.filename().string());
        write_bytes(dir / file.filename(), read_file(file));
        flz_archive::pack_directory(dir, dir.string() + ".flza", {});
        return fs::file_size(dir.string() + ".flza");
    };
    const std::uintmax_t both = [&] {
        const fs::path dir = base / "pair";
        write_bytes(dir / "net.w32", w32);
        write_bytes(dir / "net.w16", w16);
        flz_archive::pack_directory(dir, dir.string() + ".flza", {});
        return fs::file_size(dir.string() + ".flza");
    }();
    const std::uintmax_t apart = packed_alone(src / "models" / "net.w32") + packed_alone(src / "models" / "half" / "net.w16");
    CHECK(both * 10 < apart * 8);
    // Raw photographs in one archive pack as small as each packed alone.
    const std::uintmax_t photos = [&] {
        const fs::path dir = base / "photos";
        write_bytes(dir / "a.arw", raw_bayer);
        write_bytes(dir / "b.raf", raw_xtrans);
        write_bytes(dir / "c.raf", raw_fuji);
        flz_archive::pack_directory(dir, dir.string() + ".flza", {});
        flz_archive::unpack_archive(dir.string() + ".flza", base / "out_photos");
        CHECK(same_tree(dir, base / "out_photos"));
        return fs::file_size(dir.string() + ".flza");
    }();
    const std::uintmax_t photos_apart =
        packed_alone(src / "photos" / "a.arw") + packed_alone(src / "photos" / "b.raf") + packed_alone(src / "photos" / "c.raf");
    CHECK(photos * 100 < photos_apart * 101);
    // JPEG files among the compressed media are coded through their coefficients.
    const std::uintmax_t pictures = [&] {
        const fs::path dir = base / "pictures";
        write_bytes(dir / "d.jpg", jpeg_a);
        write_bytes(dir / "e.jpg", jpeg_b);
        flz_archive::pack_directory(dir, dir.string() + ".flza", {});
        flz_archive::unpack_archive(dir.string() + ".flza", base / "out_pictures");
        CHECK(same_tree(dir, base / "out_pictures"));
        return fs::file_size(dir.string() + ".flza");
    }();
    CHECK(pictures * 100 < (jpeg_a.size() + jpeg_b.size()) * 95);

    // Damage anywhere is caught.
    const Bytes good = read_file(archive);
    for (std::size_t at : {std::size_t{0}, std::size_t{100}, good.size() / 3, good.size() / 2, good.size() - 30, good.size() - 5}) {
        Bytes bad = good;
        bad[at] ^= 0x40;
        write_bytes(base / "bad.flza", bad);
        CHECK(unpack_fails(base / "bad.flza"));
    }
    write_bytes(base / "bad.flza", Bytes(good.begin(), good.end() - 1));
    CHECK(unpack_fails(base / "bad.flza"));

    // A catalog naming a path outside the directory is refused.
    const auto archive_of = [](const Bytes& catalog) {
        flz::CompressOptions o;
        o.byte_codes = true;
        const Bytes packed = flz::compress(catalog, o);
        Bytes out{'F', 'L', 'Z', 'A', 1, 0, 0, 0};
        out.insert(out.end(), packed.begin(), packed.end());
        const std::uint64_t at = 8, check = flz_archive::checksum(packed);
        for (int i = 0; i < 8; ++i)
            out.push_back(static_cast<std::uint8_t>(at >> (8 * i)));
        for (int i = 0; i < 8; ++i)
            out.push_back(static_cast<std::uint8_t>(check >> (8 * i)));
        out.insert(out.end(), {'F', 'L', 'Z', 'A'});
        return out;
    };
    // version, 2 entries: the top directory, then an empty file; 1 stream of
    // that file with no pieces; no rewritten files.
    const auto catalog_with = [](const std::string& path) {
        Bytes c{1, 2, 0, 0, 0xED, 0x03, 0, 0, 1, static_cast<std::uint8_t>(path.size())};
        c.insert(c.end(), path.begin(), path.end());
        c.insert(c.end(), {0xA4, 0x03, 0, 0, 0, 1, 2, 2, 3, 0, 1, 1, 0, 0});
        return c;
    };
    write_bytes(base / "fine.flza", archive_of(catalog_with("fine")));
    CHECK(!unpack_fails(base / "fine.flza"));
    for (const char* evil : {"../evil", "/abs", "a/../../evil", "", "./x", "a//b"}) {
        write_bytes(base / "evil.flza", archive_of(catalog_with(evil)));
        CHECK(unpack_fails(base / "evil.flza"));
    }
    fs::remove_all(base);
}

void test_member_starts()
{
    // Executables joined end to end, each found at its own start.
    Bytes joined;
    std::vector<std::uint64_t> starts;
    for (const auto& [name, data] : executables()) {
        joined.resize((joined.size() + 15) & ~std::size_t{15}, 0);
        starts.push_back(joined.size());
        joined.insert(joined.end(), data.begin(), data.end());
    }
    for (int coding : {1, 2}) {
        flz::CompressOptions options;
        options.context_model = coding == 1;
        options.byte_codes = coding == 2;
        const Bytes plain = flz::compress(joined, options);
        options.member_starts = starts;
        const Bytes members = flz::compress(joined, options);
        CHECK(flz::decompress(members) == joined);
        CHECK(members.size() < plain.size());
        options.member_starts = {0, joined.size() + 1};
        bool threw = false;
        try {
            (void)flz::compress(joined, options);
        } catch (const flz::Error&) {
            threw = true;
        }
        CHECK(threw);
    }
    // Raw photographs joined end to end: each one's sensor data is found at
    // its own start, as small as each packed alone; when the last is cut
    // short, the others still are.
    RawSpec other = small_raw();
    other.seed = 65;
    other.green_diagonal = true;
    Bytes photos;
    std::vector<std::uint64_t> photo_starts;
    std::size_t alone = 0;
    flz::CompressOptions byte_codes;
    byte_codes.byte_codes = true;
    for (const Bytes& raw : {generated_raw(small_raw()), generated_raf(small_raf(), true, false),
                             generated_raf(small_fuji_raf(), true, false), generated_raw(other)}) {
        photo_starts.push_back(photos.size());
        photos.insert(photos.end(), raw.begin(), raw.end());
        alone += flz::compress(raw, byte_codes).size();
    }
    for (std::size_t cut : {std::size_t{0}, std::size_t{1000}}) {
        const Bytes input(photos.begin(), photos.end() - static_cast<std::ptrdiff_t>(cut));
        flz::CompressOptions options = byte_codes;
        const Bytes plain = flz::compress(input, options);
        options.member_starts = photo_starts;
        const Bytes members = flz::compress(input, options);
        CHECK(flz::decompress(members) == input);
        CHECK(members.size() < plain.size());
        if (cut == 0)
            CHECK(members.size() * 100 < alone * 101);
    }
}

// Addresses in a program that look like a shuffled list: taking them out
// moves the program's sections, and it is no longer coded as a program. The
// input is then kept as it is, at any pace.
void test_rules_in_programs()
{
    Bytes program;
    for (const auto& [name, data] : executables())
        if (name == "x86-64 ELF with unwind tables")
            program = data;
    std::mt19937 rng(62);
    std::vector<std::uint32_t> places;
    for (std::uint32_t k = 0; k < 2100; ++k)
        places.push_back(0xFFFE0000u + 37 * k);
    shuffle(places, rng);
    for (std::size_t k = 0; k < places.size(); ++k) {
        put(program, 4096 + 12 * k, 0x838D, 2);  // LEA EAX, [EBX + place]
        put(program, 4098 + 12 * k, places[k], 4);
    }
    CHECK(flz::detail::take_rules(program, std::array{std::uint32_t{0x838D}, std::uint32_t{0x8D83}}, {}).numbers == places.size());
    for (const std::uint32_t time : {1600u, 12800u}) {
        flz::CompressOptions options;
        options.xz_speed = true;
        options.time_allowed = time;
        const Bytes packed = flz::compress(program, options);
        CHECK(flz::decompress(packed) == program);
        CHECK(flz::describe(packed).find("unwind tables (3)") != std::string::npos);
    }
}

// Inputs small enough to keep, one for every coder that the smallest output
// takes and that nothing faster does, each with what its archive must say.
struct SlowSample {
    std::string name, holds;
    Bytes input;
};
std::vector<SlowSample> slow_samples()
{
    namespace d = flz::detail;
    const auto text = [](const std::string& s) { return Bytes(s.begin(), s.end()); };
    d::ImageLayout colour;
    colour.width = 160;
    colour.height = 150;
    colour.channels = 3;
    Bytes scan;
    for (const std::uint16_t v : generated_scan(colour, 41))
        scan.push_back(static_cast<std::uint8_t>(v));
    return {{"molecules", "molecules (", text(generated_molecules(120, 42, false))},
            {"stars", "numbers by rules (", generated_stars(1500, 43, false)},
            {"rows", "numbers by rules (", generated_rows(3000, 44)},
            {"text", "words, version 8", generated_prose(60000, 45, false)},
            {"scan", "samples (1), with trained filters (1)", scan},
            {"arm", "Arm code (1)", signed_program(20000, 46)},
            {"arm2", "Arm code (1)", signed_program(20000, 46)},  // by the second version of its model
            {"arm3", "Arm code (1)", signed_program(20000, 46)},  // and by the third, which weighs candidates
            {"hinted", "Arm code (2)", hinted_program(false, 400, 52).bytes},     // whose functions and strings are known
            {"addresses", "Arm code (1), function addresses", addressed_program(hinted_program(true, 400, 54), HintedFormat::kElf, true, 60, 55).bytes},
            {"x86", "x86 code as instructions (1)", windows_program(false, 20000, 47)},
            {"x86_64", "x86-64 code as instructions (1)", windows_program(true, 20000, 48)},
            {"x86_2", "x86 code as instructions (1)", windows_program(false, 20000, 47)},  // by the second version of its model
            {"x86_64_2", "x86-64 code as instructions (1)", windows_program(true, 20000, 48)},
            {"x86_3", "x86 code as instructions (1)", windows_program(false, 20000, 47)},  // and by the third
            {"x86_64_3", "x86-64 code as instructions (1)", windows_program(true, 20000, 48)},
            {"hinted_windows", "x86-64 code as instructions (1)", hinted_x86_program(HintedFormat::kWindows, 900, 53).bytes},
            {"alpha", "Alpha code (1)", alpha_library(300, 49)},
            {"framed", "Alpha code (1)", framed_library(300, 56)},  // whose functions say what they do with the stack
            {"gif", "GIF pictures (3), by the model of pictures, as colours > ", generated_gif(3, 50, 255, false, false, false, true)},
            {"gif2", "GIF pictures (3), by the model of pictures, as colours > ", generated_gif(3, 50, 255, false, false, false, true)},  // what is as good as certain takes no model
            {"records", "records of 24 bytes", table_of_records(1500, 24, 51)},
            {"records2", "records of 24 bytes", table_of_records(1500, 24, 51)},  // and a byte that is, one decision
            {"tables", "tables of numbers", conversion_tables(true, 58)}};
}

// Archives of those inputs, kept as they were written: every later version reads them.
void test_slow_archives(const fs::path& dir)
{
    for (const SlowSample& s : slow_samples()) {
        const Bytes archive = read_file(dir / ("slow_" + s.name + ".flz"));
        if (flz::decompress(archive) != s.input || flz::describe(archive).find(s.holds) == std::string::npos) {
            std::fprintf(stderr, "slow archives: %s: %s\n", s.name.c_str(), flz::describe(archive).c_str());
            ++g_failures;
        }
    }
}

// The tree search lists the same matches as a plain search that adds one
// position after the other, whatever the number of threads, also on inputs
// longer than its window.
void test_tree_search()
{
    using flz::detail::TreeSearch;
    std::mt19937 rng(20261229);
    // Text of few letters, repeats at all distances, zeros and noise.
    std::vector<std::uint8_t> data;
    while (data.size() < 1500000) {
        const std::size_t n = 1 + rng() % 3000;
        switch (rng() % 4) {
        case 0:
            for (std::size_t i = 0; i < n; ++i)
                data.push_back(static_cast<std::uint8_t>('a' + rng() % 3));
            break;
        case 1:
            for (std::size_t i = 0, from = data.empty() ? 0 : rng() % data.size(); !data.empty() && i < n; ++i)
                data.push_back(data[from + i]);
            break;
        case 2:
            data.insert(data.end(), n / 4, 0);
            break;
        default:
            for (std::size_t i = 0; i < n / 8; ++i)
                data.push_back(static_cast<std::uint8_t>(rng()));
        }
    }
    constexpr std::int64_t kWindow = TreeSearch::kBlock, kNice = 273;
    constexpr int kDepth = 32;
    for (const std::size_t size : {std::size_t{70000}, std::size_t{262147}, data.size()}) {
        const auto end = static_cast<std::int64_t>(size);
        const int bits = std::clamp(static_cast<int>(std::bit_width(size)), 16, 22);
        constexpr std::int64_t kNone = -1;
        std::vector<std::int64_t> head(std::size_t{1} << bits, kNone), smaller_of(size, kNone), larger_of(size, kNone);
        TreeSearch one(data.data(), end, kDepth, kWindow, kNice, 1), five(data.data(), end, kDepth, kWindow, kNice, 5);
        TreeSearch::Block a, b;
        std::vector<std::uint32_t> searched;
        bool same = true;
        for (std::int64_t first = 0; first + 3 <= end; first += TreeSearch::kBlock) {
            const std::int64_t stop = std::min(first + TreeSearch::kBlock, end - 2);
            a.reset(first, stop);
            b.reset(first, stop);
            searched.clear();
            for (std::int64_t p = first; p < stop; ++p)
                if (p % 5000 < 4900)  // some positions stay out of the trees
                    searched.push_back(static_cast<std::uint32_t>(p));
                else
                    a.put(p, {7, 9, true}), b.put(p, {7, 9, true});
            one.search(a, searched);
            five.search(b, searched);
            for (std::int64_t p = first; p < stop; ++p) {
                std::vector<std::pair<std::int64_t, std::int64_t>> plain;
                if (p % 5000 >= 4900) {
                    plain.push_back({7, 9});
                } else {
                    const std::uint8_t* s = data.data() + p;
                    const std::size_t h = (static_cast<std::uint32_t>(s[0] | s[1] << 8 | s[2] << 16) * 0x9E3779B1u) >> (32 - bits);
                    const std::int64_t limit = std::min(end - p, kNice);
                    std::int64_t q = head[h], best = 2;
                    std::int64_t *smaller = &smaller_of[static_cast<std::size_t>(p)], *larger = &larger_of[static_cast<std::size_t>(p)];
                    head[h] = p;
                    for (int depth = kDepth;; --depth) {
                        if (q == kNone || p - q >= std::min(end, kWindow) || depth == 0) {
                            *smaller = *larger = kNone;
                            break;
                        }
                        std::int64_t len = 0;
                        while (len < limit && data[static_cast<std::size_t>(q + len)] == s[len])
                            ++len;
                        if (len > best) {
                            best = len;
                            plain.push_back({len, p - q});
                        }
                        const auto at = static_cast<std::size_t>(q);
                        if (len >= limit) {
                            *smaller = smaller_of[at];
                            *larger = larger_of[at];
                            break;
                        }
                        if (data[static_cast<std::size_t>(q + len)] < s[len]) {
                            *smaller = q;
                            smaller = &larger_of[at];
                            q = *smaller;
                        } else {
                            *larger = q;
                            larger = &smaller_of[at];
                            q = *larger;
                        }
                    }
                }
                for (const TreeSearch::Block* block : {&a, &b}) {
                    const auto list = block->at(p);
                    same = same && list.size() == plain.size() &&
                           std::equal(list.begin(), list.end(), plain.begin(),
                                      [](const TreeSearch::Match& m, const auto& w) { return m.length == w.first && m.distance == w.second; });
                }
            }
        }
        CHECK(same);
    }
}

}  // namespace

int main(int argc, char* argv[])
{
    if (argc != 2 && argc != 3) {
        std::fprintf(stderr, "usage: flz_tests <test data directory> [test name]\n");
        return 2;
    }
    const fs::path dir = argv[1];

    struct {
        const char* name;
        void (*run)(const fs::path&);
    } const tests[] = {
        {"small sizes", [](const fs::path&) { test_small_sizes(); }},
        {"large inputs", [](const fs::path&) { test_large_inputs(); }},
        {"compression works", [](const fs::path&) { test_compression_works(); }},
        {"deterministic", [](const fs::path&) { test_deterministic(); }},
        {"golden files", test_golden},
        {"text memory", test_text_memory},
        {"context model", test_context_model},
        {"head sources", test_head_sources},
        {"byte codes", test_byte_codes},
        {"token cells", test_token_cells},
        {"tree search", [](const fs::path&) { test_tree_search(); }},
        {"far matches", [](const fs::path&) { test_far_matches(); }},
        {"record maps", [](const fs::path&) { test_record_maps(); }},
        {"long repeats only", [](const fs::path&) { test_long_only(); }},
        {"empty command table", [](const fs::path&) { test_empty_command_table(); }},
        {"code filter", [](const fs::path&) { test_code_filter(); }},
        {"instruction walk", [](const fs::path&) { test_instruction_walk(); }},
        {"field streams", [](const fs::path&) { test_field_streams(); }},
        {"xml", [](const fs::path&) { test_xml(); }},
        {"source", [](const fs::path&) { test_source(); }},
        {"unwind tables", [](const fs::path&) { test_unwind_tables(); }},
        {"sensor coding", [](const fs::path&) { test_sensor_coding(); }},
        {"sensor network", [](const fs::path&) { test_sensor_network(); }},
        {"camera codecs in bands", [](const fs::path&) { test_codec_bands(); }},
        {"fuji coding", [](const fs::path&) { test_fuji_coding(); }},
        {"jpeg coding", [](const fs::path&) { test_jpeg_coding(); }},
        {"progressive jpeg", test_progressive_jpeg},
        {"deflate coding", [](const fs::path&) { test_deflate_coding(); }},
        {"pixel network", [](const fs::path&) { test_pixel_network(); }},
        {"png coding", test_png_coding},
        {"deflate pieces", [](const fs::path&) { test_deflate_pieces(); }},
        {"small bands", test_small_bands},
        {"pdf coding", test_pdf_coding},
        {"pdf text", test_pdf_text},
        {"database coding", test_database_coding},
        {"generated strings", test_generated_coding},
        {"gif coding", test_gif_coding},
        {"palette coding", [](const fs::path&) { test_palette_coding(); }},
        {"bitmap coding", test_bitmap_coding},
        {"fax coding", [](const fs::path&) { test_fax_coding(); }},
        {"fine steps", [](const fs::path&) { test_fine_steps(); }},
        {"values at once", [](const fs::path&) { test_values_at_once(); }},
        {"instruction coding", [](const fs::path&) { test_instruction_coding(false); }},
        {"instruction coding with candidates", [](const fs::path&) { test_instruction_coding(true); }},
        {"candidate ranking", [](const fs::path&) { test_candidate_ranking(); }},
        {"instruction origins", [](const fs::path&) { test_instruction_origins(); }},
        {"instruction hints", [](const fs::path&) { test_instruction_hints(); }},
        {"literal order", [](const fs::path&) { test_literal_order(); }},
        {"call sites", [](const fs::path&) { test_call_sites(); }},
        {"code hints", [](const fs::path&) { test_code_hints(); }},
        {"header in code", [](const fs::path&) { test_header_in_code(); }},
        {"address coding", [](const fs::path&) { test_address_coding(); }},
        {"instruction lesson", [](const fs::path&) { test_instruction_lesson(); }},
        {"x86 coding", [](const fs::path&) { test_x86_coding(false); }},
        {"x86 coding with candidates", [](const fs::path&) { test_x86_coding(true); }},
        {"x86 hints", [](const fs::path&) { test_x86_hints(); }},
        {"branch ends", [](const fs::path&) { test_branch_ends(); }},
        {"name tables", [](const fs::path&) { test_name_tables(); }},
        {"function ends", [](const fs::path&) { test_function_ends(); }},
        {"relocation coding", [](const fs::path&) { test_relocation_coding(); }},
        {"record coding", test_record_coding},
        {"number tables", test_number_tables},
        {"text split", test_text_split},
        {"alpha tables", [](const fs::path&) { test_alpha_tables(); }},
        {"program coding", test_program_coding},
        {"memory for programs", test_memory_for_programs},
        {"describe", test_describe},
        {"cabac engine", [](const fs::path&) { test_cabac_engine(); }},
        {"video coding", test_video_coding},
        {"zip coding", test_zip_coding},
        {"number coding", test_number_coding},
        {"literal contexts", test_literal_contexts},
        {"word coding", test_word_coding},
        {"primed words", test_primed_words},
        {"mixed words", test_mixed_words},
        {"table words", test_table_words},
        {"number rules", test_number_rules},
        {"word list", [](const fs::path&) { test_word_list(); }},
        {"quick pictures", [](const fs::path&) { test_quick_pictures(); }},
        {"trained pictures", [](const fs::path&) { test_trained_pictures(); }},
        {"molecules", [](const fs::path&) { test_molecule_coding(); }},
        {"soft double", [](const fs::path&) { test_soft_double(); }},
        {"rules", [](const fs::path&) { test_rule_coding(); }},
        {"rows with texts", [](const fs::path&) { test_rows_with_texts(); }},
        {"rules in programs", [](const fs::path&) { test_rules_in_programs(); }},
        {"slow archives", test_slow_archives},
        {"sample coding", test_sample_coding},
        {"xz speed", test_xz_speed},
        {"progress", test_progress},
        {"time allowed", test_time_allowed},
        {"memory allowed", test_memory_allowed},
        {"no time limit", test_no_time_limit},
        {"raw", [](const fs::path&) { test_raw(); }},
        {"lossless jpeg", [](const fs::path&) { test_lossless_jpeg(); }},
        {"raw codecs", [](const fs::path&) { test_raw_codecs(); }},
        {"stored", [](const fs::path&) { test_stored(); }},
        {"arguments", [](const fs::path&) { test_arguments(); }},
        {"corrupt input", test_corrupt_input},
        {"member starts", [](const fs::path&) { test_member_starts(); }},
        {"half floats", [](const fs::path&) { test_half_floats(); }},
        {"float runs", [](const fs::path&) { test_float_runs(); }},
        {"anchors", [](const fs::path&) { test_anchors(); }},
        {"page pool", [](const fs::path&) { test_page_pool(); }},
        {"archives", [](const fs::path&) { test_archive(); }},
        {"archive parts", [](const fs::path&) { test_archive_parts(); }},
    };
    bool any = false;
    for (const auto& t : tests) {
        if (argc == 3 && std::string(argv[2]) != t.name)
            continue;
        any = true;
        const int before = g_failures;
        t.run(dir);
        std::printf("%s: %s\n", g_failures == before ? "PASS" : "FAIL", t.name);
    }
    if (!any) {
        std::fprintf(stderr, "no tests named %s\n", argv[2]);
        return 2;
    }
    return g_failures == 0 ? 0 : 1;
}
