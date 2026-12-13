// FLZ tests. Usage: flz_tests <directory with the golden files> [test name]
//
// The .flz files in tests/data are fixed reference archives of the samples
// there; they must keep decoding, whatever the encoder produces today.
#include <fcntl.h>
#include <sys/stat.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <bit>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <random>
#include <string>
#include <vector>

#include "archive.hpp"
#include "code_filter.hpp"
#include "float_twins.hpp"
#include "flz/flz.hpp"
#include "source_filter.hpp"
#include "xml_filter.hpp"
#include "table_coding.hpp"
#include "token_coding.hpp"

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
        if (what < 80)
            piece = std::to_string(counter++);
        else if (what < 90)
            piece = std::string(40 + rng() % 60, static_cast<char>('A' + rng() % 26));
        else if (what < 95)
            piece = std::string(100 + rng() % 5000, "=-* "[rng() % 4]);
        else if (what < 110)
            piece = "\xC3\xA9t\xC3\xA9";
        else
            piece = words[rng() % words.size() % (1 + rng() % words.size())];
        piece += kBetween[rng() % kBetween.size()];
        b.insert(b.end(), piece.begin(), piece.end());
    }
    b.resize(size);
    return b;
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
            default: w = 0xAA0003E0u | (rng() % 4) << 16 | (rng() % 8); break;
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
        for (std::size_t at = kText; at < end; at += 4)
            put(b, at, kWords[rng() % 6] | (rng() % 2) << 12, 4);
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
                std::string v = a == "color" ? "#" + std::to_string(100000 + rng() % 900000)
                                : a == "name" ? "label " + std::to_string(rng() % 50) + (rng() % 9 == 0 ? " > b" : "")
                                              : std::to_string(static_cast<int>(rng() % 2000) - 1000) + "." + std::to_string(rng() % 100);
                const char quote = rng() % 7 == 0 ? '\'' : '"';
                x += (rng() % 10 == 0 ? "  " : " ") + a + (rng() % 12 == 0 ? " = " : "=") + quote + v + quote;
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
            x += "</" + std::string(rng() % 2 == 0 ? "group" : kNames[rng() % 6]) + (rng() % 15 == 0 ? " >" : ">") + "\n";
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
        CHECK(packed.size() > 9 && (packed[8] & 1) != 0 && packed[10] == static_cast<std::uint8_t>(d::CodeKind::kXml));
        if (packed.size() >= flz::compress(plain, options).size()) {
            std::fprintf(stderr, "XML transform does not pay%s\n", kCodings[static_cast<std::size_t>(coding)]);
            ++g_failures;
        }
        // At the highest level the document is also coded as it is, on a
        // thread of its own, and the smaller kept.
        options.level = flz::kMaxLevel;
        CHECK(flz::decompress(flz::compress(doc, options)) == doc);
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
void test_corrupt_input(const fs::path& dir)
{
    std::mt19937 rng(1);
    std::size_t rejected = 0, decoded = 0;
    std::vector<Bytes> archives;
    for (const char* name : {"sample_txt_m3.flz", "sample_bin_m3.flz", "sample_bin_m0.flz", "sample_txt_m3x.flz", "sample_bin_m3x.flz", "sample_txt_m4x.flz", "sample_txt_m3y.flz", "sample_bin_m3y.flz", "exe_arm64_m3x.flz", "exe_x86_64_m3x.flz", "sample_txt_m4z.flz", "exe_x86_m3x.flz", "exe_x86_m3y.flz", "xml_m3x.flz", "xml_m3y.flz", "source_m3x.flz", "source_m3y.flz", "source_m3z.flz"})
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
    for (const Bytes& good : archives) {
        for (int trial = 0; trial < 3000; ++trial) {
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
    }
    CHECK(rejected > 0);
    std::printf("  corrupt input: %zu rejected, %zu decoded to garbage\n", rejected, decoded);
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
    std::normal_distribution<float> weight(0.0f, 0.05f);
    Bytes out;
    for (std::size_t i = 0; i < count; ++i) {
        float w = weight(rng);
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
// permissions and modification times.
bool same_tree(const fs::path& a, const fs::path& b)
{
    std::vector<std::string> left, right;
    for (const auto& e : fs::recursive_directory_iterator(a))
        left.push_back(fs::relative(e.path(), a).string());
    for (const auto& e : fs::recursive_directory_iterator(b))
        right.push_back(fs::relative(e.path(), b).string());
    std::sort(left.begin(), left.end());
    std::sort(right.begin(), right.end());
    if (left != right)
        return false;
    left.push_back("");
    for (const std::string& rel : left) {
        const fs::path pa = rel.empty() ? a : a / rel, pb = rel.empty() ? b : b / rel;
        struct stat sa {}, sb {};
        if (::lstat(pa.c_str(), &sa) != 0 || ::lstat(pb.c_str(), &sb) != 0)
            return false;
        if ((sa.st_mode & S_IFMT) != (sb.st_mode & S_IFMT))
            return false;
#if defined(__APPLE__)
        const auto ta = sa.st_mtimespec, tb = sb.st_mtimespec;
#else
        const auto ta = sa.st_mtim, tb = sb.st_mtim;
#endif
        if (ta.tv_sec != tb.tv_sec || ta.tv_nsec != tb.tv_nsec)
            return false;
        if (S_ISLNK(sa.st_mode)) {
            if (fs::read_symlink(pa) != fs::read_symlink(pb))
                return false;
            continue;
        }
        if ((sa.st_mode & 07777) != (sb.st_mode & 07777))
            return false;
        if (S_ISREG(sa.st_mode) && read_file(pa) != read_file(pb))
            return false;
    }
    return true;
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
    const fs::path base = fs::temp_directory_path() / ("flz_archive_test_" + std::to_string(::getpid()));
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
    fs::create_symlink("docs/notes.txt", src / "notes link");
    fs::create_symlink("/nowhere/at/all", src / "dangling");
    ::chmod((src / "docs" / "notes.txt").c_str(), 0640);
    ::chmod((src / "bin").c_str(), 0750);
    struct timespec times[2] = {{0, UTIME_OMIT}, {1500000000, 123456789}};
    ::utimensat(AT_FDCWD, (src / "docs" / "notes.txt").c_str(), times, 0);
    ::utimensat(AT_FDCWD, (src / "notes link").c_str(), times, AT_SYMLINK_NOFOLLOW);
    ::utimensat(AT_FDCWD, (src / "empty folder").c_str(), times, 0);

    // Small pieces: files span pieces and executables are aligned in them.
    for (bool smallest : {false, true}) {
        flz_archive::PackOptions options;
        options.piece_size = 64 * 1024;
        options.slow_piece_size = 16 * 1024;
        options.smallest = smallest;
        const fs::path archive = base / (smallest ? "small_x.flza" : "small.flza");
        flz_archive::pack_directory(src, archive, options);
        const fs::path out = base / (smallest ? "out_x" : "out");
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
        {"context model", test_context_model},
        {"byte codes", test_byte_codes},
        {"token cells", test_token_cells},
        {"far matches", [](const fs::path&) { test_far_matches(); }},
        {"long repeats only", [](const fs::path&) { test_long_only(); }},
        {"empty command table", [](const fs::path&) { test_empty_command_table(); }},
        {"code filter", [](const fs::path&) { test_code_filter(); }},
        {"instruction walk", [](const fs::path&) { test_instruction_walk(); }},
        {"field streams", [](const fs::path&) { test_field_streams(); }},
        {"xml", [](const fs::path&) { test_xml(); }},
        {"source", [](const fs::path&) { test_source(); }},
        {"unwind tables", [](const fs::path&) { test_unwind_tables(); }},
        {"arguments", [](const fs::path&) { test_arguments(); }},
        {"corrupt input", test_corrupt_input},
        {"member starts", [](const fs::path&) { test_member_starts(); }},
        {"half floats", [](const fs::path&) { test_half_floats(); }},
        {"float runs", [](const fs::path&) { test_float_runs(); }},
        {"anchors", [](const fs::path&) { test_anchors(); }},
        {"archives", [](const fs::path&) { test_archive(); }},
    };
    for (const auto& t : tests) {
        if (argc == 3 && std::string(argv[2]) != t.name)
            continue;
        const int before = g_failures;
        t.run(dir);
        std::printf("%s: %s\n", g_failures == before ? "PASS" : "FAIL", t.name);
    }
    return g_failures == 0 ? 0 : 1;
}
