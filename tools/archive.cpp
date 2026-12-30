// Archives of directory trees (.flza): see archive.hpp.
#include "archive.hpp"

#include <dirent.h>
#include <fcntl.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <bit>
#include <cctype>
#include <cerrno>
#include <chrono>
#include <cstdio>
#include <cstring>
#include <deque>
#include <fstream>
#include <future>
#include <thread>
#include <initializer_list>
#include <map>
#include <memory>
#include <optional>
#include <set>
#include <span>
#include <string_view>
#include <system_error>
#include <utility>
#include <vector>

#include "flz/flz.hpp"
#include "float_twins.hpp"

namespace flz_archive {
namespace {

namespace fs = std::filesystem;
using Bytes = std::vector<std::uint8_t>;

constexpr char kMagic[4] = {'F', 'L', 'Z', 'A'};
constexpr std::uint8_t kVersion = 1;
constexpr std::size_t kHeaderSize = 8, kFooterSize = 20;
constexpr std::uint64_t kLargeFile = std::uint64_t{1} << 20;  // binary files from this size up are "large"
constexpr std::uint8_t kContextModel = 1, kByteCodes = 2, kTokenCells = 4;
constexpr std::uint8_t kCodeAlignment = 4;  // executables start at multiples of 16 in their stream

enum class Type : std::uint8_t { kDirectory = 0, kFile = 1, kLink = 2 };
enum class Kind : std::uint8_t { kCode = 0, kText = 1, kSmall = 2, kMedia = 3, kLarge = 4, kRaw = 5 };
constexpr std::size_t kKinds = 6;
constexpr const char* kKindNames[kKinds] = {"code", "text", "small binary", "compressed media", "large binary", "raw photographs"};

struct Entry {
    std::string path;  // relative, '/' between names; empty for the top directory
    Type type = Type::kFile;
    std::uint32_t mode = 0;
    std::int64_t seconds = 0;
    std::uint32_t nanoseconds = 0;
    std::uint64_t size = 0;
    std::string target;
};

struct Piece {
    std::uint64_t raw = 0;
    bool stored = false;
    std::uint64_t packed = 0;
    std::uint64_t check = 0;
};

struct Stream {
    Kind kind = Kind::kSmall;
    std::uint8_t coding = 0;
    std::uint8_t level = 3;
    std::uint8_t alignment = 0;
    std::vector<std::uint32_t> files;
    std::vector<Piece> pieces;
};

struct FloatFile {
    std::uint32_t entry = 0;
    std::vector<FloatRun> runs;
    std::vector<FloatException> exceptions;
};

struct Catalog {
    std::vector<Entry> entries;
    std::vector<Stream> streams;
    std::vector<FloatFile> floats;
};

[[noreturn]] void fail(const std::string& what) { throw flz::Error(what); }

std::string system_message(const std::string& what, const fs::path& p)
{
    return what + " " + p.string() + ": " + std::strerror(errno);
}

std::uint64_t align_up(std::uint64_t v, std::uint8_t log2)
{
    const std::uint64_t a = std::uint64_t{1} << log2;
    return (v + a - 1) & ~(a - 1);
}

// ---- Catalog bytes -------------------------------------------------------

void put_varint(Bytes& out, std::uint64_t v)
{
    while (v >= 0x80) {
        out.push_back(static_cast<std::uint8_t>(v | 0x80));
        v >>= 7;
    }
    out.push_back(static_cast<std::uint8_t>(v));
}

void put_string(Bytes& out, const std::string& s)
{
    put_varint(out, s.size());
    out.insert(out.end(), s.begin(), s.end());
}

void put_u32(Bytes& out, std::uint32_t v)
{
    for (int i = 0; i < 4; ++i)
        out.push_back(static_cast<std::uint8_t>(v >> (8 * i)));
}

void put_u64(Bytes& out, std::uint64_t v)
{
    for (int i = 0; i < 8; ++i)
        out.push_back(static_cast<std::uint8_t>(v >> (8 * i)));
}

std::uint64_t load_u64(const std::uint8_t* p)
{
    std::uint64_t v = 0;
    for (int i = 0; i < 8; ++i)
        v |= static_cast<std::uint64_t>(p[i]) << (8 * i);
    return v;
}

class Reader {
public:
    explicit Reader(std::span<const std::uint8_t> in) : in_(in) {}
    std::uint8_t byte()
    {
        if (at_ >= in_.size())
            corrupt();
        return in_[at_++];
    }
    std::uint64_t varint()
    {
        std::uint64_t v = 0;
        for (int shift = 0; shift < 64; shift += 7) {
            const std::uint8_t b = byte();
            v |= static_cast<std::uint64_t>(b & 0x7F) << shift;
            if ((b & 0x80) == 0)
                return v;
        }
        corrupt();
    }
    std::uint64_t count(std::uint64_t limit)
    {
        const std::uint64_t v = varint();
        if (v > limit)
            corrupt();
        return v;
    }
    std::string string()
    {
        const std::uint64_t n = count(in_.size() - at_);
        std::string s(reinterpret_cast<const char*>(in_.data() + at_), static_cast<std::size_t>(n));
        at_ += static_cast<std::size_t>(n);
        return s;
    }
    std::uint32_t u32()
    {
        std::uint32_t v = 0;
        for (int i = 0; i < 4; ++i)
            v |= static_cast<std::uint32_t>(byte()) << (8 * i);
        return v;
    }
    std::uint64_t u64()
    {
        std::uint64_t v = 0;
        for (int i = 0; i < 8; ++i)
            v |= static_cast<std::uint64_t>(byte()) << (8 * i);
        return v;
    }
    bool done() const { return at_ == in_.size(); }
    std::size_t left() const { return in_.size() - at_; }
    [[noreturn]] static void corrupt() { fail("corrupt archive catalog"); }

private:
    std::span<const std::uint8_t> in_;
    std::size_t at_ = 0;
};

Bytes write_catalog(const Catalog& c)
{
    Bytes out;
    put_varint(out, kVersion);
    put_varint(out, c.entries.size());
    for (const Entry& e : c.entries) {
        out.push_back(static_cast<std::uint8_t>(e.type));
        put_string(out, e.path);
        put_varint(out, e.mode);
        put_varint(out, (static_cast<std::uint64_t>(e.seconds) << 1) ^ static_cast<std::uint64_t>(e.seconds >> 63));
        put_varint(out, e.nanoseconds);
        if (e.type == Type::kFile)
            put_varint(out, e.size);
        else if (e.type == Type::kLink)
            put_string(out, e.target);
    }
    put_varint(out, c.streams.size());
    for (const Stream& s : c.streams) {
        out.push_back(static_cast<std::uint8_t>(s.kind));
        out.push_back(s.coding);
        out.push_back(s.level);
        out.push_back(s.alignment);
        put_varint(out, s.files.size());
        for (std::uint32_t f : s.files)
            put_varint(out, f);
        put_varint(out, s.pieces.size());
        for (const Piece& p : s.pieces) {
            put_varint(out, p.raw);
            out.push_back(p.stored ? 1 : 0);
            put_varint(out, p.packed);
            put_u64(out, p.check);
        }
    }
    put_varint(out, c.floats.size());
    for (const FloatFile& f : c.floats) {
        put_varint(out, f.entry);
        put_varint(out, f.runs.size());
        std::uint64_t end = 0;
        for (const FloatRun& r : f.runs) {
            put_varint(out, r.offset - end);
            put_varint(out, r.words);
            end = r.offset + 4 * r.words;
        }
        put_varint(out, f.exceptions.size());
        std::uint64_t previous = ~std::uint64_t{0};
        for (const FloatException& x : f.exceptions) {
            put_varint(out, x.word - previous - 1);
            put_u32(out, x.value);
            previous = x.word;
        }
    }
    return out;
}

// Whether `path` is a relative path of plain names: no empty names, no "."
// or "..", no NUL.
bool safe_path(const std::string& path)
{
    if (path.empty() || path.find('\0') != std::string::npos)
        return false;
    std::size_t start = 0;
    while (true) {
        const std::size_t slash = path.find('/', start);
        const std::string_view name(path.data() + start, (slash == std::string::npos ? path.size() : slash) - start);
        if (name.empty() || name == "." || name == "..")
            return false;
        if (slash == std::string::npos)
            return true;
        start = slash + 1;
    }
}

Catalog read_catalog(std::span<const std::uint8_t> bytes)
{
    Reader in(bytes);
    Catalog c;
    if (in.varint() != kVersion)
        fail("archive catalog of an unknown version");
    const std::uint64_t entries = in.count(in.left());
    std::set<std::string> directories, paths;
    for (std::uint64_t i = 0; i < entries; ++i) {
        Entry e;
        const std::uint8_t type = in.byte();
        if (type > static_cast<std::uint8_t>(Type::kLink))
            Reader::corrupt();
        e.type = static_cast<Type>(type);
        e.path = in.string();
        const std::uint64_t mode = in.varint();
        if (mode > 07777)
            Reader::corrupt();
        e.mode = static_cast<std::uint32_t>(mode);
        const std::uint64_t z = in.varint();
        e.seconds = static_cast<std::int64_t>(z >> 1) ^ -static_cast<std::int64_t>(z & 1);
        const std::uint64_t ns = in.varint();
        if (ns >= 1000000000)
            Reader::corrupt();
        e.nanoseconds = static_cast<std::uint32_t>(ns);
        if (e.type == Type::kFile)
            e.size = in.varint();
        else if (e.type == Type::kLink)
            e.target = in.string();
        if (i == 0) {
            if (e.type != Type::kDirectory || !e.path.empty())
                fail("archive catalog does not start with its top directory");
        } else {
            if (!safe_path(e.path))
                fail("archive holds an unsafe path: " + e.path);
            const std::size_t slash = e.path.rfind('/');
            const std::string parent = slash == std::string::npos ? std::string() : e.path.substr(0, slash);
            if (!directories.contains(parent) || !paths.insert(e.path).second)
                fail("archive catalog lists " + e.path + " out of place");
        }
        if (e.type == Type::kDirectory)
            directories.insert(e.path);
        c.entries.push_back(std::move(e));
    }
    const std::uint64_t streams = in.count(in.left());
    std::vector<bool> placed(c.entries.size(), false);
    for (std::uint64_t i = 0; i < streams; ++i) {
        Stream s;
        const std::uint8_t kind = in.byte();
        if (kind >= kKinds)
            Reader::corrupt();
        s.kind = static_cast<Kind>(kind);
        s.coding = in.byte();
        s.level = in.byte();
        s.alignment = in.byte();
        if (s.coding > 7 || s.level > flz::kMaxLevel || s.alignment > 12)
            Reader::corrupt();
        const std::uint64_t files = in.count(c.entries.size());
        for (std::uint64_t k = 0; k < files; ++k) {
            const std::uint64_t f = in.count(c.entries.size() - 1);
            if (c.entries[f].type != Type::kFile || placed[f])
                Reader::corrupt();
            placed[f] = true;
            s.files.push_back(static_cast<std::uint32_t>(f));
        }
        const std::uint64_t pieces = in.count(in.left());
        for (std::uint64_t k = 0; k < pieces; ++k) {
            Piece p;
            p.raw = in.varint();
            const std::uint8_t stored = in.byte();
            if (stored > 1 || p.raw == 0 || p.raw > flz::kMaxInputSize)
                Reader::corrupt();
            p.stored = stored == 1;
            p.packed = in.varint();
            p.check = in.u64();
            s.pieces.push_back(p);
        }
        c.streams.push_back(std::move(s));
    }
    for (std::size_t f = 0; f < c.entries.size(); ++f)
        if (c.entries[f].type == Type::kFile && !placed[f])
            fail("archive catalog leaves " + c.entries[f].path + " out of every stream");
    const std::uint64_t floats = in.count(c.entries.size());
    std::vector<bool> rewritten(c.entries.size(), false);
    for (std::uint64_t i = 0; i < floats; ++i) {
        FloatFile f;
        const std::uint64_t e = in.count(c.entries.size() - 1);
        if (c.entries[e].type != Type::kFile || rewritten[e])
            Reader::corrupt();
        rewritten[e] = true;
        f.entry = static_cast<std::uint32_t>(e);
        const std::uint64_t size = c.entries[e].size;
        const std::uint64_t runs = in.count(size / 4);
        std::uint64_t end = 0, words = 0;
        for (std::uint64_t k = 0; k < runs; ++k) {
            const std::uint64_t gap = in.count(size - end);
            const std::uint64_t n = in.count((size - end - gap) / 4);
            if (n == 0)
                Reader::corrupt();
            f.runs.push_back({end + gap, n});
            end += gap + 4 * n;
            words += n;
        }
        const std::uint64_t exceptions = in.count(words);
        std::uint64_t previous = ~std::uint64_t{0};
        for (std::uint64_t k = 0; k < exceptions; ++k) {
            const std::uint64_t word = previous + 1 + in.count(words - (previous + 1) - 1);
            f.exceptions.push_back({word, in.u32()});
            previous = word;
        }
        c.floats.push_back(std::move(f));
    }
    if (!in.done())
        Reader::corrupt();
    return c;
}

// ---- Files ---------------------------------------------------------------

struct Stat {
    Type type;
    std::uint32_t mode;
    std::int64_t seconds;
    std::uint32_t nanoseconds;
    std::uint64_t size;
};

std::optional<Stat> stat_of(const fs::path& p)
{
    struct stat st {};
    if (::lstat(p.c_str(), &st) != 0)
        fail(system_message("cannot read the details of", p));
    Stat s{};
    if (S_ISDIR(st.st_mode))
        s.type = Type::kDirectory;
    else if (S_ISREG(st.st_mode))
        s.type = Type::kFile;
    else if (S_ISLNK(st.st_mode))
        s.type = Type::kLink;
    else
        return std::nullopt;
    s.mode = static_cast<std::uint32_t>(st.st_mode & 07777);
#if defined(__APPLE__)
    s.seconds = st.st_mtimespec.tv_sec;
    s.nanoseconds = static_cast<std::uint32_t>(st.st_mtimespec.tv_nsec);
#else
    s.seconds = st.st_mtim.tv_sec;
    s.nanoseconds = static_cast<std::uint32_t>(st.st_mtim.tv_nsec);
#endif
    s.size = static_cast<std::uint64_t>(st.st_size);
    return s;
}

Bytes read_file(const fs::path& p, std::uint64_t expected)
{
    std::ifstream in(p, std::ios::binary);
    if (!in)
        fail("cannot open " + p.string());
    Bytes data(static_cast<std::size_t>(expected));
    if (expected > 0 && !in.read(reinterpret_cast<char*>(data.data()), static_cast<std::streamsize>(expected)))
        fail("cannot read " + p.string());
    if (in.peek() != std::char_traits<char>::eof())
        fail(p.string() + " changed while it was packed");
    return data;
}

// Collects the entries below `root` (the top directory first), sorted by path
// so that every directory comes before what it holds.
void walk(const fs::path& root, const std::string& rel, std::vector<Entry>& out,
          const std::function<void(const std::string&)>& report)
{
    const fs::path dir = rel.empty() ? root : root / rel;
    DIR* d = ::opendir(dir.c_str());
    if (d == nullptr)
        fail(system_message("cannot list", dir));
    std::vector<std::string> names;
    while (const dirent* e = ::readdir(d)) {
        const std::string name = e->d_name;
        if (name != "." && name != "..")
            names.push_back(name);
    }
    ::closedir(d);
    std::sort(names.begin(), names.end());
    for (const std::string& name : names) {
        const std::string path = rel.empty() ? name : rel + "/" + name;
        const fs::path full = root / path;
        const std::optional<Stat> s = stat_of(full);
        if (!s) {
            if (report)
                report("skipped " + path + ": neither a file, a directory nor a link");
            continue;
        }
        Entry e;
        e.path = path;
        e.type = s->type;
        e.mode = s->mode;
        e.seconds = s->seconds;
        e.nanoseconds = s->nanoseconds;
        if (e.type == Type::kFile)
            e.size = s->size;
        if (e.type == Type::kLink) {
            std::vector<char> buf(4096);
            const ssize_t n = ::readlink(full.c_str(), buf.data(), buf.size());
            if (n < 0 || static_cast<std::size_t>(n) >= buf.size())
                fail(system_message("cannot read the link", full));
            e.target.assign(buf.data(), static_cast<std::size_t>(n));
        }
        out.push_back(e);
        if (e.type == Type::kDirectory)
            walk(root, path, out, report);
    }
}

// ---- Kinds ---------------------------------------------------------------

bool starts_with(std::span<const std::uint8_t> d, std::initializer_list<int> magic, std::size_t at = 0)
{
    if (d.size() < at + magic.size())
        return false;
    std::size_t i = at;
    for (int b : magic)
        if (d[i++] != static_cast<std::uint8_t>(b))
            return false;
    return true;
}

// Files whose content is already compressed: pictures, video, archives.
bool is_media(std::span<const std::uint8_t> d)
{
    return starts_with(d, {0xFF, 0xD8, 0xFF}) || starts_with(d, {0x89, 'P', 'N', 'G'}) ||
           starts_with(d, {'G', 'I', 'F', '8'}) || starts_with(d, {'P', 'K', 3, 4}) || starts_with(d, {'P', 'K', 5, 6}) ||
           starts_with(d, {0x1F, 0x8B}) || starts_with(d, {'B', 'Z', 'h'}) ||
           starts_with(d, {0xFD, '7', 'z', 'X', 'Z', 0}) || starts_with(d, {0x28, 0xB5, 0x2F, 0xFD}) ||
           starts_with(d, {'7', 'z', 0xBC, 0xAF}) || starts_with(d, {'f', 't', 'y', 'p'}, 4) ||
           (starts_with(d, {'R', 'I', 'F', 'F'}) && starts_with(d, {'W', 'E', 'B', 'P'}, 8)) ||
           starts_with(d, {'i', 'c', 'n', 's'});
}

Kind kind_of(std::span<const std::uint8_t> d)
{
    if (d.empty())
        return Kind::kSmall;
    if (flz::is_raw_photograph(d))
        return Kind::kRaw;
    if (is_media(d))
        return Kind::kMedia;
    if (flz::is_executable(d))
        return Kind::kCode;
    if (flz::is_text(d))
        return Kind::kText;
    return d.size() >= kLargeFile ? Kind::kLarge : Kind::kSmall;
}

std::string extension_of(const std::string& path)
{
    const std::size_t slash = path.rfind('/');
    const std::size_t dot = path.rfind('.');
    if (dot == std::string::npos || (slash != std::string::npos && dot < slash))
        return {};
    std::string ext = path.substr(dot);
    for (char& ch : ext)
        ch = static_cast<char>(std::tolower(static_cast<unsigned char>(ch)));
    return ext;
}

// ---- Packing -------------------------------------------------------------

class Output {
public:
    explicit Output(const fs::path& path) : path_(path), out_(path, std::ios::binary | std::ios::trunc)
    {
        if (!out_)
            fail("cannot create " + path.string());
    }
    void write(std::span<const std::uint8_t> bytes)
    {
        out_.write(reinterpret_cast<const char*>(bytes.data()), static_cast<std::streamsize>(bytes.size()));
        if (!out_)
            fail("cannot write " + path_.string());
        written_ += bytes.size();
    }
    std::uint64_t written() const { return written_; }
    void close()
    {
        out_.close();
        if (!out_)
            fail("cannot write " + path_.string());
    }

private:
    fs::path path_;
    std::ofstream out_;
    std::uint64_t written_ = 0;
};

// A file in a piece: where it starts, and the extension of its name.
struct FileStart {
    std::size_t at = 0;
    std::string extension;
};

// Counts what is done of the files of an archive, and tells it.
class Counter {
public:
    Counter(const std::vector<Entry>& entries, const std::function<void(const Position&)>& tell) : tell_(tell)
    {
        for (const Entry& e : entries)
            if (e.type == Type::kFile) {
                now_.all_bytes += e.size;
                ++now_.all_files;
            }
        told();
    }
    void add(std::uint64_t bytes, std::uint64_t files)
    {
        now_.bytes = std::min(now_.bytes + bytes, now_.all_bytes);
        now_.files += files;
        told();
    }
    // Of the bytes and files being packed, about these are done; add counts
    // them once all are.
    void within(std::uint64_t bytes, std::uint64_t files) const
    {
        Position p = now_;
        p.bytes = std::min(p.bytes + bytes, p.all_bytes);
        p.files += files;
        if (tell_)
            tell_(p);
    }
    bool asked() const { return static_cast<bool>(tell_); }
    const Position& now() const { return now_; }

private:
    void told() const
    {
        if (tell_)
            tell_(now_);
    }
    const std::function<void(const Position&)>& tell_;
    Position now_;
};

constexpr std::size_t kPieceCost = 24;  // bytes a piece takes besides its data, about

// log2 of `x` (1 or more) in 256ths, rounded down.
std::uint64_t log2_in_256ths(std::uint64_t x)
{
    const int whole = std::bit_width(x) - 1;
    std::uint64_t m = whole <= 31 ? x << (31 - whole) : x >> (whole - 31);  // 1.0 is 2^31
    std::uint64_t log = static_cast<std::uint64_t>(whole);
    for (int k = 0; k < 8; ++k) {
        m = m * m >> 31;
        const std::uint64_t bit = m >> 32;
        m >>= bit;
        log = log << 1 | bit;
    }
    return log;
}

// Which byte follows which how often in a run of files, and about what coding
// it takes with these counts, in 256ths of a bit, 16 bits for each of the
// counts that is not zero included.
struct BytePairs {
    std::vector<std::uint32_t> count = std::vector<std::uint32_t>(std::size_t{1} << 16, 0);

    explicit BytePairs(std::span<const std::uint8_t> data)
    {
        for (std::size_t i = 1; i < data.size(); ++i)
            ++count[std::size_t{data[i - 1]} << 8 | data[i]];
    }
    BytePairs& operator+=(const BytePairs& other)
    {
        for (std::size_t k = 0; k < count.size(); ++k)
            count[k] += other.count[k];
        return *this;
    }
    static std::uint64_t term(std::uint64_t n)
    {
        static const std::vector<std::uint32_t> few = [] {
            std::vector<std::uint32_t> t(4096, 0);
            for (std::uint32_t k = 1; k < t.size(); ++k)
                t[k] = static_cast<std::uint32_t>(k * log2_in_256ths(k));
            return t;
        }();
        return n < few.size() ? few[static_cast<std::size_t>(n)] : n * log2_in_256ths(n);
    }
    // The cost of the two joined; of one, joined with nothing.
    static std::uint64_t cost(const BytePairs& a, const BytePairs* b = nullptr)
    {
        constexpr std::uint64_t kCount = 16 * 256;
        std::uint64_t bits = 0;
        for (std::size_t before = 0; before < 256; ++before) {
            std::uint64_t total = 0, terms = 0, counts = 0;
            for (std::size_t k = before << 8; k < (before + 1) << 8; ++k)
                if (const std::uint64_t n = std::uint64_t{a.count[k]} + (b != nullptr ? b->count[k] : 0); n != 0) {
                    total += n;
                    terms += term(n);
                    ++counts;
                }
            bits += term(total) - std::min(terms, term(total)) + counts * kCount;
        }
        return bits;
    }
};

// Several coders follow one length of records or one kind of samples through
// all that they are given, so binary files that have little in common pack
// smaller apart, while files of a kind pack smaller joined. This guesses for
// `data`, the joined `files`, how to cut it: where its parts start, the first
// at 0. Neighbours of the same extension go together into units, and so do
// files of very few bytes with the next; then the neighbours whose bytes are
// the most alike (BytePairs) are joined, as long as that saves anything.
std::vector<std::size_t> likely_parts(std::span<const std::uint8_t> data, const std::vector<FileStart>& files)
{
    constexpr std::size_t kUnits = 32, kMostUnits = 64, kUnit = std::size_t{64} << 10, kFewBytes = 4096;
    std::vector<std::size_t> starts{0};
    const std::string* before = nullptr;
    const std::size_t most = std::max(kUnit, data.size() / kUnits);
    for (std::size_t i = 0; i < files.size(); ++i) {
        const std::size_t end = i + 1 < files.size() ? files[i + 1].at : data.size();
        const bool same = before != nullptr && *before == files[i].extension && end - starts.back() <= most;
        if (files[i].at - starts.back() >= kFewBytes && !same)
            starts.push_back(files[i].at);
        before = &files[i].extension;
    }
    const auto end_of = [&](std::size_t unit) { return unit + 1 < starts.size() ? starts[unit + 1] : data.size(); };
    while (starts.size() > kMostUnits) {
        std::size_t least = 1;
        for (std::size_t k = 2; k < starts.size(); ++k)
            if (end_of(k) - starts[k - 1] < end_of(least) - starts[least - 1])
                least = k;
        starts.erase(starts.begin() + static_cast<std::ptrdiff_t>(least));
    }
    std::vector<BytePairs> pairs;
    std::vector<std::uint64_t> alone, joined;  // the cost of each, and with the next
    for (std::size_t k = 0; k < starts.size(); ++k) {
        pairs.emplace_back(data.subspan(starts[k], end_of(k) - starts[k]));
        alone.push_back(BytePairs::cost(pairs[k]));
        if (k > 0)
            joined.push_back(BytePairs::cost(pairs[k - 1], &pairs[k]));
    }
    while (starts.size() > 1) {
        const auto change = [&](std::size_t k) { return static_cast<std::int64_t>(joined[k]) - static_cast<std::int64_t>(alone[k] + alone[k + 1]); };
        std::size_t best = 0;
        for (std::size_t k = 1; k < joined.size(); ++k)
            if (change(k) < change(best))
                best = k;
        if (change(best) > 0)
            break;
        const auto next = static_cast<std::ptrdiff_t>(best + 1);
        pairs[best] += pairs[best + 1];
        alone[best] = joined[best];
        pairs.erase(pairs.begin() + next);
        alone.erase(alone.begin() + next);
        starts.erase(starts.begin() + next);
        joined.erase(joined.begin() + next - 1);
        if (best < joined.size())
            joined[best] = BytePairs::cost(pairs[best], &pairs[best + 1]);
        if (best > 0)
            joined[best - 1] = BytePairs::cost(pairs[best - 1], &pairs[best]);
    }
    return starts;
}

class PieceWriter {
public:
    // `spare_time`: see CompressOptions, over all pieces of the archive.
    PieceWriter(Stream& stream, Output& out, const PackOptions& options, std::int64_t& spare_time, Counter& counter)
        : stream_(stream), out_(out), options_(options), spare_time_(spare_time), counter_(counter),
          limit_(stream.kind != Kind::kCode && (stream.coding & (kContextModel | kTokenCells)) != 0 ? options.slow_piece_size
                                                                                                   : options.piece_size)
    {
    }

    // Starts the file `name` of `size` bytes at the stream's alignment, in
    // this piece when its first byte fits, else in the next. With `apart`, a
    // piece may be cut before it.
    void start_file(const std::string& name, std::uint64_t size, bool apart)
    {
        if (size == 0)
            return;
        const std::uint64_t aligned = align_up(buffer_.size(), stream_.alignment);
        if (!buffer_.empty() && aligned >= limit_)
            flush();
        buffer_.resize(static_cast<std::size_t>(align_up(buffer_.size(), stream_.alignment)), 0);
        if (options_.report)
            names_.push_back({buffer_.size(), "  " + name + ": " + std::to_string(size) + " bytes"});
        starts_.push_back(buffer_.size());
        if (apart)
            files_.push_back({buffer_.size(), extension_of(name)});
    }

    void append(std::span<const std::uint8_t> data)
    {
        while (!data.empty()) {
            if (buffer_.size() >= limit_)
                flush();
            const std::size_t take = static_cast<std::size_t>(
                std::min<std::uint64_t>(data.size(), limit_ - buffer_.size()));
            buffer_.insert(buffer_.end(), data.begin(), data.begin() + static_cast<std::ptrdiff_t>(take));
            data = data.subspan(take);
        }
    }

    // The file started last is whole.
    void end_file() { ends_.push_back(buffer_.size()); }

    // Ends the piece early, so that what follows (a group of twins, a raw
    // photograph, a JPEG image or other compressed file) starts a piece of its
    // own when it would not fit in this one: the models for raw photographs
    // and JPEG images take only whole files.
    void make_room(std::uint64_t bytes)
    {
        if (!buffer_.empty() && align_up(buffer_.size(), stream_.alignment) + bytes > limit_)
            flush();
    }

    // Writes what was collected: as one piece, or, where binary files pack
    // smaller apart, as several. `last`: nothing is written after it, so no
    // piece after it takes the time it leaves over.
    void flush(bool last = false)
    {
        if (buffer_.empty()) {
            counter_.add(0, ends_.size());  // files without a byte
            ends_.clear();
            return;
        }
        const auto start = std::chrono::steady_clock::now();
        const std::vector<std::size_t> parts = may_part() ? likely_parts(buffer_, files_) : std::vector<std::size_t>{0};
        std::vector<Part> pieces;
        if (parts.size() == 1) {
            pieces = pack({0}, spare_time_, last, true);
        } else {
            // Beside each other where that takes no more memory than a large piece does.
            constexpr std::size_t kBeside = std::size_t{64} << 20;
            std::int64_t joined_time = spare_time_, parted_time = spare_time_;
            std::future<std::vector<Part>> parted =
                std::async(buffer_.size() <= kBeside ? std::launch::async : std::launch::deferred, [&] { return pack(parts, parted_time, last, false); });
            pieces = pack({0}, joined_time, last, true);
            std::vector<Part> other = parted.get();
            const bool smaller = size_of(other) < size_of(pieces);
            if (smaller)
                pieces = std::move(other);
            spare_time_ = smaller ? parted_time : joined_time;
        }
        const auto tenths = static_cast<long long>(
            (std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - start).count() + 50) / 100);
        for (const Part& part : pieces) {
            const std::span<const std::uint8_t> data = part.data;
            Piece p;
            p.raw = data.size();
            p.check = checksum(data);
            p.stored = part.packed.size() >= data.size();
            p.packed = p.stored ? data.size() : part.packed.size();
            out_.write(p.stored ? data : std::span<const std::uint8_t>(part.packed));
            stream_.pieces.push_back(p);
            if (!options_.report)
                continue;
            const std::size_t end = static_cast<std::size_t>(data.data() - buffer_.data()) + data.size();
            while (!names_.empty() && names_.front().at < end) {
                options_.report(names_.front().line);
                names_.pop_front();
            }
            char line[200];
            std::snprintf(line, sizeof line, "%s, piece %zu: %llu -> %llu bytes%s, %lld.%lld s", kKindNames[static_cast<int>(stream_.kind)],
                          stream_.pieces.size(), static_cast<unsigned long long>(p.raw),
                          static_cast<unsigned long long>(p.packed), p.stored ? " (stored)" : "", tenths / 10, tenths % 10);
            options_.report(line);
            options_.report("  coding: " + (p.stored ? std::string("stored as it is") : flz::describe(part.packed)));
        }
        counter_.add(buffer_.size(), ends_.size());
        ends_.clear();
        buffer_.clear();
        buffer_.shrink_to_fit();
        starts_.clear();
        files_.clear();
    }

private:
    struct Part {
        std::span<const std::uint8_t> data;
        Bytes packed;
    };

    struct Name {
        std::size_t at;  // where the file starts in the piece
        std::string line;
    };

    // Whether this piece may be cut between its files. Levels below the usual
    // one are for speed.
    bool may_part() const
    {
        return (stream_.kind == Kind::kSmall || stream_.kind == Kind::kLarge) && (options_.smallest || options_.level >= flz::kDefaultLevel) &&
               files_.size() + (!files_.empty() && files_[0].at != 0 ? 1 : 0) >= 2;
    }

    static std::uint64_t size_of(const std::vector<Part>& parts)
    {
        std::uint64_t size = 0;
        for (const Part& p : parts)
            size += std::min(p.packed.size(), p.data.size()) + kPieceCost;
        return size;
    }

    // The buffer cut at `starts`, each part packed by itself; `last` as for
    // flush. With `told`, the counter is told how far it is.
    std::vector<Part> pack(const std::vector<std::size_t>& starts, std::int64_t& spare_time, bool last, bool told) const
    {
        flz::CompressOptions o;
        o.level = stream_.level;
        o.context_model = (stream_.coding & kContextModel) != 0;
        o.byte_codes = (stream_.coding & kByteCodes) != 0;
        o.token_cells = (stream_.coding & kTokenCells) != 0;
        o.xz_speed = options_.xz_speed;
        o.raw_speed = options_.raw_speed;
        o.time_allowed = options_.time_allowed;
        o.memory_allowed = options_.memory_allowed;
        o.spare_time = options_.xz_speed ? &spare_time : nullptr;
        if (stream_.kind == Kind::kCode || stream_.kind == Kind::kRaw)
            o.member_starts = starts_;
        std::vector<Part> parts;
        for (std::size_t k = 0; k < starts.size(); ++k) {
            const std::size_t end = k + 1 < starts.size() ? starts[k + 1] : buffer_.size();
            const std::span<const std::uint8_t> data = std::span<const std::uint8_t>(buffer_).subspan(starts[k], end - starts[k]);
            o.last_input = last && k + 1 == starts.size();
            if (told && counter_.asked())  // told only: nothing that is packed depends on it
                o.progress = [&](auto done) {
                    const auto bytes = static_cast<std::uint64_t>(done * 1000) * data.size() / 1000;
                    counter_.within(bytes, static_cast<std::uint64_t>(std::upper_bound(ends_.begin(), ends_.end(), bytes) - ends_.begin()));
                };
            parts.push_back({data, flz::compress(data, o)});
        }
        return parts;
    }

    Stream& stream_;
    Output& out_;
    const PackOptions& options_;
    std::int64_t& spare_time_;
    Counter& counter_;
    std::uint64_t limit_;
    std::vector<std::uint64_t> ends_;  // of the files that end in this piece
    Bytes buffer_;
    std::vector<std::uint64_t> starts_;
    std::vector<FileStart> files_;  // those that a piece may be cut before
    std::deque<Name> names_;        // with a report: the files that start in this piece
};

struct FileInfo {
    Kind kind = Kind::kSmall;
    std::vector<FloatRun> runs;   // of a candidate for the float transform
    std::int64_t twin = -1;       // entry index of the 16-bit twin, when the file is rewritten
    bool is_twin = false;         // a 16-bit twin of some file
};

// Finds, for each candidate (a large file mostly made of 32-bit floats), a
// large file holding most of its 16-bit roundings.
void find_twins(const fs::path& root, const std::vector<Entry>& entries, std::vector<FileInfo>& info,
                const std::function<void(const std::string&)>& report)
{
    std::vector<std::pair<std::uint64_t, std::uint32_t>> anchors;  // (anchor, candidate entry)
    std::map<std::uint32_t, std::size_t> anchor_count;
    for (std::uint32_t e = 0; e < entries.size(); ++e) {
        if (info[e].runs.empty())
            continue;
        const Bytes data = read_file(root / entries[e].path, entries[e].size);
        const std::vector<std::uint64_t> a = rounding_anchors(data, info[e].runs);
        anchor_count[e] = a.size();
        for (std::uint64_t x : a)
            anchors.push_back({x, e});
    }
    if (anchors.empty())
        return;
    std::sort(anchors.begin(), anchors.end());
    std::map<std::pair<std::uint32_t, std::uint32_t>, std::size_t> hits;  // (candidate, file) -> anchors shared
    std::vector<std::uint32_t> seen(anchors.size(), ~0u);
    for (std::uint32_t g = 0; g < entries.size(); ++g) {
        if (entries[g].type != Type::kFile || info[g].kind != Kind::kLarge)
            continue;
        const Bytes data = read_file(root / entries[g].path, entries[g].size);
        AnchorHash hash;
        for (std::uint8_t b : data)
            hash.feed(b, [&](std::uint64_t a) {
                auto it = std::lower_bound(anchors.begin(), anchors.end(), std::pair<std::uint64_t, std::uint32_t>{a, 0});
                for (; it != anchors.end() && it->first == a; ++it) {
                    const std::size_t slot = static_cast<std::size_t>(it - anchors.begin());
                    if (it->second == g || seen[slot] == g)
                        continue;
                    seen[slot] = g;
                    ++hits[{it->second, g}];
                }
            });
    }
    // The file sharing the most anchors, when it shares a tenth of them or more.
    std::map<std::uint32_t, std::pair<std::size_t, std::uint32_t>> best;
    for (const auto& [pair, n] : hits) {
        auto& b = best[pair.first];
        if (n > b.first)
            b = {n, pair.second};
    }
    for (const auto& [f, b] : best)
        if (b.first >= 8 && b.first * 10 >= anchor_count[f])
            info[f].twin = b.second;
    // A twin is packed as it is, so it is never rewritten itself.
    for (std::uint32_t f = 0; f < entries.size(); ++f)
        if (info[f].twin >= 0)
            info[static_cast<std::size_t>(info[f].twin)].is_twin = true;
    for (std::uint32_t f = 0; f < entries.size(); ++f) {
        if (info[f].is_twin)
            info[f].twin = -1;
        if (info[f].twin < 0)
            info[f].runs.clear();
        else if (report)
            report(entries[f].path + ": 32-bit twin of " + entries[static_cast<std::size_t>(info[f].twin)].path);
    }
}

}  // namespace

std::uint64_t checksum(std::span<const std::uint8_t> data)
{
    constexpr std::uint64_t kMultiplier = 0xFF51AFD7ED558CCDull;
    std::uint64_t h = 0x9E3779B97F4A7C15ull ^ data.size();
    std::size_t i = 0;
    for (; i + 8 <= data.size(); i += 8) {
        h = (h ^ load_u64(data.data() + i)) * kMultiplier;
        h ^= h >> 29;
    }
    std::uint64_t tail = 0;
    for (std::size_t k = 0; i + k < data.size(); ++k)
        tail |= static_cast<std::uint64_t>(data[i + k]) << (8 * k);
    h = (h ^ tail) * kMultiplier;
    h ^= h >> 33;
    h *= 0xC4CEB9FE1A85EC53ull;
    h ^= h >> 33;
    return h;
}

Position pack_directory(const fs::path& dir, const fs::path& archive, const PackOptions& options)
{
    for (std::uint64_t size : {options.piece_size, options.slow_piece_size})
        if (size == 0 || size > flz::kMaxInputSize || size % 4096 != 0)
            fail("piece sizes must be multiples of 4096 below 4 GiB");
    const std::optional<Stat> top = stat_of(dir);
    if (!top || top->type != Type::kDirectory)
        fail(dir.string() + " is not a directory");
    Catalog c;
    Entry root;
    root.type = Type::kDirectory;
    root.mode = top->mode;
    root.seconds = top->seconds;
    root.nanoseconds = top->nanoseconds;
    c.entries.push_back(root);
    walk(dir, "", c.entries, options.report);
    Counter counter(c.entries, options.position);

    // Kinds, and the float runs of large files that are mostly 32-bit floats.
    std::vector<FileInfo> info(c.entries.size());
    for (std::size_t e = 0; e < c.entries.size(); ++e) {
        if (c.entries[e].type != Type::kFile)
            continue;
        const Bytes data = read_file(dir / c.entries[e].path, c.entries[e].size);
        info[e].kind = kind_of(data);
        if (info[e].kind == Kind::kLarge) {
            std::vector<FloatRun> runs = find_float_runs(data);
            std::uint64_t covered = 0;
            for (const FloatRun& r : runs)
                covered += 4 * r.words;
            if (covered * 2 >= data.size())
                info[e].runs = std::move(runs);
        }
    }
    find_twins(dir, c.entries, info, options.report);

    // Streams: files in order of extension and path; a 16-bit twin is
    // followed by the files rewritten against it.
    std::array<std::vector<std::vector<std::uint32_t>>, kKinds> groups;
    std::map<std::uint32_t, std::vector<std::uint32_t>> rewritten;
    for (std::uint32_t e = 0; e < c.entries.size(); ++e)
        if (c.entries[e].type == Type::kFile && info[e].twin >= 0)
            rewritten[static_cast<std::uint32_t>(info[e].twin)].push_back(e);
    for (std::uint32_t e = 0; e < c.entries.size(); ++e) {
        if (c.entries[e].type != Type::kFile || info[e].twin >= 0)
            continue;
        std::vector<std::uint32_t> group{e};
        if (const auto it = rewritten.find(e); it != rewritten.end())
            group.insert(group.end(), it->second.begin(), it->second.end());
        groups[static_cast<std::size_t>(info[e].kind)].push_back(std::move(group));
    }
    const fs::path temp = archive.string() + ".part";
    Output out(temp);
    const std::uint8_t header[kHeaderSize] = {'F', 'L', 'Z', 'A', kVersion, 0, 0, 0};
    out.write(header);
    // Where unpacking is to take no longer than xz, files compressed before
    // come last: they leave no time over, and may use what the others do.
    std::array<std::size_t, kKinds> order{};
    for (std::size_t k = 0; k < kKinds; ++k)
        order[k] = k;
    if (options.xz_speed)
        std::stable_partition(order.begin(), order.end(), [](std::size_t k) { return static_cast<Kind>(k) != Kind::kMedia; });
    std::int64_t spare_time = 0;
    // The last stream that holds files: its last piece is the archive's last.
    std::size_t last_kind = kKinds;
    for (const std::size_t k : order)
        if (!groups[k].empty())
            last_kind = k;
    for (const std::size_t k : order) {
        auto& list = groups[k];
        if (list.empty())
            continue;
        std::stable_sort(list.begin(), list.end(), [&](const auto& a, const auto& b) {
            const std::string& pa = c.entries[a[0]].path;
            const std::string& pb = c.entries[b[0]].path;
            const std::string ea = extension_of(pa), eb = extension_of(pb);
            return ea != eb ? ea < eb : pa < pb;
        });
        Stream s;
        s.kind = static_cast<Kind>(k);
        s.level = static_cast<std::uint8_t>(options.level);
        switch (s.kind) {
            case Kind::kCode: s.coding = options.smallest ? kContextModel : kByteCodes; s.alignment = kCodeAlignment; break;
            case Kind::kText: s.coding = options.smallest ? kContextModel : options.xz_speed ? kByteCodes : kTokenCells; break;
            case Kind::kSmall: s.coding = options.smallest ? kContextModel : kByteCodes; break;
            case Kind::kMedia: case Kind::kLarge: case Kind::kRaw: s.coding = kByteCodes; break;
        }
        PieceWriter pieces(s, out, options, spare_time, counter);
        for (const auto& group : list) {
            std::uint64_t bytes = 0;
            for (std::uint32_t e : group)
                bytes += c.entries[e].size;
            if (group.size() > 1 || s.kind == Kind::kRaw || s.kind == Kind::kMedia)
                pieces.make_room(bytes);
            for (std::uint32_t e : group) {
                s.files.push_back(e);
                const Entry& entry = c.entries[e];
                pieces.start_file(entry.path, entry.size, e == group.front());
                if (entry.size == 0) {
                    pieces.end_file();
                    continue;
                }
                Bytes data = read_file(dir / entry.path, entry.size);
                if (info[e].twin >= 0) {
                    FloatFile f;
                    f.entry = e;
                    f.runs = info[e].runs;
                    f.exceptions = split_runs(data, f.runs);
                    c.floats.push_back(std::move(f));
                }
                pieces.append(data);
                pieces.end_file();
            }
        }
        pieces.flush(k == last_kind);
        c.streams.push_back(std::move(s));
    }
    const std::uint64_t catalog_at = out.written();
    flz::CompressOptions o;
    o.byte_codes = true;
    const Bytes catalog = flz::compress(write_catalog(c), o);
    out.write(catalog);
    Bytes footer;
    put_u64(footer, catalog_at);
    put_u64(footer, checksum(catalog));
    footer.insert(footer.end(), kMagic, kMagic + 4);
    out.write(footer);
    out.close();
    std::error_code ec;
    fs::rename(temp, archive, ec);
    if (ec)
        fail("cannot rename " + temp.string() + " to " + archive.string() + ": " + ec.message());
    return counter.now();
}

// ---- Unpacking -----------------------------------------------------------

namespace {

// A range of memory from mmap: the bytes of a file, or fresh zero bytes. Large
// buffers come from here rather than from malloc, which can keep hundreds of
// megabytes of freed blocks resident; a mapping is returned whole on release.
class Mapping {
public:
    Mapping() = default;
    static Mapping zeros(std::size_t size)
    {
        Mapping m;
        if (size == 0)
            return m;
        void* p = ::mmap(nullptr, size, PROT_READ | PROT_WRITE, MAP_PRIVATE | MAP_ANON, -1, 0);
        if (p == MAP_FAILED)
            fail("out of memory for " + std::to_string(size) + " bytes");
        m.base_ = p;
        m.length_ = size;
        m.size_ = size;
        return m;
    }
    static Mapping of_file(int fd, std::uint64_t at, std::size_t size)
    {
        Mapping m;
        if (size == 0)
            return m;
        const std::uint64_t page = static_cast<std::uint64_t>(::sysconf(_SC_PAGESIZE));
        const std::uint64_t start = at / page * page;
        const std::size_t length = size + static_cast<std::size_t>(at - start);
        void* p = ::mmap(nullptr, length, PROT_READ, MAP_PRIVATE, fd, static_cast<off_t>(start));
        if (p == MAP_FAILED)
            fail(std::string("cannot map the archive: ") + std::strerror(errno));
        m.base_ = p;
        m.length_ = length;
        m.skip_ = static_cast<std::size_t>(at - start);
        m.size_ = size;
        return m;
    }
    Mapping(Mapping&& o) noexcept { swap(o); }
    Mapping& operator=(Mapping&& o) noexcept
    {
        Mapping(std::move(o)).swap(*this);
        return *this;
    }
    Mapping(const Mapping&) = delete;
    Mapping& operator=(const Mapping&) = delete;
    ~Mapping()
    {
        if (base_ != nullptr)
            ::munmap(base_, length_);
    }
    std::span<std::uint8_t> bytes() const
    {
        return {static_cast<std::uint8_t*>(base_) + skip_, size_};
    }

private:
    void swap(Mapping& o) noexcept
    {
        std::swap(base_, o.base_);
        std::swap(length_, o.length_);
        std::swap(skip_, o.skip_);
        std::swap(size_, o.size_);
    }
    void* base_ = nullptr;
    std::size_t length_ = 0, skip_ = 0, size_ = 0;
};

class Input {
public:
    explicit Input(const fs::path& path) : path_(path), fd_(::open(path.c_str(), O_RDONLY | O_CLOEXEC))
    {
        struct stat st {};
        if (fd_ < 0 || ::fstat(fd_, &st) != 0)
            fail(system_message("cannot open", path));
        size_ = static_cast<std::uint64_t>(st.st_size);
    }
    ~Input() { ::close(fd_); }
    Input(const Input&) = delete;
    Input& operator=(const Input&) = delete;
    std::uint64_t size() const { return size_; }
    // `n` bytes from `at`, mapped: the pages are read as they are used and
    // given back when the mapping goes.
    Mapping map(std::uint64_t at, std::uint64_t n) const
    {
        if (at > size_ || n > size_ - at)
            fail(path_.string() + " is truncated");
        return Mapping::of_file(fd_, at, static_cast<std::size_t>(n));
    }
    Bytes read(std::uint64_t at, std::uint64_t n) const
    {
        const Mapping m = map(at, n);
        return Bytes(m.bytes().begin(), m.bytes().end());
    }

private:
    fs::path path_;
    int fd_;
    std::uint64_t size_ = 0;
};

struct timespec time_of(const Entry& e)
{
    struct timespec t {};
    t.tv_sec = static_cast<time_t>(e.seconds);
    t.tv_nsec = static_cast<long>(e.nanoseconds);
    return t;
}

void set_times(const fs::path& p, const Entry& e, int flags)
{
    struct timespec times[2];
    times[0].tv_sec = 0;
    times[0].tv_nsec = UTIME_OMIT;
    times[1] = time_of(e);
    if (::utimensat(AT_FDCWD, p.c_str(), times, flags) != 0)
        fail(system_message("cannot set the time of", p));
}

// The file being filled from the stream, written as its bytes come. In a
// file of rewritten 32-bit weights each float run is held until it is whole,
// then rebuilt and written.
class FileSink {
public:
    FileSink(const fs::path& into, const Entry& entry, const FloatFile* floats)
        : entry_(entry), floats_(floats), path_(into.empty() ? fs::path() : into / entry.path)
    {
        if (!path_.empty()) {
            fd_ = ::open(path_.c_str(), O_WRONLY | O_CREAT | O_EXCL | O_NOFOLLOW | O_CLOEXEC, 0600);
            if (fd_ < 0)
                fail(system_message("cannot create", path_));
        }
    }
    ~FileSink()
    {
        if (fd_ >= 0)
            ::close(fd_);
    }
    FileSink(const FileSink&) = delete;
    FileSink& operator=(const FileSink&) = delete;

    std::uint64_t missing() const { return entry_.size - received_; }

    void add(std::span<const std::uint8_t> data)
    {
        while (!data.empty()) {
            if (floats_ == nullptr || next_run_ == floats_->runs.size()) {
                write(data);
                received_ += data.size();
                return;
            }
            const FloatRun& run = floats_->runs[next_run_];
            if (received_ < run.offset) {
                const std::size_t n = static_cast<std::size_t>(std::min<std::uint64_t>(data.size(), run.offset - received_));
                write(data.first(n));
                received_ += n;
                data = data.subspan(n);
                continue;
            }
            const std::size_t length = static_cast<std::size_t>(4 * run.words);
            const std::size_t n = std::min(data.size(), length - pending_.size());
            // A run that is whole in this piece is rebuilt straight from it;
            // one cut by the end of a piece is gathered first.
            const bool at_hand = pending_.empty() && n == length;
            if (!at_hand)
                pending_.insert(pending_.end(), data.begin(), data.begin() + static_cast<std::ptrdiff_t>(n));
            const std::uint8_t* src = at_hand ? data.data() : pending_.data();
            received_ += n;
            data = data.subspan(n);
            if (at_hand || pending_.size() == length) {
                rebuilt_.resize(length);
                try {
                    join_run(src, rebuilt_.data(), run.words, run_word_, floats_->exceptions, next_exception_);
                } catch (const std::runtime_error& e) {
                    fail(entry_.path + ": " + e.what());
                }
                write(rebuilt_);
                pending_.clear();
                run_word_ += run.words;
                ++next_run_;
            }
        }
    }

    void finish()
    {
        if (floats_ != nullptr && (next_run_ != floats_->runs.size() || next_exception_ != floats_->exceptions.size()))
            fail(entry_.path + ": float runs or exceptions left over");
        if (fd_ >= 0) {
            if (::fchmod(fd_, static_cast<mode_t>(entry_.mode)) != 0)
                fail(system_message("cannot set the permissions of", path_));
            struct timespec times[2];
            times[0].tv_sec = 0;
            times[0].tv_nsec = UTIME_OMIT;
            times[1] = time_of(entry_);
            if (::futimens(fd_, times) != 0)
                fail(system_message("cannot set the time of", path_));
            if (::close(fd_) != 0)
                fail(system_message("cannot write", path_));
            fd_ = -1;
        }
    }

private:
    void write(std::span<const std::uint8_t> data)
    {
        while (fd_ >= 0 && !data.empty()) {
            const ssize_t n = ::write(fd_, data.data(), data.size());
            if (n <= 0) {
                if (n < 0 && errno == EINTR)
                    continue;
                fail(system_message("cannot write", path_));
            }
            data = data.subspan(static_cast<std::size_t>(n));
        }
    }

    const Entry& entry_;
    const FloatFile* floats_;
    fs::path path_;
    int fd_ = -1;
    std::uint64_t received_ = 0;
    std::size_t next_run_ = 0, next_exception_ = 0;
    std::uint64_t run_word_ = 0;  // index of the first word of the next run among all runs' words
    Bytes pending_;               // a run that came in parts
    Bytes rebuilt_;
};

}  // namespace

Position unpack_archive(const fs::path& archive, const fs::path& into, const UnpackOptions& options)
{
    const auto& report = options.report;
    Input in(archive);
    if (in.size() < kHeaderSize + kFooterSize)
        fail(archive.string() + " is not an FLZ archive");
    const Bytes header = in.read(0, kHeaderSize);
    const Bytes footer = in.read(in.size() - kFooterSize, kFooterSize);
    if (std::memcmp(header.data(), kMagic, 4) != 0 || std::memcmp(footer.data() + 16, kMagic, 4) != 0)
        fail(archive.string() + " is not an FLZ archive");
    if (header[4] != kVersion)
        fail(archive.string() + " is an FLZ archive of an unknown version");
    const std::uint64_t catalog_at = load_u64(footer.data());
    if (catalog_at < kHeaderSize || catalog_at > in.size() - kFooterSize)
        fail(archive.string() + " is damaged: no catalog");
    const Bytes packed_catalog = in.read(catalog_at, in.size() - kFooterSize - catalog_at);
    if (checksum(packed_catalog) != load_u64(footer.data() + 8))
        fail(archive.string() + " is damaged: its catalog fails its checksum");
    const Catalog c = read_catalog(flz::decompress(packed_catalog));
    std::map<std::uint32_t, const FloatFile*> floats;
    for (const FloatFile& f : c.floats)
        floats[f.entry] = &f;

    Counter counter(c.entries, options.position);
    const bool writing = !into.empty();
    if (writing) {
        if (::mkdir(into.c_str(), 0700) != 0)
            fail(system_message("cannot create the directory", into));
        for (std::size_t e = 1; e < c.entries.size(); ++e)
            if (c.entries[e].type == Type::kDirectory && ::mkdir((into / c.entries[e].path).c_str(), 0700) != 0)
                fail(system_message("cannot create the directory", into / c.entries[e].path));
    }

    // Pieces are decoded in order on threads of their own, ahead of the piece
    // whose files are being written: as many as there are processors, while
    // they unpack to options.decode_ahead bytes at most (one piece at least).
    struct PieceAt {
        const Piece* piece;
        std::uint64_t at;
    };
    std::vector<PieceAt> order;
    std::uint64_t at = kHeaderSize;
    for (const Stream& s : c.streams)
        for (const Piece& p : s.pieces) {
            if (p.packed > catalog_at - at)
                fail(archive.string() + " is damaged: pieces run into the catalog");
            order.push_back({&p, at});
            at += p.packed;
        }
    if (at != catalog_at)
        fail(archive.string() + " is damaged: bytes between the pieces and the catalog");
    std::deque<std::future<Mapping>> decoding;
    std::size_t submitted = 0, consumed = 0;
    std::uint64_t in_flight = 0;
    const std::size_t threads = std::max(2u, std::thread::hardware_concurrency());
    const auto submit = [&]() {
        const Piece& p = *order[submitted].piece;
        const std::uint64_t piece_at = order[submitted].at;
        in_flight += p.raw;
        decoding.push_back(std::async(std::launch::async, [&in, &p, piece_at]() {
            Mapping packed = in.map(piece_at, p.packed);
            const std::span<const std::uint8_t> bytes = packed.bytes();
            if (p.stored) {
                if (bytes.size() != p.raw || checksum(bytes) != p.check)
                    fail("a piece fails its checksum");
                return packed;
            }
            if (bytes.size() < 8 || flz_archive::load32(bytes.data()) != p.raw ||
                flz_archive::load32(bytes.data() + 4) != bytes.size() - 8)
                fail("a piece does not match its catalog entry");
            Mapping data = Mapping::zeros(static_cast<std::size_t>(p.raw));
            flz::decode_stream(bytes.subspan(8), data.bytes());
            if (checksum(data.bytes()) != p.check)
                fail("a piece fails its checksum");
            return data;
        }));
        ++submitted;
    };
    const auto next_piece = [&]() {
        while (submitted < order.size() &&
               (decoding.empty() ||
                (decoding.size() < threads && in_flight + order[submitted].piece->raw <= options.decode_ahead)))
            submit();
        Mapping data;
        try {
            data = decoding.front().get();
        } catch (const std::exception& e) {
            fail(archive.string() + " is damaged: " + e.what());
        }
        decoding.pop_front();
        in_flight -= order[consumed++].piece->raw;
        return data;
    };
    for (const Stream& s : c.streams) {
        std::size_t next = 0;  // next file of the stream
        std::unique_ptr<FileSink> sink;
        const auto open_next = [&]() {
            const Entry& e = c.entries[s.files[next]];
            const auto it = floats.find(s.files[next]);
            sink = std::make_unique<FileSink>(into, e, it == floats.end() ? nullptr : it->second);
            ++next;
        };
        // Empty files take no bytes: they are made as soon as they come up.
        const auto skip_empty = [&]() {
            while (!sink && next < s.files.size() && c.entries[s.files[next]].size == 0) {
                open_next();
                sink->finish();
                sink.reset();
                counter.add(0, 1);
            }
        };
        for (std::size_t k = 0; k < s.pieces.size(); ++k) {
            const Piece& p = s.pieces[k];
            const Mapping piece = next_piece();
            const std::span<const std::uint8_t> data = piece.bytes();
            std::uint64_t pos = 0;
            while (true) {
                skip_empty();
                if (!sink) {
                    if (next == s.files.size())
                        break;
                    const std::uint64_t aligned = align_up(pos, s.alignment);
                    if (aligned >= p.raw)
                        break;  // the file starts in the next piece
                    for (std::uint64_t i = pos; i < aligned; ++i)
                        if (data[static_cast<std::size_t>(i)] != 0)
                            fail(archive.string() + " is damaged: bytes between files");
                    pos = aligned;
                    open_next();
                }
                const std::uint64_t n = std::min(sink->missing(), p.raw - pos);
                sink->add(data.subspan(static_cast<std::size_t>(pos), static_cast<std::size_t>(n)));
                pos += n;
                const bool whole = sink->missing() == 0;
                if (whole) {
                    sink->finish();
                    sink.reset();
                }
                counter.add(n, whole ? 1 : 0);
                if (pos == p.raw)
                    break;
            }
            if (pos != p.raw)
                fail(archive.string() + " is damaged: a piece holds more than its files");
            if (report) {
                char line[160];
                std::snprintf(line, sizeof line, "%s, piece %zu of %zu: %llu bytes", kKindNames[static_cast<int>(s.kind)], k + 1,
                              s.pieces.size(), static_cast<unsigned long long>(p.raw));
                report(line);
            }
        }
        skip_empty();
        if (sink || next != s.files.size())
            fail(archive.string() + " is damaged: a stream ends inside its files");
    }
    if (!writing)
        return counter.now();
    for (std::size_t e = 1; e < c.entries.size(); ++e) {
        const Entry& entry = c.entries[e];
        if (entry.type != Type::kLink)
            continue;
        const fs::path p = into / entry.path;
        if (::symlink(entry.target.c_str(), p.c_str()) != 0)
            fail(system_message("cannot create the link", p));
        set_times(p, entry, AT_SYMLINK_NOFOLLOW);
    }
    // Directories last, the deepest first, so that filling them changes no time.
    std::vector<std::size_t> dirs;
    for (std::size_t e = 0; e < c.entries.size(); ++e)
        if (c.entries[e].type == Type::kDirectory)
            dirs.push_back(e);
    std::stable_sort(dirs.begin(), dirs.end(), [&](std::size_t a, std::size_t b) {
        return std::count(c.entries[a].path.begin(), c.entries[a].path.end(), '/') + !c.entries[a].path.empty() >
               std::count(c.entries[b].path.begin(), c.entries[b].path.end(), '/') + !c.entries[b].path.empty();
    });
    for (std::size_t e : dirs) {
        const fs::path p = c.entries[e].path.empty() ? into : into / c.entries[e].path;
        if (::chmod(p.c_str(), static_cast<mode_t>(c.entries[e].mode)) != 0)
            fail(system_message("cannot set the permissions of", p));
        set_times(p, c.entries[e], 0);
    }
    return counter.now();
}

}  // namespace flz_archive
