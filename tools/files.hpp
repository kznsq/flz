// The calls to the file system that archives make (archive.cpp), for POSIX
// systems (files_posix.cpp) and for Windows (files_windows.cpp); each of those
// files compiles to nothing on the other system.
//
// An archive stores its paths as UTF-8 bytes with '/' between names. On POSIX
// systems those bytes are the names themselves; on Windows names are turned
// to and from the system's UTF-16, files are reached through the "\\?\" form
// of their full path, so that paths of any length work, and an archive
// unpacks only names that Windows makes as they are (name_allowed).
#pragma once

#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <filesystem>
#include <span>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace flz_files {

// The UTF-8 bytes of a path: for messages, and for the names an archive stores.
std::string text(const std::filesystem::path& p);

// The path of UTF-8 bytes, such as a name stored in an archive or a
// command-line argument (on Windows, see utf8_arguments).
std::filesystem::path path_of(std::string_view utf8);

// The program's arguments as UTF-8. On Windows they are read again from the
// system in UTF-16, since `argv` holds them in the local code page; elsewhere
// they are `argv` as it is.
std::vector<std::string> utf8_arguments(int argc, char* argv[]);

// Whether `stream` (stdout or stderr) is a terminal.
bool is_terminal(std::FILE* stream);

// The characters that fit in a line of the terminal `stream` as it is now; 80
// where that is not known.
std::size_t columns_of(std::FILE* stream);

// Makes a terminal show UTF-8 text as such while the program runs (Windows;
// nothing elsewhere). Returns what restore_terminal_text needs.
unsigned prepare_terminal_text();
void restore_terminal_text(unsigned previous);

enum class Type : std::uint8_t { kDirectory, kFile, kLink, kOther };

struct Details {
    Type type = Type::kOther;
    std::uint32_t mode = 0;         // permission bits, 07777 at most
    std::int64_t seconds = 0;       // modification time, since 1970 in UTC
    std::uint32_t nanoseconds = 0;  // on Windows in steps of 100
    std::uint64_t size = 0;         // of a file
};

// The details of `p` itself, not of what a link at `p` points to. On Windows
// permissions are those Windows keeps: a read-only file has mode 0444, any
// other file 0644, a directory 0755 and a link 0777; a junction, which links
// a whole directory elsewhere, counts as kOther. Throws flz::Error.
Details details_of(const std::filesystem::path& p);

// The names in the directory `dir`, without "." and "..", in no particular
// order, as UTF-8. Throws flz::Error.
std::vector<std::string> names_in(const std::filesystem::path& dir);

// The target of the symbolic link `p`, as stored in archives: on Windows with
// '/' in place of '\'. Throws flz::Error.
std::string link_target(const std::filesystem::path& p);

// Whether one name of a path in an archive can be made here as it is. On
// POSIX systems any name can. On Windows a name may not hold a control
// character or one of < > : " \ | ? *, which Windows refuses or reads as
// separators (a ':' also as a drive or a stream of a file), may not end in a
// dot or a space, which Windows drops, and may not be a device name such as
// CON, NUL, COM1 or LPT1, with or without an extension.
bool name_allowed(std::string_view name);

// Makes the directory `p`, which must not exist yet. On POSIX systems it is
// open to its owner only until set_mode. Throws flz::Error.
void make_directory(const std::filesystem::path& p);

// Makes a symbolic link at `p` to `target` (with '/' between names). On
// Windows the link is to a directory where the target, read from the link's
// directory, is one; Windows makes links in Developer Mode or for an
// administrator only. Throws flz::Error.
void make_link(const std::string& target, const std::filesystem::path& p);

// Sets the modification time of `p` itself (of a link, not of what it points
// to). Throws flz::Error.
void set_time(const std::filesystem::path& p, std::int64_t seconds, std::uint32_t nanoseconds);

// Sets the permission bits of `p`, not a link. On Windows a file without the
// owner's write bit (0200) is made read-only and one with it writable, and a
// directory is left as it is. Throws flz::Error.
void set_mode(const std::filesystem::path& p, std::uint32_t mode);

// Opens `p` for std::ifstream and std::ofstream: on Windows through the
// "\\?\" form of its full path, elsewhere as it is.
std::filesystem::path openable(const std::filesystem::path& p);

// A new file, made only where nothing is yet, a link included, and written as
// its bytes come; finish() gives it its permissions and modification time and
// closes it. Throws flz::Error.
class NewFile {
public:
    explicit NewFile(const std::filesystem::path& p);
    ~NewFile();
    NewFile(const NewFile&) = delete;
    NewFile& operator=(const NewFile&) = delete;
    void write(std::span<const std::uint8_t> data);
    void finish(std::uint32_t mode, std::int64_t seconds, std::uint32_t nanoseconds);

private:
    std::filesystem::path path_;
    std::intptr_t handle_ = -1;
};

// A range of mapped memory: bytes of a file, or fresh zero bytes. Large
// buffers come from here rather than from malloc, which can keep hundreds of
// megabytes of freed blocks resident; a mapping is returned whole on release.
class Mapping {
public:
    Mapping() = default;
    // `size` zero bytes. Throws flz::Error.
    static Mapping zeros(std::size_t size);
    Mapping(Mapping&& o) noexcept { swap(o); }
    Mapping& operator=(Mapping&& o) noexcept
    {
        Mapping(std::move(o)).swap(*this);
        return *this;
    }
    Mapping(const Mapping&) = delete;
    Mapping& operator=(const Mapping&) = delete;
    ~Mapping();
    std::span<std::uint8_t> bytes() const { return {static_cast<std::uint8_t*>(base_) + skip_, size_}; }

private:
    friend class Input;
    void swap(Mapping& o) noexcept
    {
        std::swap(base_, o.base_);
        std::swap(length_, o.length_);
        std::swap(skip_, o.skip_);
        std::swap(size_, o.size_);
        std::swap(of_file_, o.of_file_);
    }
    void* base_ = nullptr;
    std::size_t length_ = 0, skip_ = 0, size_ = 0;
    bool of_file_ = false;
};

// A file opened for reading, mapped where it is read. Throws flz::Error.
class Input {
public:
    explicit Input(const std::filesystem::path& p);
    ~Input();
    Input(const Input&) = delete;
    Input& operator=(const Input&) = delete;
    std::uint64_t size() const { return size_; }
    // `n` bytes from `at`, mapped: the pages are read as they are used and
    // given back when the mapping goes. Safe to call from several threads.
    Mapping map(std::uint64_t at, std::uint64_t n) const;
    std::vector<std::uint8_t> read(std::uint64_t at, std::uint64_t n) const
    {
        const Mapping m = map(at, n);
        return std::vector<std::uint8_t>(m.bytes().begin(), m.bytes().end());
    }

private:
    std::filesystem::path path_;
    std::intptr_t handle_ = -1;
    [[maybe_unused]] std::intptr_t mapping_ = 0;  // Windows: the file-mapping object
    std::uint64_t size_ = 0;
};

}  // namespace flz_files
