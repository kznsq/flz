// The file-system calls of archives on POSIX systems: see files.hpp.
#if !defined(_WIN32)

#include "files.hpp"

#include <dirent.h>
#include <fcntl.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <unistd.h>

#include <cerrno>
#include <cstring>

#include "flz/flz.hpp"

namespace flz_files {

namespace fs = std::filesystem;

namespace {

[[noreturn]] void fail(const std::string& what) { throw flz::Error(what); }

[[noreturn]] void fail_system(const std::string& what, const fs::path& p)
{
    fail(what + " " + p.string() + ": " + std::strerror(errno));
}

struct timespec time_of(std::int64_t seconds, std::uint32_t nanoseconds)
{
    struct timespec t {};
    t.tv_sec = static_cast<time_t>(seconds);
    t.tv_nsec = static_cast<long>(nanoseconds);
    return t;
}

}  // namespace

std::string text(const fs::path& p) { return p.string(); }

fs::path path_of(std::string_view utf8) { return fs::path(std::string(utf8)); }

std::vector<std::string> utf8_arguments(int argc, char* argv[]) { return std::vector<std::string>(argv, argv + argc); }

bool is_terminal(std::FILE* stream) { return ::isatty(::fileno(stream)) != 0; }

std::size_t columns_of(std::FILE* stream)
{
    struct winsize window {};
    return ::ioctl(::fileno(stream), TIOCGWINSZ, &window) == 0 && window.ws_col != 0 ? window.ws_col : 80;
}

unsigned prepare_terminal_text() { return 0; }

void restore_terminal_text(unsigned) {}

Details details_of(const fs::path& p)
{
    struct stat st {};
    if (::lstat(p.c_str(), &st) != 0)
        fail_system("cannot read the details of", p);
    Details d;
    if (S_ISDIR(st.st_mode))
        d.type = Type::kDirectory;
    else if (S_ISREG(st.st_mode))
        d.type = Type::kFile;
    else if (S_ISLNK(st.st_mode))
        d.type = Type::kLink;
    d.mode = static_cast<std::uint32_t>(st.st_mode & 07777);
#if defined(__APPLE__)
    d.seconds = st.st_mtimespec.tv_sec;
    d.nanoseconds = static_cast<std::uint32_t>(st.st_mtimespec.tv_nsec);
#else
    d.seconds = st.st_mtim.tv_sec;
    d.nanoseconds = static_cast<std::uint32_t>(st.st_mtim.tv_nsec);
#endif
    d.size = static_cast<std::uint64_t>(st.st_size);
    return d;
}

std::vector<std::string> names_in(const fs::path& dir)
{
    DIR* d = ::opendir(dir.c_str());
    if (d == nullptr)
        fail_system("cannot list", dir);
    std::vector<std::string> names;
    while (const dirent* e = ::readdir(d)) {
        const std::string name = e->d_name;
        if (name != "." && name != "..")
            names.push_back(name);
    }
    ::closedir(d);
    return names;
}

std::string link_target(const fs::path& p)
{
    std::vector<char> buf(4096);
    const ssize_t n = ::readlink(p.c_str(), buf.data(), buf.size());
    if (n < 0 || static_cast<std::size_t>(n) >= buf.size())
        fail_system("cannot read the link", p);
    return std::string(buf.data(), static_cast<std::size_t>(n));
}

bool name_allowed(std::string_view) { return true; }

void make_directory(const fs::path& p)
{
    if (::mkdir(p.c_str(), 0700) != 0)
        fail_system("cannot create the directory", p);
}

void make_link(const std::string& target, const fs::path& p)
{
    if (::symlink(target.c_str(), p.c_str()) != 0)
        fail_system("cannot create the link", p);
}

void set_time(const fs::path& p, std::int64_t seconds, std::uint32_t nanoseconds)
{
    struct timespec times[2];
    times[0].tv_sec = 0;
    times[0].tv_nsec = UTIME_OMIT;
    times[1] = time_of(seconds, nanoseconds);
    if (::utimensat(AT_FDCWD, p.c_str(), times, AT_SYMLINK_NOFOLLOW) != 0)
        fail_system("cannot set the time of", p);
}

void set_mode(const fs::path& p, std::uint32_t mode)
{
    if (::chmod(p.c_str(), static_cast<mode_t>(mode)) != 0)
        fail_system("cannot set the permissions of", p);
}

fs::path openable(const fs::path& p) { return p; }

NewFile::NewFile(const fs::path& p) : path_(p)
{
    handle_ = ::open(p.c_str(), O_WRONLY | O_CREAT | O_EXCL | O_NOFOLLOW | O_CLOEXEC, 0600);
    if (handle_ < 0)
        fail_system("cannot create", p);
}

NewFile::~NewFile()
{
    if (handle_ >= 0)
        ::close(static_cast<int>(handle_));
}

void NewFile::write(std::span<const std::uint8_t> data)
{
    while (!data.empty()) {
        const ssize_t n = ::write(static_cast<int>(handle_), data.data(), data.size());
        if (n <= 0) {
            if (n < 0 && errno == EINTR)
                continue;
            fail_system("cannot write", path_);
        }
        data = data.subspan(static_cast<std::size_t>(n));
    }
}

void NewFile::finish(std::uint32_t mode, std::int64_t seconds, std::uint32_t nanoseconds)
{
    const int fd = static_cast<int>(handle_);
    if (::fchmod(fd, static_cast<mode_t>(mode)) != 0)
        fail_system("cannot set the permissions of", path_);
    struct timespec times[2];
    times[0].tv_sec = 0;
    times[0].tv_nsec = UTIME_OMIT;
    times[1] = time_of(seconds, nanoseconds);
    if (::futimens(fd, times) != 0)
        fail_system("cannot set the time of", path_);
    handle_ = -1;
    if (::close(fd) != 0)
        fail_system("cannot write", path_);
}

Mapping Mapping::zeros(std::size_t size)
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

Mapping::~Mapping()
{
    if (base_ != nullptr)
        ::munmap(base_, length_);
}

Input::Input(const fs::path& p) : path_(p)
{
    handle_ = ::open(p.c_str(), O_RDONLY | O_CLOEXEC);
    struct stat st {};
    if (handle_ < 0 || ::fstat(static_cast<int>(handle_), &st) != 0)
        fail_system("cannot open", p);
    size_ = static_cast<std::uint64_t>(st.st_size);
}

Input::~Input()
{
    if (handle_ >= 0)
        ::close(static_cast<int>(handle_));
}

Mapping Input::map(std::uint64_t at, std::uint64_t n) const
{
    if (at > size_ || n > size_ - at)
        fail(path_.string() + " is truncated");
    Mapping m;
    if (n == 0)
        return m;
    const std::uint64_t page = static_cast<std::uint64_t>(::sysconf(_SC_PAGESIZE));
    const std::uint64_t start = at / page * page;
    const std::size_t length = static_cast<std::size_t>(n + (at - start));
    void* p = ::mmap(nullptr, length, PROT_READ, MAP_PRIVATE, static_cast<int>(handle_), static_cast<off_t>(start));
    if (p == MAP_FAILED)
        fail(std::string("cannot map the archive: ") + std::strerror(errno));
    m.base_ = p;
    m.length_ = length;
    m.skip_ = static_cast<std::size_t>(at - start);
    m.size_ = static_cast<std::size_t>(n);
    m.of_file_ = true;
    return m;
}

}  // namespace flz_files

#endif
