// The file-system calls of archives on Windows: see files.hpp.
#if defined(_WIN32)

#ifndef NOMINMAX
#define NOMINMAX
#endif
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <windows.h>
#include <io.h>
#include <shellapi.h>
#include <winioctl.h>

#include "files.hpp"

#include <algorithm>
#include <cstring>
#include <limits>

#include "flz/flz.hpp"

#ifndef SYMBOLIC_LINK_FLAG_ALLOW_UNPRIVILEGED_CREATE
#define SYMBOLIC_LINK_FLAG_ALLOW_UNPRIVILEGED_CREATE 0x2
#endif

namespace flz_files {

namespace fs = std::filesystem;

namespace {

constexpr std::int64_t kSecondsBefore1970 = 11644473600;  // from 1601, where Windows counts time from
constexpr std::uint64_t kTicksPerSecond = 10000000;       // Windows counts time in 100 nanoseconds
constexpr DWORD kShareAll = FILE_SHARE_READ | FILE_SHARE_WRITE | FILE_SHARE_DELETE;

[[noreturn]] void fail(const std::string& what) { throw flz::Error(what); }

// UTF-8 of UTF-16; what is not valid UTF-16 becomes U+FFFD.
std::string loose_utf8(std::wstring_view w)
{
    if (w.empty())
        return {};
    const int n = WideCharToMultiByte(CP_UTF8, 0, w.data(), static_cast<int>(w.size()), nullptr, 0, nullptr, nullptr);
    std::string s(static_cast<std::size_t>(std::max(n, 0)), '\0');
    if (n > 0)
        WideCharToMultiByte(CP_UTF8, 0, w.data(), static_cast<int>(w.size()), s.data(), n, nullptr, nullptr);
    return s;
}

std::string message_of(DWORD code)
{
    wchar_t* buffer = nullptr;
    const DWORD n = FormatMessageW(FORMAT_MESSAGE_ALLOCATE_BUFFER | FORMAT_MESSAGE_FROM_SYSTEM | FORMAT_MESSAGE_IGNORE_INSERTS,
                                   nullptr, code, 0, reinterpret_cast<wchar_t*>(&buffer), 0, nullptr);
    std::wstring w = n > 0 && buffer != nullptr ? std::wstring(buffer, n) : std::wstring();
    if (buffer != nullptr)
        LocalFree(buffer);
    while (!w.empty() && (w.back() == L'\n' || w.back() == L'\r' || w.back() == L' ' || w.back() == L'.'))
        w.pop_back();
    return w.empty() ? "error " + std::to_string(code) : loose_utf8(w);
}

// Fails with the message of the last error of the system.
[[noreturn]] void fail_last(const std::string& what, const fs::path& p)
{
    const DWORD code = GetLastError();
    fail(what + " " + text(p) + ": " + message_of(code));
}

// UTF-8 of UTF-16 that must be valid: a name to be stored.
std::string strict_utf8(std::wstring_view w, const fs::path& where)
{
    if (w.empty())
        return {};
    const int n = WideCharToMultiByte(CP_UTF8, WC_ERR_INVALID_CHARS, w.data(), static_cast<int>(w.size()), nullptr, 0, nullptr, nullptr);
    if (n <= 0)
        fail("cannot store the name of " + text(where) + ": it is not valid Unicode");
    std::string s(static_cast<std::size_t>(n), '\0');
    WideCharToMultiByte(CP_UTF8, WC_ERR_INVALID_CHARS, w.data(), static_cast<int>(w.size()), s.data(), n, nullptr, nullptr);
    return s;
}

std::wstring wide_of(std::string_view s)
{
    if (s.empty())
        return {};
    const int n = MultiByteToWideChar(CP_UTF8, MB_ERR_INVALID_CHARS, s.data(), static_cast<int>(s.size()), nullptr, 0);
    if (n <= 0)
        fail("a name is not valid UTF-8");
    std::wstring w(static_cast<std::size_t>(n), L'\0');
    MultiByteToWideChar(CP_UTF8, MB_ERR_INVALID_CHARS, s.data(), static_cast<int>(s.size()), w.data(), n);
    return w;
}

// The full path of `p` in the "\\?\" form, which has no length limit and which
// the system takes as it is: '\' between names, no "." or "..".
std::wstring system_path(const fs::path& p)
{
    const std::wstring& in = p.native();
    if (in.rfind(L"\\\\?\\", 0) == 0)
        return in;
    std::wstring full(std::max<std::size_t>(in.size() + 1, MAX_PATH), L'\0');
    while (true) {
        const DWORD n = GetFullPathNameW(in.c_str(), static_cast<DWORD>(full.size()), full.data(), nullptr);
        if (n == 0)
            fail_last("cannot find the full path of", p);
        if (n < full.size()) {
            full.resize(n);
            break;
        }
        full.resize(n);
    }
    if (full.rfind(L"\\\\.\\", 0) == 0)
        return full;  // a device
    if (full.rfind(L"\\\\", 0) == 0)
        return L"\\\\?\\UNC\\" + full.substr(2);
    return L"\\\\?\\" + full;
}

class Handle {
public:
    explicit Handle(HANDLE h) : h_(h) {}
    ~Handle()
    {
        if (valid())
            CloseHandle(h_);
    }
    Handle(const Handle&) = delete;
    Handle& operator=(const Handle&) = delete;
    bool valid() const { return h_ != INVALID_HANDLE_VALUE && h_ != nullptr; }
    HANDLE get() const { return h_; }
    HANDLE release()
    {
        const HANDLE h = h_;
        h_ = INVALID_HANDLE_VALUE;
        return h;
    }

private:
    HANDLE h_;
};

// `p` itself, a link not followed, for reading or setting its attributes.
HANDLE open_itself(const std::wstring& system, DWORD access)
{
    return CreateFileW(system.c_str(), access, kShareAll, nullptr, OPEN_EXISTING,
                       FILE_FLAG_BACKUP_SEMANTICS | FILE_FLAG_OPEN_REPARSE_POINT, nullptr);
}

void unix_time(const FILETIME& t, std::int64_t& seconds, std::uint32_t& nanoseconds)
{
    const std::uint64_t ticks = (std::uint64_t{t.dwHighDateTime} << 32) | t.dwLowDateTime;
    seconds = static_cast<std::int64_t>(ticks / kTicksPerSecond) - kSecondsBefore1970;
    nanoseconds = static_cast<std::uint32_t>(ticks % kTicksPerSecond) * 100;
}

// The Windows time of a time since 1970, or nothing where Windows cannot hold it.
bool windows_time(std::int64_t seconds, std::uint32_t nanoseconds, LARGE_INTEGER& t)
{
    constexpr std::uint64_t kMaxSeconds = (std::uint64_t{std::numeric_limits<std::int64_t>::max()} - kTicksPerSecond) / kTicksPerSecond;
    if (seconds < -kSecondsBefore1970 || nanoseconds >= 1000000000 ||
        static_cast<std::uint64_t>(seconds + kSecondsBefore1970) > kMaxSeconds)
        return false;
    const std::uint64_t ticks = static_cast<std::uint64_t>(seconds + kSecondsBefore1970) * kTicksPerSecond + nanoseconds / 100;
    t.QuadPart = static_cast<LONGLONG>(ticks);
    return true;
}

LARGE_INTEGER time_for(const fs::path& p, std::int64_t seconds, std::uint32_t nanoseconds)
{
    LARGE_INTEGER t{};
    if (!windows_time(seconds, nanoseconds, t))
        fail("cannot set the time of " + text(p) + ": Windows cannot hold a time " + std::to_string(seconds) +
             " seconds from 1970");
    return t;
}

// The start of the reparse data of a symbolic link (REPARSE_DATA_BUFFER in
// the Windows Driver Kit); the names follow, as UTF-16 at offsets from its end.
struct LinkData {
    std::uint32_t tag;
    std::uint16_t data_length;
    std::uint16_t reserved;
    std::uint16_t substitute_offset, substitute_length;
    std::uint16_t print_offset, print_length;
    std::uint32_t flags;
};

}  // namespace

std::string text(const fs::path& p) { return loose_utf8(p.native()); }

fs::path path_of(std::string_view utf8) { return fs::path(wide_of(utf8)); }

std::vector<std::string> utf8_arguments(int, char*[])
{
    int n = 0;
    wchar_t** w = CommandLineToArgvW(GetCommandLineW(), &n);
    if (w == nullptr)
        fail("cannot read the command line: " + message_of(GetLastError()));
    std::vector<std::string> out;
    for (int i = 0; i < n; ++i)
        out.push_back(loose_utf8(w[i]));
    LocalFree(w);
    return out;
}

bool is_terminal(std::FILE* stream) { return _isatty(_fileno(stream)) != 0; }

std::size_t columns_of(std::FILE* stream)
{
    // Of the window, which may show only a part of the lines it holds.
    CONSOLE_SCREEN_BUFFER_INFO info;
    const auto handle = reinterpret_cast<HANDLE>(_get_osfhandle(_fileno(stream)));
    if (!GetConsoleScreenBufferInfo(handle, &info) || info.srWindow.Right < info.srWindow.Left)
        return 80;
    return static_cast<std::size_t>(info.srWindow.Right - info.srWindow.Left) + 1;
}

unsigned prepare_terminal_text()
{
    const UINT previous = GetConsoleOutputCP();
    if (previous != 0)
        SetConsoleOutputCP(CP_UTF8);
    return previous;
}

void restore_terminal_text(unsigned previous)
{
    if (previous != 0)
        SetConsoleOutputCP(previous);
}

Details details_of(const fs::path& p)
{
    const std::wstring system = system_path(p);
    WIN32_FILE_ATTRIBUTE_DATA a{};
    if (!GetFileAttributesExW(system.c_str(), GetFileExInfoStandard, &a))
        fail_last("cannot read the details of", p);
    const bool directory = (a.dwFileAttributes & FILE_ATTRIBUTE_DIRECTORY) != 0;
    Details d;
    d.type = directory ? Type::kDirectory : Type::kFile;
    // Reparse points also mark files kept in the cloud and deduplicated
    // files, which read as ordinary ones.
    if ((a.dwFileAttributes & FILE_ATTRIBUTE_REPARSE_POINT) != 0) {
        const Handle h(open_itself(system, FILE_READ_ATTRIBUTES));
        FILE_ATTRIBUTE_TAG_INFO tag{};
        if (!h.valid() || !GetFileInformationByHandleEx(h.get(), FileAttributeTagInfo, &tag, sizeof tag))
            fail_last("cannot read the details of", p);
        if (tag.ReparseTag == IO_REPARSE_TAG_SYMLINK)
            d.type = Type::kLink;
        else if (tag.ReparseTag == IO_REPARSE_TAG_MOUNT_POINT)
            d.type = Type::kOther;
    }
    d.mode = d.type == Type::kLink             ? 0777u
             : directory                       ? 0755u
             : (a.dwFileAttributes & FILE_ATTRIBUTE_READONLY) != 0 ? 0444u
                                                                   : 0644u;
    unix_time(a.ftLastWriteTime, d.seconds, d.nanoseconds);
    if (d.type == Type::kFile)
        d.size = (std::uint64_t{a.nFileSizeHigh} << 32) | a.nFileSizeLow;
    return d;
}

std::vector<std::string> names_in(const fs::path& dir)
{
    std::wstring pattern = system_path(dir);
    if (pattern.back() != L'\\')
        pattern += L'\\';
    pattern += L'*';
    WIN32_FIND_DATAW found{};
    const HANDLE h = FindFirstFileExW(pattern.c_str(), FindExInfoBasic, &found, FindExSearchNameMatch, nullptr, FIND_FIRST_EX_LARGE_FETCH);
    if (h == INVALID_HANDLE_VALUE) {
        if (GetLastError() == ERROR_FILE_NOT_FOUND)
            return {};
        fail_last("cannot list", dir);
    }
    std::vector<std::string> names;
    DWORD error = ERROR_NO_MORE_FILES;
    try {
        do {
            const std::wstring_view name(found.cFileName);
            if (name != L"." && name != L"..")
                names.push_back(strict_utf8(name, dir / fs::path(std::wstring(name))));
        } while (FindNextFileW(h, &found));
        error = GetLastError();
    } catch (...) {
        FindClose(h);
        throw;
    }
    FindClose(h);
    if (error != ERROR_NO_MORE_FILES) {
        SetLastError(error);
        fail_last("cannot list", dir);
    }
    return names;
}

std::string link_target(const fs::path& p)
{
    const Handle h(open_itself(system_path(p), FILE_READ_ATTRIBUTES));
    std::vector<unsigned char> buffer(16 * 1024);  // the largest reparse data
    DWORD got = 0;
    if (!h.valid() ||
        !DeviceIoControl(h.get(), FSCTL_GET_REPARSE_POINT, nullptr, 0, buffer.data(), static_cast<DWORD>(buffer.size()), &got, nullptr))
        fail_last("cannot read the link", p);
    LinkData data{};
    if (got < sizeof data)
        fail("cannot read the link " + text(p) + ": its reparse data is cut short");
    std::memcpy(&data, buffer.data(), sizeof data);
    if (data.tag != IO_REPARSE_TAG_SYMLINK)
        fail("cannot read the link " + text(p) + ": it is not a symbolic link");
    const std::size_t names = got - sizeof data;
    const bool print = data.print_length > 0;
    const std::size_t offset = print ? data.print_offset : data.substitute_offset;
    const std::size_t length = print ? data.print_length : data.substitute_length;
    if (offset + length > names || length % 2 != 0)
        fail("cannot read the link " + text(p) + ": its reparse data is damaged");
    std::wstring target(length / 2, L'\0');
    std::memcpy(target.data(), buffer.data() + sizeof data + offset, length);
    if (!print && target.rfind(L"\\??\\", 0) == 0)
        target.erase(0, 4);
    std::string out = strict_utf8(target, p);
    std::replace(out.begin(), out.end(), '\\', '/');
    return out;
}

bool name_allowed(std::string_view name)
{
    if (name.empty() || name.back() == '.' || name.back() == ' ')
        return false;
    for (const char c : name)
        if (static_cast<unsigned char>(c) < 32 || std::string_view("<>:\"/\\|?*").find(c) != std::string_view::npos)
            return false;
    // The part before the first dot, without spaces at its end, names a
    // device whatever extension follows.
    std::string stem(name.substr(0, name.find('.')));
    while (!stem.empty() && stem.back() == ' ')
        stem.pop_back();
    for (char& c : stem)
        if (c >= 'a' && c <= 'z')
            c = static_cast<char>(c - 'a' + 'A');
    for (const std::string_view device : {"CON", "PRN", "AUX", "NUL", "CONIN$", "CONOUT$", "CLOCK$"})
        if (stem == device)
            return false;
    if (stem.size() >= 4 && (stem.starts_with("COM") || stem.starts_with("LPT"))) {
        const std::string_view number = std::string_view(stem).substr(3);
        // A digit, or the superscript ones, twos and threes of Latin-1 in UTF-8.
        if ((number.size() == 1 && number[0] >= '0' && number[0] <= '9') || number == "\xC2\xB9" || number == "\xC2\xB2" ||
            number == "\xC2\xB3")
            return false;
    }
    return true;
}

void make_directory(const fs::path& p)
{
    if (!CreateDirectoryW(system_path(p).c_str(), nullptr))
        fail_last("cannot create the directory", p);
}

void make_link(const std::string& target, const fs::path& p)
{
    std::wstring t = wide_of(target);
    std::replace(t.begin(), t.end(), L'/', L'\\');
    const fs::path pointed = fs::path(t).is_absolute() ? fs::path(t) : p.parent_path() / fs::path(t);
    std::error_code ec;
    const bool directory = fs::is_directory(pointed, ec);
    const DWORD flags = SYMBOLIC_LINK_FLAG_ALLOW_UNPRIVILEGED_CREATE | (directory ? SYMBOLIC_LINK_FLAG_DIRECTORY : 0);
    if (!CreateSymbolicLinkW(system_path(p).c_str(), t.c_str(), flags)) {
        if (GetLastError() == ERROR_PRIVILEGE_NOT_HELD)
            fail("cannot create the link " + text(p) + ": Windows makes symbolic links only in Developer Mode or for an administrator");
        fail_last("cannot create the link", p);
    }
}

void set_time(const fs::path& p, std::int64_t seconds, std::uint32_t nanoseconds)
{
    const LARGE_INTEGER t = time_for(p, seconds, nanoseconds);
    FILETIME written;
    written.dwLowDateTime = static_cast<DWORD>(t.QuadPart);
    written.dwHighDateTime = static_cast<DWORD>(static_cast<std::uint64_t>(t.QuadPart) >> 32);
    const Handle h(open_itself(system_path(p), FILE_WRITE_ATTRIBUTES));
    if (!h.valid() || !SetFileTime(h.get(), nullptr, nullptr, &written))
        fail_last("cannot set the time of", p);
}

void set_mode(const fs::path& p, std::uint32_t mode)
{
    const std::wstring system = system_path(p);
    const DWORD a = GetFileAttributesW(system.c_str());
    if (a == INVALID_FILE_ATTRIBUTES)
        fail_last("cannot set the permissions of", p);
    if ((a & FILE_ATTRIBUTE_DIRECTORY) != 0)
        return;
    const DWORD wanted = (mode & 0200) != 0 ? a & ~DWORD{FILE_ATTRIBUTE_READONLY} : a | FILE_ATTRIBUTE_READONLY;
    if (wanted != a && !SetFileAttributesW(system.c_str(), wanted == 0 ? FILE_ATTRIBUTE_NORMAL : wanted))
        fail_last("cannot set the permissions of", p);
}

fs::path openable(const fs::path& p) { return fs::path(system_path(p)); }

NewFile::NewFile(const fs::path& p) : path_(p)
{
    const HANDLE h = CreateFileW(system_path(p).c_str(), GENERIC_WRITE, 0, nullptr, CREATE_NEW,
                                 FILE_ATTRIBUTE_NORMAL | FILE_FLAG_OPEN_REPARSE_POINT, nullptr);
    if (h == INVALID_HANDLE_VALUE)
        fail_last("cannot create", p);
    handle_ = reinterpret_cast<std::intptr_t>(h);
}

NewFile::~NewFile()
{
    if (handle_ != -1)
        CloseHandle(reinterpret_cast<HANDLE>(handle_));
}

void NewFile::write(std::span<const std::uint8_t> data)
{
    while (!data.empty()) {
        const DWORD chunk = static_cast<DWORD>(std::min<std::size_t>(data.size(), std::size_t{1} << 30));
        DWORD written = 0;
        if (!WriteFile(reinterpret_cast<HANDLE>(handle_), data.data(), chunk, &written, nullptr) || written == 0)
            fail_last("cannot write", path_);
        data = data.subspan(written);
    }
}

void NewFile::finish(std::uint32_t mode, std::int64_t seconds, std::uint32_t nanoseconds)
{
    const HANDLE h = reinterpret_cast<HANDLE>(handle_);
    FILE_BASIC_INFO info{};
    info.LastWriteTime = time_for(path_, seconds, nanoseconds);
    info.FileAttributes = (mode & 0200) != 0 ? FILE_ATTRIBUTE_NORMAL : FILE_ATTRIBUTE_READONLY;
    if (!SetFileInformationByHandle(h, FileBasicInfo, &info, sizeof info))
        fail_last("cannot set the time of", path_);
    handle_ = -1;
    if (!CloseHandle(h))
        fail_last("cannot write", path_);
}

Mapping Mapping::zeros(std::size_t size)
{
    Mapping m;
    if (size == 0)
        return m;
    void* p = VirtualAlloc(nullptr, size, MEM_RESERVE | MEM_COMMIT, PAGE_READWRITE);
    if (p == nullptr)
        fail("out of memory for " + std::to_string(size) + " bytes");
    m.base_ = p;
    m.length_ = size;
    m.size_ = size;
    return m;
}

Mapping::~Mapping()
{
    if (base_ == nullptr)
        return;
    if (of_file_)
        UnmapViewOfFile(base_);
    else
        VirtualFree(base_, 0, MEM_RELEASE);
}

Input::Input(const fs::path& p) : path_(p)
{
    Handle file(CreateFileW(system_path(p).c_str(), GENERIC_READ, FILE_SHARE_READ, nullptr, OPEN_EXISTING, FILE_ATTRIBUTE_NORMAL, nullptr));
    LARGE_INTEGER size{};
    if (!file.valid() || !GetFileSizeEx(file.get(), &size))
        fail_last("cannot open", p);
    size_ = static_cast<std::uint64_t>(size.QuadPart);
    if (size_ > 0) {
        Handle mapping(CreateFileMappingW(file.get(), nullptr, PAGE_READONLY, 0, 0, nullptr));
        if (!mapping.valid())
            fail_last("cannot map", p);
        mapping_ = reinterpret_cast<std::intptr_t>(mapping.release());
    }
    handle_ = reinterpret_cast<std::intptr_t>(file.release());
}

Input::~Input()
{
    if (mapping_ != 0)
        CloseHandle(reinterpret_cast<HANDLE>(mapping_));
    if (handle_ != -1)
        CloseHandle(reinterpret_cast<HANDLE>(handle_));
}

Mapping Input::map(std::uint64_t at, std::uint64_t n) const
{
    if (at > size_ || n > size_ - at)
        fail(text(path_) + " is truncated");
    Mapping m;
    if (n == 0)
        return m;
    SYSTEM_INFO system{};
    GetSystemInfo(&system);
    const std::uint64_t granularity = system.dwAllocationGranularity;
    const std::uint64_t start = at / granularity * granularity;
    const std::size_t length = static_cast<std::size_t>(n + (at - start));
    void* p = MapViewOfFile(reinterpret_cast<HANDLE>(mapping_), FILE_MAP_READ, static_cast<DWORD>(start >> 32),
                            static_cast<DWORD>(start), length);
    if (p == nullptr)
        fail("cannot map the archive: " + message_of(GetLastError()));
    m.base_ = p;
    m.length_ = length;
    m.skip_ = static_cast<std::size_t>(at - start);
    m.size_ = static_cast<std::size_t>(n);
    m.of_file_ = true;
    return m;
}

}  // namespace flz_files

#endif
