// What the command-line tool shows in a terminal: a bar while it works, and a
// line at the end with the files, their sizes and the time.
#pragma once

#include <sys/ioctl.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <functional>
#include <mutex>
#include <string>
#include <thread>

namespace flz_console {

// "0.4 s", "12.3 s", "3 min 05 s", "1 h 02 min 05 s".
inline std::string time_text(double seconds)
{
    char text[64];
    if (seconds < 59.95) {
        std::snprintf(text, sizeof text, "%.1f s", seconds);
        return text;
    }
    const auto all = static_cast<long long>(seconds + 0.5);
    if (all < 3600)
        std::snprintf(text, sizeof text, "%lld min %02lld s", all / 60, all % 60);
    else
        std::snprintf(text, sizeof text, "%lld h %02lld min %02lld s", all / 3600, all / 60 % 60, all % 60);
    return text;
}

// 10192446 as "10,192,446".
inline std::string count_text(std::uint64_t n)
{
    std::string text = std::to_string(n);
    for (std::size_t at = text.size(); at > 3; at -= 3)
        text.insert(at - 3, 1, ',');
    return text;
}

// "Packed 12 files: 10,192,446 -> 2,840,193 bytes (27.9%) in 3.4 s"; the
// share only where the first size is the unpacked one.
inline std::string summary(const char* done, std::uint64_t files, std::uint64_t from, std::uint64_t to, bool share, double seconds)
{
    std::string text = std::string(done) + " " + count_text(files) + (files == 1 ? " file: " : " files: ") + count_text(from) + " -> " + count_text(to) + " bytes";
    if (share && from != 0) {
        char percent[32];
        std::snprintf(percent, sizeof percent, " (%.1f%%)", 100.0 * static_cast<double>(to) / static_cast<double>(from));
        text += percent;
    }
    return text + " in " + time_text(seconds);
}

// Whether a person sees what goes to stderr.
inline bool in_terminal() { return ::isatty(STDERR_FILENO) != 0; }

// One line on stderr that is drawn again ten times a second by a thread of
// its own, so that the time goes on where the work tells nothing:
//   Packing [#############---------------]  47%  112 of 260 files  12.3 s
// Until the work tells how far it is, a block moves along the bar instead.
// Work of less than a moment shows nothing, nor does any where stderr is not
// a terminal. The line is gone once the bar is.
class ProgressBar {
public:
    explicit ProgressBar(const char* doing) : doing_(doing), start_(Clock::now())
    {
        if (in_terminal())
            drawer_ = std::thread([this] { draw_until_stopped(); });
    }
    ~ProgressBar()
    {
        if (!drawer_.joinable())
            return;
        {
            const std::lock_guard lock(mutex_);
            stopped_ = true;
        }
        wake_.notify_all();
        drawer_.join();
        erase();
    }
    ProgressBar(const ProgressBar&) = delete;
    ProgressBar& operator=(const ProgressBar&) = delete;

    // How far the work is, from 0 to 1; from any thread, as is `files`.
    void at(double fraction) { fraction_ = fraction; }
    void files(std::uint64_t done, std::uint64_t all)
    {
        all_files_ = all;
        files_ = done;
    }

    // Prints other lines while the bar is out of their way.
    void aside(const std::function<void()>& print)
    {
        const std::lock_guard lock(mutex_);
        erase();
        print();
    }

private:
    using Clock = std::chrono::steady_clock;

    void draw_until_stopped()
    {
        std::unique_lock lock(mutex_);
        wake_.wait_for(lock, std::chrono::milliseconds(300), [&] { return stopped_; });
        while (!stopped_) {
            draw();
            wake_.wait_for(lock, std::chrono::milliseconds(100), [&] { return stopped_; });
        }
    }

    void draw()
    {
        constexpr std::size_t kWidest = 40, kNarrowest = 8;
        const double seconds = std::chrono::duration<double>(Clock::now() - start_).count(), fraction = fraction_;
        std::string after;
        if (fraction >= 0) {
            // All is done only when the output is written: until then, 99%.
            char percent[16];
            std::snprintf(percent, sizeof percent, "%3d%%  ", std::clamp(static_cast<int>(fraction * 100), 0, 99));
            after = percent;
        }
        if (const std::uint64_t all = all_files_; all != 0)
            after += count_text(files_) + " of " + count_text(all) + (all == 1 ? " file  " : " files  ");
        after += time_text(seconds);
        std::string line = std::string(doing_) + " ";
        struct winsize window {};
        const std::size_t columns = ::ioctl(STDERR_FILENO, TIOCGWINSZ, &window) == 0 && window.ws_col != 0 ? window.ws_col : 80;
        const std::size_t taken = line.size() + after.size() + 5;  // brackets, two spaces, and the last column, which stays free
        if (columns >= taken + kNarrowest) {
            const std::size_t width = std::min(columns - taken, kWidest);
            std::string bar(width, '-');
            std::size_t from = 0, to = static_cast<std::size_t>(std::clamp(fraction, 0.0, 1.0) * static_cast<double>(width));
            if (fraction < 0) {
                const std::size_t block = width / 5 + 1, way = width - block, step = static_cast<std::size_t>(seconds * 10) % (2 * way);
                from = step < way ? step : 2 * way - step;
                to = from + block;
            }
            std::fill(bar.begin() + static_cast<std::ptrdiff_t>(from), bar.begin() + static_cast<std::ptrdiff_t>(to), '#');
            line += "[" + bar + (fraction < 0 ? "]  " : "] ");
        }
        line += after;
        if (line.size() >= columns)
            line.resize(columns - 1);
        const std::size_t length = line.size();
        if (length < drawn_)
            line.append(drawn_ - length, ' ');
        drawn_ = length;
        std::fprintf(stderr, "\r%s", line.c_str());
        std::fflush(stderr);
    }

    void erase()
    {
        if (drawn_ == 0)
            return;
        std::fprintf(stderr, "\r%s\r", std::string(drawn_, ' ').c_str());
        std::fflush(stderr);
        drawn_ = 0;
    }

    const char* doing_;
    Clock::time_point start_;
    std::atomic<double> fraction_{-1};  // below 0: not known
    std::atomic<std::uint64_t> files_{0}, all_files_{0};
    std::mutex mutex_;  // of what follows, and of the line
    std::condition_variable wake_;
    bool stopped_ = false;
    std::size_t drawn_ = 0;  // characters of the line as it stands
    std::thread drawer_;
};

}  // namespace flz_console
