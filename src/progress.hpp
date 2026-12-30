// How far the encoder is, told to the caller through
// CompressOptions::progress. The callback takes a fraction, so this is the one
// place of the library that computes in floating point; nothing comes back
// from here, so no choice of the encoder can depend on it.
#pragma once

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <utility>
#include <vector>

namespace flz::detail {

class Progress {
public:
    Progress() = default;
    Progress(std::function<void(double)> tell) : tell_(std::move(tell)) {}

    explicit operator bool() const { return static_cast<bool>(tell_); }

    // `done` of the `all` steps of this part are done.
    void operator()(std::int64_t done, std::int64_t all) const
    {
        if (tell_)
            tell_(from_ + (to_ - from_) * (all > 0 ? static_cast<double>(done) / static_cast<double>(all) : 1.0));
    }
    // The same in a loop, at every 2^16th step only.
    void at(std::size_t step, std::size_t all) const
    {
        if ((step & 0xFFFF) == 0 && tell_)
            (*this)(static_cast<std::int64_t>(step), static_cast<std::int64_t>(all));
    }

    // The part of this one from `from` to `to` in units of 1 / `of`.
    Progress part(int from, int to, int of) const
    {
        Progress p(tell_);
        p.from_ = from_ + (to_ - from_) * from / of;
        p.to_ = from_ + (to_ - from_) * to / of;
        return p;
    }

private:
    std::function<void(double)> tell_;
    double from_ = 0, to_ = 1;
};

// Counts the bytes that a coder has done of `all`, and tells the progress of
// them about every 2^16 bytes.
struct CodedBytes {
    Progress progress;
    std::size_t all = 0, done = 0;
    void add(std::size_t bytes)
    {
        const std::size_t before = std::exchange(done, done + bytes);
        if (((before ^ done) >> 16) != 0)
            progress(static_cast<std::int64_t>(done), static_cast<std::int64_t>(all));
    }
};

// The progress of a work whose parts run one after the other or side by side,
// `sizes` saying how much of it each is. A part tells how far it is from the
// thread it runs on. The whole is told by one thread at a time, and never
// goes back, also where a part starts again.
class ProgressShares {
public:
    ProgressShares() = default;  // nobody asks
    ProgressShares(const std::function<void(double)>& tell, std::vector<std::int64_t> sizes)
    {
        if (!tell)
            return;
        whole_ = std::make_shared<Whole>();
        whole_->tell = tell;
        whole_->done.assign(sizes.size(), 0);
        for (const std::int64_t s : sizes)
            whole_->all += static_cast<double>(s);
        whole_->sizes = std::move(sizes);
    }

    // What part `k` tells its progress to: nothing where nobody asks for it.
    std::function<void(double)> operator[](std::size_t k) const
    {
        if (whole_ == nullptr || whole_->all <= 0)
            return {};
        return [whole = whole_, k](double fraction) {
            const std::lock_guard lock(whole->mutex);
            whole->done[k] = std::clamp(fraction, whole->done[k], 1.0);
            double sum = 0;
            for (std::size_t i = 0; i < whole->sizes.size(); ++i)
                sum += static_cast<double>(whole->sizes[i]) * whole->done[i];
            whole->tell(std::min(sum / whole->all, 1.0));
        };
    }

    // Part `k` is done.
    void finish(std::size_t k) const
    {
        if (const std::function<void(double)> tell = (*this)[k])
            tell(1);
    }

private:
    struct Whole {
        std::mutex mutex;
        std::function<void(double)> tell;
        std::vector<std::int64_t> sizes;
        std::vector<double> done;  // of each part, from 0 to 1
        double all = 0;            // the sum of the sizes
    };
    std::shared_ptr<Whole> whole_;
};

}  // namespace flz::detail
