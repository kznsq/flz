// How far the encoder is, told to the caller through
// CompressOptions::progress. The callback takes a fraction, so this is the one
// place of the library that computes in floating point; nothing comes back
// from here, so no choice of the encoder can depend on it.
#pragma once

#include <cstdint>
#include <functional>
#include <utility>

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
            tell_(from_ + (to_ - from_) * (static_cast<double>(done) / static_cast<double>(all)));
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

}  // namespace flz::detail
