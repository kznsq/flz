// The search for repeats of the price-based parse, on several threads.
//
// Every position is added to a binary tree of the earlier positions with the
// same hash of three bytes, newest at the root, and the matches met on the
// way down are its list. Positions of different hashes never meet, so the
// hashes are divided into parts that threads search side by side: each part
// takes its positions in order, so every tree grows, and every list comes
// out, exactly as if one thread had added all positions one after the other.
// The number of threads changes nothing but the time.
//
// The input is searched in blocks. The children of a block's own positions
// are kept apart until the block is done, as the place in the window they
// will take still belongs to the position one window earlier, which another
// part may be reading.
#pragma once

#include <algorithm>
#include <array>
#include <atomic>
#include <bit>
#include <cassert>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <functional>
#include <limits>
#include <mutex>
#include <span>
#include <thread>
#include <vector>

namespace flz::detail {

// Length of the common start of `a` and `b`, known to be at least `len`, up to `limit`.
inline std::int64_t extend_match(const std::uint8_t* a, const std::uint8_t* b, std::int64_t len, std::int64_t limit)
{
    while (len + 8 <= limit) {
        std::uint64_t x, y;
        std::memcpy(&x, a + len, 8);
        std::memcpy(&y, b + len, 8);
        if (x != y) {
            const std::uint64_t d = x ^ y;
            if constexpr (std::endian::native == std::endian::little)
                return len + std::countr_zero(d) / 8;
            else
                return len + std::countl_zero(d) / 8;
        }
        len += 8;
    }
    while (len < limit && a[len] == b[len])
        ++len;
    return len;
}

// Threads that do numbered tasks together with the thread that asks for them.
class Workers {
public:
    explicit Workers(std::size_t threads)
    {
        for (std::size_t t = 1; t < threads; ++t)
            threads_.emplace_back([this] { serve(); });
    }

    ~Workers()
    {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            stop_ = true;
        }
        wake_.notify_all();
        for (std::thread& t : threads_)
            t.join();
    }

    Workers(const Workers&) = delete;
    Workers& operator=(const Workers&) = delete;

    std::size_t size() const { return threads_.size() + 1; }

    // Runs task(0) .. task(n - 1), which must not throw, and returns when all are done.
    void run(std::size_t n, const std::function<void(std::size_t)>& task)
    {
        if (threads_.empty() || n <= 1) {
            for (std::size_t k = 0; k < n; ++k)
                task(k);
            return;
        }
        {
            std::lock_guard<std::mutex> lock(mutex_);
            task_ = &task;
            count_ = n;
            next_.store(0, std::memory_order_relaxed);
            busy_ = threads_.size();
            ++round_;
        }
        wake_.notify_all();
        take(task, n);
        std::unique_lock<std::mutex> lock(mutex_);
        idle_.wait(lock, [this] { return busy_ == 0; });
    }

private:
    void take(const std::function<void(std::size_t)>& task, std::size_t n)
    {
        for (std::size_t k; (k = next_.fetch_add(1, std::memory_order_relaxed)) < n;)
            task(k);
    }

    void serve()
    {
        std::uint64_t seen = 0;
        for (;;) {
            const std::function<void(std::size_t)>* task;
            std::size_t n;
            {
                std::unique_lock<std::mutex> lock(mutex_);
                wake_.wait(lock, [&] { return stop_ || round_ != seen; });
                if (stop_)
                    return;
                seen = round_;
                task = task_;
                n = count_;
            }
            take(*task, n);
            std::lock_guard<std::mutex> lock(mutex_);
            if (--busy_ == 0)
                idle_.notify_one();
        }
    }

    std::mutex mutex_;
    std::condition_variable wake_, idle_;
    const std::function<void(std::size_t)>* task_ = nullptr;
    std::size_t count_ = 0, busy_ = 0;
    std::atomic<std::size_t> next_{0};
    std::uint64_t round_ = 0;
    bool stop_ = false;
    std::vector<std::thread> threads_;
};

class TreeSearch {
public:
    static constexpr std::int64_t kMinLength = 3;                    // bytes hashed, and the shortest match listed
    static constexpr std::int64_t kBlock = std::int64_t{1} << 16;    // positions searched at a time
    static constexpr std::size_t kParts = 64;                        // parts of the hashes, when threads share them
    static constexpr std::int64_t kPerThread = std::int64_t{1} << 17;  // input bytes that make one more thread worth it
    static constexpr std::int64_t kMostThreads = 6;                  // more would only wait for the parse that reads the matches

    struct Match {
        std::int64_t length;
        std::uint32_t distance;
        bool far = false;  // beyond the window: put in by the caller
    };

    // The matches of a block's positions, shortest first, each the closest found for its length.
    struct Block {
        std::int64_t first = 0, stop = 0;
        std::vector<std::uint32_t> where;  // per position, the start of its list in `matches`
        std::vector<std::uint16_t> count;  // and the matches in it
        std::vector<Match> matches;        // the lists, in no order that matters

        void reset(std::int64_t from, std::int64_t to)
        {
            first = from;
            stop = to;
            const auto n = static_cast<std::size_t>(to - from);
            where.assign(n, 0);
            count.assign(n, 0);
            matches.clear();
        }
        // Gives position `p` one match of the caller's.
        void put(std::int64_t p, const Match& m)
        {
            const auto i = static_cast<std::size_t>(p - first);
            where[i] = static_cast<std::uint32_t>(matches.size());
            count[i] = 1;
            matches.push_back(m);
        }
        std::span<const Match> at(std::int64_t p) const
        {
            const auto i = static_cast<std::size_t>(p - first);
            return std::span<const Match>(matches).subspan(where[i], count[i]);
        }
    };

    // `window`, a power of 2 and at least kBlock, is how many positions back the search reaches;
    // it visits at most `depth` positions and compares at most `nice` bytes.
    // `threads` search side by side (0: as many as the input and the
    // processor are good for); the matches do not depend on it.
    TreeSearch(const std::uint8_t* data, std::int64_t end, int depth, std::int64_t window, std::int64_t nice, std::size_t threads = 0)
        : in_(data), end_(end), window_(std::min(end, window)), nice_(nice), mask_(end > window ? window - 1 : ~std::int64_t{0}), depth_(depth),
          hash_bits_(std::clamp(static_cast<int>(std::bit_width(static_cast<std::uint64_t>(end))), 16, 22)),
          head_(std::size_t{1} << hash_bits_, kEmpty), child_(static_cast<std::size_t>(window_) * 2, kEmpty),
          fresh_(end > window ? static_cast<std::size_t>(kBlock) * 2 : 0),
          workers_(threads > 0 ? threads
                               : static_cast<std::size_t>(std::clamp<std::int64_t>(end / kPerThread, 1, std::clamp<std::int64_t>(std::thread::hardware_concurrency(), 1, kMostThreads)))),
          parts_(workers_.size() > 1 ? kParts : 1)
    {
        assert(window >= kBlock);
    }

    // Lists the matches of the positions `searched` (in order, each with
    // three bytes) of `block`, and adds them to the trees. Blocks come in
    // order, none longer than kBlock.
    void search(Block& block, const std::vector<std::uint32_t>& searched)
    {
        // The positions of each part, in order.
        std::array<std::uint32_t, kParts + 1> start{};
        hashes_.resize(searched.size());
        order_.resize(searched.size());
        const int shift = hash_bits_ - std::countr_zero(parts_);
        for (std::size_t i = 0; i < searched.size(); ++i) {
            hashes_[i] = hash(searched[i]);
            ++start[(hashes_[i] >> shift) + 1];
        }
        for (std::size_t k = 0; k < parts_; ++k)
            start[k + 1] += start[k];
        {
            std::array<std::uint32_t, kParts + 1> next = start;
            for (std::size_t i = 0; i < searched.size(); ++i)
                order_[next[hashes_[i] >> shift]++] = {searched[i], hashes_[i]};
        }
        first_ = fresh_.empty() ? std::numeric_limits<std::uint32_t>::max() : static_cast<std::uint32_t>(block.first);
        workers_.run(parts_, [&](std::size_t k) {
            search_part(block, std::span<const Item>(order_).subspan(start[k], start[k + 1] - start[k]));
        });
        // The block's children take their places in the window.
        if (!fresh_.empty()) {
            constexpr std::size_t kPiece = std::size_t{1} << 15;
            const auto n = static_cast<std::size_t>(block.stop - block.first);
            workers_.run((n + kPiece - 1) / kPiece, [&](std::size_t k) {
                for (std::size_t i = k * kPiece; i < std::min(n, (k + 1) * kPiece); ++i) {
                    const auto to = static_cast<std::size_t>((block.first + static_cast<std::int64_t>(i)) & mask_) * 2;
                    child_[to] = fresh_[2 * i];
                    child_[to + 1] = fresh_[2 * i + 1];
                }
            });
        }
    }

private:
    static constexpr std::uint32_t kEmpty = 0xFFFFFFFFu;

    struct Item {
        std::uint32_t position, hash;
    };

    std::uint32_t hash(std::int64_t p) const
    {
        const std::uint8_t* cur = in_ + p;
        return (static_cast<std::uint32_t>(cur[0] | cur[1] << 8 | cur[2] << 16) * 0x9E3779B1u) >> (32 - hash_bits_);
    }

    // The smaller and the larger child of position `p`.
    std::uint32_t* children(std::uint32_t p)
    {
        return p >= first_ ? &fresh_[static_cast<std::size_t>(p - first_) * 2] : &child_[static_cast<std::size_t>(p & mask_) * 2];
    }

    void search_part(Block& block, std::span<const Item> items)
    {
        // The part's matches are gathered in a list of this thread's, then
        // join those of the block in one piece.
        thread_local std::vector<Match> out;
        out.clear();
        for (std::size_t i = 0; i < items.size(); ++i) {
            // What the next positions read first is fetched ahead: a hint, which changes nothing found.
            if (i + 2 < items.size())
                __builtin_prefetch(&head_[items[i + 2].hash]);
            if (i + 1 < items.size()) {
                const std::uint32_t candidate = head_[items[i + 1].hash];
                if (candidate != kEmpty) {
                    __builtin_prefetch(children(candidate));
                    __builtin_prefetch(in_ + candidate);
                }
            }
            const std::size_t before = out.size();
            insert(items[i], out);
            const auto at = static_cast<std::size_t>(items[i].position - block.first);
            block.where[at] = static_cast<std::uint32_t>(before);
            block.count[at] = static_cast<std::uint16_t>(out.size() - before);
        }
        std::size_t base;
        {
            std::lock_guard<std::mutex> lock(joining_);
            base = block.matches.size();
            block.matches.insert(block.matches.end(), out.begin(), out.end());
        }
        for (const Item& item : items)
            block.where[static_cast<std::size_t>(item.position - block.first)] += static_cast<std::uint32_t>(base);
    }

    void insert(const Item& item, std::vector<Match>& out)
    {
        const std::int64_t p = item.position;
        const std::int64_t limit = std::min(end_ - p, nice_);
        const std::uint8_t* cur = in_ + p;
        std::uint32_t candidate = head_[item.hash];
        head_[item.hash] = item.position;
        std::uint32_t* smaller = children(item.position);  // where the next smaller string goes
        std::uint32_t* larger = smaller + 1;               // where the next larger string goes
        std::int64_t smaller_len = 0, larger_len = 0, best = kMinLength - 1;
        for (int depth = depth_;; --depth) {
            if (candidate == kEmpty || p - candidate >= window_ || depth == 0) {
                *smaller = *larger = kEmpty;
                return;
            }
            std::uint32_t* pair = children(candidate);
            const std::uint8_t* other = in_ + candidate;
            const std::int64_t len = extend_match(other, cur, std::min(smaller_len, larger_len), limit);
            if (len > best) {
                best = len;
                out.push_back({len, static_cast<std::uint32_t>(p - candidate)});
            }
            if (len >= limit) {
                // Equal as far as the tree looks: the new position replaces the old one.
                *smaller = pair[0];
                *larger = pair[1];
                return;
            }
            if (other[len] < cur[len]) {
                *smaller = candidate;
                smaller = &pair[1];
                candidate = *smaller;
                smaller_len = len;
            } else {
                *larger = candidate;
                larger = &pair[0];
                candidate = *larger;
                larger_len = len;
            }
        }
    }

    const std::uint8_t* in_;
    std::int64_t end_;
    std::int64_t window_;
    std::int64_t nice_;
    std::int64_t mask_;
    int depth_;
    int hash_bits_;
    std::vector<std::uint32_t> head_;
    std::vector<std::uint32_t> child_;  // smaller and larger child of each position in the window
    std::vector<std::uint32_t> fresh_;  // those of the block being searched, when the input is longer than the window
    std::uint32_t first_ = 0;           // the first position whose children are in fresh_
    std::vector<std::uint32_t> hashes_;
    std::vector<Item> order_;
    std::mutex joining_;  // held to add to a block's matches
    Workers workers_;
    std::size_t parts_;
};

}  // namespace flz::detail
