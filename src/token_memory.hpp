// A memory of the text for the decisions that the word coder is unsure of
// (word code versions 16 and 17), and one of 128 cells that votes on every
// decision of the coder of bytes (TokenBytes in text_mixing.hpp), mixed there
// as the list of words is. A gated recurrent layer of 192 cells steps
// once a token, from rows of the token before, the one before that, the pair
// of them, their classes with their kinds and the kind of the token that
// comes. Where the coder's chance of a decision on the class or the place of
// a token is less sure than 0.95, the state votes on it, and a small mixer of
// the coder's chance and the vote gives the chance that codes it. The rows of
// the votes learn after each decision voted on. The layer learns back through
// windows of 32 tokens, every weight by a step scaled by the running size of
// its gradient. That learning is worked out beside the next window, on a
// thread of its own, and its changes are made at the end of that next window,
// so the output is the same with the thread or without it.
//
// All of it in whole numbers: weights in 20 fractional bits, the state in 16,
// gradients in 24. Whatever is cut in the back pass is rounded to the
// nearest: cutting down would move every change the same way, and over a
// long text that adds up. A row of the tables gets its first values when it
// is first used, so that the memory of rows that a text never uses is never
// touched.
#pragma once

#include <algorithm>
#include <array>
#include <bit>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <mutex>
#include <thread>
#include <vector>

#include "decision_coding.hpp"

namespace flz::detail {
namespace word_detail {

template <std::size_t Cells> class BasicTokenMemory {
public:
    static constexpr std::size_t kCells = Cells, kSums = 3 * kCells;  // the sums: update, reset and candidate of every cell
    static constexpr std::size_t kWindow = 32, kInputs = 6, kSets = 6, kBands = 3;
    static constexpr int kTokenBits = 16, kOutputBits = 17;
    static constexpr std::size_t kTokenRows = std::size_t{1} << kTokenBits, kClassRows = 2048, kOutputRows = std::size_t{1} << kOutputBits;
    static constexpr std::size_t kRows = 3 * kTokenRows + 2 * kClassRows + 4;
    static constexpr int kSure = 62259;                 // 0.95: a decision surer than that is not voted on
    static constexpr std::int64_t kRate = 1048;         // 0.001: the step of a weight whose gradient is as large as usual
    static constexpr std::int64_t kOutputRate = 1311;   // 0.02: of the rows of the votes, 16 fractional bits
    static constexpr std::int64_t kMixerRate = 131;     // 0.002: of the mixer

    // The bytes the memory may take, at most.
    static constexpr std::uint64_t kBytes = kRows * (kSums * 4 + 1 + 8) + kOutputRows * (kCells * 4 + 1 + 4) + kCells * kSums * 22 +
                                            2 * kWindow * kCells * 28 + (std::uint64_t{1} << 20);

    // `beside`: the learning is worked out on a thread of its own.
    explicit BasicTokenMemory(bool beside = true)
        : u_(kCells * kSums), m_u_(kCells * kSums), rows_(new std::int32_t[kRows * kSums]), made_(kRows), m_rows_(kRows), bias_(kSums), m_bias_(kSums),
          out_(new std::int32_t[kOutputRows * kCells]), out_made_(kOutputRows), out_bias_(kOutputRows), g_u_(kCells * kSums), u_small_(kCells * kSums),
          change_u_(kCells * kSums), beside_(beside)
    {
        std::uint64_t s = 12345;
        constexpr std::int32_t kFirst = (1 << 20) / static_cast<std::int32_t>(root(kCells));  // about 1 / sqrt(kCells)
        for (std::int32_t& u : u_) {
            s = mix(s + 0x9E3779B97F4A7C15ULL);
            u = static_cast<std::int32_t>(static_cast<std::int64_t>(s >> 33) % (2 * kFirst + 1) - kFirst);
        }
        for (std::size_t k = 0; k < kCells; ++k) {
            bias_[k] = -(1 << 20);          // the update gate starts mostly closed,
            bias_[kCells + k] = 1 << 20;    // the reset gate mostly open
        }
        for (auto& set : mixer_)
            set = {1 << 16, 0, 0, 0};
        make_small();
    }
    BasicTokenMemory(const BasicTokenMemory&) = delete;
    BasicTokenMemory& operator=(const BasicTokenMemory&) = delete;
    ~BasicTokenMemory()
    {
        if (worker_.joinable()) {
            {
                const std::lock_guard<std::mutex> lock(mutex_);
                stop_ = true;
            }
            wake_.notify_all();
            worker_.join();
        }
    }

    // Before the decisions of a token: steps the state from the inputs `in`
    // (the token before and the one before that, their classes with their
    // kinds, the kind of this token, the pair of the two tokens).
    void begin_token(const std::array<std::uint64_t, kInputs>& in)
    {
        if (pending_)
            finish_token();
        at_ = {static_cast<std::size_t>(mix(in[0] + 1) >> (64 - kTokenBits)),
               kTokenRows + static_cast<std::size_t>(mix(in[1] + 2) >> (64 - kTokenBits)),
               2 * kTokenRows + static_cast<std::size_t>(in[2] % kClassRows),
               2 * kTokenRows + kClassRows + static_cast<std::size_t>(in[3] % kClassRows),
               2 * kTokenRows + 2 * kClassRows + static_cast<std::size_t>(in[4] & 3),
               2 * kTokenRows + 2 * kClassRows + 4 + static_cast<std::size_t>(mix(in[5] + 3) >> (64 - kTokenBits))};
        std::array<std::int32_t, kSums> a = bias_array();
        for (const std::size_t r : at_) {
            if (made_[r] == 0)
                make_row(r);
            const std::int32_t* row = &rows_[r * kSums];
            for (std::size_t k = 0; k < kSums; ++k)
                a[k] += row[k];  // the bias and 6 rows stay within 2^27
        }
        for (std::size_t j = 0; j < kCells; ++j)
            small_[j] = static_cast<std::int16_t>(h_[j] >> 4);
        times(0, 2 * kCells);
        Record& rec = records_[window_][count_];
        rec.at = at_;
        for (std::size_t j = 0; j < kCells; ++j) {
            rec.h[j] = h_[j];
            rec.z[j] = sigmoid(a[j] + (sum_[j] >> 4));
            rec.r[j] = sigmoid(a[kCells + j] + (sum_[kCells + j] >> 4));
            rec.kept[j] = static_cast<std::int32_t>((std::int64_t{rec.r[j]} * h_[j]) >> 16);
            small_[j] = static_cast<std::int16_t>(rec.kept[j] >> 4);
        }
        times(2 * kCells, kSums);
        for (std::size_t j = 0; j < kCells; ++j) {
            rec.c[j] = tanh_of(a[2 * kCells + j] + (sum_[2 * kCells + j] >> 4));
            hn_[j] = h_[j] + static_cast<std::int32_t>((std::int64_t{rec.z[j]} * (rec.c[j] - h_[j])) >> 16);
            rec.error[j] = 0;
        }
        pending_ = true;
    }

    // The chance, of 65536, that the decision `key` of the set `set` (the
    // kind of token and of decision, below kSets) is a 1, from the coder's
    // chance `p`: `p` itself where the coder is sure.
    int ask(int p, std::uint64_t key, std::size_t set)
    {
        const int sure = std::max(p, 65536 - p);
        asked_ = pending_ && sure < kSure;
        if (!asked_)
            return p;
        row_ = static_cast<std::size_t>(mix(key) >> (64 - kOutputBits));
        const std::int32_t* o = out_row(row_);
        std::int64_t dot = 0;
        for (std::size_t j = 0; j < kCells; ++j)
            dot += std::int64_t{hn_[j]} * o[j];
        const int vote = static_cast<int>(std::clamp<std::int64_t>(((dot >> 16) + out_bias_[row_]) >> 12, -2047, 2047));
        p_vote_ = squash16(vote);
        x_ = {kStretch12[static_cast<std::size_t>(std::clamp(p, 1, 65535) >> 4)], vote, std::clamp(vote, -512, 512), 256};
        weights_ = &mixer_[std::min(set, kSets - 1) * kBands + (sure < 45875 ? 0u : sure < 58982 ? 1u : 2u)];
        std::int64_t sum = 0;
        for (std::size_t k = 0; k < 4; ++k)
            sum += std::int64_t{(*weights_)[k]} * x_[k];
        p_mixed_ = std::clamp(squash16(static_cast<int>(std::clamp<std::int64_t>(sum >> 16, -2047, 2047))), 1, 65535);
        return p_mixed_;
    }
    // The vote, stretched, of the latest state on the decision `key`, which the
    // caller mixes itself; 0 before the first token.
    int vote_on(std::uint64_t key)
    {
        voted_ = pending_;
        if (!voted_)
            return 0;
        vote_row_ = static_cast<std::size_t>(mix(key) >> (64 - kOutputBits));
        const std::int32_t* o = out_row(vote_row_);
        std::int64_t dot = 0;
        for (std::size_t j = 0; j < kCells; ++j)
            dot += std::int64_t{hn_[j]} * o[j];
        const int vote = static_cast<int>(std::clamp<std::int64_t>(((dot >> 16) + out_bias_[vote_row_]) >> 12, -2047, 2047));
        p_voted_ = squash16(vote);
        return vote;
    }
    // After the decision last voted on: it went `bit`.
    void learn_vote(int bit)
    {
        if (!voted_)
            return;
        voted_ = false;
        const std::int64_t g = (bit != 0 ? 65536 : 0) - p_voted_;
        std::int32_t* o = &out_[vote_row_ * kCells];
        std::array<std::int64_t, kCells>& error = records_[window_][count_].error;
        for (std::size_t j = 0; j < kCells; ++j) {
            error[j] += g * o[j];
            o[j] = static_cast<std::int32_t>(std::clamp<std::int64_t>(o[j] + ((g * hn_[j] * kOutputRate) >> 28), -(8 << 20), 8 << 20));
        }
        out_bias_[vote_row_] = static_cast<std::int32_t>(std::clamp<std::int64_t>(out_bias_[vote_row_] + ((g * kOutputRate) >> 12), -(8 << 20), 8 << 20));
    }
    // After the decision last asked about: it went `bit`.
    void learn(int bit)
    {
        if (!asked_)
            return;
        asked_ = false;
        const std::int64_t e = (bit != 0 ? 65536 : 0) - p_mixed_;
        for (std::size_t k = 0; k < 4; ++k)
            (*weights_)[k] = static_cast<std::int32_t>(std::clamp<std::int64_t>((*weights_)[k] + ((e * x_[k] * kMixerRate) >> 24), -(16 << 16), 16 << 16));
        const std::int64_t g = (bit != 0 ? 65536 : 0) - p_vote_;
        std::int32_t* o = &out_[row_ * kCells];
        std::array<std::int64_t, kCells>& error = records_[window_][count_].error;
        for (std::size_t j = 0; j < kCells; ++j) {
            error[j] += g * o[j];  // 36 fractional bits
            o[j] = static_cast<std::int32_t>(std::clamp<std::int64_t>(o[j] + ((g * hn_[j] * kOutputRate) >> 28), -(8 << 20), 8 << 20));
        }
        out_bias_[row_] = static_cast<std::int32_t>(std::clamp<std::int64_t>(out_bias_[row_] + ((g * kOutputRate) >> 12), -(8 << 20), 8 << 20));
    }

private:
    static constexpr std::size_t root(std::size_t n)
    {
        std::size_t r = 1;
        while ((r + 1) * (r + 1) <= n)
            ++r;
        return r;
    }
    struct Record {
        std::array<std::size_t, kInputs> at{};
        std::array<std::int32_t, kCells> h{}, z{}, r{}, kept{}, c{};
        std::array<std::int64_t, kCells> error{};
    };
    struct Change {
        std::size_t row = 0;
        std::array<std::int64_t, kSums> sum{};
        std::array<std::int32_t, kSums> step{};
    };

    std::array<std::int32_t, kSums> bias_array() const
    {
        std::array<std::int32_t, kSums> a{};
        std::copy(bias_.begin(), bias_.end(), a.begin());
        return a;
    }
    // The sums `from` to `to` of small_ (12 fractional bits) times the weights
    // (12 fractional bits, at most 4): 32 sums are kept in registers through
    // 16 cells at a time (products below 2^26, so 16 of them stay within
    // 2^31), then added in 64 bits.
    // 32 sums are kept in registers through 16 cells at a time (products
    // below 2^26, so 16 of them stay within 2^31), then added in 64 bits. The
    // counts come from a member, not from constants: so written, compilers
    // add eight at a time.
    void times(std::size_t from, std::size_t to)
    {
        constexpr std::size_t kColumns = 32, kBlock = 16;
        const std::size_t cells = cells_, width = to - from;
        for (std::size_t c0 = 0; c0 < width; c0 += kColumns) {
            const std::size_t columns = std::min(kColumns, width - c0);
            std::array<std::int64_t, kColumns> total{};
            for (std::size_t j0 = 0; j0 < cells; j0 += kBlock) {
                std::array<std::int32_t, kColumns> acc{};
                const std::size_t j1 = std::min(cells, j0 + kBlock);
                if (columns == kColumns) {
                    for (std::size_t j = j0; j < j1; ++j) {
                        const std::int16_t h = small_[j];
                        const std::int16_t* u = &u_small_[j * kSums + from + c0];
                        for (std::size_t c = 0; c < kColumns; ++c)
                            acc[c] += h * u[c];
                    }
                } else {
                    for (std::size_t j = j0; j < j1; ++j) {
                        const std::int16_t h = small_[j];
                        const std::int16_t* u = &u_small_[j * kSums + from + c0];
                        for (std::size_t c = 0; c < columns; ++c)
                            acc[c] += h * u[c];
                    }
                }
                for (std::size_t c = 0; c < columns; ++c)
                    total[c] += acc[c];
            }
            for (std::size_t c = 0; c < columns; ++c)
                sum_[from + c0 + c] = total[c];
        }
    }
    // d_ from `from` to `to` as d_small_ (below 2^14) times 2^shift, and as
    // d_dot_ (below 2^12) times 2^(shift + 2) for the sums of products, both
    // rounded; returns the shift, at most 15.
    int to_small(std::size_t from, std::size_t to)
    {
        std::int64_t most = 0;
        for (std::size_t k = from; k < to; ++k)
            most = std::max(most, d_[k] < 0 ? -d_[k] : d_[k]);
        const int shift = std::max(0, static_cast<int>(std::bit_width(static_cast<std::uint64_t>(most))) - 14);
        const std::int64_t half = shift > 0 ? std::int64_t{1} << (shift - 1) : 0;
        for (std::size_t k = from; k < to; ++k) {
            d_small_[k] = static_cast<std::int16_t>(std::min<std::int64_t>((d_[k] + half) >> shift, 16383));
            d_dot_[k] = static_cast<std::int16_t>(std::min(d_small_[k] + 2, 16383) >> 2);
        }
        return shift;
    }
    // Weights (below 2^14) times changes (below 2^12): blocks of 32 products
    // stay within 2^31 and are added in 32 bits, which the processor does
    // eight at a time; the blocks in 64 bits.
    static std::int64_t dot(const std::int16_t* a, const std::int16_t* b, std::size_t n)
    {
        std::int64_t s = 0;
        for (std::size_t k0 = 0; k0 < n; k0 += 32) {
            std::int32_t block = 0;
            for (std::size_t k = k0; k < std::min(n, k0 + 32); ++k)
                block += a[k] * b[k];
            s += block;
        }
        return s;
    }
    // Products below 2^26, rounded to 20 fractional bits (`shift` at most 15).
    static void add_products(std::int32_t* to, const std::int16_t* from, std::int32_t factor, int shift, std::size_t count)
    {
        const int right = 16 - shift;
        const std::int32_t half = std::int32_t{1} << (right - 1);
        for (std::size_t k = 0; k < count; ++k)
            to[k] += (factor * from[k] + half) >> right;
    }
    // The weights in 12 fractional bits, at most 4, for the sums of both
    // passes: both only read them until the end of the window.
    void make_small()
    {
        for (std::size_t i = 0; i < u_.size(); ++i)
            u_small_[i] = static_cast<std::int16_t>(std::clamp(u_[i] >> 8, -16383, 16383));
    }
    // The first values of row `r` of the inputs: within 0.3, from its number.
    void make_row(std::size_t r)
    {
        std::uint64_t s = mix(r * 0x9E3779B97F4A7C15ULL + 12345);
        std::int32_t* row = &rows_[r * kSums];
        for (std::size_t k = 0; k < kSums; ++k) {
            s = mix(s + 0x9E3779B97F4A7C15ULL);
            row[k] = static_cast<std::int32_t>(static_cast<std::int64_t>(s >> 33) % (2 * 314573 + 1) - 314573);
        }
        made_[r] = 1;
    }
    // Row `r` of the votes, zero when first used.
    std::int32_t* out_row(std::size_t r)
    {
        std::int32_t* o = &out_[r * kCells];
        if (out_made_[r] == 0) {
            std::fill(o, o + kCells, 0);
            out_made_[r] = 1;
        }
        return o;
    }
    static std::int32_t sigmoid(std::int64_t a) { return squash16(static_cast<int>(std::clamp<std::int64_t>(a >> 12, -2047, 2047))); }
    static std::int32_t tanh_of(std::int64_t a) { return 2 * squash16(static_cast<int>(std::clamp<std::int64_t>(a >> 11, -2047, 2047))) - 65536; }
    static std::int64_t clamp24(std::int64_t v) { return std::clamp<std::int64_t>(v, -(std::int64_t{1} << 28), std::int64_t{1} << 28); }

    // 2^32 / sqrt(m) for m from 2^14 to 2^16, by the top 8 bits of m.
    static constexpr std::array<std::uint32_t, 192> kRoots = [] {
        std::array<std::uint32_t, 192> t{};
        for (std::size_t i = 0; i < t.size(); ++i) {
            const std::uint64_t m = ((i + 64) << 8) + 128;
            std::uint64_t lo = 1, hi = std::uint64_t{1} << 26;  // the largest r with r * r * m <= 2^64
            while (lo < hi) {
                const std::uint64_t mid = (lo + hi + 1) / 2;
                if (mid * mid / (std::uint64_t{1} << 32) * m <= (std::uint64_t{1} << 32))
                    lo = mid;
                else
                    hi = mid - 1;
            }
            t[i] = static_cast<std::uint32_t>(lo);
        }
        return t;
    }();
    // The step, in 20 fractional bits, of a weight whose gradient is `g` (20
    // fractional bits) where the mean square of its gradients is `m` (40).
    static std::int64_t step_of(std::int64_t g, std::uint64_t m)
    {
        m = std::max<std::uint64_t>(m, 1 << 14);
        const int width = static_cast<int>(std::bit_width(m)), e = width > 16 ? (width - 15) / 2 : 0;
        m >>= 2 * e;
        const std::int64_t ratio = std::clamp<std::int64_t>((g * kRoots[static_cast<std::size_t>((m >> 8) - 64)]) >> (16 + e), -(4 << 16), 4 << 16);  // 16 fractional bits
        return (ratio * kRate) >> 16;
    }
    std::uint64_t corrected(std::uint64_t m) const { return (m >> 16) * inverse_ + (((m & 0xFFFF) * inverse_) >> 16); }
    static std::uint64_t square(std::int64_t g20) { return static_cast<std::uint64_t>(g20 * g20); }

    void finish_token()
    {
        pending_ = false;
        Record& rec = records_[window_][count_];
        for (std::size_t j = 0; j < kCells; ++j)
            rec.error[j] >>= 12;  // to 24 fractional bits
        std::swap(h_, hn_);
        if (++count_ == kWindow)
            end_window();
    }

    // The changes worked out from the window before are made, and those of
    // this window are worked out from the weights then.
    void end_window()
    {
        if (beside_ && worker_.joinable()) {
            std::unique_lock<std::mutex> lock(mutex_);
            done_.wait(lock, [&] { return !busy_; });
        }
        if (changes_ready_) {
            for (std::size_t i = 0; i < u_.size(); ++i)
                u_[i] = std::clamp(u_[i] + change_u_[i], -(8 << 20), 8 << 20);
            for (std::size_t k = 0; k < kSums; ++k)
                bias_[k] = std::clamp(bias_[k] + change_bias_[k], -(16 << 20), 16 << 20);
            for (std::size_t c = 0; c < changes_count_; ++c) {
                std::int32_t* row = &rows_[changes_[c].row * kSums];
                for (std::size_t k = 0; k < kSums; ++k)
                    row[k] = std::clamp(row[k] + changes_[c].step[k], -(8 << 20), 8 << 20);
            }
            make_small();
        }
        learning_ = window_;
        window_ ^= 1;
        count_ = 0;
        changes_ready_ = true;
        if (!beside_) {
            back();
            return;
        }
        if (!worker_.joinable())
            worker_ = std::thread([this] {
                std::unique_lock<std::mutex> lock(mutex_);
                for (;;) {
                    wake_.wait(lock, [&] { return busy_ || stop_; });
                    if (stop_)
                        return;
                    lock.unlock();
                    back();
                    lock.lock();
                    busy_ = false;
                    done_.notify_all();
                }
            });
        {
            const std::lock_guard<std::mutex> lock(mutex_);
            busy_ = true;
        }
        wake_.notify_all();
    }

    // Works out the changes of the weights from the window `learning_`.
    void back()
    {
        std::fill(g_u_.begin(), g_u_.end(), 0);
        std::array<std::int64_t, kSums> g_bias{};
        std::array<std::int64_t, kCells> e_next{}, eh{}, gk{};
        std::size_t changes = 0;
        for (std::size_t t = kWindow; t-- > 0;) {
            const Record& rec = records_[learning_][t];
            for (std::size_t j = 0; j < kCells; ++j) {
                const std::int64_t e = clamp24(e_next[j] + rec.error[j]), z = rec.z[j], c = rec.c[j], hp = rec.h[j];
                d_[j] = clamp24((((e * (c - hp)) >> 16) * ((z * (65536 - z)) >> 16)) >> 16);
                d_[2 * kCells + j] = clamp24((((e * z) >> 16) * (65536 - ((c * c) >> 16))) >> 16);
                eh[j] = (e * (65536 - z)) >> 16;
            }
            const int shift_c = to_small(2 * kCells, kSums);
            const std::size_t cells = cells_;
            for (std::size_t j = 0; j < kCells; ++j)
                gk[j] = ((dot(&u_small_[j * kSums + 2 * kCells], &d_dot_[2 * kCells], cells) << (shift_c + 2)) + 2048) >> 12;
            for (std::size_t j = 0; j < kCells; ++j) {
                const std::int64_t r = rec.r[j];
                d_[kCells + j] = clamp24((((gk[j] * rec.h[j]) >> 16) * ((r * (65536 - r)) >> 16)) >> 16);
                eh[j] += (gk[j] * r) >> 16;
            }
            const int shift_g = to_small(0, 2 * kCells);
            for (std::size_t j = 0; j < kCells; ++j) {
                eh[j] += ((dot(&u_small_[j * kSums], d_dot_.data(), 2 * cells) << (shift_g + 2)) + 2048) >> 12;
                const std::int32_t hp = rec.h[j] >> 4, kept = rec.kept[j] >> 4;  // 12 fractional bits
                std::int32_t* g = &g_u_[j * kSums];  // 20 fractional bits: a window's 32 products stay within 2^31
                if (hp != 0)
                    add_products(g, d_small_.data(), hp, shift_g, 2 * cells);
                if (kept != 0)
                    add_products(&g[2 * kCells], &d_small_[2 * kCells], kept, shift_c, cells);
            }
            for (std::size_t k = 0; k < kSums; ++k)
                g_bias[k] += d_[k];
            for (const std::size_t row : rec.at) {
                std::size_t c = 0;
                while (c < changes && changes_[c].row != row)
                    ++c;
                if (c == changes) {
                    if (changes_.size() == changes)
                        changes_.emplace_back();
                    changes_[c].row = row;
                    changes_[c].sum.fill(0);
                    ++changes;
                }
                for (std::size_t k = 0; k < kSums; ++k)
                    changes_[c].sum[k] += d_[k];
            }
            for (std::size_t j = 0; j < kCells; ++j)
                e_next[j] = clamp24(eh[j]);
        }
        changes_count_ = changes;
        // The steps: the mean square of the gradients, corrected for its start.
        decay_ -= decay_ >> 10;
        inverse_ = (std::uint64_t{1} << 48) / ((std::uint64_t{1} << 32) - decay_);
        const auto move = [&](std::int32_t& x, std::uint64_t& m, std::int64_t g24) {
            const std::int64_t g = std::clamp<std::int64_t>(g24 >> 4, -(1 << 24), 1 << 24);
            m = m - (m >> 10) + (square(g) >> 10);
            x = static_cast<std::int32_t>(step_of(g, corrected(m)));
        };
        for (std::size_t i = 0; i < u_.size(); ++i)
            move(change_u_[i], m_u_[i], std::int64_t{g_u_[i]} * 16);
        for (std::size_t k = 0; k < kSums; ++k)
            move(change_bias_[k], m_bias_[k], g_bias[k]);
        for (std::size_t c = 0; c < changes; ++c) {  // one mean square per row of the inputs
            std::uint64_t mean = 0;
            for (const std::int64_t s : changes_[c].sum) {
                const std::int64_t g = std::clamp<std::int64_t>(s >> 4, -(1 << 24), 1 << 24);
                mean += square(g) / kSums;
            }
            std::uint64_t& m = m_rows_[changes_[c].row];
            m = m - (m >> 10) + (mean >> 10);
            const std::uint64_t mc = corrected(m);
            for (std::size_t k = 0; k < kSums; ++k) {
                const std::int64_t g = std::clamp<std::int64_t>(changes_[c].sum[k] >> 4, -(1 << 24), 1 << 24);
                changes_[c].step[k] = static_cast<std::int32_t>(step_of(g, mc));
            }
        }
    }

    // Per cell of the state before, its weights into the sums; their mean squares.
    std::vector<std::int32_t> u_;
    std::vector<std::uint64_t> m_u_;
    std::unique_ptr<std::int32_t[]> rows_;  // not set until a row is first used
    std::vector<std::uint8_t> made_;
    std::vector<std::uint64_t> m_rows_;  // one mean square per row
    std::vector<std::int32_t> bias_;
    std::vector<std::uint64_t> m_bias_;
    std::unique_ptr<std::int32_t[]> out_;  // the rows of the votes, not set until first used
    std::vector<std::uint8_t> out_made_;
    std::vector<std::int32_t> out_bias_;
    std::vector<std::int32_t> g_u_;                 // the gradients of u_, 20 fractional bits
    std::vector<std::int16_t> u_small_;             // u_ in 12 fractional bits, for the state step and the back pass
    std::vector<std::int32_t> change_u_;
    std::array<std::int32_t, kSums> change_bias_{};
    std::array<std::int32_t, kCells> h_{}, hn_{};   // the state before and after the step of the token at hand
    std::array<std::int16_t, kCells> small_{};      // the state before, or what the reset gate keeps of it, in 12 fractional bits
    std::array<std::int64_t, kSums> sum_{}, d_{};
    std::array<std::int16_t, kSums> d_small_{}, d_dot_{};
    std::array<std::size_t, kInputs> at_{};
    std::array<std::array<Record, kWindow>, 2> records_{};  // the window being coded, and the one being learned from
    std::vector<Change> changes_;
    std::size_t cells_ = kCells;  // kCells, for the counts of the loops (times)
    std::size_t count_ = 0, row_ = 0, window_ = 0, learning_ = 0, changes_count_ = 0;
    bool beside_ = true, changes_ready_ = false, busy_ = false, stop_ = false;
    std::thread worker_;
    std::mutex mutex_;
    std::condition_variable wake_, done_;
    std::array<std::array<std::int32_t, 4>, kSets * kBands> mixer_{};
    std::array<std::int32_t, 4>* weights_ = nullptr;
    std::array<int, 4> x_{};
    int p_vote_ = 32768, p_mixed_ = 32768;
    bool pending_ = false, asked_ = false, voted_ = false;
    std::size_t vote_row_ = 0;
    int p_voted_ = 32768;
    std::uint64_t decay_ = std::uint64_t{1} << 32, inverse_ = 1 << 16;
};

using TokenMemory = BasicTokenMemory<192>;  // of the word coder
using BytesMemory = BasicTokenMemory<128>;  // of the coder of bytes

}  // namespace word_detail
}  // namespace flz::detail
