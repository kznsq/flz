// Lossless coding of H.264 video. The CABAC slice data of every slice is
// taken out of the input and replaced by a model's code of the decisions the
// slice is made of; unpacking decodes the decisions and writes the slice data
// again with the standard's CABAC encoder (h264_syntax.hpp), byte for byte.
// Everything else (containers, parameter sets, slice headers, audio) stays in
// the input so reduced, which is packed like any other input.
//
// The model sees what CABAC sees, plus what CABAC forgets: its inputs are
// CABAC's own probability, counters per context, by position in the
// macroblock, by the last decisions and by the slice QP, and two matches into
// the history of decisions. One match finds repeats by hashed anchors; the
// other starts each macroblock at the decisions of the same macroblock in the
// last frame of the same slice type. The arithmetic coder of CABAC changes its
// state at every decision, so a repeated picture region yields different bytes
// and only the decisions show the repeat: in screen recordings most of the
// picture repeats from frame to frame and from key frame to key frame.
//
// Video found: an MP4 or QuickTime file with an H.264 track ("avc1" or "avc3",
// one sample description) or an Annex B byte stream, in the input or in one of
// the files joined into it; slices that use CABAC on progressive frames in
// 4:0:0, 4:2:0 or 4:2:2. Other slices stay as they are.
//
// Table, after a code region table whose one region, of kind kVideo, covers
// the whole input:
//   - a byte with the model version (kModelVersion);
//   - a varint with the size of the reduced input;
//   - a varint with the bit width of the decision history (kMinHistoryBits to
//     kMaxHistoryBits);
//   - a varint with the number of entries, then per entry, in decoding order,
//     a varint of zigzag(start - end of the previous entry) * 2 + 1 for a
//     parameter set or * 2 for a slice, where start is the place of the NAL
//     unit's header byte in the reduced input, then a varint of its size
//     (parameter set) or of the bytes before its slice data (slice); per
//     slice also a varint with the bytes of slice data taken out: the first
//     bytes of the standard CABAC bytes of its decisions, escaped, where they
//     are the slice data's own. What follows them (an encoder's own end of
//     the arithmetic code, cabac_zero_words) stays in the reduced input;
//   - a varint with the number of segments, then per segment a varint with
//     the number of entries it holds (the entries in order) and a varint with
//     the size of its code;
//   - the segments' codes: each a range-coded stream from a fresh model.
// Then the packed stream of the reduced input, with its own byte 0.
#pragma once

#include <algorithm>
#include <array>
#include <atomic>
#include <bit>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <exception>
#include <future>
#include <memory>
#include <new>
#include <span>
#include <thread>
#include <utility>
#include <vector>

#include "code_filter.hpp"
#include "h264_syntax.hpp"
#include "model.hpp"
#include "progress.hpp"

namespace flz::detail {

namespace video_detail {

using namespace h264_detail;

inline constexpr std::uint8_t kModelVersion = 1;
inline constexpr int kMinHistoryBits = 20, kMaxHistoryBits = 26;

// Slice data per segment before a new one starts at the next frame. Segments
// are coded and decoded side by side; each starts with an empty history,
// which costs under a thousandth of the code at this size.
inline constexpr std::uint64_t kSegmentBytes = std::uint64_t{4} << 20;

// Segments coded at once: each holds a history of up to 128 MiB.
inline constexpr std::size_t kMaxSegmentThreads = 6;

// The slice data per segment for an input of `size` bytes: the input shared
// evenly among whole rounds of the segment threads, so that no thread waits
// for a last segment, in segments of about kSegmentBytes when it is long and
// of kMinSegmentBytes or more when it is short.
inline constexpr std::uint64_t kMinSegmentBytes = std::uint64_t{1} << 20;
constexpr std::uint64_t segment_bytes_for(std::uint64_t size)
{
    const std::uint64_t round = kMaxSegmentThreads * kSegmentBytes;
    const std::uint64_t segments = kMaxSegmentThreads * std::max<std::uint64_t>((size + round / 2) / round, 1);
    return std::max((size + segments - 1) / segments, kMinSegmentBytes);
}

// The least slice data worth a transform.
inline constexpr std::uint64_t kMinSliceBytes = 4096;

inline std::uint32_t be32(const std::uint8_t* p)
{
    return std::uint32_t{p[0]} << 24 | std::uint32_t{p[1]} << 16 | std::uint32_t{p[2]} << 8 | p[3];
}
inline std::uint64_t be64(const std::uint8_t* p)
{
    return std::uint64_t{be32(p)} << 32 | be32(p + 4);
}

// A NAL unit: the place of its header byte and its size.
struct NalRef {
    std::size_t offset = 0, size = 0;
};

// NAL units of an Annex B byte stream: after each start code (00 00 01), up to
// the next one, without the zero bytes before it.
inline void annex_b_nals(std::span<const std::uint8_t> d, std::size_t base, std::vector<NalRef>& out)
{
    const auto next_start = [&](std::size_t from) {
        for (std::size_t k = from; k + 2 < d.size(); ++k)
            if (d[k] == 0 && d[k + 1] == 0 && d[k + 2] == 1)
                return k;
        return d.size();
    };
    std::size_t sc = next_start(0);
    while (sc < d.size()) {
        const std::size_t begin = sc + 3;
        const std::size_t next = next_start(begin);
        std::size_t end = next;
        while (end > begin && d[end - 1] == 0)
            --end;
        if (end > begin)
            out.push_back(NalRef{base + begin, end - begin});
        sc = next;
    }
}

// Whether `d` starts as an Annex B stream of H.264 does: a start code, then a
// NAL unit of a known type with its forbidden bit clear.
inline bool looks_like_annex_b(std::span<const std::uint8_t> d)
{
    std::size_t at = 0;
    while (at < d.size() && at < 8 && d[at] == 0)
        ++at;
    if (at < 2 || at + 1 >= d.size() || d[at] != 1)
        return false;
    const std::uint8_t head = d[at + 1];
    const int type = head & 31;
    return (head & 0x80) == 0 && (type == 1 || type == 5 || type == 6 || type == 7 || type == 9);
}

struct Box {
    std::uint32_t type = 0;
    std::size_t body = 0, end = 0;
};

constexpr std::uint32_t fourcc(const char (&s)[5])
{
    return std::uint32_t{static_cast<std::uint8_t>(s[0])} << 24 | std::uint32_t{static_cast<std::uint8_t>(s[1])} << 16 |
           std::uint32_t{static_cast<std::uint8_t>(s[2])} << 8 | static_cast<std::uint8_t>(s[3]);
}

// The boxes directly inside [begin, end); false for a malformed one.
inline bool boxes_in(std::span<const std::uint8_t> f, std::size_t begin, std::size_t end, std::vector<Box>& out)
{
    out.clear();
    std::size_t at = begin;
    while (end - at >= 8) {
        std::uint64_t size = be32(&f[at]);
        std::size_t header = 8;
        if (size == 1) {
            if (end - at < 16)
                return false;
            size = be64(&f[at + 8]);
            header = 16;
        } else if (size == 0) {
            size = end - at;
        }
        if (size < header || size > end - at)
            return false;
        out.push_back(Box{be32(&f[at + 4]), at + header, at + static_cast<std::size_t>(size)});
        at += static_cast<std::size_t>(size);
    }
    return true;
}

inline const Box* find_box(const std::vector<Box>& boxes, std::uint32_t type)
{
    for (const Box& b : boxes)
        if (b.type == type)
            return &b;
    return nullptr;
}

// NAL units of the first H.264 track of an MP4 or QuickTime file: the
// parameter sets of its sample description, then every sample's NAL units in
// the order of the samples. False when there is none or its tables do not fit.
inline bool mp4_nals(std::span<const std::uint8_t> f, std::size_t base, std::vector<NalRef>& out)
{
    if (f.size() < 16 || be32(&f[4]) != fourcc("ftyp"))
        return false;
    std::vector<Box> top, moov, trak, mdia, minf, stbl, entries, inner;
    if (!boxes_in(f, 0, f.size(), top))
        return false;
    const Box* mv = find_box(top, fourcc("moov"));
    if (!mv || !boxes_in(f, mv->body, mv->end, moov))
        return false;
    for (const Box& t : moov) {
        if (t.type != fourcc("trak") || !boxes_in(f, t.body, t.end, trak))
            continue;
        const Box* md = find_box(trak, fourcc("mdia"));
        if (!md || !boxes_in(f, md->body, md->end, mdia))
            continue;
        const Box* hd = find_box(mdia, fourcc("hdlr"));
        if (!hd || hd->end - hd->body < 12 || be32(&f[hd->body + 8]) != fourcc("vide"))
            continue;
        const Box* mi = find_box(mdia, fourcc("minf"));
        if (!mi || !boxes_in(f, mi->body, mi->end, minf))
            continue;
        const Box* st = find_box(minf, fourcc("stbl"));
        if (!st || !boxes_in(f, st->body, st->end, stbl))
            continue;
        const Box* sd = find_box(stbl, fourcc("stsd"));
        if (!sd || sd->end - sd->body < 8 || !boxes_in(f, sd->body + 8, sd->end, entries) || entries.size() != 1)
            continue;
        const Box& e = entries[0];
        if ((e.type != fourcc("avc1") && e.type != fourcc("avc3")) || e.end - e.body < 78 ||
            !boxes_in(f, e.body + 78, e.end, inner))
            continue;
        const Box* avcc = find_box(inner, fourcc("avcC"));
        if (!avcc || avcc->end - avcc->body < 7)
            continue;
        const int length_size = (f[avcc->body + 4] & 3) + 1;
        if (length_size == 3)
            continue;
        std::vector<NalRef> nals;
        std::size_t at = avcc->body + 5;
        bool ok = true;
        for (int pass = 0; pass < 2 && ok; ++pass) {
            int count = 0;
            if (pass == 0)
                count = f[at++] & 31;
            else if (at < avcc->end)
                count = f[at++];
            for (int i = 0; i < count; ++i) {
                if (avcc->end - at < 2) {
                    ok = false;
                    break;
                }
                const std::size_t n = std::size_t{f[at]} << 8 | f[at + 1];
                at += 2;
                if (n == 0 || n > avcc->end - at) {
                    ok = false;
                    break;
                }
                nals.push_back(NalRef{base + at, n});
                at += n;
            }
        }
        const Box* sz = find_box(stbl, fourcc("stsz"));
        const Box* sc = find_box(stbl, fourcc("stsc"));
        const Box* co = find_box(stbl, fourcc("stco"));
        const Box* c64 = find_box(stbl, fourcc("co64"));
        const Box* cb = co ? co : c64;
        if (!ok || !sz || !sc || !cb || sz->end - sz->body < 12 || sc->end - sc->body < 8 || cb->end - cb->body < 8)
            continue;
        const std::uint32_t fixed = be32(&f[sz->body + 4]), samples = be32(&f[sz->body + 8]);
        const std::uint32_t chunks = be32(&f[cb->body + 4]), stsc_count = be32(&f[sc->body + 4]);
        const std::size_t width = co ? 4 : 8;
        if ((fixed == 0 && (sz->end - sz->body - 12) / 4 < samples) || (cb->end - cb->body - 8) / width < chunks ||
            (sc->end - sc->body - 8) / 12 < stsc_count)
            continue;
        std::uint32_t sample = 0;
        for (std::uint32_t k = 0; k < stsc_count && ok; ++k) {
            const std::uint8_t* p = &f[sc->body + 8 + std::size_t{k} * 12];
            const std::uint32_t first = be32(p), per_chunk = be32(p + 4);
            const std::uint32_t next_first = k + 1 < stsc_count ? be32(p + 12) : chunks + 1;
            if (first < 1 || next_first < first || next_first > chunks + 1)
                ok = false;
            for (std::uint32_t c = first; ok && c < next_first; ++c) {
                std::uint64_t off = co ? be32(&f[cb->body + 8 + std::size_t{c - 1} * 4]) : be64(&f[cb->body + 8 + std::size_t{c - 1} * 8]);
                for (std::uint32_t s = 0; ok && s < per_chunk; ++s) {
                    const std::uint64_t size = fixed != 0 ? fixed : be32(&f[sz->body + 12 + std::size_t{sample} * 4]);
                    if (sample >= samples || off > f.size() || size > f.size() - off) {
                        ok = false;
                        break;
                    }
                    for (std::uint64_t q = off; q < off + size;) {
                        if (off + size - q < static_cast<std::uint64_t>(length_size)) {
                            ok = false;
                            break;
                        }
                        std::uint64_t n = 0;
                        for (int b = 0; b < length_size; ++b)
                            n = n << 8 | f[static_cast<std::size_t>(q) + static_cast<std::size_t>(b)];
                        q += static_cast<std::uint64_t>(length_size);
                        if (n == 0 || n > off + size - q) {
                            ok = false;
                            break;
                        }
                        nals.push_back(NalRef{base + static_cast<std::size_t>(q), static_cast<std::size_t>(n)});
                        q += n;
                    }
                    off += size;
                    ++sample;
                }
            }
        }
        if (!ok || sample != samples)
            continue;
        out.insert(out.end(), nals.begin(), nals.end());
        return true;
    }
    return false;
}

// NAL units of the video in `data` (see the top of this file), in decoding
// order, file after file for files joined at `member_starts`.
inline std::vector<NalRef> video_nals(std::span<const std::uint8_t> data, const std::vector<std::uint64_t>& member_starts)
{
    std::vector<NalRef> out;
    std::vector<std::size_t> starts{0};
    for (const std::uint64_t s : member_starts)
        if (s > starts.back() && s < data.size())
            starts.push_back(static_cast<std::size_t>(s));
    for (std::size_t i = 0; i < starts.size(); ++i) {
        const std::size_t end = i + 1 < starts.size() ? starts[i + 1] : data.size();
        const std::span<const std::uint8_t> member = data.subspan(starts[i], end - starts[i]);
        if (!mp4_nals(member, starts[i], out) && looks_like_annex_b(member))
            annex_b_nals(member, starts[i], out);
    }
    return out;
}

// ---------------------------------------------------------------------------
// The model of the decisions

inline constexpr std::uint32_t kFresh = std::uint32_t{1} << 31;  // probability 1/2, no updates

inline int p12(std::uint32_t s)
{
    return std::clamp(static_cast<int>(s >> 20), 1, kProbabilityOne - 1);
}

// A 22-bit probability above a 10-bit count: the rate is 1 / (count + 1.5)
// until the count reaches the limit (Counters of model.hpp).
inline void learn(std::uint32_t& s, int bit, std::uint32_t limit)
{
    static constexpr std::array<std::int32_t, 1024> kRate = [] {
        std::array<std::int32_t, 1024> r{};
        for (std::size_t n = 0; n < r.size(); ++n)
            r[n] = static_cast<std::int32_t>(131072 / (2 * n + 3));
        return r;
    }();
    const std::uint32_t n = s & 1023;
    const std::int64_t p = s >> 10;
    const std::int64_t target = bit != 0 ? (std::int64_t{1} << 22) - 1 : 0;
    s = static_cast<std::uint32_t>(p + (((target - p) * kRate[n]) >> 16)) << 10 | std::min(n + 1, limit);
}

inline int squash_clamped(int d)
{
    return kSquash[static_cast<std::size_t>(std::clamp(d, -2047, 2047) + 2047)];
}

inline std::uint32_t mix_hash(std::uint64_t x)
{
    x ^= x >> 31;
    x *= 0x7fb5d329728ea185ULL;
    x ^= x >> 27;
    x *= 0x81dadef4bc2dd44dULL;
    x ^= x >> 33;
    return static_cast<std::uint32_t>(x);
}

// The probability of a 1 for every CABAC state byte (2 * pStateIdx + valMPS),
// 12-bit, from the range of the less probable symbol over the four quarters.
inline constexpr std::array<std::int16_t, 128> kCabacStretch = [] {
    std::array<std::int16_t, 128> r{};
    for (int p = 0; p < 64; ++p) {
        int sum = 0;
        for (int q = 0; q < 4; ++q)
            sum += h264_tables::kRangeLps[p][q];
        const int lps = std::clamp(sum * kProbabilityOne / 1536, 1, kProbabilityOne / 2);
        r[static_cast<std::size_t>(2 * p)] = kStretch[static_cast<std::size_t>(lps)];
        r[static_cast<std::size_t>(2 * p + 1)] = kStretch[static_cast<std::size_t>(kProbabilityOne - lps)];
    }
    return r;
}();

// `size` zeros in pages the system hands out as they are first touched, so
// that a history longer than a segment needs takes memory only for its used
// part.
template <class T>
class ZeroPages {
public:
    explicit ZeroPages(std::size_t size) : data_(static_cast<T*>(std::calloc(size, sizeof(T))))
    {
        if (data_ == nullptr)
            throw std::bad_alloc();
    }
    T& operator[](std::size_t i) { return data_.get()[i]; }
    const T& operator[](std::size_t i) const { return data_.get()[i]; }

private:
    struct Free {
        void operator()(T* p) const { std::free(p); }
    };
    std::unique_ptr<T, Free> data_;
};

class DecisionModel {
public:
    explicit DecisionModel(int history_bits)
        : mask_((std::uint64_t{1} << history_bits) - 1),
          slow_(kContexts, kFresh),
          fast_(kContexts, kFresh),
          ord_(std::size_t{kContexts} * 16, kFresh),
          hist_(std::size_t{kContexts} * 16, kFresh),
          qp_(std::size_t{1024} * 64 * 3, kFresh),
          rel_(2 * 128 * 2, kFresh),
          long_rel_(64, kFresh),
          tok_(std::size_t{1} << kTokenBits, kFresh),
          extra_(std::size_t{1024} * 64, kFresh),
          weights_(std::size_t{kContexts} * 9 * (kInputs + 1), 65536 * 3 / (10 * kInputs)),
          apm_(std::size_t{kContexts} * 33),
          ord_count_(kContexts, 0),
          ord_stamp_(kContexts, 0),
          ring_(std::size_t{1} << history_bits),
          anchors_(std::size_t{1} << kAnchorTableBits)
    {
        for (std::size_t s = 0; s < weights_.size(); s += kInputs + 1)
            weights_[s + kInputs] = 0;
        for (std::size_t c = 0; c < kContexts; ++c)
            for (int j = 0; j < 33; ++j)
                apm_[c * 33 + static_cast<std::size_t>(j)] = static_cast<std::uint16_t>(squash_clamped((j - 16) * 128) * 16);
        for (auto& t : term_)
            t = kFresh;
        for (auto& t : pcm_)
            t = kFresh;
    }

    void start_slice(int slice_type, int qp, int width_mbs, int total_mbs)
    {
        slice_type_ = slice_type % 3;
        qp_value_ = std::clamp(qp, 0, 63);
        width_ = width_mbs;
        for (auto& v : col_start_)
            if (v.size() != static_cast<std::size_t>(total_mbs))
                v.assign(static_cast<std::size_t>(total_mbs), 0);
    }

    void start_mb(int x, int y)
    {
        ++block_id_;
        // The co-located match restarts at this macroblock's place in the last
        // frame of this slice type, unless it is predicting well.
        std::uint64_t& here = col_start_[static_cast<std::size_t>(slice_type_)][static_cast<std::size_t>(y * width_ + x)];
        Match& m = match_[1];
        if (here != 0 && (!m.active || m.misses > 0) && ring_pos_ + 1 - here <= mask_) {
            m.ptr = here - 1;
            m.active = true;
            m.len = 0;
            m.misses = 0;
        }
        here = ring_pos_ + 1;
    }

    int p_decision(int ctx, int state, const Where& w)
    {
        last_ctx_ = ctx;
        bypass_run_ = 0;
        extra_slot_ = static_cast<std::size_t>(ctx) * 64 + static_cast<std::size_t>(w.extra & 63);
        x_[0] = kCabacStretch[static_cast<std::size_t>(state & 127)];
        return predict(ctx);
    }

    int p_bypass()
    {
        const int run = std::min(bypass_run_, 15);
        ++bypass_run_;
        x_[0] = 0;
        return predict(1024 + ((last_ctx_ & 127) << 4 | run));
    }

    FLZ_ALWAYS_INLINE void update(int bit)
    {
        if (short_path_) {
            learn(*long_counter_, bit, 1023);
            match_[short_match_].update(bit);
            Match& other = match_[1 - short_match_];
            if (other.active) {
                other.predict(ring_, mask_, ctx_);
                other.update(bit);
            }
        } else {
            const int err = ((bit << kProbabilityBits) - p_mix_) * kMixRate;
            std::int32_t* w = &weights_[set_];
            // Inputs stay within 2047 and errors within 2^16 in size, so the
            // products fit 32 bits.
            for (int i = 0; i < kInputs; ++i)
                w[i] += (x_[i] * err) >> 16;
            w[kInputs] += (256 * err) >> 16;
            const int target = bit != 0 ? 65535 : 0;
            apm_[apm_i_] = static_cast<std::uint16_t>(apm_[apm_i_] + (((target - apm_[apm_i_]) * (128 - apm_w_)) >> 13));
            apm_[apm_i_ + 1] = static_cast<std::uint16_t>(apm_[apm_i_ + 1] + (((target - apm_[apm_i_ + 1]) * apm_w_) >> 13));
            learn(*c_[0], bit, 1023);
            learn(*c_[1], bit, 16);
            for (int i = 2; i < 6; ++i)
                learn(*c_[i], bit, 255);
            if (ctx_ < 1024)
                learn(*c_[6], bit, 255);
            for (int k = 0; k < 2; ++k)
                if (rel_counter_[k])
                    learn(*rel_counter_[k], bit, 1023);
            for (Match& m : match_)
                m.update(bit);
        }
        hist4_ = (hist4_ << 1) | static_cast<std::uint32_t>(bit);
        const auto tok = static_cast<std::uint32_t>(ctx_ << 1 | bit);
        prev_tok_ = tok;
        // Rolling hash of the last kAnchorLength decisions.
        constexpr std::uint64_t kBase = 0x100000001B3ULL;
        constexpr std::uint64_t kOut = [] {
            std::uint64_t p = 1;
            for (int i = 0; i < kAnchorLength; ++i)
                p *= kBase;
            return p;
        }();
        const bool full = ring_pos_ >= static_cast<std::uint64_t>(kAnchorLength);
        const std::uint64_t old = full ? ring_[(ring_pos_ - kAnchorLength) & mask_] : 0;
        roll_ = roll_ * kBase + (tok + 1) - (full ? (old + 1) * kOut : 0);
        ring_[ring_pos_ & mask_] = static_cast<std::uint16_t>(tok);
        ++ring_pos_;
        // Only places whose hash starts with kAnchorBits zero bits are looked
        // up and kept: repeated decisions share their anchors, and the table
        // costs a memory access per anchor rather than per decision.
        const std::uint32_t h = mix_hash(roll_);
        if ((h >> (32 - kAnchorBits)) != 0)
            return;
        std::uint32_t& slot = anchors_[h & ((std::uint32_t{1} << kAnchorTableBits) - 1)];
        Match& m = match_[0];
        if ((!m.active || (m.misses > 0 && m.len < 16)) && full && slot != 0 && ring_pos_ - slot < mask_ && slot != m.ptr) {
            m.ptr = slot;
            m.len = 1;
            m.misses = 0;
            m.active = true;
        }
        slot = static_cast<std::uint32_t>(ring_pos_);
    }

    // Terminating bins: 0 end of slice before the last macroblock, 1 at the
    // last macroblock, 2 the I_PCM bin of mb_type.
    int p_terminate(int kind)
    {
        term_kind_ = kind;
        return p12(term_[kind]);
    }
    void update_terminate(int bit) { learn(term_[term_kind_], bit, 1023); }

    // Bits of an I_PCM sample byte, most significant first, along a tree.
    template <class Code>
    std::uint8_t pcm_byte(Code&& code)
    {
        int node = 1;
        for (int i = 0; i < 8; ++i) {
            const int bit = code(p12(pcm_[node]));
            learn(pcm_[node], bit, 255);
            node = node * 2 + bit;
        }
        return static_cast<std::uint8_t>(node);
    }

private:
    static constexpr int kInputs = 12;
    static constexpr std::size_t kContexts = 4096;  // 1024 CABAC contexts, then bypass bins by context and run
    static constexpr int kTokenBits = 20;
    static constexpr int kAnchorTableBits = 22;
    static constexpr int kAnchorLength = 24;
    static constexpr int kAnchorBits = 3;
    static constexpr int kMaxMisses = 8;
    static constexpr int kLongRepeat = 64;
    static constexpr int kMixRate = 16;

    // A place in the history of decisions that predicts the next one. It
    // survives a few differing decisions while the decisions it predicts keep
    // the contexts being coded.
    struct Match {
        std::uint64_t ptr = 0;
        int len = 0, misses = 0;
        bool active = false;
        int expected = -1;
        void predict(const ZeroPages<std::uint16_t>& ring, std::uint64_t mask, int ctx)
        {
            expected = -1;
            if (!active)
                return;
            const std::uint16_t t = ring[ptr & mask];
            if ((t >> 1) == ctx) {
                expected = t & 1;
            } else {
                active = false;
                len = 0;
            }
        }
        void update(int bit)
        {
            if (expected < 0)
                return;
            ++ptr;
            if (expected == bit) {
                ++len;
            } else {
                len = 0;
                if (++misses > kMaxMisses)
                    active = false;
            }
        }
    };

    FLZ_ALWAYS_INLINE int predict(int ctx)
    {
        ctx_ = ctx;
        // Inside a long repeat only the match counts: one counter by the
        // length of the repeat stands in for the mixer.
        short_path_ = false;
        for (int k = 0; k < 2; ++k) {
            Match& m = match_[k];
            if (m.active && m.misses == 0 && m.len >= kLongRepeat) {
                m.predict(ring_, mask_, ctx);
                if (m.expected < 0)
                    continue;
                if (k == 0)
                    match_[1].expected = -1;
                short_path_ = true;
                short_match_ = k;
                long_counter_ = &long_rel_[static_cast<std::size_t>(std::min(m.len >> 5, 31) * 2 + m.expected)];
                return p12(*long_counter_);
            }
        }
        const auto c = static_cast<std::size_t>(ctx);
        if (ord_stamp_[c] != block_id_) {
            ord_stamp_[c] = block_id_;
            ord_count_[c] = 0;
        }
        const int ord = std::min<int>(ord_count_[c]++, 15);
        c_[0] = &slow_[c];
        c_[1] = &fast_[c];
        c_[2] = &ord_[c * 16 + static_cast<std::size_t>(ord)];
        c_[3] = &hist_[c * 16 + (hist4_ & 15)];
        c_[4] = &qp_[((c & 1023) * 64 + static_cast<std::size_t>(qp_value_)) * 3 + static_cast<std::size_t>(slice_type_)];
        c_[5] = &tok_[mix_hash(std::uint64_t{c} << 16 | prev_tok_) >> (32 - kTokenBits)];
        c_[6] = &extra_[ctx < 1024 ? extra_slot_ : 0];
        x_[1] = kStretch[static_cast<std::size_t>(p12(*c_[0]))];
        x_[2] = kStretch[static_cast<std::size_t>(p12(*c_[1]))];
        x_[3] = kStretch[static_cast<std::size_t>(p12(*c_[2]))];
        x_[8] = kStretch[static_cast<std::size_t>(p12(*c_[3]))];
        x_[9] = kStretch[static_cast<std::size_t>(p12(*c_[4]))];
        x_[10] = kStretch[static_cast<std::size_t>(p12(*c_[5]))];
        x_[11] = ctx < 1024 ? kStretch[static_cast<std::size_t>(p12(*c_[6]))] : 0;
        std::size_t set = c * 9;
        for (int k = 0; k < 2; ++k) {
            Match& m = match_[k];
            m.predict(ring_, mask_, ctx);
            if (m.expected >= 0) {
                std::uint32_t& r = rel_[static_cast<std::size_t>(k) * 256 +
                                        static_cast<std::size_t>((std::min(m.len, 31) * 4 + std::min(m.misses, 3)) * 2 + m.expected)];
                rel_counter_[k] = &r;
                x_[4 + 2 * k] = kStretch[static_cast<std::size_t>(p12(r))];
                x_[5 + 2 * k] = (m.expected != 0 ? 1 : -1) * std::min(m.len, 32) * 32;
            } else {
                rel_counter_[k] = nullptr;
                x_[4 + 2 * k] = x_[5 + 2 * k] = 0;
            }
        }
        set += static_cast<std::size_t>(match_[0].expected + 1) * 3 + static_cast<std::size_t>(match_[1].expected + 1);
        set_ = set * (kInputs + 1);
        const std::int32_t* w = &weights_[set_];
        std::int64_t dot = std::int64_t{w[kInputs]} * 256;
        for (int i = 0; i < kInputs; ++i)
            dot += std::int64_t{w[i]} * x_[i];
        const int s = static_cast<int>(std::clamp<std::int64_t>(dot >> 16, -2047, 2047));
        p_mix_ = squash_clamped(s);
        const int pos = s + 2048;
        apm_w_ = pos & 127;
        apm_i_ = c * 33 + static_cast<std::size_t>(pos >> 7);
        const int pa = (apm_[apm_i_] * (128 - apm_w_) + apm_[apm_i_ + 1] * apm_w_) >> 11;
        return std::clamp((p_mix_ + 3 * pa) >> 2, 1, kProbabilityOne - 1);
    }

    std::uint64_t mask_;
    std::vector<std::uint32_t> slow_, fast_, ord_, hist_, qp_, rel_, long_rel_, tok_, extra_;
    std::vector<std::int32_t> weights_;
    std::vector<std::uint16_t> apm_;
    std::vector<std::uint16_t> ord_count_;
    std::vector<std::uint32_t> ord_stamp_;
    ZeroPages<std::uint16_t> ring_;
    ZeroPages<std::uint32_t> anchors_;
    std::vector<std::uint64_t> col_start_[3];
    std::uint32_t term_[3];
    std::uint32_t pcm_[256];
    int term_kind_ = 0;
    int slice_type_ = 0, qp_value_ = 26, width_ = 1;
    std::uint32_t block_id_ = 0;
    int last_ctx_ = 0, bypass_run_ = 0;
    std::uint32_t hist4_ = 0, prev_tok_ = 0;
    std::uint64_t ring_pos_ = 0, roll_ = 0;
    Match match_[2];
    std::uint32_t* rel_counter_[2] = {};
    std::uint32_t* long_counter_ = nullptr;
    std::uint32_t* c_[7] = {};
    bool short_path_ = false;
    int short_match_ = 0;
    std::size_t extra_slot_ = 0, set_ = 0, apm_i_ = 0;
    int apm_w_ = 0, p_mix_ = kProbabilityOne / 2;
    int x_[kInputs] = {};
    int ctx_ = 0;
};

inline int terminate_kind(const Where& w, int width_mbs, int total_mbs)
{
    if (w.element != kEndOfSlice)
        return 2;
    return w.mb_y * width_mbs + w.mb_x == total_mbs - 1 ? 1 : 0;
}

// Packing: reads a slice with the CABAC decoder, codes its decisions with
// the model, and writes the standard CABAC bytes alongside, which shows where
// the original slice data ends otherwise.
struct PackCoder {
    PackCoder(DecisionModel& model, RangeEncoder& coder, std::vector<std::uint8_t>& out) : m(model), rc(coder), enc(out) {}
    DecisionModel& m;
    RangeEncoder& rc;
    CabacDecoder dec;
    CabacEncoder enc;
    std::uint8_t st[1024];
    const std::uint8_t* data = nullptr;
    std::size_t size = 0;
    int width_mbs = 0, total_mbs = 0;

    int decision(int ctx, const Where& w)
    {
        const std::uint8_t s0 = st[ctx];
        const int p = m.p_decision(ctx, s0, w);
        const int bit = dec.decision(st[ctx]);
        rc.encode(bit, p);
        m.update(bit);
        std::uint8_t t = s0;
        enc.decision(t, bit);
        return bit;
    }
    int bypass(const Where&)
    {
        const int p = m.p_bypass();
        const int bit = dec.bypass();
        rc.encode(bit, p);
        m.update(bit);
        enc.bypass(bit);
        return bit;
    }
    int terminate(const Where& w)
    {
        const int p = m.p_terminate(terminate_kind(w, width_mbs, total_mbs));
        const int bit = dec.terminate();
        rc.encode(bit, p);
        m.update_terminate(bit);
        enc.terminate(bit);
        return bit;
    }
    void pcm(std::size_t bytes)
    {
        const std::size_t bit = dec.bit_position();
        const std::size_t at = (bit + 7) / 8;
        for (std::size_t k = bit; k < at * 8; ++k)
            if (((data[k >> 3] >> (7 - (k & 7))) & 1) != 0)
                bad("pcm_alignment_zero_bit is one");
        if (at > size || bytes > size - at)
            bad("PCM samples past the slice");
        enc.align();
        for (std::size_t i = 0; i < bytes; ++i) {
            const std::uint8_t b = data[at + i];
            int k = 7;
            m.pcm_byte([&](int p) {
                const int v = (b >> k--) & 1;
                rc.encode(v, p);
                return v;
            });
            enc.raw_byte(b);
        }
        enc.start();
        // The arithmetic code starts again after the samples.
        data += at + bytes;
        size -= at + bytes;
        dec.start(data, size);
    }
    void mb_start(int x, int y) { m.start_mb(x, y); }
};

// Unpacking: decodes the decisions with the model and writes the CABAC bytes.
struct UnpackCoder {
    UnpackCoder(DecisionModel& model, RangeDecoder& coder, std::vector<std::uint8_t>& out) : m(model), rd(coder), enc(out) {}
    DecisionModel& m;
    RangeDecoder& rd;
    CabacEncoder enc;
    std::uint8_t st[1024];
    int width_mbs = 0, total_mbs = 0;

    int decision(int ctx, const Where& w)
    {
        const int bit = rd.decode(m.p_decision(ctx, st[ctx], w));
        m.update(bit);
        enc.decision(st[ctx], bit);
        return bit;
    }
    int bypass(const Where&)
    {
        const int bit = rd.decode(m.p_bypass());
        m.update(bit);
        enc.bypass(bit);
        return bit;
    }
    int terminate(const Where& w)
    {
        const int bit = rd.decode(m.p_terminate(terminate_kind(w, width_mbs, total_mbs)));
        m.update_terminate(bit);
        enc.terminate(bit);
        return bit;
    }
    void pcm(std::size_t bytes)
    {
        enc.align();
        for (std::size_t i = 0; i < bytes; ++i)
            enc.raw_byte(m.pcm_byte([&](int p) { return rd.decode(p); }));
        enc.start();
    }
    void mb_start(int x, int y) { m.start_mb(x, y); }
};

// Parameter sets as they stand at some point of the video.
struct ParameterSets {
    std::vector<Sps> sps = std::vector<Sps>(kSpsCount);
    std::vector<Pps> pps = std::vector<Pps>(kPpsCount);

    // Reads the parameter set in the NAL unit `nal` of `size` bytes.
    void read(const std::uint8_t* nal, std::size_t size, std::vector<std::uint8_t>& rbsp)
    {
        unescape(nal + 1, size - 1, rbsp);
        BitReader br(rbsp.data(), rbsp.size());
        int id = 0;
        if ((nal[0] & 31) == 7) {
            const Sps s = parse_sps(br, id);
            sps[static_cast<std::size_t>(id)] = s;
        } else if ((nal[0] & 31) == 8) {
            const Pps p = parse_pps(br, id, sps.data());
            pps[static_cast<std::size_t>(id)] = p;
        } else {
            bad("not a parameter set");
        }
    }
};

// Runs fn(i) for i in [0, n) on up to `limit` threads; when fn throws, the
// others stop taking work and the first exception is thrown again.
template <class F>
void for_each_segment(std::size_t n, std::size_t limit, F&& fn)
{
    const std::size_t threads = std::clamp<std::size_t>(std::thread::hardware_concurrency(), 1, std::min(std::max<std::size_t>(n, 1), limit));
    std::atomic<std::size_t> next{0};
    std::vector<std::future<void>> workers;
    for (std::size_t t = 0; t < threads; ++t)
        workers.push_back(std::async(std::launch::async, [&] {
            try {
                for (std::size_t i = next++; i < n; i = next++)
                    fn(i);
            } catch (...) {
                next = n;
                throw;
            }
        }));
    std::exception_ptr error;
    for (std::future<void>& f : workers) {
        try {
            f.get();
        } catch (...) {
            if (!error)
                error = std::current_exception();
        }
    }
    if (error)
        std::rethrow_exception(error);
}

inline std::uint64_t zigzag(std::int64_t v)
{
    return v < 0 ? (static_cast<std::uint64_t>(-(v + 1)) << 1) | 1 : static_cast<std::uint64_t>(v) << 1;
}
inline std::int64_t unzigzag(std::uint64_t v)
{
    return (v & 1) != 0 ? -static_cast<std::int64_t>(v >> 1) - 1 : static_cast<std::int64_t>(v >> 1);
}

}  // namespace video_detail

// A parameter set or a slice of the table (see the top of this file), with
// places in the input (packing) or in the reduced input (unpacking).
struct VideoEntry {
    bool parameter_set = false;
    std::size_t offset = 0;  // the NAL unit's header byte
    std::size_t size = 0;    // parameter set: its size; slice: the bytes before its slice data
    std::size_t data = 0;    // slice: bytes of slice data taken out
};

struct VideoTransform {
    int history_bits = video_detail::kMinHistoryBits;
    std::vector<VideoEntry> entries;
    std::vector<std::size_t> segment_entries;            // entries per segment
    std::vector<std::vector<std::uint8_t>> segment_codes;
    std::vector<std::uint8_t> reduced;                   // the input without the slice data
};

// Maps places of the input to places of the reduced input.
class VideoPlaces {
public:
    explicit VideoPlaces(const VideoTransform& t)
    {
        std::size_t removed = 0;
        for (const VideoEntry& e : t.entries)
            if (!e.parameter_set) {
                cuts_.push_back(e.offset + e.size);
                removed += e.data;
                removed_.push_back(removed);
            }
    }
    // The place in the reduced input of input place `x`, which is not inside
    // slice data taken out.
    std::size_t reduced(std::size_t x) const
    {
        const auto n = static_cast<std::size_t>(std::lower_bound(cuts_.begin(), cuts_.end(), x) - cuts_.begin());
        return n == 0 ? x : x - removed_[n - 1];
    }

private:
    std::vector<std::size_t> cuts_, removed_;  // cut places in order, slice data removed up to each
};

namespace video_detail {

// What the first pass learns of a NAL unit worth an entry.
struct Found {
    std::size_t nal = 0;           // index into the NAL list
    bool parameter_set = false;
    bool frame_start = false;      // a slice whose first macroblock is 0
    std::size_t head = 0, data = 0;
};

// Codes the slices of entries [first, last) of `found` with a fresh model
// into `code`, filling their entries. Returns the index of a slice the reader
// cannot follow, or SIZE_MAX when all were coded.
inline std::size_t code_segment(std::span<const std::uint8_t> input, const std::vector<NalRef>& nals, const std::vector<Found>& found,
                                std::size_t first, std::size_t last, const ParameterSets& at_start, int history_bits,
                                std::vector<VideoEntry>& entries, std::vector<std::uint8_t>& code)
{
    ParameterSets ps = at_start;
    DecisionModel model(history_bits);
    RangeEncoder rc;
    Picture pic;
    std::vector<std::uint8_t> rbsp, ours, raw;
    std::vector<std::uint32_t> epb;
    for (std::size_t i = first; i < last; ++i) {
        const Found& f = found[i];
        const NalRef& n = nals[f.nal];
        const std::uint8_t* nal = input.data() + n.offset;
        if (f.parameter_set) {
            ps.read(nal, n.size, rbsp);
            continue;
        }
        try {
            unescape(nal + 1, n.size - 1, rbsp, &epb);
            BitReader br(rbsp.data(), rbsp.size());
            SliceHeader h;
            if (!parse_slice_header(br, nal[0] & 31, (nal[0] >> 5) & 3, ps.sps.data(), ps.pps.data(), h))
                return i;
            const Pps& pp = ps.pps[static_cast<std::size_t>(h.pps_id)];
            const Sps& sp = ps.sps[static_cast<std::size_t>(pp.sps_id)];
            const std::size_t data_byte = h.data_bit / 8;
            const std::uint8_t* data = rbsp.data() + data_byte;
            const std::size_t size = rbsp.size() - data_byte;
            ours.clear();
            PackCoder coder(model, rc, ours);
            coder.data = data;
            coder.size = size;
            coder.width_mbs = sp.width_mbs;
            coder.total_mbs = sp.width_mbs * sp.height_mbs();
            init_contexts(coder.st, h.slice_type, h.cabac_init_idc, h.slice_qp);
            model.start_slice(h.slice_type, h.slice_qp, sp.width_mbs, coder.total_mbs);
            coder.dec.start(data, size);
            coder.enc.start();
            SliceWalker<PackCoder>(sp, pp, h, pic, coder).walk();
            coder.enc.align();
            // The slice data's first bytes that the standard CABAC bytes,
            // escaped, write again are taken out.
            raw.clear();
            int zeros = 0;
            for (std::size_t q = f.head; q > 0 && nal[q - 1] == 0; --q)
                ++zeros;
            escape(ours.data(), ours.size(), raw, zeros, false);
            std::size_t same = 0;
            while (same < raw.size() && same < f.data && raw[same] == nal[f.head + same])
                ++same;
            VideoEntry& e = entries[i];
            e.offset = n.offset;
            e.size = f.head;
            e.data = same;
        } catch (const Bad&) {
            return i;
        }
    }
    code = rc.finish();
    return SIZE_MAX;
}

}  // namespace video_detail

// The video in `data` (see the top of this file) with its slices coded, and
// the input without their slice data; no entries when there is no video
// worth it. Videos are looked for in each of the files joined at
// `member_starts`. A new segment starts at a frame start once the segment
// holds `segment_bytes` of slice data. `progress` is told how many segments
// are coded, by the threads that code them.
inline VideoTransform transform_video(std::span<const std::uint8_t> data, const std::vector<std::uint64_t>& member_starts,
                                      std::uint64_t segment_bytes = video_detail::kSegmentBytes, const Progress& progress = {})
{
    using namespace video_detail;
    VideoTransform out;
    const std::vector<NalRef> nals = video_nals(data, member_starts);
    if (nals.empty())
        return out;
    // First pass: parameter sets and slice headers, which give the segments.
    std::vector<Found> found;
    std::vector<ParameterSets> segment_sets;
    std::vector<std::size_t> segment_first;
    std::vector<std::uint8_t> rbsp;
    std::vector<std::uint32_t> epb;
    ParameterSets ps;
    std::uint64_t slice_bytes = 0, in_segment = 0, gop = 0, max_gop = 0;
    try {
        for (std::size_t k = 0; k < nals.size(); ++k) {
            const NalRef& n = nals[k];
            const std::uint8_t* nal = data.data() + n.offset;
            const int type = nal[0] & 31;
            if ((nal[0] & 0x80) != 0 || (type != 1 && type != 5 && type != 7 && type != 8))
                continue;
            if (type == 7 || type == 8) {
                ps.read(nal, n.size, rbsp);
                found.push_back(Found{k, true, false, n.size, 0});
                continue;
            }
            unescape(nal + 1, n.size - 1, rbsp, &epb);
            BitReader br(rbsp.data(), rbsp.size());
            SliceHeader h;
            if (!parse_slice_header(br, type, (nal[0] >> 5) & 3, ps.sps.data(), ps.pps.data(), h))
                continue;
            const std::size_t data_byte = h.data_bit / 8;
            std::size_t head = 1 + data_byte;
            for (const std::uint32_t e : epb)
                if (e <= data_byte)
                    ++head;
            if (head >= n.size)
                continue;
            const bool frame_start = h.first_mb == 0;
            if (frame_start && (segment_first.empty() || in_segment >= segment_bytes)) {
                segment_first.push_back(found.size());
                segment_sets.push_back(ps);
                in_segment = 0;
            }
            if (segment_first.empty())
                continue;  // slices before the first frame start
            if (frame_start && type == 5) {
                max_gop = std::max(max_gop, gop);
                gop = 0;
            }
            found.push_back(Found{k, false, frame_start, head, n.size - head});
            slice_bytes += n.size - head;
            in_segment += n.size - head;
            gop += n.size - head;
        }
    } catch (const Bad&) {
        return out;
    }
    if (slice_bytes < kMinSliceBytes || segment_first.empty())
        return out;
    // Parameter sets before the first segment belong to it.
    segment_first[0] = 0;
    segment_sets[0] = ParameterSets{};
    // The history holds about two groups of pictures: twelve decisions per
    // byte of slice data, more or less.
    max_gop = std::max(max_gop, gop);
    out.history_bits = std::clamp(static_cast<int>(std::bit_width(max_gop * 24)), kMinHistoryBits, kMaxHistoryBits);

    // Second pass: the segments side by side. A slice the reader cannot
    // follow is dropped from the entries and its segment coded again.
    std::vector<char> dropped(found.size(), 0);
    const std::size_t segments = segment_first.size();
    std::vector<VideoEntry> entries(found.size());
    out.segment_codes.assign(segments, {});
    std::atomic<int> failures{0};
    std::atomic<std::int64_t> coded{0};
    try {
    for_each_segment(segments, kMaxSegmentThreads, [&](std::size_t s) {
        const std::size_t first = segment_first[s];
        const std::size_t last = s + 1 < segments ? segment_first[s + 1] : found.size();
        std::vector<Found> kept(found.begin() + static_cast<std::ptrdiff_t>(first), found.begin() + static_cast<std::ptrdiff_t>(last));
        std::vector<std::size_t> index(kept.size());
        for (std::size_t i = 0; i < index.size(); ++i)
            index[i] = first + i;
        for (;;) {
            std::vector<VideoEntry> part(kept.size());
            std::vector<std::uint8_t> code;
            const std::size_t bad_at = code_segment(data, nals, kept, 0, kept.size(), segment_sets[s], out.history_bits, part, code);
            if (bad_at == SIZE_MAX) {
                for (std::size_t i = 0; i < kept.size(); ++i) {
                    part[i].parameter_set = kept[i].parameter_set;
                    if (kept[i].parameter_set) {
                        part[i].offset = nals[kept[i].nal].offset;
                        part[i].size = kept[i].head;
                    }
                    entries[index[i]] = std::move(part[i]);
                }
                out.segment_codes[s] = std::move(code);
                progress(++coded, static_cast<std::int64_t>(segments));
                return;
            }
            if (++failures > 64)
                throw Bad("too many slices that cannot be read");
            dropped[index[bad_at]] = 1;
            kept.erase(kept.begin() + static_cast<std::ptrdiff_t>(bad_at));
            index.erase(index.begin() + static_cast<std::ptrdiff_t>(bad_at));
        }
    });
    } catch (const Bad&) {
        return out;
    }
    // Entries and segment sizes without the dropped slices.
    std::size_t taken = 0;
    for (std::size_t s = 0; s < segments; ++s) {
        const std::size_t first = segment_first[s];
        const std::size_t last = s + 1 < segments ? segment_first[s + 1] : found.size();
        std::size_t count = 0;
        for (std::size_t i = first; i < last; ++i)
            if (dropped[i] == 0) {
                out.entries.push_back(std::move(entries[i]));
                ++count;
                if (!found[i].parameter_set)
                    ++taken;
            }
        out.segment_entries.push_back(count);
    }
    if (taken == 0) {
        out.entries.clear();
        return out;
    }
    // The reduced input: the input without the slice data taken out.
    out.reduced.reserve(data.size());
    std::size_t copied = 0;
    for (const VideoEntry& e : out.entries) {
        if (e.parameter_set)
            continue;
        const std::size_t cut = e.offset + e.size;
        if (cut < copied)
            return VideoTransform{};
        out.reduced.insert(out.reduced.end(), data.begin() + static_cast<std::ptrdiff_t>(copied), data.begin() + static_cast<std::ptrdiff_t>(cut));
        copied = cut + e.data;
    }
    out.reduced.insert(out.reduced.end(), data.begin() + static_cast<std::ptrdiff_t>(copied), data.end());
    return out;
}

// Writes the table of `t` (see the top of this file), the segments' codes
// included, and frees each code once written; the packed reduced input
// follows the table.
inline void write_video_table(std::vector<std::uint8_t>& out, VideoTransform& t)
{
    using namespace video_detail;
    out.push_back(kModelVersion);
    write_varint(out, t.reduced.size());
    write_varint(out, static_cast<std::uint64_t>(t.history_bits));
    write_varint(out, t.entries.size());
    const VideoPlaces places(t);
    std::int64_t previous_end = 0;
    for (const VideoEntry& e : t.entries) {
        const auto start = static_cast<std::int64_t>(places.reduced(e.offset));
        write_varint(out, zigzag(start - previous_end) << 1 | (e.parameter_set ? 1 : 0));
        write_varint(out, e.size);
        previous_end = start + static_cast<std::int64_t>(e.size);
        if (e.parameter_set)
            continue;
        write_varint(out, e.data);
    }
    write_varint(out, t.segment_entries.size());
    for (std::size_t s = 0; s < t.segment_entries.size(); ++s) {
        write_varint(out, t.segment_entries[s]);
        write_varint(out, t.segment_codes[s].size());
    }
    std::size_t codes = 0;
    for (const auto& code : t.segment_codes)
        codes += code.size();
    out.reserve(out.size() + codes);
    for (auto& code : t.segment_codes) {
        out.insert(out.end(), code.begin(), code.end());
        code = {};
    }
}

// A table read back: entries with places in the reduced input.
struct VideoTable {
    std::uint64_t reduced_size = 0;
    int history_bits = 0;
    std::vector<VideoEntry> entries;
    std::vector<std::size_t> segment_entries;
    std::vector<std::span<const std::uint8_t>> segment_codes;
};

// Reads a table at `at` for an input of `output_size` bytes and moves `at`
// past it; false for one that is truncated or impossible.
inline bool read_video_table(std::span<const std::uint8_t> in, std::size_t& at, std::uint64_t output_size, VideoTable& t)
{
    using namespace video_detail;
    std::uint64_t bits = 0, count = 0, segments = 0;
    if (at >= in.size() || in[at++] != kModelVersion || !read_varint(in, at, t.reduced_size) || t.reduced_size == 0 ||
        t.reduced_size >= output_size || !read_varint(in, at, bits) || bits < kMinHistoryBits || bits > kMaxHistoryBits ||
        (bits > kMinHistoryBits && bits > static_cast<std::uint64_t>(std::bit_width(output_size * 24))) ||
        !read_varint(in, at, count) || count == 0 || count > in.size() - at)
        return false;
    t.history_bits = static_cast<int>(bits);
    t.entries.clear();
    std::int64_t previous_end = 0;
    std::uint64_t data_total = 0;
    for (std::uint64_t k = 0; k < count; ++k) {
        VideoEntry e;
        std::uint64_t first = 0, size = 0;
        if (!read_varint(in, at, first) || !read_varint(in, at, size) || size < 2)
            return false;
        const std::int64_t start = previous_end + unzigzag(first >> 1);
        if (start < 0 || static_cast<std::uint64_t>(start) > t.reduced_size || size > t.reduced_size - static_cast<std::uint64_t>(start))
            return false;
        e.parameter_set = (first & 1) != 0;
        e.offset = static_cast<std::size_t>(start);
        e.size = static_cast<std::size_t>(size);
        previous_end = start + static_cast<std::int64_t>(size);
        if (!e.parameter_set) {
            std::uint64_t data = 0;
            if (!read_varint(in, at, data) || data > output_size - t.reduced_size - data_total)
                return false;
            data_total += data;
            e.data = static_cast<std::size_t>(data);
        }
        t.entries.push_back(std::move(e));
    }
    if (data_total != output_size - t.reduced_size || !read_varint(in, at, segments) || segments == 0 || segments > count)
        return false;
    std::vector<std::uint64_t> sizes;
    std::uint64_t entries_total = 0;
    t.segment_entries.clear();
    for (std::uint64_t s = 0; s < segments; ++s) {
        std::uint64_t n = 0, size = 0;
        if (!read_varint(in, at, n) || !read_varint(in, at, size) || n > count - entries_total)
            return false;
        entries_total += n;
        t.segment_entries.push_back(static_cast<std::size_t>(n));
        sizes.push_back(size);
    }
    if (entries_total != count)
        return false;
    t.segment_codes.clear();
    for (const std::uint64_t size : sizes) {
        if (size > in.size() - at)
            return false;
        t.segment_codes.push_back(in.subspan(at, static_cast<std::size_t>(size)));
        at += static_cast<std::size_t>(size);
    }
    return true;
}

// Writes into `out` the input whose reduced input is `reduced` and whose table
// is `t`, decoding the segments side by side; false when they do not fit.
inline bool restore_video(const VideoTable& t, std::span<const std::uint8_t> reduced, std::span<std::uint8_t> out)
{
    using namespace video_detail;
    if (reduced.size() != t.reduced_size)
        return false;
    // Where each slice's data goes in the output, and the parameter sets at
    // the start of each segment.
    const std::size_t segments = t.segment_entries.size();
    std::vector<std::size_t> place(t.entries.size(), 0);
    std::vector<ParameterSets> sets(segments);
    std::vector<std::size_t> segment_first(segments);
    std::size_t inserted = 0, last_cut = 0;
    try {
        ParameterSets ps;
        std::vector<std::uint8_t> rbsp;
        std::size_t i = 0;
        for (std::size_t s = 0; s < segments; ++s) {
            segment_first[s] = i;
            sets[s] = ps;
            for (std::size_t k = 0; k < t.segment_entries[s]; ++k, ++i) {
                const VideoEntry& e = t.entries[i];
                if (e.parameter_set) {
                    ps.read(reduced.data() + e.offset, e.size, rbsp);
                    continue;
                }
                const std::size_t cut = e.offset + e.size;
                if (cut < last_cut)
                    return false;
                last_cut = cut;
                place[i] = cut + inserted;
                inserted += e.data;
            }
        }
    } catch (const Bad&) {
        return false;
    }
    if (out.size() != reduced.size() + inserted)
        return false;
    std::atomic<bool> ok{true};
    for_each_segment(segments, kMaxSegmentThreads, [&](std::size_t s) {
        try {
            ParameterSets ps = sets[s];
            DecisionModel model(t.history_bits);
            RangeDecoder rd(t.segment_codes[s]);
            Picture pic;
            std::vector<std::uint8_t> rbsp, ours, bytes;
            for (std::size_t i = segment_first[s]; i < segment_first[s] + t.segment_entries[s]; ++i) {
                const VideoEntry& e = t.entries[i];
                const std::uint8_t* nal = reduced.data() + e.offset;
                if (e.parameter_set) {
                    ps.read(nal, e.size, rbsp);
                    continue;
                }
                unescape(nal + 1, e.size - 1, rbsp);
                BitReader br(rbsp.data(), rbsp.size());
                SliceHeader h;
                if (!parse_slice_header(br, nal[0] & 31, (nal[0] >> 5) & 3, ps.sps.data(), ps.pps.data(), h) ||
                    h.data_bit != rbsp.size() * 8)
                    bad("slice header does not fit its table entry");
                const Pps& pp = ps.pps[static_cast<std::size_t>(h.pps_id)];
                const Sps& sp = ps.sps[static_cast<std::size_t>(pp.sps_id)];
                ours.clear();
                UnpackCoder coder(model, rd, ours);
                coder.width_mbs = sp.width_mbs;
                coder.total_mbs = sp.width_mbs * sp.height_mbs();
                init_contexts(coder.st, h.slice_type, h.cabac_init_idc, h.slice_qp);
                model.start_slice(h.slice_type, h.slice_qp, sp.width_mbs, coder.total_mbs);
                coder.enc.start();
                SliceWalker<UnpackCoder>(sp, pp, h, pic, coder).walk();
                coder.enc.align();
                bytes.clear();
                int zeros = 0;
                for (std::size_t q = e.size; q > 0 && nal[q - 1] == 0; --q)
                    ++zeros;
                escape(ours.data(), ours.size(), bytes, zeros, false);
                if (bytes.size() < e.data)
                    bad("slice data shorter than its table entry");
                bytes.resize(e.data);
                if (bytes.size() != e.data)
                    bad("slice data does not fit its table entry");
                std::memcpy(out.data() + place[i], bytes.data(), bytes.size());
            }
        } catch (const Bad&) {
            ok = false;
        }
    });
    if (!ok)
        return false;
    // The reduced input around the slice data.
    std::size_t from = 0, to = 0;
    for (std::size_t i = 0; i < t.entries.size(); ++i) {
        const VideoEntry& e = t.entries[i];
        if (e.parameter_set)
            continue;
        const std::size_t cut = e.offset + e.size;
        std::memcpy(out.data() + to, reduced.data() + from, cut - from);
        to = place[i] + e.data;
        from = cut;
    }
    std::memcpy(out.data() + to, reduced.data() + from, reduced.size() - from);
    return true;
}

}  // namespace flz::detail
