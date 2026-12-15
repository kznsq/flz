// The syntax of H.264 video that the video coder reads (ITU-T Recommendation
// H.264): NAL units and their emulation prevention bytes, sequence and picture
// parameter sets, slice headers, the CABAC arithmetic decoder and encoder, and
// the macroblock layer of CABAC slices of progressive frames in 4:0:0, 4:2:0
// or 4:2:2 at any bit depth.
//
// SliceWalker follows the macroblock layer of a slice and passes every
// arithmetic-coded decision to a Coder, which supplies its value: a CABAC
// decoder reading the slice (packing), or a model decoding it while a CABAC
// encoder writes the slice again (unpacking). The walk itself needs no picture
// samples: every context the standard selects depends only on syntax already
// read in the slice.
#pragma once

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <stdexcept>
#include <vector>

#include "h264_tables.hpp"

namespace flz::detail::h264_detail {

// Thrown for video data this reader cannot follow; the video coder then
// leaves the data as it is (packing) or reports the packed stream corrupt
// (unpacking).
struct Bad : std::runtime_error {
    using std::runtime_error::runtime_error;
};
[[noreturn]] inline void bad(const char* what)
{
    throw Bad(what);
}

// Removes the emulation prevention bytes of a NAL unit's payload. `epb`, when
// given, receives for every byte removed the RBSP index of the byte after it.
inline void unescape(const std::uint8_t* raw, std::size_t size, std::vector<std::uint8_t>& rbsp, std::vector<std::uint32_t>* epb = nullptr)
{
    rbsp.clear();
    rbsp.reserve(size);
    if (epb)
        epb->clear();
    int zeros = 0;
    for (std::size_t i = 0; i < size; ++i) {
        const std::uint8_t b = raw[i];
        if (zeros >= 2 && b == 3) {
            if (epb)
                epb->push_back(static_cast<std::uint32_t>(rbsp.size()));
            zeros = 0;
            continue;
        }
        rbsp.push_back(b);
        zeros = b == 0 ? zeros + 1 : 0;
    }
}

// Escapes RBSP bytes as an encoder must: a 3 before any byte up to 3 that
// follows two zero bytes, and, when `last` (the bytes end the NAL unit), after
// a last zero byte. `zeros` is the number of zero bytes that end what was
// written before.
inline void escape(const std::uint8_t* rbsp, std::size_t size, std::vector<std::uint8_t>& out, int zeros, bool last)
{
    for (std::size_t i = 0; i < size; ++i) {
        const std::uint8_t b = rbsp[i];
        if (zeros >= 2 && b <= 3) {
            out.push_back(3);
            zeros = 0;
        }
        out.push_back(b);
        zeros = b == 0 ? zeros + 1 : 0;
    }
    if (last && size != 0 && rbsp[size - 1] == 0)
        out.push_back(3);
}

// Reads RBSP bytes most significant bit first.
class BitReader {
public:
    BitReader(const std::uint8_t* data, std::size_t size) : data_(data), bits_(size * 8) {}

    std::uint32_t bit()
    {
        if (pos_ >= bits_)
            bad("read past the end of a NAL unit");
        const std::uint32_t b = (data_[pos_ >> 3] >> (7 - (pos_ & 7))) & 1;
        ++pos_;
        return b;
    }
    std::uint32_t bits(int n)
    {
        std::uint32_t v = 0;
        while (n-- > 0)
            v = (v << 1) | bit();
        return v;
    }
    std::uint32_t ue()
    {
        int zeros = 0;
        while (bit() == 0)
            if (++zeros > 31)
                bad("Exp-Golomb code too long");
        return zeros != 0 ? (std::uint32_t{1} << zeros) - 1 + bits(zeros) : 0;
    }
    std::int32_t se()
    {
        const std::uint32_t k = ue();
        return (k & 1) != 0 ? static_cast<std::int32_t>((k + 1) / 2) : -static_cast<std::int32_t>(k / 2);
    }
    std::uint32_t ue_max(std::uint32_t limit)
    {
        const std::uint32_t v = ue();
        if (v > limit)
            bad("syntax value out of range");
        return v;
    }
    std::int32_t se_range(std::int32_t lo, std::int32_t hi)
    {
        const std::int32_t v = se();
        if (v < lo || v > hi)
            bad("syntax value out of range");
        return v;
    }
    std::size_t position() const { return pos_; }
    bool byte_aligned() const { return (pos_ & 7) == 0; }
    // Whether data other than the trailing bits of the RBSP is left.
    bool more_rbsp_data() const
    {
        std::size_t last = bits_;
        while (last > 0) {
            --last;
            if (((data_[last >> 3] >> (7 - (last & 7))) & 1) != 0)
                return pos_ < last;
        }
        return false;
    }

private:
    const std::uint8_t* data_;
    std::size_t bits_;
    std::size_t pos_ = 0;
};

inline void skip_scaling_list(BitReader& br, int size)
{
    int last = 8, next = 8;
    for (int j = 0; j < size; ++j) {
        if (next != 0)
            next = (last + br.se_range(-128, 127) + 256) % 256;
        last = next == 0 ? last : next;
    }
}

// What a sequence parameter set tells the slice reader.
struct Sps {
    bool valid = false;
    int chroma_format_idc = 1;
    bool separate_colour_plane = false;
    int bit_depth_luma = 8, bit_depth_chroma = 8;
    int log2_max_frame_num = 4;
    int poc_type = 0;
    int log2_max_poc_lsb = 4;
    bool delta_pic_order_always_zero = false;
    int width_mbs = 0, height_map_units = 0;
    bool frame_mbs_only = true;
    bool mb_adaptive_frame_field = false;
    bool direct_8x8_inference = false;

    int chroma_array_type() const { return separate_colour_plane ? 0 : chroma_format_idc; }
    int height_mbs() const { return (2 - static_cast<int>(frame_mbs_only)) * height_map_units; }
};

inline constexpr int kSpsCount = 32, kPpsCount = 256;

// Reads a sequence parameter set (the RBSP after the NAL header byte); `id`
// receives its identifier. Cropping and VUI are not needed for slices.
inline Sps parse_sps(BitReader& br, int& id)
{
    Sps s;
    const int profile_idc = static_cast<int>(br.bits(8));
    br.bits(16);  // constraint flags, level_idc
    id = static_cast<int>(br.ue_max(kSpsCount - 1));
    constexpr int kHigh[] = {100, 110, 122, 244, 44, 83, 86, 118, 128, 138, 139, 134, 135};
    if (std::find(std::begin(kHigh), std::end(kHigh), profile_idc) != std::end(kHigh)) {
        s.chroma_format_idc = static_cast<int>(br.ue_max(3));
        if (s.chroma_format_idc == 3)
            s.separate_colour_plane = br.bit() != 0;
        s.bit_depth_luma = 8 + static_cast<int>(br.ue_max(6));
        s.bit_depth_chroma = 8 + static_cast<int>(br.ue_max(6));
        br.bit();  // qpprime_y_zero_transform_bypass_flag
        if (br.bit() != 0) {
            const int lists = s.chroma_format_idc != 3 ? 8 : 12;
            for (int i = 0; i < lists; ++i)
                if (br.bit() != 0)
                    skip_scaling_list(br, i < 6 ? 16 : 64);
        }
    }
    s.log2_max_frame_num = 4 + static_cast<int>(br.ue_max(12));
    s.poc_type = static_cast<int>(br.ue_max(2));
    if (s.poc_type == 0) {
        s.log2_max_poc_lsb = 4 + static_cast<int>(br.ue_max(12));
    } else if (s.poc_type == 1) {
        s.delta_pic_order_always_zero = br.bit() != 0;
        br.se();
        br.se();
        const std::uint32_t cycle = br.ue_max(255);
        for (std::uint32_t i = 0; i < cycle; ++i)
            br.se();
    }
    br.ue();   // max_num_ref_frames
    br.bit();  // gaps_in_frame_num_value_allowed_flag
    s.width_mbs = 1 + static_cast<int>(br.ue_max(1023));
    s.height_map_units = 1 + static_cast<int>(br.ue_max(1023));
    s.frame_mbs_only = br.bit() != 0;
    if (!s.frame_mbs_only)
        s.mb_adaptive_frame_field = br.bit() != 0;
    s.direct_8x8_inference = br.bit() != 0;
    s.valid = true;
    return s;
}

// What a picture parameter set tells the slice reader.
struct Pps {
    bool valid = false;  // false too for slice groups, which are not read
    int sps_id = 0;
    bool cabac = false;
    bool bottom_field_pic_order_in_frame_present = false;
    int num_ref_idx_default[2] = {1, 1};
    bool weighted_pred = false;
    int weighted_bipred_idc = 0;
    int pic_init_qp = 26;
    bool deblocking_filter_control_present = false;
    bool redundant_pic_cnt_present = false;
    bool transform_8x8_mode = false;
};

inline Pps parse_pps(BitReader& br, int& id, const Sps* sps_table)
{
    Pps p;
    id = static_cast<int>(br.ue_max(kPpsCount - 1));
    p.sps_id = static_cast<int>(br.ue_max(kSpsCount - 1));
    const Sps& sps = sps_table[p.sps_id];
    if (!sps.valid)
        bad("picture parameter set names a missing sequence parameter set");
    p.cabac = br.bit() != 0;
    p.bottom_field_pic_order_in_frame_present = br.bit() != 0;
    if (br.ue_max(7) != 0)
        return p;  // slice groups
    p.num_ref_idx_default[0] = 1 + static_cast<int>(br.ue_max(31));
    p.num_ref_idx_default[1] = 1 + static_cast<int>(br.ue_max(31));
    p.weighted_pred = br.bit() != 0;
    p.weighted_bipred_idc = static_cast<int>(br.bits(2));
    p.pic_init_qp = 26 + br.se_range(-26 - 6 * (sps.bit_depth_luma - 8), 25);
    br.se();  // pic_init_qs_minus26
    br.se();  // chroma_qp_index_offset
    p.deblocking_filter_control_present = br.bit() != 0;
    br.bit();  // constrained_intra_pred_flag
    p.redundant_pic_cnt_present = br.bit() != 0;
    if (br.more_rbsp_data()) {
        p.transform_8x8_mode = br.bit() != 0;
        if (br.bit() != 0) {
            const int lists = 6 + (sps.chroma_format_idc != 3 ? 2 : 6) * static_cast<int>(p.transform_8x8_mode);
            for (int i = 0; i < lists; ++i)
                if (br.bit() != 0)
                    skip_scaling_list(br, i < 6 ? 16 : 64);
        }
        br.se();  // second_chroma_qp_index_offset
    }
    p.valid = true;
    return p;
}

enum SliceType { kSliceP = 0, kSliceB = 1, kSliceI = 2, kSliceSP = 3, kSliceSI = 4 };

struct SliceHeader {
    int first_mb = 0;
    int slice_type = 0;  // 0..4
    int pps_id = 0;
    int num_ref_idx_active[2] = {0, 0};
    int cabac_init_idc = 0;
    int slice_qp = 26;
    std::size_t data_bit = 0;  // first bit of the slice data, after cabac_alignment_one_bit
};

inline void skip_ref_pic_list_modification(BitReader& br)
{
    if (br.bit() == 0)
        return;
    for (int n = 0;; ++n) {
        if (br.ue_max(5) == 3)
            break;
        if (n > 64)
            bad("reference list modification too long");
        br.ue();
    }
}

inline void skip_pred_weight_table(BitReader& br, const SliceHeader& h, int chroma_array_type)
{
    br.ue_max(7);
    if (chroma_array_type != 0)
        br.ue_max(7);
    for (int list = 0; list < (h.slice_type == kSliceB ? 2 : 1); ++list) {
        for (int i = 0; i < h.num_ref_idx_active[list]; ++i) {
            if (br.bit() != 0) {
                br.se();
                br.se();
            }
            if (chroma_array_type != 0 && br.bit() != 0)
                for (int j = 0; j < 4; ++j)
                    br.se();
        }
    }
}

inline void skip_dec_ref_pic_marking(BitReader& br, bool idr)
{
    if (idr) {
        br.bits(2);
        return;
    }
    if (br.bit() == 0)
        return;
    for (int n = 0;; ++n) {
        const std::uint32_t op = br.ue_max(6);
        if (op == 0)
            break;
        if (n > 64)
            bad("reference marking too long");
        if (op == 1 || op == 3)
            br.ue();
        if (op == 2)
            br.ue();
        if (op == 3 || op == 6)
            br.ue();
        if (op == 4)
            br.ue();
    }
}

// Reads a slice header up to its slice data. False when the slice uses what
// this reader does not follow (CAVLC, interlace, 4:4:4, SP and SI slices,
// slice groups, multiview): such slices stay as they are.
inline bool parse_slice_header(BitReader& br, int nal_unit_type, int nal_ref_idc, const Sps* sps_table, const Pps* pps_table, SliceHeader& h)
{
    h.first_mb = static_cast<int>(br.ue_max(1 << 22));
    h.slice_type = static_cast<int>(br.ue_max(9)) % 5;
    h.pps_id = static_cast<int>(br.ue_max(kPpsCount - 1));
    const Pps& pps = pps_table[h.pps_id];
    if (!pps.valid || !pps.cabac || nal_unit_type == 20 || nal_unit_type == 21)
        return false;
    const Sps& sps = sps_table[pps.sps_id];
    if (!sps.valid || sps.separate_colour_plane || sps.chroma_format_idc == 3 || !sps.frame_mbs_only)
        return false;
    if (h.slice_type == kSliceSP || h.slice_type == kSliceSI)
        return false;
    br.bits(sps.log2_max_frame_num);  // frame_num
    if (nal_unit_type == 5)
        br.ue();  // idr_pic_id
    if (sps.poc_type == 0) {
        br.bits(sps.log2_max_poc_lsb);
        if (pps.bottom_field_pic_order_in_frame_present)
            br.se();
    }
    if (sps.poc_type == 1 && !sps.delta_pic_order_always_zero) {
        br.se();
        if (pps.bottom_field_pic_order_in_frame_present)
            br.se();
    }
    if (pps.redundant_pic_cnt_present)
        br.ue();
    if (h.slice_type == kSliceB)
        br.bit();  // direct_spatial_mv_pred_flag
    h.num_ref_idx_active[0] = h.num_ref_idx_active[1] = 0;
    if (h.slice_type == kSliceP || h.slice_type == kSliceB) {
        h.num_ref_idx_active[0] = pps.num_ref_idx_default[0];
        if (h.slice_type == kSliceB)
            h.num_ref_idx_active[1] = pps.num_ref_idx_default[1];
        if (br.bit() != 0) {
            h.num_ref_idx_active[0] = 1 + static_cast<int>(br.ue_max(31));
            if (h.slice_type == kSliceB)
                h.num_ref_idx_active[1] = 1 + static_cast<int>(br.ue_max(31));
        }
    }
    if (h.slice_type != kSliceI)
        skip_ref_pic_list_modification(br);
    if (h.slice_type == kSliceB)
        skip_ref_pic_list_modification(br);
    if ((pps.weighted_pred && h.slice_type == kSliceP) || (pps.weighted_bipred_idc == 1 && h.slice_type == kSliceB))
        skip_pred_weight_table(br, h, sps.chroma_array_type());
    if (nal_ref_idc != 0)
        skip_dec_ref_pic_marking(br, nal_unit_type == 5);
    h.cabac_init_idc = h.slice_type != kSliceI ? static_cast<int>(br.ue_max(2)) : 0;
    h.slice_qp = pps.pic_init_qp + br.se();
    if (h.slice_qp < -6 * (sps.bit_depth_luma - 8) || h.slice_qp > 51)
        bad("slice QP out of range");
    if (pps.deblocking_filter_control_present && br.ue_max(2) != 1) {
        br.se_range(-6, 6);
        br.se_range(-6, 6);
    }
    while (!br.byte_aligned())
        if (br.bit() == 0)
            bad("cabac_alignment_one_bit is zero");
    h.data_bit = br.position();
    if (h.first_mb >= sps.width_mbs * sps.height_mbs())
        bad("first_mb_in_slice past the picture");
    return true;
}

// Context states, one byte each: 2 * pStateIdx + valMPS.
inline void init_contexts(std::uint8_t* states, int slice_type, int cabac_init_idc, int slice_qp)
{
    const int table = slice_type == kSliceI ? 0 : 1 + cabac_init_idc;
    const int qp = std::clamp(slice_qp, 0, 51);
    for (int i = 0; i < 1024; ++i) {
        const int m = h264_tables::kContextInit[table][i][0], n = h264_tables::kContextInit[table][i][1];
        const int pre = std::clamp(((m * qp) >> 4) + n, 1, 126);
        states[i] = static_cast<std::uint8_t>(pre <= 63 ? 2 * (63 - pre) : 2 * (pre - 64) + 1);
    }
}

inline std::uint8_t next_state(std::uint8_t state, int bin)
{
    const int p = state >> 1, mps = state & 1;
    if (bin != mps)
        return static_cast<std::uint8_t>(2 * h264_tables::kNextStateLps[p] + (p == 0 ? 1 - mps : mps));
    return static_cast<std::uint8_t>(2 * std::min(p + 1, 62) + mps);
}

// The CABAC arithmetic decoder (clause 9.3.3.2), reading whole words.
class CabacDecoder {
public:
    // `data`: RBSP bytes of the slice data from its first byte.
    void start(const std::uint8_t* data, std::size_t size)
    {
        data_ = data;
        size_ = size;
        next_ = 0;
        buf_ = 0;
        cnt_ = 0;
        pos_ = 0;
        range_ = 510;
        offset_ = take(9);
        if (offset_ >= 510)
            bad("bad start of CABAC data");
    }
    int decision(std::uint8_t& state)
    {
        const int p = state >> 1, mps = state & 1;
        const std::uint32_t lps = h264_tables::kRangeLps[p][(range_ >> 6) & 3];
        range_ -= lps;
        int bin;
        if (offset_ >= range_) {
            bin = 1 - mps;
            offset_ -= range_;
            range_ = lps;
        } else {
            bin = mps;
        }
        state = next_state(state, bin);
        renorm();
        return bin;
    }
    int bypass()
    {
        offset_ = (offset_ << 1) | take(1);
        if (offset_ >= range_) {
            offset_ -= range_;
            return 1;
        }
        return 0;
    }
    int terminate()
    {
        range_ -= 2;
        if (offset_ >= range_)
            return 1;
        renorm();
        return 0;
    }
    // Bits read so far; after a terminating bin of 1, the end of the stop bit.
    std::size_t bit_position() const { return pos_; }

private:
    void renorm()
    {
        if (range_ < 256) {
            const int s = __builtin_clz(range_) - 23;
            range_ <<= s;
            offset_ = (offset_ << s) | take(s);
        }
    }
    // The next s bits (1 to 32); bytes past the end read as zero, a few.
    std::uint32_t take(int s)
    {
        if (cnt_ < s)
            refill();
        const auto v = static_cast<std::uint32_t>(buf_ >> (64 - s));
        buf_ <<= s;
        cnt_ -= s;
        pos_ += static_cast<std::size_t>(s);
        return v;
    }
    void refill()
    {
        while (cnt_ <= 56) {
            std::uint64_t b = 0;
            if (next_ < size_)
                b = data_[next_];
            else if (next_ >= size_ + 16)
                bad("CABAC data runs past the slice");
            ++next_;
            buf_ |= b << (56 - cnt_);
            cnt_ += 8;
        }
    }
    const std::uint8_t* data_ = nullptr;
    std::size_t size_ = 0, next_ = 0, pos_ = 0;
    std::uint64_t buf_ = 0;
    int cnt_ = 0;
    std::uint32_t range_ = 510, offset_ = 0;
};

// The CABAC arithmetic encoder (clause 9.3.4.2), writing whole bytes: low_
// holds the bits not yet written above the 10-bit window of the standard's
// encoder, and a carry out of them is added into the bytes already written.
// The standard's encoder drops its first bit, which is always 0.
class CabacEncoder {
public:
    explicit CabacEncoder(std::vector<std::uint8_t>& out) : out_(out) {}

    void start()
    {
        low_ = 0;
        range_ = 510;
        pending_ = -1;
    }
    void decision(std::uint8_t& state, int bin)
    {
        const int p = state >> 1, mps = state & 1;
        const std::uint32_t lps = h264_tables::kRangeLps[p][(range_ >> 6) & 3];
        range_ -= lps;
        if (bin != mps) {
            low_ += range_;
            range_ = lps;
        }
        state = next_state(state, bin);
        renorm();
    }
    void bypass(int bin)
    {
        low_ <<= 1;
        if (bin != 0)
            low_ += range_;
        if (++pending_ >= 24)
            emit();
    }
    void terminate(int bin)
    {
        range_ -= 2;
        if (bin == 0) {
            renorm();
            return;
        }
        low_ += range_;
        // The flush: range 2 renormalises by 7 bits, then window bits 9 and
        // 8, then the stop bit.
        low_ <<= 7;
        pending_ += 7;
        carry();
        const int n = pending_ + 2;
        const std::uint64_t v = low_ >> 8;
        for (int i = n - 1; i >= 0; --i)
            put_bit(static_cast<int>((v >> i) & 1));
        put_bit(1);
        low_ = 0;
        pending_ = -1;
    }
    // Zero bits up to the next byte.
    void align()
    {
        while (nacc_ != 0)
            put_bit(0);
    }
    void raw_byte(std::uint8_t b)
    {
        if (nacc_ != 0)
            bad("raw byte while not aligned");
        out_.push_back(b);
    }

private:
    void renorm()
    {
        if (range_ < 256) {
            const int s = __builtin_clz(range_) - 23;
            range_ <<= s;
            low_ <<= s;
            pending_ += s;
            if (pending_ >= 24)
                emit();
        }
    }
    void carry()
    {
        const int top = 10 + std::max(pending_, 0);
        if ((low_ >> top) != 0) {
            std::size_t i = out_.size();
            while (i > start_ && out_[i - 1] == 0xFF)
                out_[--i] = 0;
            if (i == start_)
                bad("CABAC carry past the start");
            ++out_[i - 1];
            low_ &= (std::uint64_t{1} << top) - 1;
        }
    }
    void emit()
    {
        carry();
        while (pending_ >= 8) {
            pending_ -= 8;
            out_.push_back(static_cast<std::uint8_t>(low_ >> (10 + pending_)));
            low_ &= (std::uint64_t{1} << (10 + pending_)) - 1;
        }
    }
    void put_bit(int b)
    {
        acc_ = static_cast<std::uint8_t>((acc_ << 1) | b);
        if (++nacc_ == 8) {
            out_.push_back(acc_);
            nacc_ = 0;
            acc_ = 0;
        }
    }

public:
    // Bytes of out before this slice's: carries never reach them.
    std::size_t start_ = 0;

private:
    std::vector<std::uint8_t>& out_;
    std::uint64_t low_ = 0;
    std::uint32_t range_ = 510;
    int pending_ = -1;
    std::uint8_t acc_ = 0;
    int nacc_ = 0;
};

// What the walk tells a coder about the decision being made.
enum Element : std::uint8_t {
    kSkip,
    kMbType,
    kSubMbType,
    kTransform8x8,
    kPrevIntraMode,
    kRemIntraMode,
    kChromaPredMode,
    kRefIdx,
    kMvd,
    kCbpLuma,
    kCbpChroma,
    kQpDelta,
    kCodedBlockFlag,
    kSignificant,
    kLast,
    kLevel,
    kSign,
    kEndOfSlice,
};

struct Where {
    int mb_x = 0, mb_y = 0;
    Element element = kSkip;
    int block = 0;  // block within the macroblock
    int cat = 0;    // ctxBlockCat of residual elements
    int index = 0;  // coefficient position or bin number
    int list = 0;   // reference list, or list * 2 + component of an mvd
    int extra = 0;  // significance and last flags: coefficients so far; levels: 16 + the previous level
                    // (up to 7) * 4 + coefficients (up to 3); coded_block_flag: 48 + block (mod 16)
};

// What context selection in later macroblocks needs of a macroblock.
struct MbInfo {
    std::int32_t slice = -1;  // running slice number
    std::uint8_t skip = 0, intra = 0, pcm = 0, i16 = 0, inxn = 0, direct16 = 0, t8x8 = 0;
    std::uint8_t cbp_luma = 0, cbp_chroma = 0, chroma_pred_nonzero = 0;
    std::uint16_t cbf_luma = 0;    // 4x4 blocks in raster order
    std::uint8_t cbf_dc = 0;       // bit 0 luma DC, bits 1 and 2 chroma DC
    std::uint8_t cbf_ac[2] = {};   // chroma 4x4 blocks in raster order, per component
    std::int8_t ref[2][4] = {{-1, -1, -1, -1}, {-1, -1, -1, -1}};  // per 8x8 block; above 0 counts for ref_idx
    std::uint8_t mvd[2][16][2] = {};  // |mvd| up to 64, per list, 4x4 block in raster order, component
};

// Macroblocks of the pictures being read. Slice numbers never repeat, so a
// macroblock of an earlier slice or picture is never taken for a neighbour.
struct Picture {
    int width_mbs = 0, height_mbs = 0;
    std::vector<MbInfo> mbs;
    std::int32_t slices = 0;
    void resize(int w, int h)
    {
        if (w != width_mbs || h != height_mbs) {
            width_mbs = w;
            height_mbs = h;
            mbs.assign(static_cast<std::size_t>(w) * static_cast<std::size_t>(h), MbInfo{});
        }
    }
};

// Follows the macroblock layer of one slice (clause 7.3.4 and 7.3.5) and the
// context selection of every CABAC decision (clause 9.3.3.1). Coder:
//   int decision(int ctx_idx, const Where&)
//   int bypass(const Where&)
//   int terminate(const Where&)
//   void pcm(std::size_t bytes)   the samples of an I_PCM macroblock
//   void mb_start(int mb_x, int mb_y)
template <class Coder>
class SliceWalker {
public:
    SliceWalker(const Sps& sps, const Pps& pps, const SliceHeader& h, Picture& pic, Coder& coder)
        : sps_(sps), pps_(pps), h_(h), pic_(pic), coder_(coder)
    {
        pic_.resize(sps.width_mbs, sps.height_mbs());
        slice_ = pic_.slices++;
        cat_ = sps.chroma_array_type();
        c8x8_ = cat_ == 2 ? 2 : 1;
        chroma_rows_ = cat_ == 2 ? 4 : 2;
    }

    void walk()
    {
        const int total = pic_.width_mbs * pic_.height_mbs;
        int addr = h_.first_mb;
        prev_qp_nonzero_ = false;
        for (;;) {
            if (addr >= total)
                bad("slice runs past the picture");
            begin_mb(addr);
            coder_.mb_start(w_.mb_x, w_.mb_y);
            if (h_.slice_type != kSliceI && decode_skip())
                skip_mb();
            else
                macroblock();
            pic_.mbs[static_cast<std::size_t>(addr)] = cur_;
            w_.element = kEndOfSlice;
            w_.index = 0;
            if (coder_.terminate(w_) != 0)
                break;
            ++addr;
        }
    }

private:
    using Info = MbInfo;

    void begin_mb(int addr)
    {
        w_ = Where{};
        w_.mb_x = addr % pic_.width_mbs;
        w_.mb_y = addr / pic_.width_mbs;
        cur_ = Info{};
        cur_.slice = slice_;
        a_ = b_ = nullptr;
        if (w_.mb_x > 0 && pic_.mbs[static_cast<std::size_t>(addr - 1)].slice == slice_)
            a_ = &pic_.mbs[static_cast<std::size_t>(addr - 1)];
        if (w_.mb_y > 0 && pic_.mbs[static_cast<std::size_t>(addr - pic_.width_mbs)].slice == slice_)
            b_ = &pic_.mbs[static_cast<std::size_t>(addr - pic_.width_mbs)];
    }

    int dec(int ctx) { return coder_.decision(ctx, w_); }
    int bypass() { return coder_.bypass(w_); }

    bool decode_skip()
    {
        w_.element = kSkip;
        const int base = h_.slice_type == kSliceB ? 24 : 11;
        return dec(base + (a_ && !a_->skip) + (b_ && !b_->skip)) != 0;
    }

    void skip_mb()
    {
        cur_.skip = 1;
        cur_.direct16 = h_.slice_type == kSliceB;
        for (auto& list : cur_.ref)
            for (auto& r : list)
                r = 0;
        prev_qp_nonzero_ = false;
    }

    // Intra macroblock types: 0 I_NxN, 1 to 24 I_16x16, 25 I_PCM.
    int decode_intra_type(bool in_i_slice, int base)
    {
        w_.element = kMbType;
        w_.index = 0;
        const int first = in_i_slice ? dec(3 + (a_ && !a_->inxn) + (b_ && !b_->inxn)) : dec(base);
        if (first == 0)
            return 0;
        w_.index = 1;
        if (coder_.terminate(w_) != 0)
            return 25;
        const int c_luma = in_i_slice ? 3 + 3 : base + 1;
        const int c_chroma = in_i_slice ? 3 + 4 : base + 2;
        const int c_chroma2 = in_i_slice ? 3 + 5 : base + 2;
        const int c_pred1 = in_i_slice ? 3 + 6 : base + 3;
        const int c_pred2 = in_i_slice ? 3 + 7 : base + 3;
        w_.index = 2;
        const int luma = dec(c_luma);
        w_.index = 3;
        int chroma = dec(c_chroma);
        if (chroma != 0) {
            w_.index = 4;
            chroma = dec(c_chroma2) != 0 ? 2 : 1;
        }
        w_.index = 5;
        int pred = dec(c_pred1) << 1;
        w_.index = 6;
        pred |= dec(c_pred2);
        return 1 + pred + 4 * chroma + 12 * luma;
    }

    static constexpr std::uint8_t kL0 = 1, kL1 = 2, kBi = 3, kDirect = 4;
    struct InterType {
        int parts;  // 1, 2, or 4 for the 8x8 types
        bool wide;  // two parts: 16x8 (true) or 8x16 (false)
        std::uint8_t pred[2];
    };

    static InterType b_type(int t)
    {
        constexpr std::uint8_t kPairs[9][2] = {{kL0, kL0}, {kL1, kL1}, {kL0, kL1}, {kL1, kL0}, {kL0, kBi},
                                               {kL1, kBi}, {kBi, kL0}, {kBi, kL1}, {kBi, kBi}};
        if (t == 0)
            return {1, false, {kDirect, 0}};
        if (t <= 3)
            return {1, false, {static_cast<std::uint8_t>(t), 0}};
        if (t == 22)
            return {4, false, {0, 0}};
        const auto& p = kPairs[(t - 4) / 2];
        return {2, (t & 1) == 0, {p[0], p[1]}};
    }

    void macroblock()
    {
        int type = 0;
        bool intra = false;
        int itype = 0;
        w_.element = kMbType;
        w_.index = 0;
        if (h_.slice_type == kSliceI) {
            intra = true;
            itype = decode_intra_type(true, 3);
        } else if (h_.slice_type == kSliceP) {
            if (dec(14) != 0) {
                intra = true;
                itype = decode_intra_type(false, 17);
            } else {
                w_.index = 1;
                const int b1 = dec(15);
                w_.index = 2;
                if (b1 == 0)
                    type = dec(16) != 0 ? 3 : 0;
                else
                    type = dec(17) != 0 ? 1 : 2;
            }
        } else if (dec(27 + (a_ && !a_->direct16) + (b_ && !b_->direct16)) == 0) {
            type = 0;
        } else {
            w_.index = 1;
            if (dec(27 + 3) == 0) {
                w_.index = 2;
                type = dec(27 + 5) != 0 ? 2 : 1;
            } else {
                w_.index = 2;
                int v = dec(27 + 4) << 3;
                w_.index = 3;
                v |= dec(27 + 5) << 2;
                w_.index = 4;
                v |= dec(27 + 5) << 1;
                w_.index = 5;
                v |= dec(27 + 5);
                if (v < 8) {
                    type = v + 3;
                } else if (v == 13) {
                    intra = true;
                    itype = decode_intra_type(false, 32);
                } else if (v == 14) {
                    type = 11;
                } else if (v == 15) {
                    type = 22;
                } else {
                    w_.index = 6;
                    type = ((v << 1) | dec(27 + 5)) - 4;
                }
            }
        }
        if (intra) {
            intra_mb(itype);
            return;
        }

        bool small_parts = false;  // a sub-macroblock part smaller than 8x8
        bool direct16 = false;
        if (h_.slice_type == kSliceP) {
            if (type == 3)
                small_parts = p_8x8();
            else
                partitions(InterType{type == 0 ? 1 : 2, type == 1, {kL0, kL0}});
        } else if (type == 0) {
            direct16 = true;
            cur_.direct16 = 1;
            for (auto& list : cur_.ref)
                for (auto& r : list)
                    r = 0;
        } else if (type == 22) {
            small_parts = b_8x8();
        } else {
            partitions(b_type(type));
        }

        decode_cbp();
        if (cur_.cbp_luma != 0 && pps_.transform_8x8_mode && !small_parts && (!direct16 || sps_.direct_8x8_inference))
            cur_.t8x8 = static_cast<std::uint8_t>(decode_transform_flag());
        if (cur_.cbp_luma != 0 || cur_.cbp_chroma != 0) {
            decode_qp_delta();
            residual();
        } else {
            prev_qp_nonzero_ = false;
        }
    }

    void intra_mb(int itype)
    {
        cur_.intra = 1;
        if (itype == 25) {
            cur_.pcm = 1;
            cur_.cbp_luma = 15;
            cur_.cbp_chroma = 2;
            cur_.cbf_luma = 0xFFFF;
            cur_.cbf_dc = 7;
            cur_.cbf_ac[0] = cur_.cbf_ac[1] = 0xFF;
            const std::size_t chroma = cat_ == 0 ? 0 : static_cast<std::size_t>(2 * 64 * c8x8_);
            coder_.pcm((std::size_t{256} * static_cast<std::size_t>(sps_.bit_depth_luma) +
                        chroma * static_cast<std::size_t>(sps_.bit_depth_chroma)) /
                       8);
            prev_qp_nonzero_ = false;
            return;
        }
        if (itype == 0) {
            cur_.inxn = 1;
            if (pps_.transform_8x8_mode)
                cur_.t8x8 = static_cast<std::uint8_t>(decode_transform_flag());
            const int n = cur_.t8x8 != 0 ? 4 : 16;
            for (int i = 0; i < n; ++i) {
                w_.block = i;
                w_.element = kPrevIntraMode;
                w_.index = 0;
                if (dec(68) == 0) {
                    w_.element = kRemIntraMode;
                    for (int k = 0; k < 3; ++k) {
                        w_.index = k;
                        dec(69);
                    }
                }
            }
            w_.block = 0;
        } else {
            cur_.i16 = 1;
            cur_.cbp_luma = itype >= 13 ? 15 : 0;
            cur_.cbp_chroma = static_cast<std::uint8_t>(((itype - 1) / 4) % 3);
        }
        if (cat_ == 1 || cat_ == 2) {
            w_.element = kChromaPredMode;
            w_.index = 0;
            const auto cond = [](const Info* n) { return n && n->intra && !n->pcm && n->chroma_pred_nonzero; };
            int mode = 0;
            if (dec(64 + cond(a_) + cond(b_)) != 0) {
                w_.index = 1;
                mode = 1;
                if (dec(64 + 3) != 0) {
                    w_.index = 2;
                    mode = dec(64 + 3) != 0 ? 3 : 2;
                }
            }
            cur_.chroma_pred_nonzero = mode != 0;
        }
        if (itype == 0)
            decode_cbp();
        if (cur_.cbp_luma != 0 || cur_.cbp_chroma != 0 || cur_.i16 != 0) {
            decode_qp_delta();
            residual();
        } else {
            prev_qp_nonzero_ = false;
        }
    }

    int decode_transform_flag()
    {
        w_.element = kTransform8x8;
        w_.index = 0;
        return dec(399 + (a_ && a_->t8x8) + (b_ && b_->t8x8));
    }

    // Neighbour terms of ref_idx and mvd at 4x4 block (x, y); x or y may be -1.
    int ref_cond(int list, int x, int y) const
    {
        std::int8_t r;
        if (x >= 0 && y >= 0)
            r = cur_.ref[list][(y >> 1) * 2 + (x >> 1)];
        else if (x < 0)
            r = a_ ? a_->ref[list][(y >> 1) * 2 + 1] : -1;
        else
            r = b_ ? b_->ref[list][2 + (x >> 1)] : -1;
        return r > 0;
    }
    int mvd_abs(int list, int comp, int x, int y) const
    {
        if (x >= 0 && y >= 0)
            return cur_.mvd[list][y * 4 + x][comp];
        if (x < 0)
            return a_ ? a_->mvd[list][y * 4 + 3][comp] : 0;
        return b_ ? b_->mvd[list][12 + x][comp] : 0;
    }

    void decode_ref(int list, int x, int y, int mask)
    {
        w_.element = kRefIdx;
        w_.list = list;
        w_.index = 0;
        int v = 0;
        if (dec(54 + ref_cond(list, x - 1, y) + 2 * ref_cond(list, x, y - 1)) != 0) {
            v = 1;
            w_.index = 1;
            if (dec(54 + 4) != 0) {
                v = 2;
                w_.index = 2;
                while (dec(54 + 5) != 0)
                    if (++v > 31)
                        bad("ref_idx too large");
            }
        }
        if (v >= h_.num_ref_idx_active[list])
            bad("ref_idx past the active references");
        for (int i = 0; i < 4; ++i)
            if ((mask & (1 << i)) != 0)
                cur_.ref[list][i] = static_cast<std::int8_t>(v);
    }

    int decode_mvd_comp(int list, int comp, int x, int y)
    {
        w_.element = kMvd;
        w_.list = list * 2 + comp;
        w_.index = 0;
        const int base = comp == 0 ? 40 : 47;
        const int sum = mvd_abs(list, comp, x - 1, y) + mvd_abs(list, comp, x, y - 1);
        if (dec(base + (sum < 3 ? 0 : (sum > 32 ? 2 : 1))) == 0)
            return 0;
        constexpr int kInc[9] = {0, 3, 4, 5, 6, 6, 6, 6, 6};
        int v = 1;
        while (v < 9) {
            w_.index = v;
            if (dec(base + kInc[v]) == 0)
                break;
            ++v;
        }
        if (v >= 9) {
            int k = 3;
            w_.index = 9;
            while (bypass() != 0) {
                v += 1 << k;
                if (++k > 24)
                    bad("mvd too large");
            }
            while (k-- > 0)
                v += bypass() << k;
        }
        w_.index = 10;
        return bypass() != 0 ? -v : v;
    }

    // Both components of one partition's mvd; fills its 4x4 blocks.
    void decode_mvd(int list, int x, int y, int w, int h)
    {
        const int mx = decode_mvd_comp(list, 0, x, y);
        const int my = decode_mvd_comp(list, 1, x, y);
        const auto ax = static_cast<std::uint8_t>(std::min(std::abs(mx), 64));
        const auto ay = static_cast<std::uint8_t>(std::min(std::abs(my), 64));
        for (int j = y; j < y + h; ++j)
            for (int i = x; i < x + w; ++i) {
                cur_.mvd[list][j * 4 + i][0] = ax;
                cur_.mvd[list][j * 4 + i][1] = ay;
            }
    }

    void partitions(const InterType& t)
    {
        int px[2] = {0, 0}, py[2] = {0, 0}, pw = 4, ph = 4, mask[2] = {15, 0};
        if (t.parts == 2 && t.wide) {
            py[1] = 2;
            ph = 2;
            mask[0] = 3;
            mask[1] = 12;
        } else if (t.parts == 2) {
            px[1] = 2;
            pw = 2;
            mask[0] = 5;
            mask[1] = 10;
        }
        for (int l = 0; l < 2; ++l)
            for (int p = 0; p < t.parts; ++p) {
                if ((t.pred[p] & (1 << l)) == 0)
                    continue;
                w_.block = p;
                if (h_.num_ref_idx_active[l] > 1)
                    decode_ref(l, px[p], py[p], mask[p]);
                else
                    for (int i = 0; i < 4; ++i)
                        if ((mask[p] & (1 << i)) != 0)
                            cur_.ref[l][i] = 0;
            }
        for (int l = 0; l < 2; ++l)
            for (int p = 0; p < t.parts; ++p) {
                if ((t.pred[p] & (1 << l)) == 0)
                    continue;
                w_.block = p;
                decode_mvd(l, px[p], py[p], pw, ph);
            }
        w_.block = 0;
    }

    // Motion vectors of one sub-macroblock: 1, 2 (wide or tall) or 4 parts.
    void sub_mvds(int l, int i, int parts, bool wide)
    {
        const int x0 = (i & 1) * 2, y0 = (i >> 1) * 2;
        if (parts == 1) {
            decode_mvd(l, x0, y0, 2, 2);
        } else if (parts == 2 && wide) {
            decode_mvd(l, x0, y0, 2, 1);
            decode_mvd(l, x0, y0 + 1, 2, 1);
        } else if (parts == 2) {
            decode_mvd(l, x0, y0, 1, 2);
            decode_mvd(l, x0 + 1, y0, 1, 2);
        } else {
            decode_mvd(l, x0, y0, 1, 1);
            decode_mvd(l, x0 + 1, y0, 1, 1);
            decode_mvd(l, x0, y0 + 1, 1, 1);
            decode_mvd(l, x0 + 1, y0 + 1, 1, 1);
        }
    }

    // P_8x8; true when a sub-macroblock part is smaller than 8x8.
    bool p_8x8()
    {
        int sub[4];
        for (int i = 0; i < 4; ++i) {
            w_.element = kSubMbType;
            w_.block = i;
            w_.index = 0;
            if (dec(21) != 0) {
                sub[i] = 0;
            } else {
                w_.index = 1;
                if (dec(22) == 0) {
                    sub[i] = 1;
                } else {
                    w_.index = 2;
                    sub[i] = dec(23) != 0 ? 2 : 3;
                }
            }
        }
        for (int i = 0; i < 4; ++i) {
            w_.block = i;
            if (h_.num_ref_idx_active[0] > 1)
                decode_ref(0, (i & 1) * 2, (i >> 1) * 2, 1 << i);
            else
                cur_.ref[0][i] = 0;
        }
        constexpr int kParts[4] = {1, 2, 2, 4};
        bool small = false;
        for (int i = 0; i < 4; ++i) {
            w_.block = i;
            sub_mvds(0, i, kParts[sub[i]], sub[i] == 1);
            small = small || sub[i] != 0;
        }
        w_.block = 0;
        return small;
    }

    // B_8x8; true when a sub-macroblock part is smaller than 8x8.
    bool b_8x8()
    {
        int sub[4];
        for (int i = 0; i < 4; ++i) {
            w_.element = kSubMbType;
            w_.block = i;
            w_.index = 0;
            if (dec(36) == 0) {
                sub[i] = 0;
                continue;
            }
            w_.index = 1;
            if (dec(37) == 0) {
                w_.index = 2;
                sub[i] = 1 + dec(39);
                continue;
            }
            w_.index = 2;
            if (dec(38) != 0) {
                w_.index = 3;
                if (dec(39) != 0) {
                    w_.index = 4;
                    sub[i] = 11 + dec(39);
                } else {
                    w_.index = 4;
                    int v = dec(39) << 1;
                    w_.index = 5;
                    v |= dec(39);
                    sub[i] = 7 + v;
                }
            } else {
                w_.index = 3;
                int v = dec(39) << 1;
                w_.index = 4;
                v |= dec(39);
                sub[i] = 3 + v;
            }
        }
        constexpr std::uint8_t kPred[13] = {kDirect, kL0, kL1, kBi, kL0, kL0, kL1, kL1, kBi, kBi, kL0, kL1, kBi};
        constexpr int kParts[13] = {4, 1, 1, 1, 2, 2, 2, 2, 2, 2, 4, 4, 4};
        constexpr bool kWide[13] = {false, false, false, false, true, false, true, false, true, false, false, false, false};
        bool small = false;
        for (int i = 0; i < 4; ++i) {
            if (kPred[sub[i]] == kDirect) {
                cur_.ref[0][i] = cur_.ref[1][i] = 0;
                small = small || !sps_.direct_8x8_inference;
            } else {
                small = small || kParts[sub[i]] > 1;
            }
        }
        for (int l = 0; l < 2; ++l)
            for (int i = 0; i < 4; ++i) {
                const std::uint8_t pred = kPred[sub[i]];
                if (pred == kDirect || (pred & (1 << l)) == 0)
                    continue;
                w_.block = i;
                if (h_.num_ref_idx_active[l] > 1)
                    decode_ref(l, (i & 1) * 2, (i >> 1) * 2, 1 << i);
                else
                    cur_.ref[l][i] = 0;
            }
        for (int l = 0; l < 2; ++l)
            for (int i = 0; i < 4; ++i) {
                const std::uint8_t pred = kPred[sub[i]];
                if (pred == kDirect || (pred & (1 << l)) == 0)
                    continue;
                w_.block = i;
                sub_mvds(l, i, kParts[sub[i]], kWide[sub[i]]);
            }
        w_.block = 0;
        return small;
    }

    // coded_block_pattern: a luma bin per 8x8 block, whose neighbour terms
    // count blocks without coefficients (unavailable and I_PCM ones do not
    // count), then up to two chroma bins.
    void decode_cbp()
    {
        w_.element = kCbpLuma;
        int luma = 0;
        for (int b8 = 0; b8 < 4; ++b8) {
            w_.index = b8;
            const int cond_a = (b8 & 1) != 0 ? !((luma >> (b8 - 1)) & 1) : (a_ ? !((a_->cbp_luma >> (b8 + 1)) & 1) : 0);
            const int cond_b = (b8 & 2) != 0 ? !((luma >> (b8 - 2)) & 1) : (b_ ? !((b_->cbp_luma >> (b8 + 2)) & 1) : 0);
            luma |= dec(73 + cond_a + 2 * cond_b) << b8;
        }
        cur_.cbp_luma = static_cast<std::uint8_t>(luma);
        if (cat_ == 1 || cat_ == 2) {
            w_.element = kCbpChroma;
            w_.index = 0;
            int chroma = 0;
            if (dec(77 + (a_ && a_->cbp_chroma != 0) + 2 * (b_ && b_->cbp_chroma != 0)) != 0) {
                w_.index = 1;
                chroma = dec(77 + 4 + (a_ && a_->cbp_chroma == 2) + 2 * (b_ && b_->cbp_chroma == 2)) != 0 ? 2 : 1;
            }
            cur_.cbp_chroma = static_cast<std::uint8_t>(chroma);
        }
    }

    void decode_qp_delta()
    {
        w_.element = kQpDelta;
        w_.index = 0;
        int k = 0;
        if (dec(60 + (prev_qp_nonzero_ ? 1 : 0)) != 0) {
            k = 1;
            w_.index = 1;
            if (dec(60 + 2) != 0) {
                k = 2;
                w_.index = 2;
                while (dec(60 + 3) != 0)
                    if (++k > 2 * (26 + 3 * (sps_.bit_depth_luma - 8)) + 1)
                        bad("mb_qp_delta out of range");
            }
        }
        prev_qp_nonzero_ = k != 0;
    }

    // Neighbour terms of coded_block_flag.
    int cbf_luma_cond(int x, int y) const
    {
        if (x >= 0 && y >= 0)
            return (cur_.cbf_luma >> (y * 4 + x)) & 1;
        const Info* n = x < 0 ? a_ : b_;
        if (!n)
            return cur_.intra;
        if (n->pcm)
            return 1;
        return x < 0 ? (n->cbf_luma >> (y * 4 + 3)) & 1 : (n->cbf_luma >> (12 + x)) & 1;
    }
    int cbf_dc_cond(const Info* n, int bit) const
    {
        if (!n)
            return cur_.intra;
        if (n->pcm)
            return 1;
        return (n->cbf_dc >> bit) & 1;
    }
    int cbf_ac_cond(int comp, int x, int y) const
    {
        if (x >= 0 && y >= 0)
            return (cur_.cbf_ac[comp] >> (y * 2 + x)) & 1;
        const Info* n = x < 0 ? a_ : b_;
        if (!n)
            return cur_.intra;
        if (n->pcm)
            return 1;
        return x < 0 ? (n->cbf_ac[comp] >> (y * 2 + 1)) & 1 : (n->cbf_ac[comp] >> ((chroma_rows_ - 1) * 2 + x)) & 1;
    }

    // One residual block; returns its coded_block_flag. cbf_inc below 0: the
    // flag is not coded and is 1.
    int residual_block(int cat, int block, int cbf_inc, int max_coeff)
    {
        constexpr int kCbfOffset[5] = {0, 4, 8, 12, 16};
        constexpr int kSigOffset[5] = {0, 15, 29, 44, 47};
        constexpr int kAbsOffset[5] = {0, 10, 20, 30, 39};
        w_.cat = cat;
        w_.block = block;
        if (cbf_inc >= 0) {
            w_.element = kCodedBlockFlag;
            w_.index = 0;
            w_.extra = 48 + (block & 15);
            if (dec(85 + kCbfOffset[cat] + cbf_inc) == 0)
                return 0;
        }
        const int sig_base = cat == 5 ? 402 : 105 + kSigOffset[cat];
        const int last_base = cat == 5 ? 417 : 166 + kSigOffset[cat];
        const int abs_base = cat == 5 ? 426 : 227 + kAbsOffset[cat];
        int sig[64];
        int n = 0;
        int num = max_coeff;
        for (int i = 0; i < num - 1; ++i) {
            int sinc, linc;
            if (cat == 5) {
                sinc = h264_tables::kSignificant8x8[i];
                linc = h264_tables::kLast8x8[i];
            } else if (cat == 3) {
                sinc = linc = std::min(i / c8x8_, 2);
            } else {
                sinc = linc = i;
            }
            w_.element = kSignificant;
            w_.index = i;
            w_.extra = n;
            if (dec(sig_base + sinc) != 0) {
                sig[n++] = i;
                w_.element = kLast;
                if (dec(last_base + linc) != 0) {
                    num = i + 1;
                    break;
                }
            }
        }
        if (num == max_coeff)
            sig[n++] = max_coeff - 1;
        int gt1 = 0, eq1 = 0, prev_level = 0;
        for (int k = n - 1; k >= 0; --k) {
            w_.element = kLevel;
            w_.index = sig[k];
            w_.extra = 16 + std::min(prev_level, 7) * 4 + std::min(n, 3);
            int v = 0;
            if (dec(abs_base + (gt1 != 0 ? 0 : std::min(4, 1 + eq1))) != 0) {
                const int incn = 5 + std::min(4 - (cat == 3 ? 1 : 0), gt1);
                v = 1;
                while (v < 14 && dec(abs_base + incn) != 0)
                    ++v;
                if (v == 14) {
                    int e = 0;
                    while (bypass() != 0) {
                        v += 1 << e;
                        if (++e > 24)
                            bad("coefficient too large");
                    }
                    while (e-- > 0)
                        v += bypass() << e;
                }
            }
            w_.element = kSign;
            bypass();
            prev_level = v + 1;
            if (v == 0)
                ++eq1;
            else
                ++gt1;
        }
        return 1;
    }

    void residual()
    {
        if (cur_.i16 != 0 && residual_block(0, 0, cbf_dc_cond(a_, 0) + 2 * cbf_dc_cond(b_, 0), 16) != 0)
            cur_.cbf_dc |= 1;
        for (int b8 = 0; b8 < 4; ++b8) {
            if (((cur_.cbp_luma >> b8) & 1) == 0)
                continue;
            if (cur_.t8x8 != 0) {
                residual_block(5, b8, -1, 64);
                cur_.cbf_luma |= static_cast<std::uint16_t>(0x33u << ((b8 >> 1) * 8 + (b8 & 1) * 2));
                continue;
            }
            for (int b4 = 0; b4 < 4; ++b4) {
                const int x = (b8 & 1) * 2 + (b4 & 1), y = (b8 >> 1) * 2 + (b4 >> 1);
                const int inc = cbf_luma_cond(x - 1, y) + 2 * cbf_luma_cond(x, y - 1);
                if (residual_block(cur_.i16 != 0 ? 1 : 2, b8 * 4 + b4, inc, cur_.i16 != 0 ? 15 : 16) != 0)
                    cur_.cbf_luma |= static_cast<std::uint16_t>(1u << (y * 4 + x));
            }
        }
        if (cat_ != 1 && cat_ != 2)
            return;
        if ((cur_.cbp_chroma & 3) != 0)
            for (int c = 0; c < 2; ++c)
                if (residual_block(3, c, cbf_dc_cond(a_, 1 + c) + 2 * cbf_dc_cond(b_, 1 + c), 4 * c8x8_) != 0)
                    cur_.cbf_dc |= static_cast<std::uint8_t>(2 << c);
        if ((cur_.cbp_chroma & 2) != 0)
            for (int c = 0; c < 2; ++c)
                for (int b = 0; b < 4 * c8x8_; ++b) {
                    const int x = b & 1, y = b >> 1;
                    const int inc = cbf_ac_cond(c, x - 1, y) + 2 * cbf_ac_cond(c, x, y - 1);
                    if (residual_block(4, c * 8 + b, inc, 15) != 0)
                        cur_.cbf_ac[c] |= static_cast<std::uint8_t>(1u << (y * 2 + x));
                }
    }

    const Sps& sps_;
    const Pps& pps_;
    const SliceHeader& h_;
    Picture& pic_;
    Coder& coder_;
    std::int32_t slice_ = 0;
    int cat_ = 1, c8x8_ = 1, chroma_rows_ = 2;
    Where w_;
    Info cur_;
    const Info* a_ = nullptr;
    const Info* b_ = nullptr;
    bool prev_qp_nonzero_ = false;
};

}  // namespace flz::detail::h264_detail
