// Reversible transforms of the unwind and exception tables of ELF files,
// applied before compression and undone after decompression, as the machine
// code transforms of code_filter.hpp are.
//
// The tables describe every function: where it starts, how to unwind its
// stack and where its exception handlers are. Their pointers are stored
// relative to their own position, so pointers to neighbouring functions and
// records are different numbers that grow through the table. The transforms
// replace them with distances from the pointer before, which are small and
// repeat:
//
//   .eh_frame (eh_frame): in each FDE (frame description entry), the pointer
//     to its CIE (common information entry) becomes the CIE's place in the
//     region plus 1; the start of the function becomes its distance from the
//     end of the function of the FDE before; the pointer to the LSDA
//     (language-specific data area) becomes its distance from the LSDA of the
//     FDE before.
//   .eh_frame_hdr (eh_frame_header): its table of functions and their FDEs,
//     sorted by function, is predicted from the FDEs of the .eh_frame regions,
//     and each number becomes its difference from the prediction: zero when
//     the table matches the FDEs.
//   .gcc_except_table (exception_table): in the call-site table of each LSDA
//     an FDE points to, the start of each call site becomes its distance from
//     the end of the call site before, and its landing pad its distance from
//     the last landing pad before (zero, no landing pad, stays zero).
//   .ARM.exidx (arm_index): the function of each entry becomes its distance
//     from the function of the entry before, and a pointer to .ARM.extab its
//     distance from the pointer before.
//   .ARM.extab (arm_table): in each entry an .ARM.exidx entry points to, the
//     pointer to the personality routine becomes the routine's position, and
//     the LSDA after the unwind instructions gets the call-site transform of
//     .gcc_except_table.
//
// Positions are offsets in the whole input. The transforms change numbers in
// place and keep every byte that decides how the tables are read: record
// lengths, pointer encodings, and the lengths of LEB128 numbers (a number of
// n bytes changes modulo 2^(7n) and is written back in n bytes), so the
// decoder finds the same records in the transformed data. The .eh_frame_hdr,
// .gcc_except_table and .ARM.extab transforms find their entries through
// pointers in .eh_frame and .ARM.exidx regions, which they read untransformed:
// the encoder applies them before the other transforms, the decoder after.
// They visit entries in order of position, each only when it starts after
// every byte the entry before read or changed, so that what one entry changes
// never decides how another is read.
#pragma once

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <span>
#include <utility>
#include <vector>

namespace flz::detail::unwind {

// A region a transform reads pointers from.
struct Extent {
    std::uint64_t offset = 0;
    std::uint64_t size = 0;
};

inline constexpr std::uint8_t kOmit = 0xFF;  // pointer encoding: no pointer
inline constexpr std::uint64_t kPrel31 = 0x7FFFFFFF;

// The `bytes`-byte little-endian number at `at` (the caller checks bounds).
inline std::uint64_t load(std::span<const std::uint8_t> d, std::uint64_t at, int bytes)
{
    std::uint64_t v = 0;
    for (int i = bytes - 1; i >= 0; --i)
        v = v << 8 | d[static_cast<std::size_t>(at) + static_cast<std::size_t>(i)];
    return v;
}

inline void store(std::span<std::uint8_t> d, std::uint64_t at, int bytes, std::uint64_t v)
{
    for (int i = 0; i < bytes; ++i)
        d[static_cast<std::size_t>(at) + static_cast<std::size_t>(i)] = static_cast<std::uint8_t>(v >> (8 * i));
}

inline constexpr std::uint64_t low_bits(int bits) { return bits >= 64 ? ~std::uint64_t{0} : (std::uint64_t{1} << bits) - 1; }

// A LEB128 number: its value (the low 63 bits) and its length in bytes, 0
// when it does not end before `end` within `max_length` bytes.
struct Leb {
    std::uint64_t value = 0;
    std::uint64_t length = 0;
};

inline Leb read_leb(std::span<const std::uint8_t> d, std::uint64_t at, std::uint64_t end, std::uint64_t max_length)
{
    Leb r;
    for (std::uint64_t i = 0; i < max_length && at + i < end; ++i) {
        const std::uint8_t byte = d[static_cast<std::size_t>(at + i)];
        if (i < 9)
            r.value |= static_cast<std::uint64_t>(byte & 0x7F) << (7 * i);
        if ((byte & 0x80) == 0) {
            r.length = i + 1;
            return r;
        }
    }
    return {};
}

// Writes `v` modulo 2^(7 × length) as a LEB128 number of `length` bytes.
inline void write_leb(std::span<std::uint8_t> d, std::uint64_t at, std::uint64_t length, std::uint64_t v)
{
    for (std::uint64_t i = 0; i < length; ++i, v >>= 7)
        d[static_cast<std::size_t>(at + i)] = static_cast<std::uint8_t>((v & 0x7F) | (i + 1 < length ? 0x80 : 0));
}

// x - base modulo `mask` + 1 with zero kept as zero: base, which would become
// zero, takes the value zero would have become.
inline std::uint64_t shift(std::uint64_t x, std::uint64_t base, std::uint64_t mask)
{
    base &= mask;
    if (x == 0)
        return 0;
    return x == base ? (0 - base) & mask : (x - base) & mask;
}

inline std::uint64_t unshift(std::uint64_t y, std::uint64_t base, std::uint64_t mask)
{
    base &= mask;
    if (y == 0)
        return 0;
    return y == ((0 - base) & mask) ? base : (y + base) & mask;
}

// The size of a pointer of DWARF encoding `e` that the transforms change: 2,
// 4 or 8 bytes, absolute or relative to its own position; 0 for others.
inline int pointer_size(std::uint8_t e)
{
    if ((e & 0xF0) != 0x00 && (e & 0xF0) != 0x10)
        return 0;
    switch (e & 0x0F) {
        case 0x02:
        case 0x0A: return 2;
        case 0x03:
        case 0x0B: return 4;
        case 0x04:
        case 0x0C: return 8;
        default: return 0;
    }
}

inline bool relative(std::uint8_t e) { return (e & 0x70) == 0x10; }

// The length of the pointer of encoding `e` at `at`, any application,
// indirect or not; 0 when it is unknown or does not end before `end`.
inline std::uint64_t pointer_length(std::span<const std::uint8_t> d, std::uint64_t at, std::uint64_t end, std::uint8_t e)
{
    if ((e & 0x0F) == 0x01 || (e & 0x0F) == 0x09)
        return read_leb(d, at, end, 10).length;
    const auto length = static_cast<std::uint64_t>(pointer_size(static_cast<std::uint8_t>(e & 0x0F)));
    return length != 0 && at <= end && length <= end - at ? length : 0;
}

// What the FDEs of a CIE need from it.
struct Cie {
    std::uint64_t offset = 0;   // position of its length field
    std::uint8_t pointer = 0;   // encoding of the function's start and size; 0 when the transform leaves them alone
    std::uint8_t lsda = kOmit;  // encoding of the LSDA pointer; kOmit when the FDEs have none
};

// The CIE whose length field is at `record` and whose content (from the CIE
// id) is [content, end).
inline Cie read_cie(std::span<const std::uint8_t> d, std::uint64_t record, std::uint64_t content, std::uint64_t end)
{
    Cie cie;
    cie.offset = record;
    std::uint64_t p = content + 4;
    if (p >= end)
        return cie;
    const std::uint8_t version = d[static_cast<std::size_t>(p++)];
    if (version != 1 && version != 3)
        return cie;
    const std::uint64_t augmentation = p;
    while (p < end && d[static_cast<std::size_t>(p)] != 0 && p - augmentation < 8)
        ++p;
    if (p >= end || d[static_cast<std::size_t>(p)] != 0 || p == augmentation || d[static_cast<std::size_t>(augmentation)] != 'z')
        return cie;
    const std::uint64_t augmentation_end = p++;
    // Code alignment, data alignment, return address register (one byte in
    // version 1), length of the augmentation data.
    for (int field = 0; field < 4; ++field) {
        if (field == 2 && version == 1) {
            if (p >= end)
                return cie;
            ++p;
            continue;
        }
        const Leb n = read_leb(d, p, end, 10);
        if (n.length == 0)
            return cie;
        p += n.length;
    }
    std::uint8_t pointer = 0, lsda = kOmit;
    for (std::uint64_t a = augmentation + 1; a < augmentation_end; ++a) {
        const std::uint8_t letter = d[static_cast<std::size_t>(a)];
        if (letter == 'S' || letter == 'B' || letter == 'G')
            continue;
        if ((letter != 'R' && letter != 'L' && letter != 'P') || p >= end)
            return cie;
        const std::uint8_t e = d[static_cast<std::size_t>(p++)];
        if (letter == 'R')
            pointer = e;
        else if (letter == 'L')
            lsda = e;
        else if (e != kOmit) {
            const std::uint64_t n = pointer_length(d, p, end, e);
            if (n == 0)
                return cie;
            p += n;
        }
    }
    if (pointer_size(pointer) != 0 && (lsda == kOmit || pointer_size(lsda) != 0)) {
        cie.pointer = pointer;
        cie.lsda = lsda;
    }
    return cie;
}

// An FDE, as the tables that point into .eh_frame read it.
struct Frame {
    std::uint64_t record = 0;    // position of its length field
    std::uint64_t function = 0;  // position of its function, modulo 2^(8 × pointer size)
    std::uint64_t length = 0;    // of its function
    std::uint64_t lsda = 0;      // position of its LSDA, when has_lsda
    bool has_lsda = false;
};

// Walks the records of the .eh_frame region [offset, end) and applies
// (`encode`) or undoes the transform when `out` is the data itself, or only
// reads untransformed data when `out` is null; lists the FDEs it reads in
// `frames` when given. Returns the end of the last record taken: the walk
// stops at a zero length (the terminator), a 64-bit length, a record that does
// not end by `end`, and an FDE whose CIE pointer does not lead to a CIE before
// it in the region.
inline std::uint64_t walk_eh_frame(std::span<const std::uint8_t> d, std::uint8_t* out, bool encode, std::uint64_t offset,
                                   std::uint64_t end, std::vector<Frame>* frames)
{
    const bool original = out == nullptr || encode;  // the data holds the untransformed numbers
    const std::span<std::uint8_t> o(out, out == nullptr ? 0 : d.size());
    std::vector<Cie> cies;
    std::uint64_t at = offset, function_end = 0, last_lsda = 0;
    while (end - at >= 8) {
        const std::uint64_t length = load(d, at, 4);
        if (length < 4 || length == 0xFFFFFFFFu || length > end - at - 4)
            break;
        const std::uint64_t content = at + 4, record_end = content + length;
        const std::uint64_t id = load(d, content, 4);
        if (id == 0) {
            cies.push_back(read_cie(d, at, content, record_end));
            at = record_end;
            continue;
        }
        if (id > content - offset)
            break;
        const std::uint64_t cie_at = original ? content - id : offset + id - 1;
        const auto cie = std::lower_bound(cies.begin(), cies.end(), cie_at, [](const Cie& c, std::uint64_t v) { return c.offset < v; });
        if (cie == cies.end() || cie->offset != cie_at)
            break;
        if (out != nullptr)
            store(o, content, 4, encode ? cie_at - offset + 1 : content - cie_at);
        Frame frame;
        frame.record = at;
        const int size = pointer_size(cie->pointer);
        if (size != 0 && length >= 4 + 2 * static_cast<std::uint64_t>(size)) {
            const std::uint64_t field = content + 4, mask = low_bits(8 * size);
            const std::uint64_t value = load(d, field, size);
            std::uint64_t function = value;
            if (original && relative(cie->pointer))
                function = (value + field) & mask;
            else if (!original)
                function = (value + function_end) & mask;
            if (out != nullptr)
                store(o, field, size, encode ? function - function_end : relative(cie->pointer) ? function - field : function);
            function_end = function + load(d, field + static_cast<std::uint64_t>(size), size);
            frame.function = function;
            frame.length = function_end - function;
            const Leb augmentation = read_leb(d, field + 2 * static_cast<std::uint64_t>(size), record_end, 10);
            const int lsda_size = pointer_size(cie->lsda);
            const std::uint64_t lsda_field = field + 2 * static_cast<std::uint64_t>(size) + augmentation.length;
            if (lsda_size != 0 && augmentation.length != 0 && augmentation.value >= static_cast<std::uint64_t>(lsda_size) &&
                record_end - lsda_field >= static_cast<std::uint64_t>(lsda_size)) {
                const std::uint64_t lsda_mask = low_bits(8 * lsda_size);
                const std::uint64_t v = load(d, lsda_field, lsda_size);
                std::uint64_t lsda = v;
                if (original && relative(cie->lsda))
                    lsda = (v + lsda_field) & lsda_mask;
                else if (!original)
                    lsda = (v + last_lsda) & lsda_mask;
                if (out != nullptr)
                    store(o, lsda_field, lsda_size, encode ? lsda - last_lsda : relative(cie->lsda) ? lsda - lsda_field : lsda);
                last_lsda = lsda;
                frame.lsda = lsda;
                frame.has_lsda = relative(cie->lsda);
            }
        }
        if (frames != nullptr)
            frames->push_back(frame);
        at = record_end;
    }
    return at;
}

// The FDEs of untransformed .eh_frame regions.
inline std::vector<Frame> read_frames(std::span<const std::uint8_t> d, const std::vector<Extent>& regions)
{
    std::vector<Frame> frames;
    for (const Extent& r : regions)
        (void)walk_eh_frame(d, nullptr, false, r.offset, r.offset + r.size, &frames);
    return frames;
}

inline void eh_frame(std::span<std::uint8_t> d, std::uint64_t offset, std::uint64_t size, bool encode)
{
    (void)walk_eh_frame(d, d.data(), encode, offset, offset + size, nullptr);
}

// An .eh_frame_hdr the transform knows: version 1, a 4-byte .eh_frame pointer
// relative to its position, a 4-byte count and a table of 4-byte numbers
// relative to the start of the section.
inline bool eh_frame_header_known(std::span<const std::uint8_t> d, std::uint64_t offset, std::uint64_t size)
{
    return size >= 12 && d[static_cast<std::size_t>(offset)] == 1 && d[static_cast<std::size_t>(offset + 1)] == 0x1B &&
           d[static_cast<std::size_t>(offset + 2)] == 0x03 && d[static_cast<std::size_t>(offset + 3)] == 0x3B;
}

inline void eh_frame_header(std::span<std::uint8_t> d, std::uint64_t offset, std::uint64_t size, const std::vector<Extent>& frame_regions,
                            bool encode)
{
    if (!eh_frame_header_known(d, offset, size))
        return;
    // The table as a linker writes it: per function, its position and the
    // position of its first FDE relative to the section, sorted by function.
    std::vector<std::pair<std::uint32_t, std::uint32_t>> predicted;
    for (const Frame& f : read_frames(d, frame_regions))
        predicted.emplace_back(static_cast<std::uint32_t>(f.function - offset), static_cast<std::uint32_t>(f.record - offset));
    std::sort(predicted.begin(), predicted.end(), [](const auto& x, const auto& y) {
        const auto fx = static_cast<std::int32_t>(x.first), fy = static_cast<std::int32_t>(y.first);
        return fx != fy ? fx < fy : x.second < y.second;
    });
    predicted.erase(std::unique(predicted.begin(), predicted.end(), [](const auto& x, const auto& y) { return x.first == y.first; }),
                    predicted.end());
    const std::uint64_t count = std::min<std::uint64_t>(load(d, offset + 8, 4), (size - 12) / 8);
    for (std::uint64_t i = 0; i < count; ++i) {
        const std::uint64_t at = offset + 12 + 8 * i;
        const auto p = i < predicted.size() ? predicted[static_cast<std::size_t>(i)] : std::pair<std::uint32_t, std::uint32_t>{};
        store(d, at, 4, encode ? load(d, at, 4) - p.first : load(d, at, 4) + p.first);
        store(d, at + 4, 4, encode ? load(d, at + 4, 4) - p.second : load(d, at + 4, 4) + p.second);
    }
}

// The LSDA at `at`, before `end`: when its call sites are LEB128 numbers
// relative to the start of the function, transforms its call-site table.
// Returns the end of the bytes it read or changed.
inline std::uint64_t call_sites(std::span<std::uint8_t> d, std::uint64_t at, std::uint64_t end, bool encode)
{
    std::uint64_t p = at;
    if (p >= end || d[static_cast<std::size_t>(p++)] != kOmit)  // landing pads relative to the function
        return p;
    if (p >= end)
        return p;
    if (d[static_cast<std::size_t>(p++)] != kOmit) {  // the offset of the type table
        const Leb types = read_leb(d, p, end, 10);
        if (types.length == 0)
            return end;
        p += types.length;
    }
    if (p >= end || d[static_cast<std::size_t>(p++)] != 0x01)
        return p;
    const Leb length = read_leb(d, p, end, 10);
    if (length.length == 0)
        return end;
    p += length.length;
    if (length.value > end - p)
        return p;
    const std::uint64_t table_end = p + length.value;
    std::uint64_t last_end = 0, landing = 0;
    while (p < table_end) {
        // Start, length, landing pad and action; numbers of up to 9 bytes.
        Leb f[4];
        std::uint64_t at_field[4];
        for (int k = 0; k < 4; ++k) {
            at_field[k] = p;
            f[k] = read_leb(d, p, table_end, 9);
            if (f[k].length == 0)
                return table_end;
            p += f[k].length;
        }
        const std::uint64_t start_mask = low_bits(7 * static_cast<int>(f[0].length));
        const std::uint64_t start = encode ? f[0].value : (f[0].value + last_end) & start_mask;
        write_leb(d, at_field[0], f[0].length, encode ? start - last_end : start);
        last_end = start + f[1].value;
        const std::uint64_t pad_mask = low_bits(7 * static_cast<int>(f[2].length));
        const std::uint64_t pad = encode ? f[2].value : unshift(f[2].value, landing, pad_mask);
        write_leb(d, at_field[2], f[2].length, encode ? shift(pad, landing, pad_mask) : pad);
        if (pad != 0)
            landing = pad;
    }
    return table_end;
}

inline void exception_table(std::span<std::uint8_t> d, std::uint64_t offset, std::uint64_t size, const std::vector<Extent>& frame_regions,
                            bool encode)
{
    const std::uint64_t end = offset + size;
    std::vector<std::uint64_t> starts;
    for (const Frame& f : read_frames(d, frame_regions))
        if (f.has_lsda && f.lsda >= offset && f.lsda < end)
            starts.push_back(f.lsda);
    std::sort(starts.begin(), starts.end());
    std::uint64_t free = offset;
    for (const std::uint64_t s : starts)
        if (s >= free)
            free = call_sites(d, s, end, encode);
}

inline void arm_index(std::span<std::uint8_t> d, std::uint64_t offset, std::uint64_t size, bool encode)
{
    std::uint64_t function = 0, table = 0;
    for (std::uint64_t at = offset; size - (at - offset) >= 8; at += 8) {
        const std::uint64_t w = load(d, at, 4);
        const std::uint64_t f = encode ? (w + at) & kPrel31 : (w + function) & kPrel31;
        store(d, at, 4, (w & ~kPrel31) | ((encode ? f - function : f - at) & kPrel31));
        function = f;
        // The second word: 1 (cannot unwind), the unwind instructions
        // themselves (bit 31 set), or a pointer to .ARM.extab, which never
        // becomes 1: the pointer that would becomes what 1 would have.
        const std::uint64_t field = at + 4, x = load(d, field, 4);
        if (x == 1 || (x >> 31) != 0)
            continue;
        const std::uint64_t one = (1 + field - table) & kPrel31;
        std::uint64_t target = 0;
        if (encode) {
            target = (x + field) & kPrel31;
            const std::uint64_t y = (target - table) & kPrel31;
            store(d, field, 4, y == 1 ? one : y);
        } else {
            target = x == one ? (table + 1) & kPrel31 : (x + table) & kPrel31;
            store(d, field, 4, (target - field) & kPrel31);
        }
        table = target;
    }
}

inline void arm_table(std::span<std::uint8_t> d, std::uint64_t offset, std::uint64_t size, const std::vector<Extent>& indexes, bool encode)
{
    const std::uint64_t end = offset + size;
    std::vector<std::uint64_t> starts;
    for (const Extent& r : indexes)
        for (std::uint64_t at = r.offset; r.size - (at - r.offset) >= 8; at += 8) {
            const std::uint64_t x = load(d, at + 4, 4);
            if (x == 1 || (x >> 31) != 0)
                continue;
            const std::uint64_t target = (x + at + 4) & kPrel31;
            if (target >= offset && target < end && end - target >= 8)
                starts.push_back(target);
        }
    std::sort(starts.begin(), starts.end());
    std::uint64_t free = offset;
    for (const std::uint64_t s : starts) {
        if (s < free)
            continue;
        const std::uint64_t w = load(d, s, 4);
        if ((w >> 31) != 0) {  // a compact model: the instructions themselves
            free = s + 4;
            continue;
        }
        store(d, s, 4, (encode ? w + s : w - s) & kPrel31);
        free = s + 8;
        // The unwind instructions: the rest of the second word and as many
        // words again as its top byte says; the LSDA follows them.
        const std::uint64_t lsda = s + 8 + 4 * static_cast<std::uint64_t>(d[static_cast<std::size_t>(s + 7)]);
        if (lsda < end)
            free = std::max(free, call_sites(d, lsda, end, encode));
    }
}

}  // namespace flz::detail::unwind
