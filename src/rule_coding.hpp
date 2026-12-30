// Tables whose numbers follow a rule that makes them short.
//
// Numbers with a point are often whole multiples of a unit: a scale's steps,
// thousandths of a second of time turned into radians. Written with a point,
// such numbers look random to their last bits. The unit is found as the
// greatest common divisor of the numbers, as far as their rounding lets it be
// seen; then every number is replaced by its whole multiple, in as few bytes
// as the largest needs, the highest first, or by how far that is from the one
// above. Where the steps by which a program computed a number are known
// (Form), its last bit comes out right too; elsewhere a byte beside it says by
// how many of the smallest steps it is off, and the few that fit nothing are
// listed whole. A table is any stretch of records of one length in which such
// numbers stand in the same place.
//
// In the rows of a database that start after the same bytes, a column may hold
// the numbers of a list in random order: keys, or anything that rises by even
// steps once sorted. Such a list is taken out. It is coded as the numbers that
// it holds, which cost next to nothing, and their order: a row holds one of
// those that no row before it held, and the fewer are left, the less it costs
// to say which.
//
// Region of kind kRules (format.hpp), after the code region table: a varint
// with the number of tables; for each, in order, varints of the bytes from the
// end of the one before (or the start) to it, of the records, of their length
// and of the columns with units, for each of which a byte with its place, one
// with its Form in the low four bits, then whether it has 64 bits, the byte
// order, whether it is coded as differences and whether a byte beside it holds
// its error, a byte with the digits after the point, one with its width, eight with the unit and a varint with the smallest multiple, zigzag;
// then a varint with the number of listed numbers and for each a varint of how
// many numbers of the table lie between it and the one before, and its bytes.
// Then a byte with the number of lists, and unless it is 0, two bytes with
// what the rows start after, varints with the number of rows and of the places
// that look like a row's start but are not, and for each of these, of the
// starts since the one before; for each list a byte with its place, the byte
// order in the highest bit, eight bytes with the first number and eight with
// the step, in 2^32ths, a varint with the size of its code, and the code.
// Then the packed stream of the rest.
//
// Whole numbers only (soft_double.hpp).
#pragma once

#include <algorithm>
#include <array>
#include <bit>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <optional>
#include <span>
#include <utility>
#include <vector>

#include "code_filter.hpp"
#include "decision_coding.hpp"
#include "field_model.hpp"
#include "record_coding.hpp"
#include "soft_double.hpp"

namespace flz::detail {
namespace rule_detail {

inline constexpr std::size_t kMaxLength = 256;  // of a record
inline constexpr std::size_t kLeastRows = 1024;  // of a table or a list

// How a number comes from its whole multiple k.
enum class Form : std::uint8_t {
    kProduct,  // k times the unit
    kDegrees,  // k counts parts of a second of an angle, kept as degrees, minutes and seconds in one number, then turned into degrees and by the unit into radians
    kHours,    // the same in hours, 15 degrees each
    kDecimal,  // k times the unit, a whole number, by a power of ten: the nearest number to a decimal one
};
inline constexpr std::size_t kForms = 4;

struct Column {
    std::uint32_t place = 0;     // in the record
    bool wide = false;           // of 64 bits, not 32
    bool high_first = false;     // the byte order
    bool steps = false;          // coded as differences from the record before
    bool errors = false;         // a byte beside it holds its error
    Form form = Form::kProduct;
    std::uint32_t digits = 0;    // after the point, of a second or of a decimal number
    std::uint32_t width = 0;     // bytes of the multiple
    std::uint64_t unit = 0;      // the bits of a number of 64
    std::int64_t least = 0;      // the smallest multiple, or 0 with `steps`

    std::size_t size() const { return wide ? 8 : 4; }
    int bits() const { return wide ? 64 : 32; }
};

inline std::uint64_t read_number(const std::uint8_t* p, std::size_t size, bool high_first)
{
    std::uint64_t v = 0;
    for (std::size_t k = 0; k < size; ++k)
        v = v << 8 | p[high_first ? k : size - 1 - k];
    return v;
}
inline void write_number(std::uint8_t* p, std::size_t size, bool high_first, std::uint64_t v)
{
    for (std::size_t k = 0; k < size; ++k)
        p[high_first ? size - 1 - k : k] = static_cast<std::uint8_t>(v >> (8 * k));
}

inline constexpr std::array<std::int64_t, 10> kTens = {1, 10, 100, 1000, 10000, 100000, 1000000, 10000000, 100000000, 1000000000};

// Makes the numbers of a column from their multiples.
class Maker {
public:
    Maker(Form form, std::uint32_t digits, const SoftDouble& unit) : form_(form), parts_(kTens[digits]), second_(parts_), unit_(unit) {}

    SoftDouble operator()(std::int64_t k) const
    {
        if (form_ == Form::kProduct)
            return SoftDouble(k) * unit_;
        if (form_ == Form::kDecimal)
            return SoftDouble(k) * unit_ / second_;
        // As one number: whole degrees, minutes as hundredths, seconds below.
        const std::int64_t v = std::abs(k), minute = 60 * parts_, degree = 60 * minute;
        const SoftDouble d(v / degree), m(v / minute % 60);
        const SoftDouble packed = d + m / SoftDouble(100) + SoftDouble(v % minute) / second_ / SoftDouble(10000);
        const SoftDouble s = ((packed - d) * SoftDouble(100) - m) * SoftDouble(100);
        SoftDouble r = (d + m / SoftDouble(60) + s / SoftDouble(3600)) * unit_;
        if (form_ == Form::kHours)
            r = r * SoftDouble(15);
        return k < 0 ? -r : r;
    }
    // The multiple whose number is the nearest to `v`.
    std::optional<std::int64_t> multiple(const SoftDouble& v) const
    {
        if (form_ == Form::kProduct)
            return (v / unit_).nearest();
        if (form_ == Form::kDecimal)
            return (v * second_ / unit_).nearest();
        const SoftDouble degrees = v / unit_;
        return ((form_ == Form::kHours ? degrees / SoftDouble(15) : degrees) * SoftDouble(3600 * parts_)).nearest();
    }

private:
    Form form_;
    std::int64_t parts_;  // of a second
    SoftDouble second_, unit_;
};

// Bits of a number that differ by `error` of the smallest steps from `bits`;
// the sign stays.
inline std::uint64_t off_by(std::uint64_t bits, int error) { return bits + static_cast<std::uint64_t>(static_cast<std::int64_t>(error)); }

inline constexpr int kMostError = 3;          // either way
inline constexpr std::uint8_t kNoError = 4;   // the byte of a number that is right; those beside it are off
inline constexpr std::uint8_t kMinusZero = 0; // that of a zero with a minus

// What a number is in a column: its multiple, and its error byte.
struct Told {
    std::int64_t multiple = 0;
    std::uint8_t error = kNoError;
};
inline std::optional<Told> tell(const Maker& maker, std::uint64_t bits, int size)
{
    const std::optional<SoftDouble> v = SoftDouble::from_bits(bits, size);
    if (!v)
        return std::nullopt;
    if (v->zero())
        return Told{0, v->minus() ? kMinusZero : kNoError};
    const std::optional<std::int64_t> k = maker.multiple(*v);
    if (!k || *k == 0)
        return std::nullopt;
    const std::optional<std::uint64_t> made = maker(*k).bits(size);
    if (!made)
        return std::nullopt;
    const auto error = static_cast<std::int64_t>(bits - *made);
    if (error < -kMostError || error > kMostError)
        return std::nullopt;
    return Told{*k, static_cast<std::uint8_t>(kNoError + error)};
}

struct Table {
    std::size_t begin = 0, rows = 0, length = 0;
    std::vector<Column> columns;  // by their places
    // The numbers that fit nothing: which one, counted row by row, and its bytes.
    std::vector<std::pair<std::uint64_t, std::uint64_t>> listed;

    // The bytes of a record once its columns are replaced.
    std::size_t short_length() const
    {
        std::size_t n = length;
        for (const Column& c : columns)
            n = n - c.size() + c.width + (c.errors ? 1 : 0);
        return n;
    }
};

// Replaces the records at `in` by the short ones at `out`.
inline void shorten(const Table& t, const std::uint8_t* in, std::uint8_t* out)
{
    std::vector<Maker> makers;
    for (const Column& c : t.columns)
        makers.emplace_back(c.form, c.digits, *SoftDouble::from_bits(c.unit, 64));
    std::vector<std::int64_t> last;
    for (const Column& c : t.columns)
        last.push_back(c.least);
    for (std::size_t r = 0; r < t.rows; ++r, in += t.length) {
        std::size_t at = 0;
        for (std::size_t k = 0; k < t.columns.size(); ++k) {
            const Column& c = t.columns[k];
            out = std::copy(in + at, in + c.place, out);
            const std::optional<Told> told = tell(makers[k], read_number(in + c.place, c.size(), c.high_first), c.bits());
            const std::int64_t multiple = told ? told->multiple : last[k];
            write_number(out, c.width, true, static_cast<std::uint64_t>(multiple - (c.steps ? last[k] : c.least)));
            last[k] = multiple;
            out += c.width;
            if (c.errors)
                *out++ = told ? told->error : kNoError;
            at = c.place + c.size();
        }
        out = std::copy(in + at, in + t.length, out);
    }
}

// The other way, but for the listed numbers; false for what no encoder writes.
inline bool lengthen(const Table& t, const std::uint8_t* in, std::uint8_t* out)
{
    std::vector<Maker> makers;
    for (const Column& c : t.columns)
        makers.emplace_back(c.form, c.digits, *SoftDouble::from_bits(c.unit, 64));
    std::vector<std::int64_t> last(t.columns.size());
    constexpr std::int64_t kFar = std::int64_t{1} << 53;
    for (std::size_t r = 0; r < t.rows; ++r, out += t.length) {
        std::size_t at = 0;
        for (std::size_t k = 0; k < t.columns.size(); ++k) {
            const Column& c = t.columns[k];
            std::copy(in, in + (c.place - at), out + at);
            in += c.place - at;
            const std::uint64_t raw = read_number(in, c.width, true);
            in += c.width;
            const int above = 64 - 8 * static_cast<int>(c.width);
            const std::int64_t v = c.steps ? last[k] + (static_cast<std::int64_t>(raw << above) >> above) : c.least + static_cast<std::int64_t>(raw);
            if (v <= -kFar || v >= kFar)
                return false;
            last[k] = v;
            const std::uint8_t error = c.errors ? *in++ : kNoError;
            std::uint64_t bits = 0;
            if (error == kMinusZero) {
                bits = std::uint64_t{1} << (c.bits() - 1);
            } else {
                const std::optional<std::uint64_t> made = makers[k](v).bits(c.bits());
                if (!made || error > kNoError + kMostError)
                    return false;
                bits = off_by(*made, error - kNoError);
            }
            write_number(out + c.place, c.size(), c.high_first, bits);
            at = c.place + c.size();
        }
        std::copy(in, in + (t.length - at), out + at);
        in += t.length - at;
    }
    return true;
}

// The unit of which `small`, multiples of it from the smallest up, are whole
// multiples, each right to about `off`; it is no smaller than `least`.
inline std::optional<SoftDouble> common_divisor(std::span<const SoftDouble> small, const SoftDouble& off, const SoftDouble& least)
{
    SoftDouble unit = small[0], unit_off = off;
    for (std::size_t j = 1; j < small.size(); ++j) {
        // Euclid's algorithm, down to where the rounding hides what is left.
        SoftDouble a = small[j], a_off = off, b = unit, b_off = unit_off;
        while (true) {
            if (smaller(b, least) || smaller(b, b_off.scaled(2)))
                return std::nullopt;
            const std::optional<std::int64_t> q = (a / b).nearest();
            if (!q)
                return std::nullopt;
            const SoftDouble times(*q), rest = (a - times * b).size(), rest_off = a_off + times * b_off;
            if (smaller(rest, rest_off.scaled(1)))
                break;
            a = b;
            a_off = b_off;
            b = rest;
            b_off = rest_off;
        }
        // The larger number tells the unit more exactly.
        const std::optional<std::int64_t> k = (small[j] / b).nearest();
        if (!k || *k == 0)
            return std::nullopt;
        unit = small[j] / SoftDouble(*k);
        unit_off = off / SoftDouble(*k);
    }
    return unit;
}

// `unit`, fitted better to `values`, from small multiples up; none if more
// than a sixteenth of them are no multiples.
inline std::optional<SoftDouble> fitted_unit(SoftDouble unit, std::span<const SoftDouble> values)
{
    SoftDouble products, squares;
    std::size_t wrong = 0;
    for (const SoftDouble& v : values) {
        const SoftDouble in_units = v / unit;
        const std::optional<std::int64_t> k = in_units.nearest();
        if (!k)
            return std::nullopt;
        const SoftDouble whole(*k);
        if (!smaller((in_units - whole).size(), SoftDouble(1).scaled(-2))) {
            if (++wrong * 16 > values.size())
                return std::nullopt;
            continue;
        }
        products = products + v * whole;
        squares = squares + whole * whole;
        if (!squares.zero())
            unit = products / squares;
    }
    return unit.zero() ? std::nullopt : std::optional(unit);
}

// The unit of which numbers are whole multiples: `values` without their
// signs, from the smallest up, none twice, none 0. Their last places are
// rounded: they are right to about 2^-kept of their size.
inline std::optional<SoftDouble> common_unit(std::span<const SoftDouble> values, int kept)
{
    if (values.size() < 16)
        return std::nullopt;
    // A multiple must have fewer bits than the number: of random numbers,
    // few enough lie so near to multiples then. A few odd numbers may be large.
    const SoftDouble& large = values[values.size() - 1 - values.size() / 64];
    const SoftDouble least = large.scaled(-(kept >= 52 ? 44 : 18)), off = large.scaled(1 - kept);
    // What is a multiple of the unit too, but a small one, in which errors
    // stay small: the differences between neighbours.
    const auto less = [](const SoftDouble& a, const SoftDouble& b) { return smaller(a, b); };
    std::vector<SoftDouble> small;
    for (std::size_t j = 1; j < values.size(); ++j)
        if (const SoftDouble d = values[j] - values[j - 1]; !smaller(d, off.scaled(2)))
            small.push_back(d);
    if (small.empty())
        return std::nullopt;
    constexpr std::size_t kSmall = 24;
    std::sort(small.begin(), small.end(), less);
    small.resize(std::min(small.size(), kSmall));
    // How far the numbers are from the one in their middle, then the numbers themselves.
    std::vector<SoftDouble> apart;
    for (const SoftDouble& v : values)
        apart.push_back((v - values[values.size() / 2]).size());
    std::sort(apart.begin(), apart.end(), less);
    const auto unit_of = [&]() -> std::optional<SoftDouble> {
        std::optional<SoftDouble> unit = common_divisor(small, off, least);
        if (unit)
            unit = fitted_unit(*unit, apart);
        return unit ? fitted_unit(*unit, values) : unit;
    };
    if (const std::optional<SoftDouble> unit = unit_of())
        return unit;
    // Numbers may be apart by several units, all of them.
    small.insert(std::upper_bound(small.begin(), small.end(), values[0], less), values[0]);
    return unit_of();
}

// The number `by` of the smallest steps away from `v`.
inline std::optional<SoftDouble> beside(const SoftDouble& v, int by) { return SoftDouble::from_bits(off_by(*v.bits(64), by), 64); }

// How a column's numbers follow from whole ones, and how many of its samples do.
struct Found {
    Form form = Form::kProduct;
    std::uint32_t digits = 0;
    SoftDouble unit;
    std::size_t exact = 0, near = 0;  // samples that come out right, or within kMostError
};
// `samples` are the bits of numbers of `size` bits.
inline Found judge(Form form, std::uint32_t digits, const SoftDouble& unit, std::span<const std::uint64_t> samples, int size)
{
    Found f{form, digits, unit, 0, 0};
    const Maker maker(form, digits, unit);
    for (const std::uint64_t bits : samples)
        if (const std::optional<Told> t = tell(maker, bits, size)) {
            ++f.near;
            f.exact += t->error == kNoError;
        }
    return f;
}

inline std::optional<Found> find_rule(std::span<const std::uint64_t> samples, int size)
{
    std::vector<SoftDouble> values;
    for (const std::uint64_t bits : samples) {
        const std::optional<SoftDouble> v = SoftDouble::from_bits(bits, size);
        if (v && !v->zero())
            values.push_back(v->size());
    }
    const auto less = [](const SoftDouble& a, const SoftDouble& b) { return smaller(a, b); };
    std::sort(values.begin(), values.end(), less);
    values.erase(std::unique(values.begin(), values.end(), [](const SoftDouble& a, const SoftDouble& b) { return !smaller(a, b) && !smaller(b, a); }), values.end());
    const std::optional<SoftDouble> unit = common_unit(values, size == 64 ? 52 : 23);
    if (!unit || !unit->bits(64))
        return std::nullopt;
    Found best = judge(Form::kProduct, 0, *unit, samples, size);
    const auto take = [&](const Found& f) {
        if (f.exact > best.exact)
            best = f;
    };
    // Decimal numbers: a power of ten times the unit is whole, and small.
    for (std::uint32_t digits = 0; digits < kTens.size(); ++digits) {
        const SoftDouble whole = *unit * SoftDouble(kTens[digits]);
        const std::optional<std::int64_t> n = whole.nearest();
        if (!n || *n == 0 || *n > 1000)
            continue;
        if (smaller((whole - SoftDouble(*n)).size(), whole.scaled(-18))) {
            take(judge(Form::kDecimal, digits, SoftDouble(*n), samples, size));
            break;
        }
    }
    if (best.exact * 64 >= samples.size() * 63)
        return best;
    // Every number allows units between two bounds: the unit is where the most of these stretches meet.
    std::vector<std::pair<SoftDouble, int>> bounds;
    for (const std::uint64_t bits : samples) {
        const std::uint64_t plus = bits & ~(std::uint64_t{1} << (size - 1));
        const std::optional<SoftDouble> v = SoftDouble::from_bits(plus, size), next = SoftDouble::from_bits(plus + 1, size);
        const std::optional<std::int64_t> k = v && !v->zero() ? (*v / *unit).nearest() : std::nullopt;
        if (!k || *k == 0 || !next)
            continue;
        const SoftDouble half = (*next - *v).scaled(-1), whole(*k);
        // Of 64 bits, a bound has no more to show how near it is.
        bounds.push_back({(*v - (size == 64 ? half.scaled(1) : half)) / whole, 1});
        bounds.push_back({(*v + (size == 64 ? half.scaled(1) : half)) / whole, -1});
    }
    // Where one stretch ends and another begins at the same bound, the end goes first: sorting may leave no
    // choice to the standard library, as the unit is stored.
    std::sort(bounds.begin(), bounds.end(), [](const auto& a, const auto& b) {
        if (smaller(a.first, b.first) || smaller(b.first, a.first))
            return smaller(a.first, b.first);
        return a.second < b.second;
    });
    int depth = 0, most = 0;
    SoftDouble middle = *unit;
    for (std::size_t i = 0; i + 1 < bounds.size(); ++i) {
        depth += bounds[i].second;
        if (depth > most) {
            most = depth;
            middle = (bounds[i].first + bounds[i + 1].first).scaled(-1);
        }
    }
    take(judge(Form::kProduct, 0, middle, samples, size));
    if (size == 64) {
        for (int by = -2; by <= 2; ++by)
            if (const std::optional<SoftDouble> near = beside(middle, by); near && by != 0)
                take(judge(Form::kProduct, 0, *near, samples, size));
        // A unit of a whole part of a second of an angle: a degree in radians, and what programs write for it.
        constexpr std::uint64_t kDegree = 0x3F91DF46A2529D39;
        const std::span<const std::uint64_t> few = samples.first(std::min<std::size_t>(samples.size(), 512));
        for (const Form form : {Form::kDegrees, Form::kHours})
            for (std::uint32_t digits = 0; digits < 7; ++digits) {
                const SoftDouble degree = *SoftDouble::from_bits(kDegree, 64);
                const SoftDouble part = (form == Form::kHours ? degree * SoftDouble(15) : degree) / SoftDouble(3600 * kTens[digits]);
                if (!smaller((part - *unit).size(), part.scaled(-20)))
                    continue;
                Found among{form, digits, degree, 0, 0};
                for (int by = -4; by <= 4; ++by)
                    if (const Found f = judge(form, digits, *beside(degree, by), few, size); f.exact > among.exact)
                        among = f;
                take(judge(form, digits, among.unit, samples, size));
            }
    }
    if (best.near * 16 < samples.size() * 15)
        return std::nullopt;
    return best;
}

// The likeliest lengths of records in `window`, those at which bytes repeat
// the most, from the shortest up.
inline std::vector<std::size_t> likely_lengths(std::span<const std::uint8_t> window)
{
    std::array<std::uint32_t, kMaxLength + 1> same{};
    for (std::size_t length = 4; length <= kMaxLength && length * 2 < window.size(); ++length)
        for (std::size_t i = length; i < window.size(); ++i)
            same[length] += window[i] == window[i - length];
    std::vector<std::size_t> lengths(kMaxLength - 3);
    for (std::size_t k = 0; k < lengths.size(); ++k)
        lengths[k] = k + 4;
    std::stable_sort(lengths.begin(), lengths.end(), [&](std::size_t a, std::size_t b) { return same[a] > same[b]; });
    lengths.resize(3);
    for (const std::size_t length : {std::size_t{4}, std::size_t{8}, std::size_t{12}})
        if (std::find(lengths.begin(), lengths.end(), length) == lengths.end())
            lengths.push_back(length);
    std::sort(lengths.begin(), lengths.end());
    return lengths;
}

// Whether bits look like numbers with a point of one kind: hardly any out of
// the ordinary, all of about one size, not all alike.
inline bool looks_like_numbers(std::span<const std::uint64_t> bits, int size)
{
    const int kept = size == 64 ? 52 : 23, high = size == 64 ? 2047 : 255, middle = size == 64 ? 1023 : 127;
    int low = high, top = 0;
    std::size_t odd = 0, other = 0;
    for (const std::uint64_t b : bits) {
        const int e = static_cast<int>(b >> kept) & high;
        if (e == 0 && (b & ((std::uint64_t{1} << kept) - 1)) == 0)
            continue;
        if (e < middle - 60 || e > middle + 60) {
            if (++odd * 32 > bits.size())
                return false;
            continue;
        }
        low = std::min(low, e);
        top = std::max(top, e);
        if (top - low > 45)
            return false;
        other += b != bits[0];
    }
    return other * 4 > bits.size();
}

// The columns with units in the records of `length` bytes at `in`, `rows` of
// them and one more: a column may lie across the end of a record, as they are
// cut here.
inline std::vector<Column> find_columns(const std::uint8_t* in, std::size_t rows, std::size_t length)
{
    std::vector<Column> found;
    std::vector<std::uint64_t> bits(rows);
    std::vector<bool> used(length);
    for (const bool wide : {true, false})
        for (std::size_t place = 0; place < length; ++place) {
            const std::size_t size = wide ? 8 : 4;
            const auto each_byte = [&](auto what) {
                for (std::size_t k = 0; k < size; ++k)
                    what((place + k) % length);
            };
            bool there = size > length;
            each_byte([&](std::size_t k) { there = there || used[k]; });
            for (const bool high_first : {false, true}) {
                if (there)
                    continue;
                const int all = wide ? 64 : 32;
                const auto looks_so = [&](std::size_t count) {
                    for (std::size_t r = 0; r < count; ++r)
                        bits[r] = read_number(in + r * length + place, size, high_first);
                    return looks_like_numbers(std::span(bits).first(count), all);
                };
                if (!looks_so(std::min<std::size_t>(rows, 32)) || !looks_so(rows))
                    continue;
                if (const std::optional<Found> f = find_rule(bits, all)) {
                    Column c;
                    c.place = static_cast<std::uint32_t>(place);
                    c.wide = wide;
                    c.high_first = high_first;
                    c.form = f->form;
                    c.digits = f->digits;
                    c.unit = *f->unit.bits(64);
                    found.push_back(c);
                    each_byte([&](std::size_t k) { used[k] = true; });
                    there = true;
                }
            }
        }
    std::sort(found.begin(), found.end(), [](const Column& a, const Column& b) { return a.place < b.place; });
    return found;
}

// The same records cut where the column `first` starts.
inline std::vector<Column> cut_at(const std::vector<Column>& columns, std::size_t first, std::size_t length)
{
    std::vector<Column> cut(columns.begin() + static_cast<std::ptrdiff_t>(first), columns.end());
    cut.insert(cut.end(), columns.begin(), columns.begin() + static_cast<std::ptrdiff_t>(first));
    const std::size_t start = columns[first].place;
    for (Column& c : cut)
        c.place = static_cast<std::uint32_t>((c.place + length - start) % length);
    return cut;
}

inline constexpr std::size_t kWindow = std::size_t{1} << 15;

// The table that `input` holds around the bytes from `from` to `from` + the
// window, no earlier than `begin`; none without a gain.
inline std::optional<Table> find_table(std::span<const std::uint8_t> input, std::size_t begin, std::size_t from)
{
    const std::span<const std::uint8_t> window = input.subspan(from, std::min(kWindow, input.size() - from));
    std::optional<Table> best;
    std::size_t saved = 0;
    for (const std::size_t length : likely_lengths(window)) {
        const std::size_t rows = std::min<std::size_t>(window.size() / length, 1025) - 1;
        if (window.size() < 64 * length)
            continue;
        std::vector<Column> columns = find_columns(window.data(), rows, length);
        std::size_t bytes = 0;
        for (const Column& c : columns)
            bytes += c.size();
        // Several records are no better than one.
        if (bytes * 256 / length <= saved + saved / 16)
            continue;
        saved = bytes * 256 / length;
        best = Table{from + columns[0].place, 0, length, cut_at(columns, 0, length), {}};
    }
    if (!best)
        return best;
    Table& t = *best;
    // Whether most numbers of the record at `at` fit.
    const auto fits = [&](std::size_t at) {
        std::size_t good = 0;
        for (const Column& c : t.columns)
            good += tell(Maker(c.form, c.digits, *SoftDouble::from_bits(c.unit, 64)), read_number(input.data() + at + c.place, c.size(), c.high_first), c.bits()).has_value();
        return good * 2 > t.columns.size();
    };
    // The records before and after, as long as they do.
    constexpr std::size_t kMostRowsOff = 8;
    std::size_t end = t.begin;
    for (std::size_t first = t.begin, off = 0; first >= begin + t.length && off < kMostRowsOff;) {
        first -= t.length;
        off = fits(first) ? 0 : off + 1;
        if (off == 0)
            t.begin = first;
    }
    // Records cut where another column starts may begin earlier.
    const std::vector<Column> columns = t.columns;
    const std::size_t cut = t.begin;
    for (std::size_t k = 1; k < columns.size(); ++k) {
        const std::size_t earlier = t.length - columns[k].place;
        if (cut < begin + earlier || cut - earlier >= t.begin)
            continue;
        std::vector<Column> others = cut_at(columns, k, t.length);
        std::swap(t.columns, others);
        if (fits(cut - earlier)) {
            end = end - (t.begin - (cut - earlier)) % t.length;
            t.begin = cut - earlier;
        } else {
            std::swap(t.columns, others);
        }
    }
    std::size_t last = end;
    for (std::size_t off = 0; input.size() - end >= t.length && off < kMostRowsOff;) {
        const bool good = fits(end);
        end += t.length;
        if (good) {
            last = end;
            off = 0;
        } else {
            ++off;
        }
    }
    t.rows = (last - t.begin) / t.length;
    if (t.rows < kLeastRows)
        return std::nullopt;

    // The unit, from numbers all over the table; then what its multiples take.
    std::size_t in_columns = 0;
    for (const Column& c : t.columns)
        in_columns += c.size();
    const bool array = in_columns == t.length;
    for (std::size_t k = 0; k < t.columns.size(); ++k) {
        Column& c = t.columns[k];
        const std::uint8_t* const data = input.data() + t.begin + c.place;
        constexpr std::size_t kSamples = std::size_t{1} << 15;
        const std::size_t step = std::max<std::size_t>(t.rows / kSamples, 1);
        std::vector<std::uint64_t> samples;
        for (std::size_t r = 0; r < t.rows; r += step)
            samples.push_back(read_number(data + r * t.length, c.size(), c.high_first));
        if (const std::optional<Found> f = find_rule(samples, c.bits())) {
            c.form = f->form;
            c.digits = f->digits;
            c.unit = *f->unit.bits(64);
        }
        const Maker maker(c.form, c.digits, *SoftDouble::from_bits(c.unit, 64));
        std::int64_t low = 0, high = 0, before = 0, fall = 0, rise = 0;
        std::uint64_t plain = 0, by_steps = 0;  // bits of the numbers, one way and the other
        std::size_t errors = 0, told_rows = 0;
        for (std::size_t r = 0; r < t.rows; ++r) {
            const std::uint64_t bits = read_number(data + r * t.length, c.size(), c.high_first);
            const std::optional<Told> told = tell(maker, bits, c.bits());
            if (!told) {
                t.listed.push_back({r * t.columns.size() + k, bits});
                continue;
            }
            const std::int64_t v = told->multiple, by = v - before;
            errors += told->error != kNoError;
            low = told_rows == 0 ? v : std::min(low, v);
            high = told_rows == 0 ? v : std::max(high, v);
            ++told_rows;
            fall = std::min(fall, by);
            rise = std::max(rise, by);
            by_steps += static_cast<std::uint64_t>(std::bit_width(static_cast<std::uint64_t>(std::abs(by))));
            plain += static_cast<std::uint64_t>(std::bit_width(static_cast<std::uint64_t>(std::abs(v))));
            before = v;
        }
        // Differences from the number above must be far smaller to say more than
        // that number does beside a column of whole ones.
        // Arrays without other columns stay whole numbers, for the sample coder.
        c.steps = by_steps + 8 * t.rows < plain && !array;
        c.least = c.steps ? 0 : low;
        const std::uint64_t range = c.steps ? static_cast<std::uint64_t>(std::max(rise, -(fall + 1))) * 2 + 1 : static_cast<std::uint64_t>(high - low);
        c.width = std::max<std::uint32_t>((static_cast<std::uint32_t>(std::bit_width(range)) + 7) / 8, 1);
        // A few are listed instead: a byte in every record takes its time.
        c.errors = errors * 1024 > t.rows;
        if (!c.errors && errors != 0)
            for (std::size_t r = 0; r < t.rows; ++r) {
                const std::uint64_t bits = read_number(data + r * t.length, c.size(), c.high_first);
                if (const std::optional<Told> told = tell(maker, bits, c.bits()); told && told->error != kNoError)
                    t.listed.push_back({r * t.columns.size() + k, bits});
            }
    }
    std::sort(t.listed.begin(), t.listed.end());
    if (t.listed.size() * 16 > t.rows * t.columns.size() || t.short_length() > t.length)
        return std::nullopt;

    // Shorter to a simple model too, by a sixteenth at least, the listed numbers counted.
    Table part = t;
    part.rows = std::min<std::size_t>(t.rows, (std::size_t{1} << 18) / t.length);
    part.begin = t.begin + (t.rows - part.rows) / 2 * t.length;
    std::vector<std::uint8_t> brief(part.rows * part.short_length());
    shorten(part, input.data() + part.begin, brief.data());
    const std::span<const std::uint8_t> as_it_was = input.subspan(part.begin, part.rows * part.length), now = brief;
    const auto cost = [](std::span<const std::uint8_t> data, std::size_t length) {
        const RecordLayout layout{length > 1 ? LayoutKind::kFixed : LayoutKind::kNone, static_cast<std::uint32_t>(length), 0};
        const record_detail::LayoutCost c = record_detail::cost_of(layout, std::span(&data, 1));
        return std::min(c.by_column, c.by_above);
    };
    const std::uint64_t listed = std::uint64_t{t.listed.size()} * 72 * part.rows / t.rows << 16;
    if ((cost(now, part.short_length()) + listed) * 16 > cost(as_it_was, part.length) * 15)
        return std::nullopt;
    return best;
}

inline std::vector<Table> find_tables(std::span<const std::uint8_t> input)
{
    // A window in every 128 KiB, off its start: headers stand there.
    constexpr std::size_t kEvery = std::size_t{1} << 17;
    std::vector<Table> tables;
    std::size_t begin = 0;
    for (std::size_t at = 0; at < input.size(); at += kEvery) {
        const std::size_t from = std::max(begin, at + std::min(kEvery, input.size() - at) / 4);
        if (from >= at + kEvery)
            continue;
        if (std::optional<Table> t = find_table(input, begin, from)) {
            begin = t->begin + t->rows * t->length;
            tables.push_back(std::move(*t));
        }
    }
    return tables;
}

// --- Lists in rows ---

// A list: numbers of 32 bits, `place` bytes after what the rows start after,
// that lie on a line: the n-th is (first + n * step) >> 32, give or take
// kMostOff.
struct List {
    std::uint32_t place = 0;
    bool high_first = false;
    std::uint64_t first = 0, step = 0;
    std::vector<std::uint8_t> code;

    std::uint64_t at(std::uint64_t n) const { return (first + n * step) >> 32; }
};
inline constexpr std::int64_t kMostOff = 3;
inline constexpr std::size_t kListBytes = 4;
inline constexpr std::uint32_t kMostPlace = 64;

struct Rows {
    std::uint32_t marker = 0;  // two bytes, the last lowest
    std::uint64_t count = 0;   // of the rows whose numbers are taken out
    std::vector<std::uint64_t> others;  // starts that are none, counted among all from 0
    std::vector<List> lists;   // by their places, none across another
};

// Numbers below a bound that changes from one to the next, all alike likely.
class EvenEncoder {
public:
    explicit EvenEncoder(std::vector<std::uint8_t>& out) : out_(out) {}
    void encode(std::uint32_t v, std::uint32_t bound)
    {
        range_ /= bound;
        const std::uint64_t add = range_ * v;
        low_ += add;
        if (low_ < add)  // a carry into the bytes already written
            for (std::size_t k = out_.size(); k-- > 0 && ++out_[k] == 0;) {
            }
        while (range_ >> 56 == 0) {
            out_.push_back(static_cast<std::uint8_t>(low_ >> 56));
            low_ <<= 8;
            range_ <<= 8;
        }
    }
    void finish()
    {
        for (int k = 0; k < 8; ++k, low_ <<= 8)
            out_.push_back(static_cast<std::uint8_t>(low_ >> 56));
    }

private:
    std::vector<std::uint8_t>& out_;
    std::uint64_t low_ = 0, range_ = ~std::uint64_t{0};
};
class EvenDecoder {
public:
    explicit EvenDecoder(std::span<const std::uint8_t> in) : in_(in)
    {
        for (int k = 0; k < 8; ++k)
            code_ = code_ << 8 | next();
    }
    std::uint32_t decode(std::uint32_t bound)
    {
        range_ /= bound;
        const std::uint64_t v = std::min<std::uint64_t>(code_ / range_, bound - 1);
        code_ -= v * range_;
        while (range_ >> 56 == 0) {
            code_ = code_ << 8 | next();
            range_ <<= 8;
        }
        return static_cast<std::uint32_t>(v);
    }

private:
    std::uint64_t next() { return at_ < in_.size() ? in_[at_++] : 0u; }
    std::span<const std::uint8_t> in_;
    std::size_t at_ = 0;
    std::uint64_t code_ = 0, range_ = ~std::uint64_t{0};
};

// The numbers from 0 up that are still there: which place one has among them.
class Left {
public:
    explicit Left(std::size_t count) : leaves_(std::bit_ceil(count)), counts_(2 * leaves_)
    {
        std::fill_n(counts_.begin() + static_cast<std::ptrdiff_t>(leaves_), count, 1u);
        for (std::size_t k = leaves_; k-- > 1;)
            counts_[k] = counts_[2 * k] + counts_[2 * k + 1];
    }
    // Takes out number `v` and returns its place.
    std::uint32_t take(std::size_t v)
    {
        std::uint32_t before = 0;
        std::size_t k = v + leaves_;
        for (; k > 1; k /= 2) {
            --counts_[k];
            before += (k & 1) != 0 ? counts_[k - 1] : 0;
        }
        return before;
    }
    // Takes out the number at `place` and returns it.
    std::size_t take_at(std::uint32_t place)
    {
        std::size_t k = 1;
        while (k < leaves_) {
            k *= 2;
            if (place >= counts_[k])
                place -= counts_[k++];
            --counts_[k];
        }
        return k - leaves_;
    }

private:
    std::size_t leaves_;
    std::vector<std::uint32_t> counts_;
};

// Codes which numbers a list holds: the places on the line that are left out,
// and how far each number is off it.
template <bool kDecode> class ListedNumbers {
public:
    ListedNumbers(std::vector<std::uint8_t>* out, std::span<const std::uint8_t> in) : port_(out, in) {}
    // `skipped` places since the number before, then this one, `off` the line.
    void code(std::uint64_t& skipped, int& off)
    {
        const std::size_t before = std::min<std::size_t>(last_skipped_, 2);
        int width = 0;
        const int bits = kDecode ? 0 : std::bit_width(skipped + 1) - 1;
        while (width < 32 && bit(widths_[before][static_cast<std::size_t>(std::min(width, 15))], width < bits))
            ++width;
        std::uint64_t v = 1;
        for (int k = width; k-- > 0;)
            v = v << 1 | static_cast<std::uint64_t>(bit(digits_[static_cast<std::size_t>(std::min(k, 15))], static_cast<int>(kDecode ? 0 : (skipped + 1) >> k & 1)));
        skipped = v - 1;
        last_skipped_ = skipped;
        int size = 0;
        while (size < kMostOff && bit(sizes_[last_off_ != 0][static_cast<std::size_t>(size)], size < std::abs(off)))
            ++size;
        const bool minus = size != 0 && bit(sign_, off < 0) != 0;
        off = minus ? -size : size;
        last_off_ = off;
    }
    void finish() { port_.finish(); }

private:
    // A chance out of 65536 that learns.
    struct Chance {
        std::int32_t p = 32768;
    };
    int bit(Chance& c, int b)
    {
        b = port_.code(b, std::clamp(c.p, 16, 65520));
        c.p += ((b != 0 ? 65536 : 0) - c.p) / 64;
        return b;
    }
    field_detail::CodePort<kDecode> port_;
    std::array<std::array<Chance, 16>, 3> widths_{};
    std::array<Chance, 16> digits_{};
    std::array<std::array<Chance, 4>, 2> sizes_{};
    Chance sign_;
    std::uint64_t last_skipped_ = 0;
    int last_off_ = 0;
};

// The starts of rows in `data`: calls `row` with the place after each marker,
// which returns how many bytes from there belong to it.
template <class Row> void each_start(std::span<const std::uint8_t> data, std::uint32_t marker, Row row)
{
    const auto first = static_cast<std::uint8_t>(marker >> 8), second = static_cast<std::uint8_t>(marker);
    for (std::size_t i = 1; i < data.size();) {
        if (data[i] == second && data[i - 1] == first)
            i += std::max<std::size_t>(row(i + 1), 1);
        else
            ++i;
    }
}

// The line on which `values`, sorted, lie; none if few do.
inline std::optional<List> find_line(std::span<const std::uint32_t> values)
{
    std::vector<std::uint32_t> apart(values.size() - 1);
    for (std::size_t i = 1; i < values.size(); ++i)
        apart[i - 1] = values[i] - values[i - 1];
    const auto middle = apart.begin() + static_cast<std::ptrdiff_t>(apart.size() / 2);
    std::nth_element(apart.begin(), middle, apart.end());
    const std::uint32_t usual = *middle;
    if (usual == 0)
        return std::nullopt;
    std::uint64_t sum = 0, count = 0;
    const std::uint32_t room = std::min(std::max(usual / 64, 2u), usual);
    for (const std::uint32_t d : apart)
        if (d >= usual - room && d <= usual + room) {
            sum += d;
            ++count;
        }
    if (count * 4 < values.size() * 3)
        return std::nullopt;
    // Every number's place on the line, from that of the one before; the step
    // from the means of the lowest and the highest quarter.
    const std::uint64_t step = (sum << 24) / count << 8;
    std::vector<std::pair<std::uint32_t, std::uint32_t>> placed{{values[0], 0}};
    for (const std::uint32_t v : values.subspan(1)) {
        const std::uint64_t by = std::uint64_t{v - placed.back().first} << 32, steps = (by + step / 2) / step;
        const std::uint64_t off = by > steps * step ? by - steps * step : steps * step - by;
        if (steps != 0 && off <= std::uint64_t{kMostOff} << 32 && placed.back().second + steps < values.size() * 4)
            placed.push_back({v, placed.back().second + static_cast<std::uint32_t>(steps)});
    }
    if (placed.size() * 16 < values.size() * 15)
        return std::nullopt;
    const std::size_t quarter = placed.size() / 4;
    std::uint64_t low_value = 0, low_place = 0, high_value = 0, high_place = 0;
    for (std::size_t k = 0; k < quarter; ++k) {
        low_value += placed[k].first;
        low_place += placed[k].second;
        high_value += placed[placed.size() - 1 - k].first;
        high_place += placed[placed.size() - 1 - k].second;
    }
    const auto exact = [](std::uint64_t v) { return SoftDouble(static_cast<std::int64_t>(v)); };
    const std::optional<std::int64_t> fitted = (exact(high_value - low_value) / exact(high_place - low_place)).scaled(20).nearest();
    // Fractions of the step below 2^-20 matter: the quotient again, for what is left.
    if (!fitted || *fitted <= 0 || *fitted >> 52 != 0)
        return std::nullopt;
    const SoftDouble rest = exact(high_value - low_value) / exact(high_place - low_place) - SoftDouble(*fitted).scaled(-20);
    const std::optional<std::int64_t> below = rest.scaled(32).nearest();
    if (!below)
        return std::nullopt;
    List l;
    l.step = (static_cast<std::uint64_t>(*fitted) << 12) + static_cast<std::uint64_t>(*below);
    // The first number: where most of the stretches that each number allows meet.
    std::vector<std::pair<std::int64_t, int>> bounds;
    for (const auto& [v, n] : placed) {
        const auto low = static_cast<std::int64_t>((std::uint64_t{v} << 32) - n * l.step - (std::uint64_t{placed[0].first} << 32));
        bounds.push_back({low, 1});
        bounds.push_back({low + (std::int64_t{1} << 32), -1});
    }
    std::sort(bounds.begin(), bounds.end());
    int depth = 0, most = 0;
    for (std::size_t i = 0; i + 1 < bounds.size(); ++i) {
        depth += bounds[i].second;
        if (depth > most) {
            most = depth;
            const std::uint64_t base = std::uint64_t{placed[0].first} << 32, by = static_cast<std::uint64_t>(bounds[i].first + (bounds[i + 1].first - bounds[i].first) / 2);
            l.first = static_cast<std::int64_t>(by) < 0 && base < 0 - by ? 0 : base + by;
        }
    }
    return l;
}

// The place of `v` on a list's line, below `most`, if it is no farther off it than kMostOff.
inline std::optional<std::uint32_t> place_on(const List& l, std::uint32_t v, std::uint64_t most)
{
    const std::uint64_t whole = std::uint64_t{v} << 32, n = whole > l.first ? (whole - l.first) / l.step : 0;
    // The nearest of the places around.
    std::optional<std::uint32_t> best;
    std::int64_t off = kMostOff + 1;
    for (std::uint64_t k = n >= 4 ? n - 4 : 0; k <= n + 4 && k < most; ++k) {
        const std::int64_t d = std::abs(static_cast<std::int64_t>(l.at(k)) - static_cast<std::int64_t>(v));
        if (d < off) {
            off = d;
            best = static_cast<std::uint32_t>(k);
        }
    }
    return best;
}

// About the bits that a simple model takes for the numbers of `values`, in
// the order of the rows: every byte after the one before it, or below the one above.
inline std::uint64_t plain_bits(std::span<const std::uint32_t> values)
{
    std::vector<std::uint8_t> bytes(values.size() * 4);
    for (std::size_t i = 0; i < values.size(); ++i)
        write_number(&bytes[4 * i], 4, true, values[i]);
    const std::span<const std::uint8_t> all = bytes;
    const record_detail::LayoutCost c = record_detail::cost_of({LayoutKind::kFixed, 4, 0}, std::span(&all, 1));
    return std::min(c.by_column, c.by_above) >> 16;
}

// The code of a list (read_list): `held` gives, for every place on its line,
// 0 where no number lies, else 1 + kMostOff + how far off the line the number
// there is; `places` the place of every number, in their order. The places
// that are held, and how far off, come first, then the order.
inline std::vector<std::uint8_t> list_code(std::span<const std::uint8_t> held, std::span<const std::uint32_t> places)
{
    std::vector<std::uint8_t> numbers, order, code;
    ListedNumbers<false> listed(&numbers, {});
    std::vector<std::uint32_t> rank(held.size());
    std::uint32_t next = 0;
    std::uint64_t skipped = 0;
    for (std::size_t n = 0; n < held.size(); ++n) {
        if (held[n] == 0) {
            ++skipped;
            continue;
        }
        rank[n] = next++;
        int off = held[n] - 1 - static_cast<int>(kMostOff);
        listed.code(skipped, off);
        skipped = 0;
    }
    listed.finish();
    EvenEncoder even(order);
    Left left(places.size());
    for (std::size_t r = 0; r < places.size(); ++r)
        even.encode(left.take(rank[places[r]]), static_cast<std::uint32_t>(places.size() - r));
    even.finish();
    write_varint(code, numbers.size());
    code.insert(code.end(), numbers.begin(), numbers.end());
    code.insert(code.end(), order.begin(), order.end());
    return code;
}

// The lists in the rows of `input` that start after one of `markers`, taken
// out; none without a gain. `rest` receives what is left,
// and `taken` the places in `input` of what was taken out.
inline std::optional<Rows> take_lists(std::span<const std::uint8_t> input, std::span<const std::uint32_t> markers, std::vector<std::uint8_t>& rest, std::vector<std::size_t>& taken)
{
    for (const std::uint32_t marker : markers) {
        std::vector<std::size_t> starts;
        each_start(input, marker, [&](std::size_t at) {
            if (input.size() - at >= kMostPlace + kListBytes)
                starts.push_back(at);
            return std::size_t{1};
        });
        if (starts.size() < kLeastRows || starts.size() >> 27 != 0)
            continue;
        Rows rows;
        rows.marker = marker;
        std::vector<std::uint32_t> values(starts.size()), sorted;
        for (std::uint32_t place = 0; place < kMostPlace;) {
            bool found = false;
            for (const bool high_first : {false, true}) {
                if (found)
                    continue;
                const auto value = [&](std::size_t k) { return static_cast<std::uint32_t>(read_number(&input[starts[k] + place], kListBytes, high_first)); };
                // Hardly any twice, in some rows and then in all.
                const auto differ = [&](std::size_t count) {
                    sorted.resize(count);
                    for (std::size_t k = 0; k < count; ++k)
                        sorted[k] = value(k);
                    std::sort(sorted.begin(), sorted.end());
                    std::size_t twice = 0;
                    for (std::size_t k = 1; k < count; ++k)
                        twice += sorted[k] == sorted[k - 1];
                    return twice * 64 < count;
                };
                if (!differ(std::min<std::size_t>(starts.size(), 512)) || !differ(starts.size()))
                    continue;
                std::optional<List> l = find_line(sorted);
                if (!l)
                    continue;
                l->place = place;
                l->high_first = high_first;
                // The order costs the binary logarithm of 1 * 2 * 3 ... numbers.
                std::uint64_t order = 0;
                for (std::size_t k = 1; k <= starts.size(); ++k) {
                    values[k - 1] = value(k - 1);
                    order += sample_detail::log2_16(static_cast<std::uint32_t>(k));
                }
                if ((order >> 16) * 16 > plain_bits(values) * 15)
                    continue;
                rows.lists.push_back(std::move(*l));
                found = true;
            }
            place += static_cast<std::uint32_t>(found ? kListBytes : 1);
        }
        if (rows.lists.empty())
            continue;

        // The rows whose numbers all lie on the lines, no two at one place.
        const std::uint64_t most = std::uint64_t{starts.size()} * 5;
        const std::size_t end = rows.lists.back().place + kListBytes;
        std::vector<std::vector<std::uint32_t>> places(rows.lists.size());  // by row
        std::vector<std::vector<std::uint8_t>> held(rows.lists.size(), std::vector<std::uint8_t>(static_cast<std::size_t>(most)));  // 1 + kMostOff + how far off the number at a place is
        std::uint64_t seen = 0;
        std::size_t copied = 0;
        rest.clear();
        taken.clear();
        each_start(input, marker, [&](std::size_t at) {
            const std::uint64_t number = seen++;
            std::array<std::pair<std::uint32_t, std::uint8_t>, kMostPlace / kListBytes + 1> on;
            bool fits = input.size() - at >= end;
            for (std::size_t k = 0; fits && k < rows.lists.size(); ++k) {
                const List& l = rows.lists[k];
                const auto v = static_cast<std::uint32_t>(read_number(&input[at + l.place], kListBytes, l.high_first));
                const std::optional<std::uint32_t> n = place_on(l, v, most);
                fits = n && held[k][*n] == 0;
                if (fits)
                    on[k] = {*n, static_cast<std::uint8_t>(1 + kMostOff + static_cast<std::int64_t>(v) - static_cast<std::int64_t>(l.at(*n)))};
            }
            if (!fits) {
                rows.others.push_back(number);
                return std::size_t{1};
            }
            for (std::size_t k = 0; k < rows.lists.size(); ++k) {
                held[k][on[k].first] = on[k].second;
                places[k].push_back(on[k].first);
                rest.insert(rest.end(), input.begin() + static_cast<std::ptrdiff_t>(copied), input.begin() + static_cast<std::ptrdiff_t>(at + rows.lists[k].place));
                taken.push_back(at + rows.lists[k].place);
                copied = taken.back() + kListBytes;
            }
            return end + 1;
        });
        rest.insert(rest.end(), input.begin() + static_cast<std::ptrdiff_t>(copied), input.end());
        rows.count = places[0].size();
        if (rows.count < kLeastRows || rows.others.size() * 16 > rows.count)
            continue;
        for (std::size_t k = 0; k < rows.lists.size(); ++k)
            rows.lists[k].code = list_code(held[k], places[k]);
        return rows;
    }
    return std::nullopt;
}

// The numbers of a list by row; false for what no encoder writes.
inline bool read_list(const List& l, std::uint64_t count, std::span<const std::uint8_t> code, std::vector<std::uint32_t>& numbers)
{
    std::size_t at = 0;
    std::uint64_t size = 0;
    if (!read_varint(code, at, size) || size > code.size() - at)
        return false;
    std::vector<std::uint32_t> sorted(static_cast<std::size_t>(count));
    ListedNumbers<true> listed(nullptr, code.subspan(at, static_cast<std::size_t>(size)));
    std::uint64_t place = 0;
    for (std::uint32_t& v : sorted) {
        std::uint64_t skipped = 0;
        int off = 0;
        listed.code(skipped, off);
        place += skipped;
        if (place > count * 8)
            return false;
        const std::int64_t made = static_cast<std::int64_t>(l.at(place)) + off;
        if (made < 0 || made >> 32 != 0)
            return false;
        v = static_cast<std::uint32_t>(made);
        ++place;
    }
    EvenDecoder even(code.subspan(at + static_cast<std::size_t>(size)));
    Left left(sorted.size());
    numbers.resize(sorted.size());
    for (std::size_t r = 0; r < numbers.size(); ++r)
        numbers[r] = sorted[left.take_at(even.decode(static_cast<std::uint32_t>(numbers.size() - r)))];
    return true;
}

// Puts the numbers of lists back into the rows of `rest`; false where they do not fit `output`.
inline bool put_lists(const Rows& rows, const std::vector<std::vector<std::uint32_t>>& numbers, std::span<const std::uint8_t> rest, std::span<std::uint8_t> output)
{
    const auto first = static_cast<std::uint8_t>(rows.marker >> 8), second = static_cast<std::uint8_t>(rows.marker);
    if (rest.size() + rows.count * rows.lists.size() * kListBytes != output.size())
        return false;
    std::size_t in = 0, out = 0, other = 0;
    std::uint64_t row = 0, seen = 0;
    const auto copy = [&](std::size_t bytes) {
        if (bytes > rest.size() - in || bytes > output.size() - out)
            return false;
        std::copy_n(rest.begin() + static_cast<std::ptrdiff_t>(in), bytes, output.begin() + static_cast<std::ptrdiff_t>(out));
        in += bytes;
        out += bytes;
        return true;
    };
    // As each_start goes: `next` is what the place after a start must pass.
    for (std::size_t next = 1;;) {
        if (out > next && output[out - 1] == second && output[out - 2] == first) {
            if (other < rows.others.size() && rows.others[other] == seen) {
                ++other;
            } else {
                if (row == rows.count)
                    return false;
                std::size_t place = 0;
                for (std::size_t k = 0; k < rows.lists.size(); ++k) {
                    if (!copy(rows.lists[k].place - place) || output.size() - out < kListBytes)
                        return false;
                    write_number(&output[out], kListBytes, rows.lists[k].high_first, numbers[k][static_cast<std::size_t>(row)]);
                    out += kListBytes;
                    place = rows.lists[k].place + kListBytes;
                }
                ++row;
            }
            ++seen;
            next = out;
        }
        if (in == rest.size())
            return out == output.size() && row == rows.count && other == rows.others.size();
        if (!copy(1))
            return false;
    }
}

}  // namespace rule_detail

// An input without what a rule tells, and how to put it back.
struct RuleTransform {
    std::vector<rule_detail::Table> tables;
    std::optional<rule_detail::Rows> rows;
    std::uint64_t numbers = 0;  // that are made or put back
    std::vector<std::uint8_t> rest;
    std::vector<std::uint64_t> member_starts;  // those of the input, in the rest
};

// The rules in `input`; `markers` are pairs of bytes after which its rows may
// start. Nothing is found where `numbers` is 0.
inline RuleTransform take_rules(std::span<const std::uint8_t> input, std::span<const std::uint32_t> markers, std::span<const std::uint64_t> member_starts)
{
    using namespace rule_detail;
    RuleTransform t;
    t.member_starts.assign(member_starts.begin(), member_starts.end());
    t.tables = find_tables(input);
    std::vector<std::uint8_t> brief;
    if (!t.tables.empty()) {
        std::size_t at = 0;
        auto start = t.member_starts.begin();
        for (const Table& table : t.tables) {
            const std::size_t end = table.begin + table.rows * table.length;
            for (; start != t.member_starts.end() && *start < end; ++start)
                *start = brief.size() + (*start <= table.begin ? static_cast<std::size_t>(*start) - at
                                                               : table.begin - at + (static_cast<std::size_t>(*start) - table.begin) / table.length * table.short_length());
            brief.insert(brief.end(), input.begin() + static_cast<std::ptrdiff_t>(at), input.begin() + static_cast<std::ptrdiff_t>(table.begin));
            const std::size_t now = brief.size();
            brief.resize(now + table.rows * table.short_length());
            shorten(table, input.data() + table.begin, brief.data() + now);
            at = end;
            t.numbers += table.rows * table.columns.size();
        }
        for (; start != t.member_starts.end(); ++start)
            *start = brief.size() + static_cast<std::size_t>(*start) - at;
        brief.insert(brief.end(), input.begin() + static_cast<std::ptrdiff_t>(at), input.end());
    }
    std::vector<std::size_t> taken;
    t.rows = take_lists(t.tables.empty() ? input : std::span<const std::uint8_t>(brief), markers, t.rest, taken);
    if (t.rows) {
        for (std::uint64_t& start : t.member_starts)
            start -= static_cast<std::uint64_t>(std::lower_bound(taken.begin(), taken.end(), start) - taken.begin()) * kListBytes;
        t.numbers += taken.size();
    } else {
        t.rest = std::move(brief);
    }
    return t;
}

// The table of a region of kind kRules.
inline void write_rule_table(std::vector<std::uint8_t>& out, const RuleTransform& t)
{
    using namespace rule_detail;
    const auto eight = [&](std::uint64_t v) {
        for (int k = 0; k < 8; ++k)
            out.push_back(static_cast<std::uint8_t>(v >> (8 * k)));
    };
    write_varint(out, t.tables.size());
    std::size_t end = 0;
    for (const Table& table : t.tables) {
        write_varint(out, table.begin - end);
        write_varint(out, table.rows);
        write_varint(out, table.length);
        write_varint(out, table.columns.size());
        for (const Column& c : table.columns) {
            out.push_back(static_cast<std::uint8_t>(c.place));
            out.push_back(static_cast<std::uint8_t>(static_cast<int>(c.form) | (c.wide ? 16 : 0) | (c.high_first ? 32 : 0) | (c.steps ? 64 : 0) | (c.errors ? 128 : 0)));
            out.push_back(static_cast<std::uint8_t>(c.digits));
            out.push_back(static_cast<std::uint8_t>(c.width));
            eight(c.unit);
            write_varint(out, static_cast<std::uint64_t>(c.least) << 1 ^ static_cast<std::uint64_t>(c.least >> 63));
        }
        write_varint(out, table.listed.size());
        std::uint64_t next = 0;
        for (const auto& [number, bits] : table.listed) {
            write_varint(out, number - next);
            for (std::size_t k = 0; k < table.columns[static_cast<std::size_t>(number % table.columns.size())].size(); ++k)
                out.push_back(static_cast<std::uint8_t>(bits >> (8 * k)));
            next = number + 1;
        }
        end = table.begin + table.rows * table.length;
    }
    out.push_back(static_cast<std::uint8_t>(t.rows ? t.rows->lists.size() : 0));
    if (!t.rows)
        return;
    out.push_back(static_cast<std::uint8_t>(t.rows->marker >> 8));
    out.push_back(static_cast<std::uint8_t>(t.rows->marker));
    write_varint(out, t.rows->count);
    write_varint(out, t.rows->others.size());
    std::uint64_t next = 0;
    for (const std::uint64_t n : t.rows->others) {
        write_varint(out, n - next);
        next = n + 1;
    }
    for (const List& l : t.rows->lists) {
        out.push_back(static_cast<std::uint8_t>(l.place | (l.high_first ? 128u : 0u)));
        eight(l.first);
        eight(l.step);
        write_varint(out, l.code.size());
        out.insert(out.end(), l.code.begin(), l.code.end());
    }
}

struct RuleTable {
    std::vector<rule_detail::Table> tables;
    rule_detail::Rows rows;  // without lists, there are none
    std::vector<std::span<const std::uint8_t>> codes;  // of the lists
    std::uint64_t numbers = 0;
    std::uint64_t brief_size = 0, rest_size = 0;  // of the input with short records, and without the lists too
};

// Reads that table at `at`, for an input of `output_size` bytes; false for what no encoder writes.
inline bool read_rule_table(std::span<const std::uint8_t> packed, std::size_t& at, std::uint64_t output_size, RuleTable& t)
{
    using namespace rule_detail;
    const auto eight = [&](std::uint64_t& v) {
        if (packed.size() - at < 8)
            return false;
        v = read_number(&packed[at], 8, false);
        at += 8;
        return true;
    };
    std::uint64_t count = 0, end = 0;
    if (!read_varint(packed, at, count) || count > output_size / kLeastRows)
        return false;
    t.brief_size = output_size;
    for (std::uint64_t n = 0; n < count; ++n) {
        std::uint64_t gap = 0, rows = 0, length = 0, columns = 0, listed = 0;
        if (!read_varint(packed, at, gap) || gap > output_size - end || !read_varint(packed, at, rows) || !read_varint(packed, at, length) || !read_varint(packed, at, columns))
            return false;
        if (length < 4 || length > kMaxLength || rows == 0 || rows > (output_size - end - gap) / length || columns == 0 || columns > length / 4)
            return false;
        Table table{static_cast<std::size_t>(end + gap), static_cast<std::size_t>(rows), static_cast<std::size_t>(length), {}, {}};
        std::size_t next = 0;
        for (std::uint64_t k = 0; k < columns; ++k) {
            if (packed.size() - at < 4)
                return false;
            Column c;
            const std::uint8_t flags = packed[at + 1];
            c.place = packed[at];
            c.wide = (flags & 16) != 0;
            c.high_first = (flags & 32) != 0;
            c.steps = (flags & 64) != 0;
            c.errors = (flags & 128) != 0;
            c.form = static_cast<Form>(flags & 15);
            c.digits = packed[at + 2];
            c.width = packed[at + 3];
            at += 4;
            std::uint64_t least = 0;
            if ((flags & 15) >= kForms || c.digits >= kTens.size() || c.width == 0 || c.width > 7 || c.place < next || c.place + c.size() > length || !eight(c.unit) || !read_varint(packed, at, least))
                return false;
            const std::optional<SoftDouble> unit = SoftDouble::from_bits(c.unit, 64);
            c.least = static_cast<std::int64_t>(least >> 1 ^ (0 - (least & 1)));
            if (!unit || unit->zero() || (c.steps && c.least != 0) || std::abs(c.least >> 1) >= std::int64_t{1} << 52)
                return false;
            next = c.place + c.size();
            table.columns.push_back(c);
        }
        if (!read_varint(packed, at, listed) || listed > (packed.size() - at) / 5)
            return false;
        std::uint64_t number = 0;
        for (std::uint64_t k = 0; k < listed; ++k, ++number) {
            std::uint64_t by = 0;
            if (!read_varint(packed, at, by) || by >= rows * columns || (number += by) >= rows * columns)
                return false;
            const std::size_t size = table.columns[static_cast<std::size_t>(number % columns)].size();
            if (packed.size() - at < size)
                return false;
            table.listed.push_back({number, read_number(&packed[at], size, false)});
            at += size;
        }
        if (table.short_length() > length)
            return false;
        end += gap + rows * length;
        t.brief_size = t.brief_size - rows * length + rows * table.short_length();
        t.numbers += rows * columns;
        t.tables.push_back(std::move(table));
    }
    t.rest_size = t.brief_size;
    if (at >= packed.size())
        return false;
    const std::size_t lists = packed[at++];
    if (lists == 0)
        return count != 0;
    std::uint64_t others = 0, start = 0;
    if (lists > kMostPlace / kListBytes || packed.size() - at < 2)
        return false;
    t.rows.marker = static_cast<std::uint32_t>(packed[at] << 8 | packed[at + 1]);
    at += 2;
    if (!read_varint(packed, at, t.rows.count) || t.rows.count == 0 || t.rows.count >> 27 != 0 || t.rows.count * lists * kListBytes > t.brief_size || !read_varint(packed, at, others) ||
        others > packed.size() - at)
        return false;
    for (std::uint64_t k = 0; k < others; ++k, ++start) {
        std::uint64_t by = 0;
        if (!read_varint(packed, at, by) || by > output_size || (start += by) > output_size)
            return false;
        t.rows.others.push_back(start);
    }
    std::uint32_t next = 0;
    for (std::size_t k = 0; k < lists; ++k) {
        if (at >= packed.size())
            return false;
        List l;
        l.place = packed[at] & 127;
        l.high_first = (packed[at++] & 128) != 0;
        std::uint64_t size = 0;
        if (l.place < next || l.place >= kMostPlace || !eight(l.first) || !eight(l.step) || l.step >> 32 == 0 || !read_varint(packed, at, size) || size > packed.size() - at)
            return false;
        next = l.place + kListBytes;
        t.codes.push_back(packed.subspan(at, static_cast<std::size_t>(size)));
        at += static_cast<std::size_t>(size);
        t.rows.lists.push_back(std::move(l));
    }
    t.numbers += t.rows.count * lists;
    t.rest_size -= t.rows.count * lists * kListBytes;
    return true;
}

// The numbers of the lists of `t`, by list and row; false for damaged ones.
inline bool decode_lists(const RuleTable& t, std::vector<std::vector<std::uint32_t>>& numbers)
{
    numbers.resize(t.rows.lists.size());
    for (std::size_t k = 0; k < numbers.size(); ++k)
        if (!rule_detail::read_list(t.rows.lists[k], t.rows.count, t.codes[k], numbers[k]))
            return false;
    return true;
}

// Makes `output` from the rest of an input and the numbers of its lists; false where they do not fit.
inline bool put_rules(const RuleTable& t, const std::vector<std::vector<std::uint32_t>>& numbers, std::span<const std::uint8_t> rest, std::span<std::uint8_t> output)
{
    using namespace rule_detail;
    std::vector<std::uint8_t> brief;
    std::span<const std::uint8_t> in = rest;
    if (!t.rows.lists.empty()) {
        if (t.tables.empty())
            return put_lists(t.rows, numbers, rest, output);
        brief.resize(static_cast<std::size_t>(t.brief_size));
        if (!put_lists(t.rows, numbers, rest, brief))
            return false;
        in = brief;
    }
    std::size_t from = 0, to = 0;
    for (const Table& table : t.tables) {
        std::copy_n(in.begin() + static_cast<std::ptrdiff_t>(from), table.begin - to, output.begin() + static_cast<std::ptrdiff_t>(to));
        from += table.begin - to;
        if (!lengthen(table, in.data() + from, output.data() + table.begin))
            return false;
        for (const auto& [number, bits] : table.listed) {
            const Column& c = table.columns[static_cast<std::size_t>(number % table.columns.size())];
            write_number(output.data() + table.begin + static_cast<std::size_t>(number / table.columns.size()) * table.length + c.place, c.size(), c.high_first, bits);
        }
        from += table.rows * table.short_length();
        to = table.begin + table.rows * table.length;
    }
    std::copy(in.begin() + static_cast<std::ptrdiff_t>(from), in.end(), output.begin() + static_cast<std::ptrdiff_t>(to));
    return true;
}

}  // namespace flz::detail
