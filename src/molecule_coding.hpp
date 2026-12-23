// Coding of the tables of molecules in chemical files (MDL molfiles, version
// V2000, alone and in SD files): the atoms with their places and kinds, and
// the bonds between them. Such a table is a drawing: atoms lie at the ends of
// bonds of one usual length, bonds part at even angles, rings are regular.
// So the bonds are coded first, then each atom's place by the turn and the
// length of the bond that leads to it, which for most atoms are the expected
// ones and cost next to nothing. The tables leave the text; the rest of it is
// packed as text.
//
// A table is taken where it is a counts line of 39 characters that ends in
// V2000 and the lines of atoms and bonds it announces, with 1 to 255 atoms
// that lie in a plane (the third coordinate 0) and coordinates written with
// four places after the point; and where writing it again gives the same
// bytes, checked for every table. What follows the numbers in a line is its
// kind: the kinds are listed once, and at most 256 of atoms, 16 of bonds and
// 256 of counts lines are taken.
//
// Order of a molecule's parts: the number of atoms, of bonds, the kind of the
// counts line; the kind of every atom. Then the bonds. Plain hydrogens that
// come last, each with one bond, their bonds last too and in rising order of
// the atoms that hold them, are told by how many every atom holds; the other
// bonds by their ends, counted down from the highest atom named so far, and
// their kind. Then the places, against the first atom: each atom in turn that
// has a bond to one already placed is placed from it, by one of four ways:
// where the bonds of that atom part evenly, at the usual length; at a turn of
// kTurns to the full circle and the usual length; at a turn and a length; at
// a finer turn and a length. An atom with no such bond starts a part of its
// own and has its coordinates told. Then where the whole stands, against a
// drawing whose left edge is at 2 and whose middle height is at 0; and for
// every atom what is still off, up to kOff units of the last digit, or its
// coordinates whole; and for a coordinate of 0 whether it has a minus.
//
// All of it goes through the field coder (field_model.hpp). Angles are parts
// of a full circle of 2^32; positions are whole numbers, 1024 to the last
// digit; sines, cosines and angles are found by turning step by step
// (CORDIC), in whole numbers, the same on every machine.
//
// Table, after a code region table whose one region, of kind kMolecules,
// covers the whole input: a varint with the size of the rest, one with the
// number of molecules; varints with the number of kinds of atoms, bonds and
// counts lines; a varint with the size of the code, and the code: the kinds,
// as text, then the molecules. Then the packed stream of the rest, which has
// a byte kMark where each molecule's table stood and nowhere else.
#pragma once

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <limits>
#include <map>
#include <memory>
#include <span>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "code_filter.hpp"
#include "field_model.hpp"

namespace flz::detail {
namespace molecule_detail {

inline constexpr std::uint8_t kMark = 1;  // stands for a table in the rest
inline constexpr std::size_t kMostAtoms = 255, kMostAtomKinds = 256, kMostBondKinds = 16, kMostCountKinds = 256, kLongestKind = 200;
inline constexpr int kFarthest = 4'000'000;  // of a coordinate, in units of its last digit
inline constexpr int kTableBits = 14;        // of the field coder
inline constexpr std::uint32_t kNone = 0xFFFFFFFF;

struct Atom {
    int x = 0, y = 0;
    std::uint32_t kind = 0;
    bool minus_x = false, minus_y = false;  // of a coordinate that is 0
};
struct Bond {
    int a = 0, b = 0;  // counted from 0
    std::uint32_t kind = 0;
};
struct Molecule {
    std::vector<Atom> atoms;
    std::vector<Bond> bonds;
    std::uint32_t kind = 0;
};
// The ends of the lines, by kind.
struct Kinds {
    std::vector<std::string> atoms, bonds, counts;
    std::uint32_t hydrogen = kNone;  // the first kind of atoms that is a hydrogen with nothing else to say

    void find_hydrogen()
    {
        hydrogen = kNone;
        for (std::size_t k = 0; k < atoms.size() && hydrogen == kNone; ++k)
            if (atoms[k].starts_with(" H ") && atoms[k].find_first_not_of(" 0\r", 3) == std::string::npos)
                hydrogen = static_cast<std::uint32_t>(k);
    }
};

// ---- text ----

inline void put_count(std::string& out, std::size_t v)
{
    const std::string digits = std::to_string(v);
    out.append(digits.size() < 3 ? 3 - digits.size() : 0, ' ');
    out += digits;
}
// A coordinate in ten characters or more, four of them after the point.
inline void put_coordinate(std::string& out, int v, bool minus)
{
    const auto size = static_cast<std::uint32_t>(v < 0 ? -v : v);
    std::string digits = std::to_string(size / 10000);
    if (v < 0 || minus)
        digits.insert(0, 1, '-');
    out.append(digits.size() < 5 ? 5 - digits.size() : 0, ' ');
    out += digits;
    out += '.';
    for (std::uint32_t unit = 1000; unit != 0; unit /= 10)
        out += static_cast<char>('0' + size / unit % 10);
}
inline void put_table(std::string& out, const Molecule& m, const Kinds& kinds)
{
    put_count(out, m.atoms.size());
    put_count(out, m.bonds.size());
    out += kinds.counts[m.kind];
    out += '\n';
    for (const Atom& a : m.atoms) {
        put_coordinate(out, a.x, a.minus_x);
        put_coordinate(out, a.y, a.minus_y);
        put_coordinate(out, 0, false);
        out += kinds.atoms[a.kind];
        out += '\n';
    }
    for (const Bond& b : m.bonds) {
        put_count(out, static_cast<std::size_t>(b.a) + 1);
        put_count(out, static_cast<std::size_t>(b.b) + 1);
        out += kinds.bonds[b.kind];
        out += '\n';
    }
}

// A number of three characters; -1 for anything else.
inline int count_at(const char* p)
{
    int v = 0;
    bool any = false;
    for (int k = 0; k < 3; ++k) {
        if (p[k] == ' ' && !any)
            continue;
        if (p[k] < '0' || p[k] > '9')
            return -1;
        any = true;
        v = v * 10 + (p[k] - '0');
    }
    return any ? v : -1;
}
// A coordinate of ten characters with the point at the sixth. Whether it is
// written the usual way shows when the table is written again.
inline bool coordinate_at(const char* p, int& v, bool& minus)
{
    std::int64_t sum = 0;
    minus = false;
    for (int k = 0; k < 10; ++k) {
        if (k == 5) {
            if (p[k] != '.')
                return false;
        } else if (p[k] >= '0' && p[k] <= '9') {
            sum = sum * 10 + (p[k] - '0');
        } else if (p[k] == '-' && k < 5) {
            minus = true;
        } else if (p[k] != ' ' || k > 5) {
            return false;
        }
    }
    if (sum > kFarthest)
        return false;
    v = static_cast<int>(minus ? -sum : sum);
    minus = minus && sum == 0;
    return true;
}

// The kinds met so far, by name.
class KindList {
public:
    explicit KindList(std::size_t most) : most_(most) {}
    // The number of a kind; kNone when there is no room for it.
    std::uint32_t of(std::string_view name)
    {
        if (last_ < names.size() && names[last_] == name)
            return last_;
        const auto at = numbers_.find(name);
        if (at != numbers_.end())
            return last_ = at->second;
        if (names.size() == most_ || name.size() > kLongestKind)
            return kNone;
        last_ = static_cast<std::uint32_t>(names.size());
        names.emplace_back(name);
        numbers_.emplace(std::string(name), last_);
        return last_;
    }
    // Forgets the kinds after the first `count`.
    void cut(std::size_t count)
    {
        while (names.size() > count) {
            numbers_.erase(names.back());
            names.pop_back();
        }
    }
    std::vector<std::string> names;

private:
    std::size_t most_;
    std::map<std::string, std::uint32_t, std::less<>> numbers_;
    std::uint32_t last_ = 0;
};

// ---- angles ----

struct Vec {
    std::int64_t x = 0, y = 0;
};
inline constexpr std::array<std::uint32_t, 30> kSteps{536870912, 316933406, 167458907, 85004756, 42667331, 21354465, 10679838, 5340245, 2670163, 1335087,
                                                      667544,    333772,    166886,    83443,    41722,    20861,    10430,    5215,    2608,    1304,
                                                      652,       326,       163,       81,       41,       20,       10,       5,       3,       1};
inline constexpr std::int64_t kShrink = 652032874;  // 2^30 over what the steps stretch a vector by
inline constexpr std::uint32_t kHalf = 0x80000000, kQuarter = 0x40000000;
inline constexpr std::int64_t kOne = 1024;    // of a coordinate's last digit
inline constexpr std::uint32_t kTurns = 240;  // a turn is told in steps of 1 1/2 degrees
inline constexpr int kOff = 2;

// The angle of a vector of less than 2^42.
inline std::uint32_t angle_of(Vec v)
{
    std::uint32_t a = 0;
    if (v.x < 0) {
        v = {-v.x, -v.y};
        a = kHalf;
    }
    v = {v.x * (1 << 20), v.y * (1 << 20)};
    for (std::size_t k = 0; k < kSteps.size(); ++k) {
        const std::int64_t dx = v.y >> k, dy = v.x >> k;
        if (v.y > 0) {
            v = {v.x + dx, v.y - dy};
            a += kSteps[k];
        } else {
            v = {v.x - dx, v.y + dy};
            a -= kSteps[k];
        }
    }
    return a;
}
// The vector of `length` along `a`.
inline Vec along(std::uint32_t a, std::int64_t length)
{
    const bool turned = a > kQuarter && a < kHalf + kQuarter;
    if (turned)
        a -= kHalf;
    std::int64_t left = static_cast<std::int32_t>(a), x = kShrink, y = 0;
    for (std::size_t k = 0; k < kSteps.size(); ++k) {
        const std::int64_t dx = y >> k, dy = x >> k;
        if (left >= 0) {
            x -= dx;
            y += dy;
            left -= kSteps[k];
        } else {
            x += dx;
            y -= dy;
            left += kSteps[k];
        }
    }
    if (turned) {
        x = -x;
        y = -y;
    }
    return {(x * length + (1 << 29)) >> 30, (y * length + (1 << 29)) >> 30};
}
inline std::int64_t whole(std::int64_t v) { return (v + kOne / 2) >> 10; }
inline std::uint32_t turn_angle(std::uint32_t q) { return static_cast<std::uint32_t>(((std::uint64_t{q} << 32) + kTurns / 2) / kTurns); }
inline std::uint32_t nearest_turn(std::uint32_t a) { return static_cast<std::uint32_t>((std::uint64_t{a} * kTurns + (std::uint64_t{1} << 31)) >> 32) % kTurns; }
inline std::int64_t square_root(std::int64_t v)
{
    std::int64_t r = 0;
    for (std::int64_t b = std::int64_t{1} << 30; b != 0; b >>= 1)
        if ((r + b) * (r + b) <= v)
            r += b;
    return r;
}

// ---- the coder ----

template <class... T> constexpr std::uint64_t together(T... v)
{
    std::uint64_t h = 0x2545F4914F6CDD1D;
    ((h = (h ^ (static_cast<std::uint64_t>(v) + 1)) * 0x9E3779B97F4A7C15, h ^= h >> 29), ...);
    return h;
}

inline constexpr field_detail::FieldSettings kSettings{
    .contexts = 16, .last_pace = 6, .node_fields = 32, .by_choice = false, .field_in_contexts = true, .refiner_bits = 14};

// Codes molecules, one after another, or reads them.
template <bool kDecode> class MoleculeCoder {
    using u32 = std::uint32_t;
    using u64 = std::uint64_t;
    using i64 = std::int64_t;

public:
    MoleculeCoder(std::vector<std::uint8_t>* out, std::span<const std::uint8_t> in) : model_(std::make_unique<Model>(kTableBits, out, in)) {}
    static constexpr u64 memory() { return Model::bytes(kTableBits); }
    void finish() { model_->finish(); }

    // The kinds of one list: lines of text. False for one that is too long.
    bool code_kinds(std::vector<std::string>& names)
    {
        std::string before;
        for (std::string& name : names) {
            std::string now;
            u32 last = 0;  // the four characters before
            for (std::size_t k = 0;; ++k) {
                const u32 above = k < before.size() ? static_cast<std::uint8_t>(before[k]) : 10u, next = k + 1 < before.size() ? static_cast<std::uint8_t>(before[k + 1]) : 10u;
                contexts(above, together(above, last & 255), last & 0xFFFF, last & 0xFFFFFF, last, together(above, next), together(k, above), together(k, last & 0xFFFF));
                const u32 c = field(kName, 8, k < name.size() ? static_cast<std::uint8_t>(name[k]) : 10u);
                if (c == 10)
                    break;
                if (k == kLongestKind)
                    return false;
                now += static_cast<char>(c);
                last = last << 8 | c;
            }
            name = now;
            before = std::move(now);
        }
        return true;
    }

    // One molecule; reading, `m` is filled. False for what no molecule gives.
    bool code(Molecule& m, const Kinds& kinds)
    {
        hydrogen_ = kinds.hydrogen;
        if (!code_counts(m, kinds) || !code_atom_kinds(m, kinds) || !code_bonds(m, kinds))
            return false;
        place_atoms(m);
        return good_ && code_coordinates(m);
    }

private:
    using Model = field_detail::FieldModel<kDecode, kSettings>;
    enum Field : std::size_t {
        kAtoms, kBonds, kCountKind, kAtomKind, kPlainLast, kFirstEnd, kSecondEnd, kBondKind, kHolds, kWay, kWayLight, kTurn, kFineTurn, kLengthLow, kLengthHigh,
        kPart, kStands, kStandsBytes, kLeft, kWholePlace, kMinus, kName
    };
    static_assert(kName < Model::kFields);

    // The contexts of the next field, all set at once; each hashed with its place in the list.
    template <class... T> void contexts(T... c)
    {
        static_assert(sizeof...(c) <= kSettings.contexts);
        std::size_t k = 0;
        ((model_->context[k] = together(k + 1, static_cast<u64>(c)), ++k), ...);
        for (; k < kSettings.contexts; ++k)
            model_->context[k] = together(99, 0);
        model_->expected = {};
        model_->kind = 0;
    }
    void expect(std::size_t e, u32 v, u32 trust) { model_->expected[e] = {v, static_cast<int>(trust)}; }
    u32 field(Field f, int bits, u32 v) { return model_->code(f, bits, v); }
    // A number of `bytes` bytes, the highest first, in contexts of what it is.
    u32 bytes(Field f, int count, u32 v, u32 what)
    {
        u32 so_far = 0;
        for (int s = 8 * count - 8; s >= 0; s -= 8) {
            contexts(together(count, s), together(count, s, what), together(count, s, so_far));
            so_far = so_far << 8 | field(f, 8, v >> s & 255);
        }
        return so_far;
    }
    static std::size_t at(int i) { return static_cast<std::size_t>(i); }

    bool code_counts(Molecule& m, const Kinds& kinds)
    {
        contexts(0, atoms_before_, together(atoms_before_, bonds_before_));
        expect(0, atoms_before_, 0);
        atoms_ = field(kAtoms, 8, static_cast<u32>(m.atoms.size()));
        contexts(0, atoms_, together(atoms_, atoms_before_, bonds_before_), bonds_before_ + 1000 - atoms_before_);
        extra_ = field(kBonds, 8, static_cast<u32>(m.bonds.size() + 32 - m.atoms.size()));
        contexts(0, kind_before_);
        m.kind = field(kCountKind, 8, m.kind);
        if (atoms_ == 0 || extra_ + atoms_ < 32 || m.kind >= kinds.counts.size())
            return false;
        bonds_ = extra_ + atoms_ - 32;
        if constexpr (kDecode) {
            m.atoms.assign(atoms_, {});
            m.bonds.assign(bonds_, {});
        }
        atoms_before_ = atoms_;
        bonds_before_ = bonds_;
        kind_before_ = m.kind;
        return true;
    }

    bool code_atom_kinds(Molecule& m, const Kinds& kinds)
    {
        u32 k1 = 255, k2 = 255, k3 = 255, k4 = 255, run = 0;  // the kinds before
        for (u32 i = 0; i < atoms_; ++i) {
            const u32 left = std::min(atoms_ - i, 63u);
            contexts(0, k1, k1 | k2 << 8, together(k1, k2, k3), together(k1, k2, k3, k4), together(k1, std::min(i, 40u)), together(k1, left), together(k1, run),
                     together(k1, i * 16 / atoms_, extra_), together(k1, k3), together(k1 | k2 << 8, run, left), together(k1, extra_, run));
            const u32 k = field(kAtomKind, 8, m.atoms[i].kind);
            if (k >= kinds.atoms.size())
                return false;
            m.atoms[i].kind = k;
            run = k == k1 ? std::min(run + 1, 31u) : 0;
            k4 = k3;
            k3 = k2;
            k2 = k1;
            k1 = k;
        }
        return true;
    }

    // Whether the plain hydrogens after the first `heavy_` atoms are told by
    // the atoms that hold them.
    bool holds_plainly(const Molecule& m) const
    {
        const u32 plain = atoms_ - heavy_;
        if (plain == 0 || bonds_ < plain)
            return false;
        const auto heavy = static_cast<int>(heavy_);
        for (u32 k = 0; k < bonds_ - plain; ++k)
            if (m.bonds[k].a >= heavy || m.bonds[k].b >= heavy)
                return false;
        for (u32 k = 0; k < plain; ++k) {
            const Bond& b = m.bonds[bonds_ - plain + k];
            if (b.b != heavy + static_cast<int>(k) || b.a >= heavy || b.kind != 0 || (k > 0 && b.a < m.bonds[bonds_ - plain + k - 1].a))
                return false;
        }
        return true;
    }

    bool code_bonds(Molecule& m, const Kinds& kinds)
    {
        heavy_ = atoms_;
        while (heavy_ > 0 && m.atoms[heavy_ - 1].kind == hydrogen_)
            --heavy_;
        const u32 plain = atoms_ - heavy_;
        contexts(0, plain != 0);
        plainly_ = field(kPlainLast, 1, !kDecode && holds_plainly(m)) != 0;
        if (plainly_ && (plain == 0 || bonds_ < plain || kinds.bonds.empty()))
            return false;
        chain_ = plainly_ ? bonds_ - plain : bonds_;
        const auto atoms = static_cast<int>(atoms_);
        degree_.assign(atoms_, 0);
        order_.assign(atoms_, 0);
        last_kind_.assign(atoms_, 0);
        const auto kind = [&](int i) { return i < atoms ? m.atoms[at(i)].kind : 255u; };
        const auto degree = [&](int i) { return std::min(degree_[at(i)], 5u); };
        int top = 0, a1 = 0, b1 = 0;  // the highest atom named so far, and the ends of the bond before
        u32 k1 = 0, k2 = 0;           // the kinds of the two bonds before
        for (u32 k = 0; k < chain_; ++k) {
            Bond& b = m.bonds[k];
            const u32 next_kinds = kind(b1) | kind(top + 1) << 8;
            const u32 to_come = std::min(chain_ - k, 20u), unnamed = std::min(atoms_ - 1 - static_cast<u32>(top), 20u);
            contexts(0, top + 1 - b1, together(top + 1 - b1, top + 1 - a1), together(next_kinds, top + 1 - b1, degree(b1)), together(next_kinds, k1, degree(b1), top + 1 - b1),
                     together(k1, k2, degree(b1), top - b1), together(top + 1 - b1, to_come, unnamed), together(next_kinds, order_[at(b1)], top - b1),
                     together(top - a1, degree(a1), degree(b1), kind(a1)), together(degree(b1), top - b1), together(next_kinds, kind(a1), top - b1, k1),
                     together(top + 1 - b1, chain_ - k, atoms - top));
            expect(0, static_cast<u32>(top + 1 - b1) & 255, degree(b1));
            const u32 first = field(kFirstEnd, 8, static_cast<u32>(top + 1 - b.a) & 255);
            if constexpr (kDecode) {
                b.a = top + 1 - static_cast<int>(first);
                b.a += b.a < 0 ? 256 : 0;
            }
            if (b.a >= atoms)
                return false;
            const std::size_t ia = at(b.a);
            const int above = std::max(top, b.a);
            contexts(0, together(first == 0, degree(b.a)), together(kind(b.a), degree(b.a), kind(above + 1)), together(b.a == b1, degree(b.a), order_[ia]),
                     together(first, to_come, unnamed), together(kind(b.a), order_[ia], k1), together(above - a1, b.a == b1), together(to_come, unnamed, b.a == b1),
                     together(above - b.a, degree(b.a)), together(above - b.a, above - b1, above - a1), together(to_come - unnamed, degree(b.a), b.a == b1),
                     together(kind(b.a), k1, k2, degree(b.a)));
            const u32 second = field(kSecondEnd, 8, static_cast<u32>(above + 1 - b.b) & 255);
            if constexpr (kDecode) {
                b.b = above + 1 - static_cast<int>(second);
                b.b += b.b < 0 ? 256 : 0;
            }
            if (b.b >= atoms || b.a == b.b)
                return false;
            const std::size_t ib = at(b.b);
            contexts(0, k1, together(k1, k2), together(kind(b.a), kind(b.b)), together(kind(b.a), order_[ia], degree_[ia]), together(kind(b.b), order_[ib], degree_[ib]),
                     together(kind(b.a), kind(b.b), order_[ia], order_[ib]), together(last_kind_[ia], b.a == b1, k1, k2), together(last_kind_[ia], last_kind_[ib], second == 0),
                     together(kind(b.a), kind(b.b), last_kind_[ia], last_kind_[ib], degree_[ia]), together(second, k1, k2),
                     together(kind(b.a), kind(b.b), kind(b.b + 1), last_kind_[ia]));
            b.kind = field(kBondKind, 4, b.kind);
            if (b.kind >= kinds.bonds.size())
                return false;
            ++degree_[ia];
            ++degree_[ib];
            order_[ia] += b.kind + 1;
            order_[ib] += b.kind + 1;
            last_kind_[ia] = last_kind_[ib] = b.kind + 1;
            top = std::max(above, b.b);
            a1 = b.a;
            b1 = b.b;
            k2 = k1;
            k1 = b.kind;
        }
        return !plainly_ || code_holders(m);
    }

    // For each atom but the plain hydrogens how many of these it holds, told one by one.
    bool code_holders(Molecule& m)
    {
        const u32 plain = atoms_ - heavy_;
        u32 owner = 0, held = 0, before = 0;
        for (u32 k = 0; k < plain; ++k) {
            Bond& b = m.bonds[chain_ + k];
            for (;; ++owner) {
                if (owner >= heavy_)
                    return false;
                const u32 kind = m.atoms[owner].kind, order = order_[owner], left = heavy_ - owner;
                contexts(0, together(kind, order, held), together(kind, order, held, degree_[owner]), together(kind, order, held, degree_[owner], before), together(kind, held),
                         together(left, plain - k), together(kind, order, held, std::min(left, 8u), std::min(plain - k, 8u)));
                if (field(kHolds, 1, !kDecode && b.a == static_cast<int>(owner)) != 0)
                    break;
                before = static_cast<u32>(together(kind, held) & 0xFFFF);
                held = 0;
            }
            ++held;
            if constexpr (kDecode)
                b = {static_cast<int>(owner), static_cast<int>(heavy_ + k), 0};
        }
        return true;
    }

    // ---- places ----

    // The size of the smallest ring through g, j and i, two of whose bonds
    // are those of j with g and i; 0 above 8.
    u32 ring_of(u32 g, u32 j, u32 i)
    {
        seen_.assign(atoms_, 0);
        queue_.assign(1, i);
        seen_[j] = 9;
        seen_[i] = 1;
        for (std::size_t head = 0; head < queue_.size(); ++head) {
            const u32 q = queue_[head];
            if (q == g)
                return seen_[q] + 1;
            if (seen_[q] >= 7)
                break;
            for (const u32 n : near_[q])
                if (seen_[n] == 0) {
                    seen_[n] = seen_[q] + 1;
                    queue_.push_back(n);
                }
        }
        return 0;
    }

    // Places atom i, bound to atom j, which has its place.
    void place(const Molecule& m, u32 i, u32 j, bool light)
    {
        // The neighbours of j that have a place, by their angle from the
        // first of them, g; the one j was placed from is the first.
        const std::vector<u32>& near = near_[j];
        u32 g = from_[j];
        for (std::size_t k = 0; k < near.size() && g == kNone; ++k)
            if (placed_[near[k]])
                g = near[k];
        const auto angle_to = [&](u32 q) { return from_[q] == j ? heading_[q] : angle_of({place_[q].x - place_[j].x, place_[q].y - place_[j].y}); };
        const u32 base = g == kNone ? 0u : g == from_[j] ? heading_[j] + kHalf : angle_to(g);
        std::array<u32, 8> others{};
        std::size_t count = 0;
        u32 open = 0, mine = 0;  // the neighbours without a place, and which of them i is
        for (const u32 q : near) {
            if (placed_[q]) {
                if (q != g && count < others.size()) {
                    const u32 angle = angle_to(q) - base;
                    std::size_t at = count++;  // kept in order
                    for (; at > 0 && others[at - 1] > angle; --at)
                        others[at] = others[at - 1];
                    others[at] = angle;
                }
            } else {
                if (q == i)
                    mine = open;
                ++open;
            }
        }
        // The widest gap between them, which those without a place part evenly.
        constexpr u32 kSame = u32{1} << 22;
        u32 start = 0, gap = 0xFFFFFFFF;
        if (count != 0) {
            u32 last = 0;
            gap = 0;
            for (std::size_t q = 0; q <= count; ++q) {
                const u32 next = q < count ? others[q] : 0;
                if (next - last > gap + kSame) {
                    gap = next - last;
                    start = last;
                }
                last = next;
            }
        }
        const u32 even = start + static_cast<u32>((u64{gap} + 1) * (mine + 1) / (open + 1));
        const u32 kind_i = m.atoms[i].kind, kind_j = m.atoms[j].kind, degree = static_cast<u32>(near.size());
        u64 around = count;
        for (std::size_t q = 0; q < count; ++q)
            around = together(around, nearest_turn(others[q]));
        const i64 usual = light ? 6200 : 10000;
        const u32 ring = light || g == kNone ? 0 : ring_of(g, j, i), turned = turn_[j];
        u32 way = 3, turn = 0, fine = 0, length = 0;
        if constexpr (!kDecode) {
            const Vec to = against_first(m, i);
            const auto reach = [&](u32 a, i64 l) {
                const Vec d = along(base + a, l * kOne);
                return std::abs(place_[j].x + d.x - to.x) <= kOne * 3 / 2 && std::abs(place_[j].y + d.y - to.y) <= kOne * 3 / 2;
            };
            constexpr i64 kFar = i64{1} << 27;
            const Vec v{std::clamp(to.x - place_[j].x, -kFar, kFar), std::clamp(to.y - place_[j].y, -kFar, kFar)};
            const u32 a = angle_of(v) - base;
            turn = nearest_turn(a);
            length = static_cast<u32>(std::min<i64>(whole(square_root(v.x * v.x + v.y * v.y)), 65535));
            if (reach(even, usual)) {
                way = 0;
            } else if (reach(turn_angle(turn), usual)) {
                way = 1;
            } else if (reach(turn_angle(turn), length_1_)) {
                way = 2;
                length = length_1_;
            } else if (reach(turn_angle(turn), length)) {
                way = 2;
            } else {
                const i64 off = static_cast<std::int32_t>(a - turn_angle(turn));
                fine = static_cast<u32>(std::clamp<i64>(((off * 512 * kTurns + (i64{1} << 31)) >> 32) + 256, 0, 511));
            }
        }
        const u64 where = together(degree, count, open, mine);
        contexts(0, together(light, way_1_), together(light, way_1_, way_2_), together(light, kind_i, kind_j, where), together(light, where, around),
                 together(light, ring, where, around), together(light, way_[j], way_1_, ring), together(light, ring, turned, where, around),
                 together(light, kind_i, kind_j, ring, where, around), together(light, length_1_, way_1_), together(light, ring, turned, kind_i, kind_j),
                 together(light, way_[j], where, around), together(light, ring, turned, turn_1_, where));
        model_->kind = (light ? 32 : 0) + way_1_ * 4 + way_2_;
        way = field(light ? kWayLight : kWay, 2, way);
        if (way != 0) {
            contexts(0, together(light, ring, turned), together(light, ring, around), together(ring, turned, around, where), together(ring, turned, turned_1_),
                     together(ring, around, kind_i, kind_j), together(ring, turned, turn_[g == kNone ? j : g], around), together(light, where, around, way), together(turned, way),
                     together(ring, way, turn_1_), together(ring, turned, kind_i, kind_j, degree), together(around, turned));
            expect(0, nearest_turn(even), static_cast<u32>(std::min<std::size_t>(count, 3)) * 4 + std::min(open, 3u));
            if (g != kNone) {
                expect(1, turned, ring);
                expect(2, (kTurns - turned) % kTurns, ring);
            }
            turn = field(kTurn, 8, turn);
        }
        if (way >= 2) {
            contexts(0, together(light, length_1_), together(light, length_1_, length_2_));
            expect(0, length_1_ & 255, way_1_ >= 2);
            const u32 low = field(kLengthLow, 8, length & 255);
            contexts(0, together(light, low), together(light, low, length_1_), together(light, length_1_));
            expect(0, length_1_ >> 8, (length_1_ & 255) == low);
            length = field(kLengthHigh, 8, length >> 8) << 8 | low;
            length_2_ = length_1_;
            length_1_ = length;
        }
        if (way == 3) {
            contexts(0, 0);
            const u32 high = field(kFineTurn, 5, fine >> 4);
            contexts(0, together(1, high));
            fine = high << 4 | field(kFineTurn, 4, fine & 15);
        }
        const u32 a = way == 0 ? even : turn_angle(turn) + (way == 3 ? static_cast<u32>((static_cast<i64>(fine) - 256) * (i64{1} << 32) / (512 * i64{kTurns})) : 0u);
        const Vec d = along(base + a, (way >= 2 ? i64{length} : usual) * kOne);
        place_[i] = {place_[j].x + d.x, place_[j].y + d.y};
        heading_[i] = base + a;
        from_[i] = j;
        turn_[i] = nearest_turn(a);
        placed_[i] = 1;
        way_[i] = way;
        way_2_ = way_1_;
        way_1_ = way;
        turned_1_ = turned;
        turn_1_ = turn_[i];
    }
    static Vec against_first(const Molecule& m, u32 i) { return {(i64{m.atoms[i].x} - m.atoms[0].x) * kOne, (i64{m.atoms[i].y} - m.atoms[0].y) * kOne}; }

    void place_atoms(const Molecule& m)
    {
        good_ = true;
        near_.resize(std::max<std::size_t>(near_.size(), atoms_));
        for (u32 i = 0; i < atoms_; ++i)
            near_[i].clear();
        for (const Bond& b : m.bonds) {
            near_[at(b.a)].push_back(static_cast<u32>(b.b));
            near_[at(b.b)].push_back(static_cast<u32>(b.a));
        }
        place_.assign(atoms_, {});
        heading_.assign(atoms_, 0);
        turn_.assign(atoms_, 0);
        from_.assign(atoms_, kNone);
        placed_.assign(atoms_, 0);
        way_.assign(atoms_, 0);
        length_1_ = length_2_ = 10000;
        way_1_ = way_2_ = turn_1_ = turned_1_ = 0;
        const u32 inner = plainly_ ? heavy_ : atoms_;
        for (u32 done = 0; done < inner; ++done) {
            u32 i = kNone, j = kNone, lowest = kNone;
            for (u32 k = 0; k < inner && i == kNone; ++k) {
                if (placed_[k])
                    continue;
                lowest = std::min(lowest, k);
                for (const u32 q : near_[k])
                    if (placed_[q]) {
                        i = k;
                        j = q;
                        break;
                    }
            }
            if (i != kNone) {
                place(m, i, j, m.atoms[i].kind == hydrogen_);
                continue;
            }
            if (done != 0) {  // a part of its own
                int x = 0, y = 0;
                if constexpr (!kDecode) {
                    x = m.atoms[lowest].x - m.atoms[0].x;
                    y = m.atoms[lowest].y - m.atoms[0].y;
                }
                constexpr int kMiddle = 1 << 23;
                static_assert(2 * kFarthest < kMiddle);
                x = static_cast<int>(bytes(kPart, 3, static_cast<u32>(x + kMiddle), 0)) - kMiddle;
                y = static_cast<int>(bytes(kPart, 3, static_cast<u32>(y + kMiddle), 1)) - kMiddle;
                place_[lowest] = {x * kOne, y * kOne};
            }
            placed_[lowest] = 1;
        }
        if (plainly_)
            for (u32 k = heavy_; k < atoms_; ++k)
                place(m, k, static_cast<u32>(m.bonds[chain_ + k - heavy_].a), true);
    }

    // Where the drawing stands, then what every atom is off by.
    bool code_coordinates(Molecule& m)
    {
        const u32 counted = heavy_ != 0 ? heavy_ : atoms_;
        i64 left = std::numeric_limits<i64>::max(), low = left, high = -left;
        for (u32 i = 0; i < counted; ++i) {
            left = std::min(left, place_[i].x);
            low = std::min(low, place_[i].y);
            high = std::max(high, place_[i].y);
        }
        std::array<i64, 2> shift{20000 * kOne - left, -((low + high) >> 1)};
        std::array<i64, 2> stands{};
        if constexpr (!kDecode)
            stands = {m.atoms[0].x - whole(place_[0].x + shift[0]), m.atoms[0].y - whole(place_[0].y + shift[1])};
        for (std::size_t w = 0; w < 2; ++w) {
            const i64 v = stands[w];
            contexts(0, w, together(w, stands_before_[w]), together(w, w == 1 && stands[0] != 0), together(w, way_1_));
            const u32 how = field(kStands, 2, v == 0 ? 0u : std::abs(v) <= 3 ? 1u : v % 2500 == 0 && std::abs(v) < 2500 * 100 ? 2u : 3u);
            if (how == 1)
                stands[w] = i64{bytes(kStandsBytes, 1, static_cast<u32>(v + 3), static_cast<u32>(w))} - 3;
            else if (how == 2)
                stands[w] = (i64{bytes(kStandsBytes, 1, static_cast<u32>(v / 2500 + 100), static_cast<u32>(w))} - 100) * 2500;
            else if (how == 3)
                stands[w] = i64{bytes(kStandsBytes, 4, static_cast<u32>(v + (i64{1} << 31)), static_cast<u32>(w))} - (i64{1} << 31);
            else
                stands[w] = 0;
            stands_before_[w] = stands[w] != 0;
            shift[w] += stands[w] * kOne;
        }
        constexpr u32 kSide = 2 * kOff + 1, kEscape = kSide * kSide;
        off_.assign(atoms_, 0);
        u32 left_1 = 4, left_2 = 4;  // what the two atoms before were off by
        for (u32 i = 0; i < atoms_; ++i) {
            Atom& atom = m.atoms[i];
            const Vec p{place_[i].x + shift[0], place_[i].y + shift[1]};
            const i64 x = whole(p.x), y = whole(p.y);
            u32 off = kEscape;
            if constexpr (!kDecode) {
                const i64 ex = atom.x - x, ey = atom.y - y;
                if (std::abs(ex) <= kOff && std::abs(ey) <= kOff)
                    off = static_cast<u32>((ex + kOff) * kSide + ey + kOff);
            }
            const u32 before = from_[i] != kNone && from_[i] < i ? off_[from_[i]] : 31u;
            const u32 edge_x = edge(p.x), edge_y = edge(p.y);
            contexts(0, together(edge_x, edge_y), together(left_1, way_[i]), together(left_1, left_2, way_[i]), before, together(before, edge_x, edge_y),
                     together(stands[0] != 0, stands[1] != 0, way_[i]), together(edge_x, edge_y, way_[i], left_1), together(before, way_[i], left_1));
            off = field(kLeft, 5, off);
            if (off > kEscape)
                return false;
            off_[i] = off;
            left_2 = left_1;
            left_1 = off;
            i64 now_x = x + off / kSide - kOff, now_y = y + off % kSide - kOff;
            if (off == kEscape) {
                now_x = i64{bytes(kWholePlace, 3, static_cast<u32>(atom.x + (1 << 23)), 0)} - (1 << 23);
                now_y = i64{bytes(kWholePlace, 3, static_cast<u32>(atom.y + (1 << 23)), 1)} - (1 << 23);
            }
            if constexpr (kDecode) {
                if (std::abs(now_x) > kFarthest || std::abs(now_y) > kFarthest)
                    return false;
                atom.x = static_cast<int>(now_x);
                atom.y = static_cast<int>(now_y);
            }
            for (int w = 0; w < 2; ++w)
                if ((w == 0 ? atom.x : atom.y) == 0) {
                    bool& minus = w == 0 ? atom.minus_x : atom.minus_y;
                    const i64 v = w == 0 ? p.x : p.y;
                    contexts(0, v < 0, together(v < 0, v == 0), together(std::clamp<i64>(v / 8, -40, 40) + 50, w));
                    minus = field(kMinus, 1, minus) != 0;
                }
        }
        return true;
    }
    // How near a place is to where it would be written otherwise.
    static u32 edge(i64 v)
    {
        const i64 part = (v + kOne / 2) & (kOne - 1);
        return part < 24 ? 0 : part < 100 ? 1 : part < 300 ? 2 : part >= kOne - 24 ? 3 : part >= kOne - 100 ? 4 : part >= kOne - 300 ? 5 : 6;
    }

    std::unique_ptr<Model> model_;
    // Of the molecule before.
    u32 atoms_before_ = 0, bonds_before_ = 0, kind_before_ = 0;
    std::array<bool, 2> stands_before_{};
    // Of this one.
    u32 hydrogen_ = kNone, atoms_ = 0, bonds_ = 0, extra_ = 0;
    u32 heavy_ = 0, chain_ = 0;  // the atoms before the last plain hydrogens; the bonds told by their ends
    bool plainly_ = false, good_ = true;
    std::vector<u32> degree_, order_, last_kind_;  // of the atoms, by the bonds so far
    std::vector<std::vector<u32>> near_;           // the atoms bound to each
    std::vector<Vec> place_;
    std::vector<u32> heading_, turn_, from_, way_;  // the angle, the turn and the atom each was placed by, and how
    std::vector<char> placed_;
    std::vector<u32> seen_, queue_, off_;
    // Of the atoms placed before: the lengths of their bonds, the ways, the turns.
    u32 length_1_ = 10000, length_2_ = 10000, way_1_ = 0, way_2_ = 0, turn_1_ = 0, turned_1_ = 0;
};

// The molecule whose table starts at `at` of `text` with a counts line that
// ends in V2000; its size in bytes, or 0 when it is not taken.
inline std::size_t read_table(std::string_view text, std::size_t at, KindList& atoms, KindList& bonds, KindList& counts, Molecule& m, std::string& again)
{
    const auto line = [&](std::size_t& from) {
        const std::size_t end = std::min(text.find('\n', from), text.size());
        const std::string_view l = end < text.size() ? text.substr(from, end - from) : std::string_view{};
        from = end + 1;
        return l;
    };
    std::size_t next = at;
    const std::string_view first = line(next);
    const int na = count_at(first.data()), nb = count_at(first.data() + 3);
    if (na <= 0 || na > static_cast<int>(kMostAtoms) || nb < 0 || nb + 32 - na < 0 || nb + 32 - na > 255)
        return 0;
    const std::array<std::size_t, 3> known{atoms.names.size(), bonds.names.size(), counts.names.size()};
    const auto read = [&] {
        m.atoms.resize(static_cast<std::size_t>(na));
        m.bonds.resize(static_cast<std::size_t>(nb));
        m.kind = counts.of(first.substr(6));
        if (m.kind == kNone)
            return false;
        for (Atom& a : m.atoms) {
            if (next >= text.size())
                return false;
            const std::string_view l = line(next);
            int z = 0;
            bool minus = false;
            if (l.size() < 31 || !coordinate_at(l.data(), a.x, a.minus_x) || !coordinate_at(l.data() + 10, a.y, a.minus_y) || !coordinate_at(l.data() + 20, z, minus) || z != 0)
                return false;
            a.kind = atoms.of(l.substr(30));
            if (a.kind == kNone)
                return false;
        }
        for (Bond& b : m.bonds) {
            if (next >= text.size())
                return false;
            const std::string_view l = line(next);
            if (l.size() < 7)
                return false;
            b.a = count_at(l.data()) - 1;
            b.b = count_at(l.data() + 3) - 1;
            b.kind = bonds.of(l.substr(6));
            if (b.a < 0 || b.a >= na || b.b < 0 || b.b >= na || b.a == b.b || b.kind == kNone)
                return false;
        }
        return true;
    };
    if (read()) {
        // Written again: the numbers here, the kinds by comparing.
        Kinds kinds;
        kinds.atoms.swap(atoms.names);
        kinds.bonds.swap(bonds.names);
        kinds.counts.swap(counts.names);
        again.clear();
        put_table(again, m, kinds);
        kinds.atoms.swap(atoms.names);
        kinds.bonds.swap(bonds.names);
        kinds.counts.swap(counts.names);
        if (next <= text.size() && text.substr(at, next - at) == again)
            return next - at;
    }
    atoms.cut(known[0]);
    bonds.cut(known[1]);
    counts.cut(known[2]);
    return 0;
}

}  // namespace molecule_detail

// What unpacking the molecules takes besides the tables' text.
constexpr std::uint64_t molecule_memory() { return molecule_detail::MoleculeCoder<true>::memory() + (std::uint64_t{1} << 20); }

// An input whose tables of molecules are taken out and coded.
struct MoleculeTransform {
    std::size_t count = 0;                      // the molecules; 0: nothing is taken
    std::uint64_t bytes = 0;                    // of their tables
    std::array<std::size_t, 3> kinds{};         // of atoms, bonds, counts lines
    std::vector<std::uint8_t> rest, code;       // the input with a mark for each table; the kinds and the molecules
    std::vector<std::uint64_t> member_starts;   // the starts of the joined files, in the rest
};

// Takes the tables of molecules out of `input` when they make up a quarter of
// it or more; `member_starts` as in CompressOptions.
inline MoleculeTransform take_molecules(std::span<const std::uint8_t> input, const std::vector<std::uint64_t>& member_starts)
{
    using namespace molecule_detail;
    MoleculeTransform out;
    const std::string_view text(reinterpret_cast<const char*>(input.data()), input.size());
    constexpr std::string_view kVersion = "V2000";
    KindList atoms(kMostAtomKinds), bonds(kMostBondKinds), counts(kMostCountKinds);
    std::vector<Molecule> molecules;
    std::string again;
    std::size_t kept = 0, start = 0;  // where the text not yet copied begins; the next joined file
    const auto keep_until = [&](std::size_t end) {
        for (; start < member_starts.size() && member_starts[start] <= end; ++start)
            out.member_starts.push_back(out.rest.size() + (std::max<std::uint64_t>(member_starts[start], kept) - kept));
        out.rest.insert(out.rest.end(), input.begin() + static_cast<std::ptrdiff_t>(kept), input.begin() + static_cast<std::ptrdiff_t>(end));
    };
    for (std::size_t at = text.find(kVersion); at != std::string_view::npos; at = text.find(kVersion, at)) {
        at += kVersion.size();
        constexpr std::size_t kLine = 39;
        const std::size_t end = at < text.size() && text[at] == '\r' ? at + 1 : at;
        if (at < kept + kLine || end >= text.size() || text[end] != '\n' || (at > kLine && text[at - kLine - 1] != '\n'))
            continue;
        Molecule m;
        const std::size_t begin = at - kLine, size = text.substr(begin, kLine).find('\n') == std::string_view::npos ? read_table(text, begin, atoms, bonds, counts, m, again) : 0;
        if (size == 0)
            continue;
        keep_until(begin);
        out.rest.push_back(kMark);
        molecules.push_back(std::move(m));
        kept = at = begin + size;
        out.bytes += size;
    }
    if (molecules.empty() || out.bytes < input.size() / 4)
        return {};
    keep_until(input.size());
    if (static_cast<std::size_t>(std::count(out.rest.begin(), out.rest.end(), kMark)) != molecules.size())
        return {};  // the text has the mark's byte itself
    Kinds kinds{std::move(atoms.names), std::move(bonds.names), std::move(counts.names)};
    kinds.find_hydrogen();
    out.kinds = {kinds.atoms.size(), kinds.bonds.size(), kinds.counts.size()};
    MoleculeCoder<false> coder(&out.code, {});
    for (std::vector<std::string>* names : {&kinds.atoms, &kinds.bonds, &kinds.counts})
        (void)coder.code_kinds(*names);
    for (Molecule& m : molecules)
        if (!coder.code(m, kinds))
            return {};
    coder.finish();
    out.count = molecules.size();
    return out;
}

inline void write_molecule_table(std::vector<std::uint8_t>& out, const MoleculeTransform& t)
{
    write_varint(out, t.rest.size());
    write_varint(out, t.count);
    for (const std::size_t kinds : t.kinds)
        write_varint(out, kinds);
    write_varint(out, t.code.size());
    out.insert(out.end(), t.code.begin(), t.code.end());
}

// The table of the molecules of an input, as read.
struct MoleculeTable {
    std::uint64_t rest_size = 0, count = 0;
    std::array<std::uint64_t, 3> kinds{};
    std::span<const std::uint8_t> code;
};

// Reads the table at `at` of an input of `output_size` bytes and moves `at`
// past it; false when it is not a valid one.
inline bool read_molecule_table(std::span<const std::uint8_t> packed, std::size_t& at, std::size_t output_size, MoleculeTable& t)
{
    using namespace molecule_detail;
    std::uint64_t size = 0;
    if (!read_varint(packed, at, t.rest_size) || t.rest_size > output_size || !read_varint(packed, at, t.count) || t.count == 0 || t.count > t.rest_size ||
        !read_varint(packed, at, t.kinds[0]) || !read_varint(packed, at, t.kinds[1]) || !read_varint(packed, at, t.kinds[2]) || t.kinds[0] == 0 ||
        t.kinds[0] > kMostAtomKinds || t.kinds[1] > kMostBondKinds || t.kinds[2] == 0 || t.kinds[2] > kMostCountKinds || !read_varint(packed, at, size) ||
        size > packed.size() - at)
        return false;
    t.code = packed.subspan(at, static_cast<std::size_t>(size));
    at += static_cast<std::size_t>(size);
    return true;
}

// The text of the molecules' tables, and where each ends in it.
struct MoleculeText {
    std::string text;
    std::vector<std::size_t> ends;
};

// Reads the molecules of `t`, whose tables must take exactly what the rest,
// but for its marks, leaves of an input of `output_size` bytes; false when
// they do not.
inline bool decode_molecules(const MoleculeTable& t, std::size_t output_size, MoleculeText& out)
{
    using namespace molecule_detail;
    const std::uint64_t size = output_size - (t.rest_size - t.count);
    MoleculeCoder<true> coder(nullptr, t.code);
    Kinds kinds;
    kinds.atoms.resize(static_cast<std::size_t>(t.kinds[0]));
    kinds.bonds.resize(static_cast<std::size_t>(t.kinds[1]));
    kinds.counts.resize(static_cast<std::size_t>(t.kinds[2]));
    for (std::vector<std::string>* names : {&kinds.atoms, &kinds.bonds, &kinds.counts})
        if (!coder.code_kinds(*names))
            return false;
    kinds.find_hydrogen();
    Molecule m;
    out.text.reserve(static_cast<std::size_t>(size));
    for (std::uint64_t k = 0; k < t.count; ++k) {
        m = {};
        if (!coder.code(m, kinds))
            return false;
        put_table(out.text, m, kinds);
        if (out.text.size() > size)
            return false;
        out.ends.push_back(out.text.size());
    }
    return out.text.size() == size;
}

// Writes the input from its rest and the molecules' tables; false when they
// do not make it up.
inline bool put_molecules(const MoleculeText& molecules, std::span<const std::uint8_t> rest, std::span<std::uint8_t> output)
{
    std::size_t from = 0, to = 0, k = 0;
    while (true) {
        const auto mark = std::find(rest.begin() + static_cast<std::ptrdiff_t>(from), rest.end(), molecule_detail::kMark);
        const auto plain = static_cast<std::size_t>(mark - rest.begin()) - from;
        if (plain > output.size() - to)
            return false;
        std::copy_n(rest.begin() + static_cast<std::ptrdiff_t>(from), plain, output.begin() + static_cast<std::ptrdiff_t>(to));
        to += plain;
        if (mark == rest.end())
            return k == molecules.ends.size() && to == output.size();
        from += plain + 1;
        if (k == molecules.ends.size())
            return false;
        const std::size_t begin = k > 0 ? molecules.ends[k - 1] : 0, size = molecules.ends[k] - begin;
        if (size > output.size() - to)
            return false;
        std::memcpy(output.data() + to, molecules.text.data() + begin, size);
        to += size;
        ++k;
    }
}

}  // namespace flz::detail
