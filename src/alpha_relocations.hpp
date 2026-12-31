// Which words of an ECOFF program for Alpha processors are relocated, by
// which symbol, and the padding words of the relocation table (.rel.dyn), as
// decisions in one stream for all programs of an input. The order of the table
// is told apart (alpha_relocation_order.hpp).
//
// A word is relocated when it holds an address: one inside a section of the
// program (not in main programs, which stay where they are), or the value
// .got gives a symbol of another library. Its symbol is the global symbol
// with that value or the symbol of the section. Where both fit, words that
// point into their own object file go by the section and all others by the
// symbol. Nothing says where the object files begin; it is foreseen from the
// words around, as the pointers into .text go up from object file to object
// file.
//
// Whole numbers only. Tables found by a hash are only looked up, and what they
// say is only a guess that a decision confirms.
#pragma once

#include <algorithm>
#include <array>
#include <bit>
#include <cstddef>
#include <cstdint>
#include <span>
#include <string_view>
#include <tuple>
#include <utility>
#include <vector>

#include "alpha_sections.hpp"
#include "decision_stream.hpp"

namespace flz::detail {
namespace alpha_relocation_detail {

using Bytes = std::vector<std::uint8_t>;
using View = std::span<const std::uint8_t>;
using decision_detail::key;
using object_detail::kRelocationBytes;
using object_detail::kSymbolBytes;
using object_detail::load32;
using object_detail::load64;

// The table without its order: `head` empty entries, one entry for each of
// `words`, and empty ones up to its end. `empty` holds the paddings of all the
// empty entries.
struct Word {
    std::uint64_t address = 0;
    std::uint32_t symbol = 0, type = 0, padding = 0;
};
struct Table {
    std::vector<Word> words;  // by address
    std::size_t head = 0;
    std::vector<std::uint32_t> empty;
};

// The symbols of a program by their values, and those of its sections.
class Symbols {
public:
    static constexpr std::uint32_t kNone = 0xffffffffu;
    explicit Symbols(const AlphaProgram& p)
    {
        const View table = p[SectionKind::kSymbols], strings = p[SectionKind::kStrings], got = p[SectionKind::kAddresses], dynamic = p[SectionKind::kDynamic];
        const std::size_t n = table.size() / kSymbolBytes;
        for (std::size_t i = 0; i < n; ++i) {
            const std::size_t at = std::min<std::size_t>(load32(&table[kSymbolBytes * i]), strings.size());
            const View rest = strings.subspan(at, std::min(strings.size() - at, kMostName));
            names_.push_back(rest.first(static_cast<std::size_t>(std::find(rest.begin(), rest.end(), std::uint8_t{0}) - rest.begin())));
        }
        // .got has one or more parts. .dynamic names for each where the words
        // of its global symbols begin, and its first global symbol; the words
        // follow the symbols.
        struct Part {
            std::uint32_t symbol, word;
        };
        std::vector<Part> parts;
        std::uint32_t word = 0;
        for (std::size_t at = 0; at + 16 <= dynamic.size(); at += 16) {
            const std::uint32_t tag = load32(&dynamic[at]), value = load32(&dynamic[at + 8]);
            if (tag == 0x7000000a)
                word = value;
            if (tag == 0x70000013 && value <= n && (parts.empty() || value >= parts.back().symbol))
                parts.push_back({value, word});
        }
        for (std::size_t k = 0; k < parts.size(); ++k)
            for (std::size_t i = parts[k].symbol; i < (k + 1 < parts.size() ? parts[k + 1].symbol : n); ++i) {
                const std::size_t at = parts[k].word + (i - parts[k].symbol);
                const bool number = load32(&table[kSymbolBytes * i + 20]) >> 16 == 0xfff1;  // a value that is no address
                if (at < got.size() / 8 && !number)
                    if (const std::uint64_t v = load64(&got[8 * at]); v != 0)
                        values_.push_back({v, static_cast<std::uint32_t>(i)});
            }
        std::sort(values_.begin(), values_.end());
        // The symbols of the sections come first, with the names of the sections.
        for (const AlphaProgram::Section& s : p.sections) {
            if (s.address == 0 || s.size == 0 || ranges_.size() == kMostRanges)
                continue;
            std::uint32_t symbol = kNone;
            for (std::size_t i = std::min<std::size_t>(parts.empty() ? n : parts[0].symbol, 64); i-- > 1;)
                if (std::equal(names_[i].begin(), names_[i].end(), s.name.begin(), s.name.end(),
                               [](std::uint8_t a, char b) { return a == static_cast<std::uint8_t>(b); }))
                    symbol = static_cast<std::uint32_t>(i);
            ranges_.push_back({s.address, s.size, symbol});
        }
    }
    std::size_t count() const { return names_.size(); }
    View name(std::uint32_t symbol) const { return names_[symbol]; }
    std::uint32_t with_value(std::uint64_t v) const
    {
        const auto i = std::lower_bound(values_.begin(), values_.end(), std::pair(v, std::uint32_t{0}));
        return i != values_.end() && i->first == v ? i->second : kNone;
    }
    // Whether `v` lies in a section, and the symbol of that section.
    std::pair<bool, std::uint32_t> section_of(std::uint64_t v) const
    {
        for (const Range& r : ranges_)
            if (v - r.address < r.size)
                return {true, r.symbol};
        return {false, kNone};
    }

private:
    static constexpr std::size_t kMostName = 1024, kMostRanges = 64;
    struct Range {
        std::uint64_t address, size;
        std::uint32_t symbol;
    };
    std::vector<View> names_;
    std::vector<Range> ranges_;
    std::vector<std::pair<std::uint64_t, std::uint32_t>> values_;
};

// Codes program after program, in the order of the archive. The same steps
// write and read.
class RelocationCoder {
public:
    explicit RelocationCoder(Bytes& out) : decide_(out) { set_up(); }
    explicit RelocationCoder(View in) : decide_(in) { set_up(); }
    static constexpr std::uint64_t memory() { return Decisions::memory() + (std::uint64_t{2 * sizeof(std::uint32_t)} << kFoundBits); }
    void finish() { decide_.finish(); }  // after the last program, writing

    // Takes a table apart. False when it is not of this kind: a size that is no
    // multiple of 16, words outside of the four sections of data or named
    // twice, symbols that do not exist. Nothing of such a table is to be coded.
    static bool parse(View table, const AlphaProgram& p, Table& t);
    // The words with their symbols and types, and where the empty entries stand.
    // Writing, `t` is what parse made; reading, it is filled, but for the
    // paddings. `entries` is the size of the table in entries.
    bool words(const AlphaProgram& p, std::size_t entries, Table& t);
    // The paddings, in the order of the linker's list before its sort: `list`
    // names each word once, as an index into t.words.
    bool paddings(const AlphaProgram& p, std::span<const std::uint32_t> list, Table& t);

private:
    enum Kind : std::size_t {
        kHead,
        kPlain,
        kAddress,
        kNoAddress,
        kOwnText,
        kOwnData,
        kOther,
        kSymbol,
        kUsualType,
        kType,
        kRegistered,
        kAgain,
        kNotZero,
        kNotOne,
        kIsText,
        kSmall,
        kText
    };
    struct Place {
        std::uint64_t address, content;
    };
    struct Pointer {
        std::uint64_t at, to;
    };

    void set_up()
    {
        found_.assign(std::size_t{1} << kFoundBits, 0);
        registered_.assign(std::size_t{1} << kFoundBits, 0);
    }
    static std::vector<Place> places(const AlphaProgram& p);
    static std::uint64_t class_of(View name);
    bool goes_by_section(bool really, const Place& w, bool text, std::uint32_t global, View name);
    std::uint32_t padding(std::uint32_t x, std::size_t index);
    std::uint32_t before(std::size_t i) const { return i <= old_.size() ? old_[old_.size() - i] : 0; }
    void add_to_registry(const AlphaProgram& p);
    static std::size_t found_at(std::uint64_t k) { return static_cast<std::size_t>(k >> (64 - kFoundBits)); }

    static constexpr int kFoundBits = 18, kClassBits = 16;
    static constexpr std::size_t kMostEntries = std::size_t{1} << 30, kMostRegistry = std::size_t{1} << 24;  // positions fit 32 bits
    using Decisions = decision_detail::DecisionStream<8, 20>;
    Decisions decide_;

    // Of the program at hand: pointers into .text that name no symbol, so far
    // those that went by the section and by a symbol, and what was decided last
    // (0: nothing, 1: by the symbol, 2: by the section) for a symbol and for
    // the class in its name.
    std::vector<Pointer> sure_;
    std::size_t next_sure_ = 0;
    std::vector<std::uint64_t> near_, far_;
    std::vector<std::uint8_t> of_symbol_, of_class_;
    std::uint32_t lately_ = 0;

    // The paddings of all programs so far, and where the last ones stood before.
    std::vector<std::uint32_t> old_;
    std::vector<std::uint32_t> found_;
    std::size_t again_ = 0, length_ = 0;

    // What the linker's registry of addresses says of the libraries so far.
    Bytes registry_;
    std::vector<std::uint32_t> registered_;
    std::size_t entry_ = 0, agreed_ = 0;
};

inline bool RelocationCoder::parse(View table, const AlphaProgram& p, Table& t)
{
    t = {};
    if (table.size() % kRelocationBytes != 0)
        return false;
    const std::size_t n = table.size() / kRelocationBytes;
    const auto is_empty = [&](std::size_t i) { return load64(&table[kRelocationBytes * i]) == 0 && load32(&table[kRelocationBytes * i + 8]) == 0; };
    std::size_t end = n;
    while (t.head < std::min<std::size_t>(n, 7) && is_empty(t.head))
        ++t.head;
    while (end > t.head && is_empty(end - 1))
        --end;
    for (std::size_t i = 0; i < n; ++i) {
        const std::uint32_t info = load32(&table[kRelocationBytes * i + 8]), padding = load32(&table[kRelocationBytes * i + 12]);
        if (i < t.head || i >= end)
            t.empty.push_back(padding);
        else
            t.words.push_back({load64(&table[kRelocationBytes * i]), info >> 8, info & 255, padding});
    }
    std::sort(t.words.begin(), t.words.end(), [](const Word& a, const Word& b) { return a.address < b.address; });
    const std::size_t symbols = p[SectionKind::kSymbols].size() / kSymbolBytes;
    std::size_t at = 0;
    for (const Place& w : places(p))
        if (at < t.words.size() && t.words[at].address == w.address && t.words[at].symbol < symbols)
            ++at;
    return at == t.words.size();
}

// The words that can be relocated, by address, each once.
inline std::vector<RelocationCoder::Place> RelocationCoder::places(const AlphaProgram& p)
{
    std::vector<std::pair<std::uint64_t, View>> data;  // the address of a section, and its bytes
    for (const SectionKind k : {SectionKind::kData, SectionKind::kReadOnly, SectionKind::kUnwind, SectionKind::kSmallData})
        if (p[k].size() >= 8)
            data.emplace_back(p.find(k).address, p[k]);
    std::stable_sort(data.begin(), data.end(), [](const auto& a, const auto& b) { return a.first < b.first; });
    std::vector<Place> all;
    for (const auto& [address, bytes] : data)
        for (std::size_t at = 0; at + 8 <= bytes.size(); at += 8)
            if (const std::uint64_t a = address + at; all.empty() || a > all.back().address)
                all.push_back({a, load64(&bytes[at])});
    return all;
}

// The class of a function or a table in a C++ name such as Reset__7DecoderXv:
// what stands between the last two underscores and an X.
inline std::uint64_t RelocationCoder::class_of(View name)
{
    std::size_t at = name.size();
    while (at >= 2 && !(name[at - 1] == '_' && name[at - 2] == '_'))
        --at;
    std::uint64_t k = at >= 2;
    for (; k != 0 && at < name.size() && name[at] != 'X'; ++at)
        k = word_detail::hash(k, name[at]);
    return k >> (64 - kClassBits);
}

// Whether a word that both a global symbol and a section fit goes by the
// section: when it points into its own object file.
inline bool RelocationCoder::goes_by_section(bool really, const Place& w, bool text, std::uint32_t global, View name)
{
    // How far the pointer goes from `from`: the length of the number, and the
    // direction.
    const auto way = [&](std::uint64_t from) { return w.content >= from ? std::bit_width(w.content - from) : 64 + std::bit_width(from - w.content); };
    const auto closest = [&](const std::vector<std::uint64_t>& to) {
        std::uint64_t least = ~std::uint64_t{0};
        for (std::size_t i = to.size(), n = 0; i > 0 && n < 32; --i, ++n)
            least = std::min(least, to[i - 1] > w.content ? to[i - 1] - w.content : w.content - to[i - 1]);
        return std::bit_width(least);
    };
    while (next_sure_ < sure_.size() && sure_[next_sure_].at < w.address)
        ++next_sure_;
    constexpr int kNothing = 200;
    const int left = next_sure_ > 0 ? way(sure_[next_sure_ - 1].to) : kNothing, right = next_sure_ < sure_.size() ? way(sure_[next_sure_].to) : kNothing;
    const int last = near_.empty() ? kNothing : way(near_.back()), hop = text ? 0 : way(w.address);
    std::uint8_t& of_symbol = of_symbol_[global];
    std::uint8_t& of_class = of_class_[class_of(name)];
    const std::uint32_t one = lately_ & 1;
    const bool own = decide_.code(really, text ? kOwnText : kOwnData,
                                  {key(1, one, left, right), key(2, closest(near_), closest(far_)), key(3, hop, one), key(4, std::min(left, right)),
                                   key(5, of_symbol, of_class, lately_ & 3), key(6, last, of_symbol, of_class), key(7, right, of_class, one)}) != 0;
    of_symbol = of_class = own ? 2 : 1;
    lately_ = lately_ << 1 | own;
    return own;
}

inline bool RelocationCoder::words(const AlphaProgram& p, std::size_t entries, Table& t)
{
    constexpr std::uint32_t kWord = 2;  // the type of all relocations of whole words
    const bool writes = !decide_.reads();
    const Symbols symbols(p);
    const std::vector<Place> all = places(p);
    const AlphaProgram::Section code = p.find(SectionKind::kCode);
    const auto in_text = [&](std::uint64_t v) { return code.has(v); };

    sure_.clear(), near_.clear(), far_.clear();
    next_sure_ = 0;
    lately_ = 0;
    of_symbol_.assign(symbols.count(), 0);
    of_class_.assign(std::size_t{1} << kClassBits, 0);
    for (const Place& w : all)
        if (in_text(w.content) && symbols.with_value(w.content) == Symbols::kNone)
            sure_.push_back({w.address, w.content});

    // Looks at every word: what is known of it, and (writing) its entry.
    struct Seen {
        bool inside, named;
        std::uint32_t section, global;
        const Word* entry;
    };
    std::size_t at = 0;
    const auto look = [&](const Place& w) {
        Seen s{};
        s.global = w.content != 0 ? symbols.with_value(w.content) : Symbols::kNone;
        s.named = s.global != Symbols::kNone;
        std::tie(s.inside, s.section) = w.content != 0 ? symbols.section_of(w.content) : std::pair(false, Symbols::kNone);
        if (writes && at < t.words.size() && t.words[at].address == w.address)
            s.entry = &t.words[at++];
        return s;
    };
    // Plain programs have no exceptions: only addresses are relocated, all of
    // one type and by a symbol that fits.
    bool plain = true;
    if (writes)
        for (const Place& w : all) {
            const Seen s = look(w);
            plain = plain && (s.entry == nullptr || (s.entry->type == kWord && ((s.named && s.entry->symbol == s.global) || (s.inside && s.entry->symbol == s.section))));
        }
    at = 0;
    plain = decide_.code(plain, kPlain, {0}) != 0;
    t.head = decide_.code_number(static_cast<std::uint32_t>(t.head), 3, kHead, {0});

    std::vector<Word> made;
    std::uint32_t moves = 1;  // whether pointers into the program itself were relocated lately
    for (const Place& w : all) {
        const Seen s = look(w);
        const bool address = s.inside || s.named;
        if (!address && plain)
            continue;
        const bool taken = decide_.code(s.entry != nullptr, address ? kAddress : kNoAddress, {key(1, s.named, s.inside ? moves : 4), key(2, s.section, s.named)}) != 0;
        if (s.inside)
            moves = (moves << 1 | taken) & 3;
        if (!taken)
            continue;
        if (t.head + made.size() >= entries)
            return false;
        const bool text = in_text(w.content);
        bool by_section = s.section != Symbols::kNone;
        if (by_section && s.named)
            by_section = goes_by_section(s.entry != nullptr && s.entry->symbol == s.section, w, text, s.global, symbols.name(s.global));
        if (text)
            (by_section ? near_ : far_).push_back(w.content);
        Word x{w.address, by_section ? s.section : s.global, kWord, 0};
        if (!plain) {
            if (decide_.code(s.entry != nullptr && s.entry->symbol != x.symbol, kOther, {key(s.inside, s.named)}) != 0)
                x.symbol = decide_.code_number(s.entry != nullptr ? s.entry->symbol : 0, 24, kSymbol, {0});
            if (decide_.code(s.entry != nullptr && s.entry->type != kWord, kUsualType, {0}) != 0)
                x.type = decide_.code_number(s.entry != nullptr ? s.entry->type : 0, 8, kType, {0});
        }
        if (x.symbol >= symbols.count())
            return false;
        made.push_back(x);
    }
    if (writes)
        return made.size() == t.words.size();
    if (t.head + made.size() > entries)
        return false;
    t.empty.assign(entries - made.size(), 0);
    t.words = std::move(made);
    return true;
}

// The table is memory the linker took from its heap and did not clear: the
// paddings show what lay there before, 4 bytes of every 16. They are zeros,
// ones (the upper halves of pointers), fields of relocations (small numbers),
// and texts: lists of names, and the registry of addresses. The same text
// often lies there again when the next program is linked.
inline std::uint32_t RelocationCoder::padding(std::uint32_t x, std::size_t index)
{
    const auto kind = [](std::uint32_t v) { return v < 2 ? v : v > 0xffff ? 3u : 2u; };
    const auto byte = [](std::uint32_t v, int j) { return j < 0 || j > 3 ? 256u : v >> 8 * j & 255; };
    const std::uint32_t last = before(1);

    // Goes on where the last ones stood before, or where the last three, two or
    // one did.
    if (again_ != 0 && old_[again_] == last)
        ++again_, ++length_;
    else
        again_ = length_ = 0;
    const bool search = again_ == 0;
    std::uint64_t k = 0;
    for (std::size_t n = 1; n <= 3 && last > 1; ++n) {
        k = key(k, before(n));
        std::uint32_t& f = found_[found_at(k)];
        if (search && f != 0 && f < old_.size() && old_[f - 1] == last)
            again_ = f, length_ = n;
        f = static_cast<std::uint32_t>(old_.size());
    }
    const std::uint32_t like = again_ != 0 ? old_[again_] : 0;
    if (again_ != 0 && decide_.code(x == like, kAgain, {key(1, std::min<std::size_t>(length_, 20), kind(like)), key(2, like, last), key(3, like, last, before(2))}) != 0)
        return like;

    // Or on in the registry.
    const auto registered = [&](std::size_t i) { return i + 4 <= registry_.size() ? load32(&registry_[i]) : 0; };
    if (last <= 0xffff) {
        entry_ = agreed_ = 0;
    } else if (entry_ != 0 && registered(entry_) == last) {
        entry_ += 16;
        ++agreed_;
    } else {
        const std::size_t both = registered_[found_at(key(before(2), last))], one = registered_[found_at(key(last))];
        agreed_ = both != 0 && registered(both) == last && registered(both - 16) == before(2);
        entry_ = agreed_ != 0 ? both + 16 : one != 0 && registered(one) == last ? one + 16 : 0;
    }
    const std::uint32_t entry = entry_ != 0 ? registered(entry_) : 0;
    if (entry != 0 && !(again_ != 0 && like == entry)) {
        const std::size_t sure = std::min<std::size_t>(agreed_, 8);
        if (decide_.code(x == entry, kRegistered, {key(1, sure), key(2, sure, again_ != 0), key(3, entry), key(4, sure, length_)}) != 0)
            return entry;
    }

    // What kind it is, by the kinds of the last ones (2 bits each).
    std::uint64_t kinds = 0, even = 0;
    for (std::size_t i = 32; i > 0; --i)
        kinds = kinds << 2 | kind(before(i));
    for (std::size_t i = 16; i > 0; i -= 2)
        even = even << 2 | kind(before(i));
    const auto of_last = [&](int n) { return kinds & ((std::uint64_t{1} << 2 * n) - 1); };
    // The list grew at these sizes, and moved to other memory.
    const bool border = (index + 2) % 160 < 3 || (index + 1) % 512 < 3;
    const auto ask = [&](bool bit, Kind which) {
        return decide_.code(bit, which,
                            {key(which, 1, of_last(1), border ? 1 + index % 32 : 0), key(which, 2, of_last(3)), key(which, 3, of_last(6)), key(which, 4, of_last(11)),
                             key(which, 5, of_last(24)), key(which, 6, kinds), key(which, 7, even, of_last(1)), key(which, 8, index, of_last(1))}) != 0;
    };
    if (!ask(x != 0, kNotZero))
        return 0;
    if (!ask(x != 1, kNotOne))
        return 1;
    if (!ask(x > 0xffff, kIsText))
        return decide_.code_number(x, 16, kSmall, {1, key(2, last), key(3, last, before(2)), key(4, last, before(2), before(3))});

    // A text, byte by byte: u is the byte 16 before in the text, v 32 before.
    const std::uint32_t up = last > 0xffff ? last : 0, upper = before(2) > 0xffff ? before(2) : 0;
    std::uint32_t y = 0;
    for (int j = 0; j < 4; ++j) {
        const std::uint32_t a = j > 0 ? byte(y, j - 1) : 256 + byte(up, 3), b = byte(y, j - 2), c = byte(y, j - 3), u = byte(up, j), v = byte(upper, j);
        y |= decide_.code_number(x >> 8 * j & 255, 8, kText + static_cast<std::size_t>(j),
                                 {1, key(2, j > 0 ? a : 0, j > 0), key(3, a, b), key(4, a, b, c), key(5, u, byte(up, j + 1)), key(6, u, v, a),
                                  key(7, u, byte(up, j - 1), a), key(8, u, v)})
             << 8 * j;
    }
    return y;
}

inline bool RelocationCoder::paddings(const AlphaProgram& p, std::span<const std::uint32_t> list, Table& t)
{
    std::vector<bool> named(t.words.size());
    if (list.size() != t.words.size() || t.empty.size() < t.head || t.empty.size() + t.words.size() > kMostEntries - std::min(old_.size(), kMostEntries))
        return false;
    for (const std::uint32_t i : list) {
        if (i >= named.size() || named[i])
            return false;
        named[i] = true;
    }
    again_ = length_ = entry_ = agreed_ = 0;
    old_.insert(old_.end(), 4, 0);
    std::size_t index = 0;
    const auto next = [&](std::uint32_t& x) {
        x = padding(x, index++);
        old_.push_back(x);
    };
    for (std::size_t i = 0; i < t.head; ++i)
        next(t.empty[i]);
    for (const std::uint32_t i : list)
        next(t.words[i].padding);
    for (std::size_t i = t.head; i < t.empty.size(); ++i)
        next(t.empty[i]);
    add_to_registry(p);
    return true;
}

// The registry, a text file named so_locations, has an entry for each library
// the linker made: its name, and for .text and .data the address and the size
// of the blocks of 64 KiB it takes.
inline void RelocationCoder::add_to_registry(const AlphaProgram& p)
{
    const AlphaProgram::Section text = p.find(SectionKind::kCode), data = p.find(SectionKind::kData);
    const View dynamic = p[SectionKind::kDynamic], strings = p[SectionKind::kStrings];
    std::size_t name = 0;
    for (std::size_t at = 0; at + 16 <= dynamic.size(); at += 16)
        if (load32(&dynamic[at]) == 0xe)  // the name of the library
            name = load32(&dynamic[at + 8]);
    if (name == 0 || name >= strings.size() || text.address == 0 || data.address == 0 || registry_.size() > kMostRegistry)
        return;
    const std::size_t begin = registry_.size();
    const auto add = [&](std::string_view s) { registry_.insert(registry_.end(), s.begin(), s.end()); };
    const auto hex = [&](std::uint64_t v) {
        for (int i = 60; i >= 0; i -= 4)
            registry_.push_back(static_cast<std::uint8_t>("0123456789abcdef"[v >> i & 15]));
    };
    for (std::size_t i = name; i < strings.size() && strings[i] != 0 && i < name + 256; ++i)
        registry_.push_back(strings[i]);
    add(" \\\n");
    for (const AlphaProgram::Section& part : {text, data}) {
        // The sections in blocks that touch those of this one.
        std::uint64_t from = part.address >> 16, to = (part.address + part.size + 0xffff) >> 16;
        for (std::size_t again = 0; again < 8; ++again)
            for (const AlphaProgram::Section& s : p.sections)
                if (s.address != 0 && s.size != 0)
                    if (const std::uint64_t f = s.address >> 16, e = (s.address + s.size + 0xffff) >> 16; f <= to && e >= from)
                        from = std::min(from, f), to = std::max(to, e);
        add("\t\t:st = ");
        add(part.name);
        add(" 0x");
        hex(from << 16);
        add(", 0x");
        hex((to - from) << 16);
        add(":\\\n");
    }
    add("\n");
    for (std::size_t i = std::max<std::size_t>(begin, 16); i + 4 <= registry_.size(); ++i) {
        registered_[found_at(key(load32(&registry_[i])))] = static_cast<std::uint32_t>(i);
        registered_[found_at(key(load32(&registry_[i - 16]), load32(&registry_[i])))] = static_cast<std::uint32_t>(i);
    }
}

}  // namespace alpha_relocation_detail
}  // namespace flz::detail
