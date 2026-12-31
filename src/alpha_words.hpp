// The words of 8 bytes in the data of ECOFF programs for Alpha processors
// (.rdata, .data and .sdata), foreseen by what the program's other tables say
// of its functions, names and classes.
//
// .rdata is what the C++ compiler writes for each object file: tables of
// virtual functions, and descriptions of classes with their names and bases.
// Every word is told by its part in that: rules propose values (the same class
// in an earlier program, the table of a base with the class exchanged in the
// names, the next function), and decisions say which one it is. The words of
// .data and .sdata are pointers or numbers.
//
// Three streams for all programs of an input: the code of the decisions,
// `plain` with the words of .rdata and .sdata that nothing foretells, and
// `numbers` with those of .data that are no pointers.
#pragma once

#include <algorithm>
#include <array>
#include <bit>
#include <cstddef>
#include <cstdint>
#include <span>
#include <string_view>
#include <unordered_map>
#include <utility>
#include <vector>

#include "alpha_sections.hpp"
#include "decision_stream.hpp"

namespace flz::detail {
namespace alpha_word_detail {

using Bytes = std::vector<std::uint8_t>;
using View = std::span<const std::uint8_t>;
using object_detail::load32;
using object_detail::load64;
using object_detail::store64;
using word_detail::hash;
using u64 = std::uint64_t;
using u32 = std::uint32_t;

struct Mixed {
    std::size_t operator()(u64 x) const { return static_cast<std::size_t>(word_detail::mix(x + 0x9E3779B97F4A7C15ULL)); }
};
template <class T> using Map = std::unordered_map<u64, T, Mixed>;  // looked up only, never walked through

// What is known of a program before its words: where its sections lie, and
// the bytes of the tables that were written before.
using Place = AlphaProgram::Section;
struct Program {
    std::vector<Place> places;  // every section, in the order of the headers
    Place code, read_only, constants_at, data, small_data, room, small_room, procedures_at;
    View strings, symbols, dynamic, constants, procedures, addresses;

    Program() = default;
    explicit Program(const AlphaProgram& p)
        : places(p.sections), code(p.find(SectionKind::kCode)), read_only(p.find(SectionKind::kReadOnly)), constants_at(p.find(SectionKind::kConstants)),
          data(p.find(SectionKind::kData)), small_data(p.find(SectionKind::kSmallData)), room(p.find(".bss")), small_room(p.find(".sbss")),
          procedures_at(p.find(SectionKind::kProcedures)), strings(p[SectionKind::kStrings]), symbols(p[SectionKind::kSymbols]), dynamic(p[SectionKind::kDynamic]),
          constants(p[SectionKind::kConstants]), procedures(p[SectionKind::kProcedures]), addresses(p[SectionKind::kAddresses])
    {}
};

using Decisions = decision_detail::DecisionStream<7, 64>;

// A name of the C++ compiler, "method__5ClassXsignature" or "__vtbl_5Class":
// its class, and the rest of it.
struct Method {
    u64 rest = 0, of = 0;
};

inline u64 hash_text(std::string_view s, u64 h = 0)
{
    h += s.size();
    for (const char c : s)
        h = (h ^ static_cast<std::uint8_t>(c)) * 0x100000001B3u;
    return word_detail::mix(h) | 1;
}

// The length of the class name that starts `s`: digits and as many letters,
// or Q, digits, _ and as many of those.
inline std::size_t class_length(std::string_view s)
{
    const auto one = [&](std::size_t at) -> std::size_t {
        std::size_t n = 0, k = at;
        for (; k < s.size() && k < at + 4 && s[k] >= '0' && s[k] <= '9'; ++k)
            n = n * 10 + static_cast<std::size_t>(s[k] - '0');
        return k > at && n != 0 && k + n <= s.size() ? k + n : 0;
    };
    if (s.empty() || s[0] != 'Q')
        return one(0);
    if (s.size() < 4 || s[1] < '1' || s[1] > '9' || s[2] != '_')
        return 0;
    std::size_t at = 3;
    for (int k = s[1] - '0'; k > 0 && at != 0; --k)
        at = one(at);
    return at;
}
inline Method take_apart(std::string_view name)
{
    for (std::size_t at = name.find("__", 1); at != std::string_view::npos && at + 2 < name.size(); at = name.find("__", at + 1)) {
        const std::size_t from = at + 2 + (name[at + 2] == 'C' ? 1 : 0), n = class_length(name.substr(from));
        if (n != 0)
            return {hash_text(name.substr(from + n), hash_text(name.substr(0, from))), hash_text(name.substr(from, n))};
    }
    return {hash_text(name), 0};
}
// The class as the names of its functions have it, from its name in plain
// text; 0 when it takes more to know it (templates).
inline u64 class_of(std::string_view plain)
{
    if (plain.empty() || plain.size() > 512 || plain.find('<') != std::string_view::npos)
        return 0;
    std::array<char, 1200> text{};
    std::size_t n = 0, parts = 1;
    for (std::size_t at = plain.find("::"); at != std::string_view::npos; at = plain.find("::", at + 2))
        ++parts;
    if (parts > 9)
        return 0;
    const auto put = [&](char c) {
        if (n < text.size())
            text[n++] = c;
    };
    if (parts > 1)
        put('Q'), put(static_cast<char>('0' + parts)), put('_');
    while (true) {
        const std::string_view part = plain.substr(0, plain.find("::"));
        std::array<char, 8> digits{};
        std::size_t d = 0;
        for (std::size_t v = part.size(); v != 0; v /= 10)
            digits[d++] = static_cast<char>('0' + v % 10);
        while (d != 0)
            put(digits[--d]);
        for (const char c : part)
            put(c);
        if (part.size() == plain.size())
            break;
        plain.remove_prefix(part.size() + 2);
    }
    return hash_text({text.data(), n});
}

inline constexpr u64 kMark = 0x6974747269747472u;  // "rttirtti", before every table of virtual functions

// What a word is for. The compiler writes, for every object file, its tables of
// virtual functions, each after kMark and a pointer to a pair, then what
// describes the classes: a pair (0, class); the class: the table of the class
// type_info, its name, its number in the throw tables, its destructor, its
// bases; a pair (offset, class) for each further table; the bases, each with
// its offset and flags (2: the last).
enum Role : std::uint8_t { kPlain, kPair, kFunction, kOffset, kClass, kTypeTable, kName, kThrow, kDestructor, kBases, kBase, kBaseOffset, kBaseFlags, kNumbers, kRoles };

// The rules that say what a word may be.
enum Rule : std::uint8_t {
    kIsZero,
    kIsMark,
    kFollows,
    kSameClass,
    kSameStep,
    kOfBase,
    kByName,
    kFamilyStep,
    kUp,
    kDown,
    kAgainStep,
    kFresh,
    kOfClass,
    kIsDestructor,
    kIsHere,
    kIsLast,
    kTwoFollow,
    kNextName,
    kEarlierName,
    kFarUp,
    kBack2,
    kBack4,
    kBack8,
    kNextString,
    kThunk,
    kNextThunk,
    kBeforeOfClass,
    kAfterData,
    kAfterSmall,
    kAfterConstant,
    kIdentifier,
    kRules
};

enum Kind : std::uint8_t { kZero, kSmall, kOther, kStart, kCode, kKnownClass, kReadOnly, kConstant, kDataAt, kSmallAt, kRoom, kSmallRoom, kInside, kFar, kKinds };

class Words {
public:
    explicit Words(Bytes& decisions) : code_(decisions) {}
    explicit Words(View decisions) : code_(decisions) {}
    void finish() { code_.finish(); }
    // The bytes of its slots.
    static constexpr std::uint64_t memory() { return Decisions::memory(); }

    // Starts the next program.
    void begin(const AlphaProgram& program);
    // The words of one section (kPlain: .rdata, kNumbers: .data and .sdata),
    // `real`; what stays as it is goes to `literals`. `out` has as many bytes,
    // zeros, and gets what unpacking has by then.
    bool write(Role role, const Place& at, View real, std::span<std::uint8_t> out, Bytes& literals)
    {
        literals_ = &literals;
        return !code_.reads() && real.size() == out.size() && section(role, at, real, out);
    }
    // Fills the section `out`; `literals` is read from `taken` on. False when a
    // stream is damaged.
    bool read(Role role, const Place& at, std::span<std::uint8_t> out, View literals, std::size_t& taken)
    {
        kept_ = literals;
        taken_ = &taken;
        return code_.reads() && section(role, at, {}, out);
    }

private:
    static constexpr std::size_t kPlaces = 64, kTable = 4096, kBasesUsed = 64;

    struct Slot {
        u64 word = 0;
        std::int64_t number = -1;
        Method name;
        std::uint8_t kind = 0, before = 0;
    };  // `before`: how many functions before the one of that name
    struct Table {
        std::vector<Slot> slots;
        u32 program = 0;
    };
    struct Base {
        u64 name = 0, word = 0, offset = 0, flags = 0, method_class = 0;
    };
    struct Class {
        std::vector<Base> bases;
        std::vector<u64> pairs;
        u64 far_throw = 0;
        std::size_t destructor = 0;
    };
    struct Info {
        u64 name = 0, method_class = 0;
        std::vector<Base> bases;
        std::vector<u64> offsets;
        std::size_t at = 0;
        u64 address = 0;  // of the word `at` of its section
        u64 destructor = 0;
    };
    struct Owner {
        std::size_t info = 0, table = 0;
    };
    struct Guess {
        u64 value = 0;
        u32 rules = 0;
        std::uint32_t miss = 65536;
    };

    u64 here(std::size_t i) const { return at_.address + 8 * i; }
    static bool inside(const Place& p, u64 x) { return p.has(x); }
    std::int64_t number_of(u64 x) const
    {
        const auto f = numbers_.find(x);
        return f != numbers_.end() ? f->second : -1;
    }
    u64 start(std::int64_t n) const { return n >= 0 && static_cast<std::size_t>(n) < starts_.size() ? starts_[static_cast<std::size_t>(n)] : 0; }
    std::string_view text(u64 x) const
    {
        return inside(p_.constants_at, x) ? object_detail::name_at(p_.constants, static_cast<u32>(x - p_.constants_at.address)) : std::string_view{};
    }
    // The hash of the text at x, and where the one behind it begins: each is looked at once.
    struct SeenText {
        u64 name = 0, after = 0;
    };
    const SeenText& seen_text(u64 x)
    {
        const auto [at, fresh] = seen_texts_.try_emplace(x);
        if (fresh)
            at->second = {hash_text(text(x)), x + (text(x).size() / 8 + 1) * 8};
        return at->second;
    }
    bool section(Role role, const Place& at, View real, std::span<std::uint8_t> out);
    Kind kind_of(u64 x) const;
    Slot describe(u64 x) const;
    u64 resolve(const Slot& s, u32 program, std::span<const u64> classes) const;
    void guess(Rule r, u64 value);
    u64 word(std::size_t i, Role role, u64 column);
    u64 missed(std::size_t i, Role role, u64 real);
    u64 number(u64 v, std::size_t set, u64 context);
    u64 signed_number(u64 d, std::size_t set, u64 context) { return object_detail::unzigzag(number(object_detail::zigzag(d), set, context)); }
    u64 pick(u64 v, int bits, std::size_t set, u64 a, u64 b);
    std::size_t info(std::size_t t);
    std::size_t rest(std::size_t at);
    bool pair(std::size_t t);
    bool ask(bool yes, u64 what, u64 a, u64 b)
    {
        return code_.code(yes, 41,
                          {hash(what, a), hash(what, b), hash(what, a, b), hash(what, kinds_ & 0xff, a), hash(what, found_ & 0xff, a), what,
                           hash(what, kinds_ & 0xffff, b)}) != 0;
    }
    u64 take(std::size_t i) const { return load64(&out_[8 * i]); }
    std::vector<Base> list_of_bases(std::size_t& at, std::size_t self, const Class* seen);
    void functions(std::size_t i, const Owner& o);
    void plain_guesses(std::size_t i);
    bool numbers_and_pointers();
    bool literal(u64& x, std::size_t bytes);
    void expect(u64 pair) { expected_.insert(std::upper_bound(expected_.begin(), expected_.end(), pair), pair); }  // nearly always the last

    Decisions code_;
    Program p_;
    u32 program_ = 0;
    // of this program
    std::vector<u64> starts_, far_;
    std::vector<Method> methods_;            // by function: its name, or that of the next one with a name
    std::vector<std::uint8_t> before_name_;  // how far that one is
    std::vector<std::uint8_t> used_;         // a word pointed to it
    Map<std::vector<u32>> of_class_;         // class -> its functions, also those that lead to them
    std::vector<u32> free_;                  // functions of the class at hand that no table has yet, of the kind its table holds
    Map<std::int64_t> numbers_;
    Map<u64> by_name_;            // hash(rest, class) -> address
    Map<Method> names_;           // address -> name
    Map<u64> throws_;             // class -> its number in the throw tables
    Map<std::uint8_t> table_at_;  // where names say that tables of functions start
    Map<u64> class_names_;        // address of a class, table -> hash of its class as in names
    std::vector<Info> infos_;
    Map<SeenText> seen_texts_;  // by address
    Map<Owner> owners_;          // address of a pair -> whose
    Map<std::size_t> class_at_;  // address of a class -> info
    Map<std::size_t> latest_;    // name of a class -> its last info
    u64 last_name_ = 0, last_throw_ = 0, type_table_ = 0;
    const u64 destructor_name_ = hash_text("Xv", hash_text("__dt__"));
    std::array<u64, kKinds> last_{};  // last word of each kind
    std::array<u64, 16> size_{};      // the small number after it
    Map<u32> constant_at_;            // a word of .rconst -> where it is (packing only)
    bool listed_ = false;
    u64 constant_ = 0;                                  // the last one found there
    std::size_t identifier_ = 0, next_identifier_ = 0;  // where in .rconst the second half of an identifier is
    // of the section
    Place at_;
    View real_;
    std::span<std::uint8_t> out_;
    std::vector<std::uint8_t> known_;
    Bytes* literals_ = nullptr;  // packing: where what stays as it is goes
    View kept_;                  // unpacking: where it comes from, and how much of that is taken
    std::size_t* taken_ = nullptr;
    bool good_ = true;
    std::vector<std::size_t> waiting_;  // classes whose list of bases comes later
    u64 last_list_ = 0;
    std::vector<u64> expected_;  // pairs that the next tables may point to
    std::size_t next_expected_ = 0, end_ = 0;
    std::size_t unit_ = 0;  // the first class described for the object file at hand
    std::int64_t function_ = -1, step_ = 1, fresh_ = -1;
    u64 before_ = 0, before2_ = 0;
    u64 kinds_ = 0;  // of the last words
    u64 found_ = 0;  // how the last words were found
    // of all programs
    Map<Class> classes_;  // by name
    std::vector<Table> tables_;
    Map<u32> table_of_, family_of_;  // class and number of the table -> its last table; a base -> the last table of a class with it
    Map<Base> next_base_;            // base before -> the next in the list, by name
    Map<u64> follows_, follow_two_;
    Map<std::uint8_t> opens_;  // names that open the names of an object file
    std::array<std::array<std::uint16_t, kRules>, kRoles> trust_ = [] {
        std::array<std::array<std::uint16_t, kRules>, kRoles> t{};
        for (auto& r : t)
            r.fill(32768);
        return t;
    }();
    std::array<std::array<std::uint8_t, kRules>, kRoles> history_{};
    std::vector<Guess> guesses_;
    std::uint32_t asked_ = 0;
    std::array<u64, kRules> said_{};
};

inline void Words::begin(const AlphaProgram& program)
{
    p_ = Program(program);
    const Program& p = p_;
    p_.places.resize(std::min<std::size_t>(p_.places.size(), kPlaces));
    ++program_;
    starts_.clear(), far_.clear(), numbers_.clear(), of_class_.clear(), by_name_.clear(), names_.clear(), class_names_.clear(), throws_.clear(), table_at_.clear(),
        constant_at_.clear(), infos_.clear(), owners_.clear(), class_at_.clear(), latest_.clear(), seen_texts_.clear();
    for (std::size_t at = 0; at + 8 <= p.procedures.size(); at += 8) {
        const u64 a = p.procedures_at.address + static_cast<u64>(std::int64_t{static_cast<std::int32_t>(load32(&p.procedures[at]) & ~3u)});
        if (inside(p.code, a))
            starts_.push_back(a);
    }
    std::sort(starts_.begin(), starts_.end());
    starts_.erase(std::unique(starts_.begin(), starts_.end()), starts_.end());
    for (std::size_t k = 0; k < starts_.size(); ++k)
        numbers_.emplace(starts_[k], static_cast<std::int64_t>(k));
    methods_.assign(starts_.size(), {});
    used_.assign(starts_.size(), 0);
    // Names: the value of a symbol, or for the global ones their word in .got.
    constexpr u64 kLocalEntries = 0x7000000a, kFirstGlobal = 0x70000013;
    u64 locals = ~u64{0}, first = 0;
    for (std::size_t at = 0; at + 16 <= p.dynamic.size(); at += 16) {
        const u64 tag = load64(&p.dynamic[at]);
        if (tag == kLocalEntries)
            locals = load64(&p.dynamic[at + 8]) & 0xFFFFFFFFu;
        else if (tag == kFirstGlobal)
            first = load64(&p.dynamic[at + 8]) & 0xFFFFFFFFu;
    }
    const std::size_t count = p.symbols.size() / object_detail::kSymbolBytes, entries = p.addresses.size() / 8;
    const auto somewhere = [&](u64 x) { return std::any_of(p_.places.begin(), p_.places.end(), [&](const Place& q) { return inside(q, x); }); };
    for (std::size_t k = 0; k < count; ++k) {
        const std::uint8_t* const s = &p.symbols[k * object_detail::kSymbolBytes];
        u64 value = load64(s + 8);
        if (locals != ~u64{0} && k >= first && k - first + locals < entries)
            if (const u64 v = load64(&p.addresses[(k - first + locals) * 8]); v != 0)
                value = v;
        if (value < 65536)
            continue;
        const std::string_view name = object_detail::name_at(p.strings, load32(s));
        const Method m = take_apart(name);
        names_.emplace(value, m);
        by_name_.emplace(hash(m.rest, m.of), value);
        const auto after = [&](std::string_view start) {
            return name.size() > start.size() && name.substr(0, start.size()) == start ? hash_text(name.substr(start.size())) : 0;
        };
        if (const u64 c = after("__cxxexsig"); c != 0)
            class_names_.emplace(value, c), throws_.emplace(c, value);
        if (const u64 c = after("__T_"); c != 0)
            class_names_.emplace(value, c);
        if (after("__vtbl_") != 0)
            table_at_.emplace(value, std::uint8_t{1});
        if (const std::int64_t f = number_of(value); f >= 0 && methods_[static_cast<std::size_t>(f)].rest == 0)
            methods_[static_cast<std::size_t>(f)] = m;
        if (!somewhere(value))
            far_.push_back(value);
    }
    for (std::size_t k = 0; k < std::min<std::size_t>(entries, static_cast<std::size_t>(std::min<u64>(locals, entries))); ++k)
        if (const u64 v = load64(&p.addresses[k * 8]); v >= 65536 && !somewhere(v))
            far_.push_back(v);
    // The compiler puts the functions without names that lead to a function of
    // a class from its further tables right before it.
    before_name_.assign(starts_.size(), 0);
    for (std::size_t k = starts_.size(), next = k; k-- > 0;) {
        if (methods_[k].rest != 0)
            next = k;
        else if (next < starts_.size() && next - k < 64)
            methods_[k] = methods_[next], before_name_[k] = static_cast<std::uint8_t>(next - k);
    }
    for (std::size_t k = 0; k < starts_.size(); ++k)
        if (methods_[k].of != 0)
            if (auto& of = of_class_[methods_[k].of]; of.size() < kTable)
                of.push_back(static_cast<u32>(k));
    std::sort(far_.begin(), far_.end());
    far_.erase(std::unique(far_.begin(), far_.end()), far_.end());
    last_ = {}, size_ = {}, listed_ = false, constant_ = 0, identifier_ = next_identifier_ = 0;
    last_name_ = last_throw_ = 0;
}

inline Kind Words::kind_of(u64 x) const
{
    if (x < 65536)
        return x == 0 ? kZero : kSmall;
    if (inside(p_.code, x))
        return number_of(x) >= 0 ? kStart : kCode;
    if (inside(p_.read_only, x))
        return class_at_.count(x) != 0 ? kKnownClass : kReadOnly;
    if (inside(p_.constants_at, x))
        return kConstant;
    if (inside(p_.data, x))
        return kDataAt;
    if (inside(p_.small_data, x))
        return kSmallAt;
    if (inside(p_.room, x))
        return kRoom;
    if (inside(p_.small_room, x))
        return kSmallRoom;
    if (std::binary_search(far_.begin(), far_.end(), x))
        return kFar;
    for (const Place& q : p_.places)
        if (inside(q, x))
            return kInside;
    return kOther;
}

inline Words::Slot Words::describe(u64 x) const
{
    Slot s;
    s.word = x;
    s.number = number_of(x);
    if (const auto n = names_.find(x); n != names_.end())
        s.name = n->second;
    else if (s.number >= 0)
        s.name = methods_[static_cast<std::size_t>(s.number)], s.before = before_name_[static_cast<std::size_t>(s.number)];
    s.kind = kind_of(x);
    return s;
}

// What the word of a table seen before is in this program, for a class that
// has its functions from `classes`, its own ones first; 0 when that is not known.
inline u64 Words::resolve(const Slot& s, u32 program, std::span<const u64> classes) const
{
    if (s.name.rest != 0) {
        const auto find = [&](u64 of) -> u64 {
            const auto f = by_name_.find(hash(s.name.rest, of));
            if (f == by_name_.end() || s.before == 0)
                return f == by_name_.end() ? 0 : f->second;
            const std::int64_t n = number_of(f->second);
            return n >= s.before && before_name_[static_cast<std::size_t>(n - s.before)] == s.before ? start(n - s.before) : 0;
        };
        if (s.name.of != 0)
            for (const u64 of : classes)
                if (const u64 x = of != 0 ? find(of) : 0; x != 0)
                    return x;
        if (const u64 x = find(s.name.of); x != 0)
            return x;
    }
    return program == program_ || s.kind == kFar ? s.word : 0;
}

inline void Words::guess(Rule r, u64 value)
{
    if ((asked_ >> r & 1) != 0)
        return;
    asked_ |= 1u << r;
    said_[r] = value;
    for (Guess& g : guesses_)
        if (g.value == value) {
            g.rules |= 1u << r;
            return;
        }
    guesses_.push_back({value, 1u << r, 65536});
}

inline u64 Words::pick(u64 v, int bits, std::size_t set, u64 a, u64 b)
{
    u64 made = 1;
    for (int k = bits - 1; k >= 0; --k) {
        const u64 n = made << 8 | static_cast<u64>(bits);
        made = made << 1 | static_cast<u64>(code_.code(static_cast<int>(v >> k & 1), set,
                                                       {hash(n, 0), hash(n, a), hash(n, b), hash(n, a, b), hash(n, a, b, kinds_ & 0xff), hash(n, a, kinds_ & 0xffff),
                                                        hash(n, b, found_ & 0xffff)}));
    }
    return made - (u64{1} << bits);
}

// A number: how many bits it has, then those below the highest.
inline u64 Words::number(u64 v, std::size_t set, u64 context)
{
    const u64 n = pick(static_cast<u64>(std::bit_width(v)), 7, set, context, found_ & 0xff);
    if (n <= 1)
        return n;
    u64 made = 1;
    for (int k = static_cast<int>(std::min<u64>(n, 64)) - 2; k >= 0; --k) {
        const bool high = made < 16;
        const u64 c = hash(n, static_cast<u64>(k), high ? made : 0);
        made = made << 1 | static_cast<u64>(code_.code(static_cast<int>(v >> k & 1), set + 1,
                                                       {hash(n, static_cast<u64>(k)), c, hash(c, context), hash(n, made, context), hash(made, n),
                                                        hash(n, static_cast<u64>(k), context), hash(static_cast<u64>(k), context)}));
    }
    return made;
}

// A word that no rule foretold.
inline u64 Words::missed(std::size_t i, Role role, u64 real)
{
    const Kind kind = static_cast<Kind>(std::min<u64>(pick(kind_of(real), 4, 1, role, kinds_ & 0xfff), kKinds - 1));
    const std::size_t set = 2 + 2 * std::size_t{kind};
    const auto step = [&](u64 from, u64 unit) { return from + signed_number((real - from) / unit, set, role) * unit; };  // `unit` only where it is exact
    const auto steps = [&](u64 from) {
        const bool even = code_.code(((real - from) & 7) == 0, 40, {kind, hash(kind, role), hash(kind, from & 7), 0, 0, 0, 0}) != 0;
        return even ? from + signed_number(static_cast<u64>(static_cast<std::int64_t>(real - from) / 8), set, role) * 8 : step(from, 1);
    };
    switch (kind) {
    case kZero:
        return 0;
    case kSmall:
        return number(real, set, hash(role, last_[kSmall]));
    case kStart: {
        if (!free_.empty()) {
            // By its place among those of the class that no table has yet.
            const auto rank = [&](u32 f) { return std::lower_bound(free_.begin(), free_.end(), f) - free_.begin(); };
            const std::int64_t n = number_of(real), left = std::ssize(free_), from = rank(static_cast<u32>(function_ + 1));
            const std::int64_t to = n >= 0 ? rank(static_cast<u32>(n)) : left;
            const u64 after = static_cast<u64>(std::bit_width(static_cast<u64>(left - from))), before = static_cast<u64>(std::bit_width(static_cast<u64>(from)));
            if (code_.code(to < left && free_[static_cast<std::size_t>(to)] == n, 43,
                           {after, before, hash(after, before), found_ & 0xfff, kinds_ & 0xfff, 0, hash(after, before, found_ & 0xf)}) != 0) {
                const std::int64_t k = static_cast<std::int64_t>(static_cast<u64>(from) + signed_number(static_cast<u64>(to - from), 44, hash(after, before)));
                if (k < 0 || k >= left) {
                    good_ = false;
                    return 0;
                }
                return start(free_[static_cast<std::size_t>(k)]);
            }
        }
        const std::int64_t from = function_ >= 0 ? function_ : 0;
        const std::int64_t to = static_cast<std::int64_t>(static_cast<u64>(from) + signed_number(static_cast<u64>(number_of(real) - from), set, role));
        if (start(to) == 0)
            good_ = false;
        return start(to);
    }
    case kKnownClass: {
        const auto f = class_at_.find(real);
        const u64 back = number(f != class_at_.end() ? infos_.size() - f->second : 0, set, role);
        if (back == 0 || back > infos_.size()) {
            good_ = false;
            return 0;
        }
        return infos_[infos_.size() - back].address;
    }
    case kFar: {
        const auto rank = [&](u64 x) { return static_cast<u64>(std::lower_bound(far_.begin(), far_.end(), x) - far_.begin()); };
        const u64 from = rank(last_[kFar]), to = from + signed_number(rank(real) - from, set, role);
        if (to >= far_.size()) {
            good_ = false;
            return 0;
        }
        return far_[to];
    }
    case kCode:
        return step(last_[kCode] != 0 ? last_[kCode] : p_.code.address, 1);
    case kReadOnly:
        return steps(role == kPair || role == kPlain ? here(i) : last_[kReadOnly] != 0 ? last_[kReadOnly] : p_.read_only.address);
    case kConstant:
        return steps(last_[kConstant] != 0 ? last_[kConstant] : p_.constants_at.address);
    case kDataAt:
        return steps(last_[kDataAt] != 0 ? last_[kDataAt] : p_.data.address);
    case kSmallAt:
        return steps(last_[kSmallAt] != 0 ? last_[kSmallAt] : p_.small_data.address);
    case kRoom:
        return steps(last_[kRoom] != 0 ? last_[kRoom] : p_.room.address);
    case kSmallRoom:
        return steps(last_[kSmallRoom] != 0 ? last_[kSmallRoom] : p_.small_room.address);
    case kInside:
        return steps(last_[kInside] != 0 ? last_[kInside] : p_.places.empty() ? 0 : p_.places.front().address);
    default:
        break;
    }
    // Class identifiers of 16 bytes also stand in .rconst.
    const std::size_t count = p_.constants.size() / 8;
    if (!code_.reads() && !listed_) {
        listed_ = true;
        for (std::size_t k = 0; k < count; ++k)
            if (const u64 x = load64(&p_.constants[8 * k]); x >= 65536)
                constant_at_.emplace(x, static_cast<u32>(k));
    }
    const auto f = constant_at_.find(real);
    if (count != 0 && ask(f != constant_at_.end(), 10, role, 0)) {
        const u64 at = constant_ + signed_number((f != constant_at_.end() ? f->second : 0) - constant_, set, 0);
        if (at >= count) {
            good_ = false;
            return 0;
        }
        constant_ = at;
        if (at + 1 < count)
            next_identifier_ = 8 * static_cast<std::size_t>(at) + 8;
        return load64(&p_.constants[8 * static_cast<std::size_t>(at)]);
    }
    u64 x = real;
    literal(x, 8);
    return x;
}

// Codes the word i, which the rules asked before foretell.
inline u64 Words::word(std::size_t i, Role role, u64 column)
{
    guess(kIsZero, 0);
    if (table_at_.count(here(i) + 16) != 0)
        guess(kNextString, kMark);
    if (const auto f = follows_.find(before_); f != follows_.end())
        guess(kFollows, f->second);
    if (const auto f = follow_two_.find(hash(before_, before2_)); f != follow_two_.end())
        guess(kTwoFollow, f->second);
    const u64 real = real_.empty() ? 0 : load64(&real_[8 * i]);
    // The most trusted guess first.
    for (Guess& g : guesses_)
        for (std::size_t r = 0; r < kRules; ++r)
            if ((g.rules >> r & 1) != 0)
                g.miss = static_cast<u32>(u64{g.miss} * (65536 - trust_[role][r]) >> 16);
    std::stable_sort(guesses_.begin(), guesses_.end(), [](const Guess& a, const Guess& b) { return a.miss < b.miss; });
    constexpr std::size_t kMost = 10;
    u64 made = 0;
    std::size_t rank = 0;
    for (; rank < std::min(kMost, guesses_.size()); ++rank) {
        const Guess& g = guesses_[rank];
        std::size_t best = 0;
        for (std::size_t r = 1; r < kRules; ++r)
            if ((g.rules >> r & 1) != 0 && ((g.rules >> best & 1) == 0 || trust_[role][r] > trust_[role][best]))
                best = r;
        const u64 at = hash(role, rank), kind = g.value == 0 ? 0 : g.value == kMark ? 1 : g.value < 65536 ? 2 : 3;
        if (code_.code(g.value == real,
                       48 + std::min<std::size_t>(rank, 3) +
                           (role == kFunction ? 4
                            : role == kPlain  ? 8
                                              : 0),
                       {hash(at, g.rules), hash(at, best, history_[role][best] & 63), hash(at, column, best), hash(at, g.rules, found_ & 0xff),
                        hash(at, kind, kinds_ & 0xffff), hash(at, g.rules, kinds_ & 0xff, found_ & 0xffff), hash(at, g.miss >> 11, best)}) != 0) {
            made = g.value;
            break;
        }
    }
    const bool found = rank < std::min(kMost, guesses_.size());
    std::size_t by = kRules;
    if (!found)
        made = missed(i, role, real);
    else
        for (std::size_t r = 0; r < kRules; ++r)
            if ((guesses_[rank].rules >> r & 1) != 0 && (by == kRules || trust_[role][r] > trust_[role][by]))
                by = r;
    for (std::size_t r = 0; r < kRules; ++r)
        if ((asked_ >> r & 1) != 0) {
            const bool right = said_[r] == made;
            trust_[role][r] = static_cast<std::uint16_t>(trust_[role][r] + ((right ? 65535 - trust_[role][r] : -int{trust_[role][r]}) >> 5));
            history_[role][r] = static_cast<std::uint8_t>(history_[role][r] << 1 | (right ? 1 : 0));
        }
    guesses_.clear();
    asked_ = 0;
    identifier_ = std::exchange(next_identifier_, 0);
    // What the word leaves behind.
    store64(&out_[8 * i], made);
    known_[i] = 1;
    const Kind kind = kind_of(made);
    if (kind == kStart) {
        const std::int64_t f = number_of(made);
        step_ = f - function_;
        function_ = f;
        if (used_[static_cast<std::size_t>(f)] == 0)
            fresh_ = f;
        used_[static_cast<std::size_t>(f)] = 1;
    }
    if (role != kName)
        last_[kind] = made;
    if (role == kPlain || role == kFunction) {
        if (before_ != 0) {
            follows_[before_] = made;
            follow_two_[hash(before_, before2_)] = made;
        }
        before2_ = before_;
        before_ = made;
    }
    kinds_ = kinds_ << 4 | kind;
    found_ = found_ << 4 | std::min<u64>(rank, 7) | (found && by != kIsZero ? 8 : 0);
    return made;
}

// Codes what describes a class, from the word t on (behind its first pair, if
// it has one); returns its number.
inline std::size_t Words::info(std::size_t t)
{
    const std::size_t n = known_.size(), self = infos_.size();
    infos_.emplace_back();
    infos_[self].at = t;
    infos_[self].address = here(t);
    const auto unknown = [&](std::size_t i) { return i < n && known_[i] == 0; };
    // Its name comes first: the others follow from it.
    u64 name = 0;
    if (unknown(t + 1)) {
        const auto after = [&](u64 x) { return seen_text(x).after; };
        if (last_name_ != 0)
            guess(kNextName, after(last_name_));
        u64 x = last_name_ != 0 ? last_name_ : p_.constants_at.address;
        for (int k = 0; k < 4096 && inside(p_.constants_at, x); ++k) {
            x = after(x);
            if (opens_.count(seen_text(x).name) != 0) {
                guess(kEarlierName, x);
                break;
            }
        }
        const std::int64_t f = function_;
        const u64 pointer = word(t + 1, kName, 0);
        function_ = f;
        if (last_name_ == 0 || pointer != after(last_name_))
            opens_[hash_text(text(pointer))] = 1;
        last_name_ = pointer;
        last_[kConstant] = pointer;
        name = hash_text(text(pointer));
        infos_[self].method_class = class_of(text(pointer));
    }
    infos_[self].name = name;
    latest_[name] = self;
    if (const auto c = class_names_.find(here(t)); c != class_names_.end())
        infos_[self].method_class = c->second;
    const Class* const seen = classes_.count(name) != 0 ? &classes_.at(name) : nullptr;
    if (unknown(t)) {
        guess(kIsLast, last_[kFar]);
        guess(kFarUp, type_table_);
        type_table_ = word(t, kTypeTable, 0);
    }
    u64 thrown = 0;
    if (unknown(t + 2)) {
        if (seen != nullptr && seen->far_throw != 0)
            guess(kSameClass, seen->far_throw);
        if (const auto f = throws_.find(infos_[self].method_class); f != throws_.end())
            guess(kByName, f->second);
        if (const auto f = throws_.find(hash(name, 1)); f != throws_.end())
            guess(kSameStep, f->second);
        guess(kUp, last_throw_ + 8);
        thrown = word(t + 2, kThrow, 0);
        throws_[hash(name, 1)] = thrown;
        if (kind_of(thrown) != kFar && thrown > last_throw_)
            last_throw_ = thrown;
        if (infos_[self].method_class == 0)
            if (const auto c = class_names_.find(thrown); c != class_names_.end())
                infos_[self].method_class = c->second;
    }
    class_at_[here(t)] = self;
    if (unknown(t + 3)) {
        const u64 of = infos_[self].method_class;
        if (const auto f = by_name_.find(hash(destructor_name_, of)); f != by_name_.end())
            guess(kByName, f->second);
        guess(kUp, start(function_ + 1));
        infos_[self].destructor = word(t + 3, kDestructor, seen == nullptr ? 0 : 1 + seen->destructor);
    }
    Class& c = classes_[name];
    c.far_throw = kind_of(thrown) == kFar ? thrown : 0;
    c.destructor = infos_[self].destructor != 0;
    // No bases, or a list that comes later (`rest`).
    if (unknown(t + 4)) {
        const u64 list = real_.empty() ? 0 : load64(&real_[8 * (t + 4)]);
        if (ask(list == 0, 0, seen == nullptr ? 0 : seen->bases.empty() ? 1 : 2, name)) {
            word(t + 4, kBases, 0);
            c.bases.clear(), c.pairs.clear();
        } else
            waiting_.push_back(self);
    }
    return self;
}

// Codes what follows a class, from the word `at` on, until every class that
// waits for the list of its bases has it: pairs for its further tables, other
// classes, lists. Returns where that ends.
inline std::size_t Words::rest(std::size_t at)
{
    const std::size_t n = known_.size();
    const auto unknown = [&](std::size_t i) { return i < n && known_[i] == 0; };
    u64 last = 1;  // 1 after a class, 2 after a pair, 3 after a list
    while (!waiting_.empty() && waiting_.size() < 256 && at + 1 < n) {
        const std::size_t newest = waiting_.back(), t = infos_[newest].at, pairs = infos_[newest].offsets.size();
        const auto known_class = classes_.find(infos_[newest].name);
        const Class* const seen = known_class != classes_.end() ? &known_class->second : nullptr;
        const u64 more = seen == nullptr ? 0 : pairs < seen->pairs.size() ? 1 : pairs == seen->pairs.size() ? 2 : 3;
        std::size_t whose = waiting_.size();
        if (!real_.empty())
            for (std::size_t k = waiting_.size(); k-- > 0 && whose == waiting_.size();)
                if (load64(&real_[8 * (infos_[waiting_[k]].at + 4)]) == here(at))
                    whose = k;
        const u64 state = last * 4 + std::min<u64>(waiting_.size(), 3);
        if (ask(whose < waiting_.size(), 1, hash(state, more), hash(std::min<std::size_t>(pairs, 6), last))) {
            if (waiting_.size() > 1 && !ask(whose + 1 == waiting_.size(), 2, state, last_list_)) {
                last_list_ = 1;
                whose = ask(whose == 0, 3, state, 0) ? 0 : static_cast<std::size_t>(pick(whose, 8, 46, 0, 0));
            } else
                last_list_ = 0, whose = waiting_.size() - 1;
            if (whose >= waiting_.size()) {
                good_ = false;
                break;
            }
            const std::size_t self = waiting_[whose];
            waiting_.erase(waiting_.begin() + static_cast<std::ptrdiff_t>(whose));
            guess(kIsHere, here(at));
            word(infos_[self].at + 4, kBases, 1);
            Class& c = classes_[infos_[self].name];
            infos_[self].bases = list_of_bases(at, self, &c);
            c.bases = infos_[self].bases;
            c.pairs = infos_[self].offsets;
            last = 3;
            continue;
        }
        if (seen != nullptr && pairs < seen->pairs.size())
            guess(kSameClass, seen->pairs[pairs]);
        guess(kFarUp, type_table_);
        guess(kUp, (pairs != 0 ? infos_[newest].offsets.back() : 0) + 8);
        const u64 x = known_[at] != 0 ? take(at) : word(at, kOffset, state);
        guesses_.clear();
        asked_ = 0;
        if (x != 0 && x == type_table_ && unknown(at + 1)) {
            info(at);
            at += 5;
            last = 1;
            continue;
        }
        if (x >= 65536)
            break;
        if (unknown(at + 1)) {
            guess(kIsHere, x == 0 ? here(at + 2) : here(t));
            word(at + 1, kClass, x == 0 ? 0 : 1);
        }
        const u64 of = take(at + 1);
        expect(here(at));
        if (x == 0 && of == here(at + 2) && unknown(at + 2) && at + 7 <= n) {
            owners_[here(at)] = {info(at + 2), 0};
            at += 7;
            last = 1;
        } else if (const auto c = class_at_.find(of); c != class_at_.end()) {
            infos_[c->second].offsets.push_back(x);
            owners_[here(at)] = {c->second, infos_[c->second].offsets.size()};
            at += 2;
            last = 2;
        } else
            break;
    }
    for (const std::size_t k : waiting_)
        if (unknown(infos_[k].at + 4))
            word(infos_[k].at + 4, kBases, 2);
    waiting_.clear();
    return at;
}

// Codes the pair at the word t, and the class it leads to if nothing did
// before; false when it is no such pair.
inline bool Words::pair(std::size_t t)
{
    const auto unknown = [&](std::size_t i, std::size_t count) {
        for (; count != 0; ++i, --count)
            if (i >= known_.size() || known_[i] != 0)
                return false;
        return true;
    };
    if (!unknown(t, 2))
        return false;
    const u64 offset = word(t, kOffset, 0);
    guess(kIsHere, here(t + 2));
    const u64 of = word(t + 1, kClass, 0);
    expect(here(t));
    if (const auto known = class_at_.find(of); known != class_at_.end()) {
        owners_[here(t)] = {known->second, offset == 0 ? std::size_t{0} : std::size_t{1}};
        return true;
    }
    if (!inside(at_, of) || ((of - at_.address) & 7) != 0)
        return false;
    const std::size_t s = static_cast<std::size_t>((of - at_.address) / 8);
    if (!unknown(s, 5))
        return false;
    const std::size_t made = infos_.size();
    if (s >= 2 && s != t + 2 && unknown(s - 2, 2)) {  // the pair of its first table
        word(s - 2, kOffset, 0);
        guess(kIsHere, here(s));
        word(s - 1, kClass, 0);
        expect(here(s - 2));
        owners_[here(s - 2)] = {made, 0};
    }
    info(s);
    if (s == t + 2)
        owners_[here(t)] = {made, 0};
    end_ = std::max(end_, rest(s + 5));
    owners_.emplace(here(t), Owner{made, 0});
    return true;
}

// The list of the bases of a class, from the word `at` on, which is moved to its end.
inline std::vector<Words::Base> Words::list_of_bases(std::size_t& at, std::size_t self, const Class* seen)
{
    std::vector<Base> bases;
    const auto unknown = [&](std::size_t i) { return i < known_.size() && known_[i] == 0; };
    while (bases.size() < kTable && unknown(at) && unknown(at + 1) && unknown(at + 2)) {
        const std::size_t k = bases.size(), column = std::min<std::size_t>(k, 7);
        const Base* const same = seen != nullptr && k < seen->bases.size() ? &seen->bases[k] : nullptr;
        const Base before = k != 0 ? bases.back() : Base{};
        Base x;
        if (same != nullptr) {
            if (same->name == 0)
                guess(kSameClass, same->word);
            else if (const auto f = latest_.find(same->name); f != latest_.end())
                guess(kSameClass, here(infos_[f->second].at));
        }
        guess(kUp, here(infos_.back().at));
        if (self > 0)
            guess(kDown, here(infos_[self - 1].at));
        const auto follow = [&](Rule r, u64 key) {
            if (const auto f = follows_.find(key); f != follows_.end())
                guess(r, f->second);
        };
        follow(kFamilyStep, hash(before.word, 1, program_));
        follow(kAgainStep, hash(before.word, before.flags, 2, program_));
        const auto named = [&](Rule r, u64 key) {
            if (const auto f = next_base_.find(key); f != next_base_.end()) {
                if (f->second.name == 0)
                    guess(r, f->second.word);
                else if (const auto l = latest_.find(f->second.name); l != latest_.end())
                    guess(r, here(infos_[l->second].at));
            }
        };
        const Base before2 = k > 1 ? bases[k - 2] : Base{};
        const bool opens = k == 0 || (before.flags & 16) != 0;  // the first of the bases of a base
        named(kEarlierName, hash(before.name, before.flags));
        if (opens)
            named(kIsLast, 0);
        if (unit_ < self)
            guess(kFresh, here(infos_[unit_].at));
        named(kNextName, hash(before.name, before2.name, before.flags, 1));
        // The list of the class described last, then that class itself.
        if (const Info& d = infos_[infos_.size() - (self + 1 == infos_.size() && self > 0 ? 2 : 1)]; k < d.bases.size())
            guess(kOfBase, d.bases[k].word);
        else if (k == d.bases.size())
            guess(kOfBase, here(d.at));
        x.word = word(at, kBase, column);
        follows_[hash(before.word, 1, program_)] = follows_[hash(before.word, before.flags, 2, program_)] = x.word;
        if (const auto c = class_at_.find(x.word); c != class_at_.end())
            x.name = infos_[c->second].name, x.method_class = infos_[c->second].method_class;
        else if (const auto m = class_names_.find(x.word); m != class_names_.end())
            x.method_class = m->second;
        const Base left{x.name, x.word, 0, 0, 0};
        if (opens && x.name != 0)
            next_base_[0] = left;
        next_base_[hash(before.name, before.flags)] = next_base_[hash(before.name, before2.name, before.flags, 1)] = left;
        if (same != nullptr)
            guess(kSameClass, same->offset);
        guess(kIsLast, before.offset);
        const std::vector<u64>& offsets = infos_[self].offsets;
        if (const auto f = std::upper_bound(offsets.begin(), offsets.end(), before.offset); f != offsets.end())
            guess(kNextName, *f);
        x.offset = word(at + 1, kBaseOffset, hash(column, before.flags));
        if (same != nullptr)
            guess(kSameClass, same->flags);
        guess(kUp, 0x16);
        guess(kDown, 0xc);
        guess(kAgainStep, 0x14);
        x.flags = word(at + 2, kBaseFlags, hash(column, before.flags));
        bases.push_back(x);
        at += 3;
        if ((x.flags & 2) != 0)
            break;
    }
    return bases;
}

// Codes a table of virtual functions from the word i on, up to the next mark.
inline void Words::functions(std::size_t i, const Owner& o)
{
    const Info& me = infos_[o.info];
    Table table;
    table.program = program_;
    // Relatives: the last table of the same class; those of its bases at the
    // offset of this table, the nearest first; the last ones of other classes
    // with such a base.
    std::vector<const Table*> bases, cousins;
    std::vector<u64> families;
    std::vector<u64> classes{me.method_class};
    const Table* same = nullptr;
    if (const auto f = table_of_.find(hash(me.name, o.table)); f != table_of_.end())
        same = &tables_[f->second];
    const u64 offset = o.table == 0 || o.table > me.offsets.size() ? 0 : me.offsets[o.table - 1];
    for (std::size_t k = me.bases.size(), left = kBasesUsed; k-- > 0 && left-- > 0;) {
        const Base& b = me.bases[k];
        classes.push_back(b.method_class);
        if (b.offset != offset)
            continue;
        const u64 id = b.name != 0 ? b.name : b.word;
        families.push_back(id);
        if (const auto f = table_of_.find(hash(id, 0)); f != table_of_.end())
            bases.push_back(&tables_[f->second]);
        if (const auto f = family_of_.find(id); f != family_of_.end())
            cousins.push_back(&tables_[f->second]);
    }
    const auto slot = [](const Table* t, std::size_t j) -> const Slot* { return t != nullptr && j < t->slots.size() ? &t->slots[j] : nullptr; };
    const auto first = [&](const std::vector<const Table*>& all, std::size_t j) -> const Table* {
        for (const Table* const t : all)
            if (j < t->slots.size())
                return t;
        return nullptr;
    };
    const auto stepped = [&](const Table* f, std::size_t j) -> u64 {
        const Slot* const a = slot(f, j);
        if (a == nullptr || a->number < 0 || function_ < 0)
            return 0;
        for (std::size_t k = j; k-- > 0;)
            if (f->slots[k].number >= 0)
                return k < table.slots.size() && table.slots[k].number >= 0 ? start(table.slots[k].number + a->number - f->slots[k].number) : 0;
        return 0;
    };
    free_.clear();
    if (const auto f = of_class_.find(me.method_class); me.method_class != 0 && f != of_class_.end())
        for (const u32 k : f->second)
            if ((before_name_[k] != 0) == (o.table != 0))
                free_.push_back(k);
    for (std::size_t j = 0; j < kTable && i < known_.size() && known_[i] == 0; ++i, ++j) {
        const Table* const of_base = first(bases, j);
        const Table* const of_family = first(cousins, j);
        if (same != nullptr) {
            if (const Slot* const s = slot(same, j); s == nullptr)
                guess(kSameClass, kMark);
            else {
                if (const u64 x = s->word == 0 ? 0 : resolve(*s, same->program, {}); x != 0 || s->word == 0)
                    guess(kSameClass, x);
                if (const u64 x = stepped(same, j); x != 0)
                    guess(kSameStep, x);
            }
        }
        if (const Slot* const s = slot(of_base, j); s != nullptr) {
            if (const u64 x = resolve(*s, of_base->program, {}); x != 0)
                guess(kOfBase, x);
            if (const u64 x = resolve(*s, of_base->program, classes); x != 0)
                guess(kByName, x);
        }
        if (const Slot* const s = slot(of_family, j); s != nullptr) {
            if (const u64 x = resolve(*s, of_family->program, classes); x != 0)
                guess(kEarlierName, x);
            if (const u64 x = stepped(of_family, j); x != 0)
                guess(kFamilyStep, x);
        } else if (!cousins.empty())
            guess(kEarlierName, kMark);
        guess(kIsMark, kMark);
        if (function_ >= 0) {
            if (const u64 x = start(function_ + 1))
                guess(kUp, x);
            if (const u64 x = start(function_ - 1))
                guess(kDown, x);
            if (const u64 x = start(function_ + step_))
                guess(kAgainStep, x);
        }
        if (fresh_ >= 0)
            if (const u64 x = start(fresh_ + 1))
                guess(kFresh, x);
        if (me.destructor != 0)
            guess(kIsDestructor, me.destructor);
        // The first function without a name that leads to the one of the name
        // that the table of a relative has here, and that no table has yet.
        if (o.table != 0)
            for (const Slot* const s : {slot(of_family, j), slot(of_base, j)})
                if (s != nullptr && s->name.rest != 0)
                    if (const auto f = by_name_.find(hash(s->name.rest, me.method_class)); f != by_name_.end())
                        if (const std::int64_t to = number_of(f->second); to > 0) {
                            std::int64_t k = to;
                            while (k > 0 && before_name_[static_cast<std::size_t>(k - 1)] == to - k + 1 && used_[static_cast<std::size_t>(k - 1)] == 0)
                                --k;
                            if (k != to)
                                guess(kThunk, start(k));
                        }
        std::erase_if(free_, [&](u32 f) { return used_[f] != 0; });
        if (!free_.empty() && function_ >= 0) {
            const auto next = std::upper_bound(free_.begin(), free_.end(), static_cast<u32>(function_));
            if (next != free_.end())
                guess(kOfClass, starts_[*next]);
            if (next != free_.end() && next + 1 != free_.end())
                guess(kNextThunk, starts_[next[1]]);
            if (next != free_.begin())
                guess(kBeforeOfClass, starts_[next[-1]]);
        }
        const u64 x = word(i, kFunction, std::min<std::size_t>(j, 15));
        if (x == kMark)
            break;
        table.slots.push_back(describe(x));
    }
    free_.clear();
    const u32 at = static_cast<u32>(tables_.size());
    tables_.push_back(std::move(table));
    table_of_[hash(me.name, o.table)] = at;
    for (const u64 id : families)
        family_of_[id] = at;
}

inline void Words::plain_guesses(std::size_t i)
{
    guess(kIsMark, kMark);
    const auto back = [&](Rule r, std::size_t k) {
        if (i >= k && known_[i - k] != 0)
            guess(r, load64(&out_[8 * (i - k)]));
    };
    back(kIsLast, 1);
    back(kBack2, 2);
    back(kBack4, 4);
    back(kBack8, 8);
    if (last_[kConstant] != 0)
        guess(kNextString, last_[kConstant] + (text(last_[kConstant]).size() / 8 + 1) * 8);
    if (function_ >= 0)
        if (const u64 x = start(function_ + 1))
            guess(kUp, x);
    // Tables of (pointer, size): what they point to often follows closely.
    if (i > 0 && known_[i - 1] != 0)
        if (const u64 size = take(i - 1); size < 65536 && i > 1 && known_[i - 2] != 0)
            size_[kinds_ >> 4 & 15] = size;
    const auto after = [&](Rule r, Kind k) {
        if (last_[k] != 0 && size_[k] != 0)
            guess(r, last_[k] + (size_[k] + 7) / 8 * 8);
    };
    after(kAfterData, kDataAt);
    after(kAfterSmall, kSmallAt);
    after(kAfterConstant, kConstant);
    if (identifier_ != 0)
        guess(kIdentifier, load64(&p_.constants[identifier_]));
}

// Bytes that stay as they are.
inline bool Words::literal(u64& x, std::size_t bytes)
{
    if (!code_.reads()) {
        for (std::size_t k = 0; k < bytes; ++k)
            literals_->push_back(static_cast<std::uint8_t>(x >> 8 * k));
        return true;
    }
    if (kept_.size() - *taken_ < bytes)
        return good_ = false;
    x = 0;
    for (std::size_t k = 0; k < bytes; ++k)
        x |= u64{kept_[(*taken_)++]} << 8 * k;
    return true;
}

// Codes a section where most words are numbers: which words are pointers, and
// those; the numbers go to their stream as they are.
inline bool Words::numbers_and_pointers()
{
    u64 pointers = 0;  // a bit for each of the last words
    for (std::size_t i = 0; i < known_.size() && good_; ++i) {
        const u64 real = real_.empty() ? 0 : load64(&real_[8 * i]), last = i > 0 ? take(i - 1) : 0;
        const u64 like = last == 0 ? 0 : (pointers & 1) != 0 ? 1 : last < 65536 ? 2 : 3;
        const bool pointer = code_.code(kind_of(real) > kOther, 47,
                                        {pointers & 0xff, hash(pointers & 0xffff, 1), hash(pointers & 0xf, like), hash(kinds_ & 0xffff, 2), hash(kinds_ & 0xff, last, 3),
                                         hash(pointers >> 1 & 0x55, 4), hash(pointers & 0x888888, 5)}) != 0;
        if (pointer) {
            plain_guesses(i);
            word(i, kNumbers, 0);
        } else {
            u64 x = real;
            if (!literal(x, 8))
                return false;
            store64(&out_[8 * i], x);
            known_[i] = 1;
            kinds_ = kinds_ << 4 | kind_of(x);
        }
        pointers = pointers << 1 | (pointer ? 1 : 0);
    }
    return good_;
}

inline bool Words::section(Role role, const Place& at, View real, std::span<std::uint8_t> out)
{
    const std::size_t n = out.size() / 8;
    at_ = at, real_ = real, out_ = out;
    known_.assign(n, 0);
    expected_.clear();
    next_expected_ = end_ = unit_ = 0;
    function_ = -1, step_ = 1, fresh_ = -1, before_ = before2_ = 0;
    kinds_ = found_ = 0;
    last_throw_ = 0;
    good_ = true;
    // The bytes after the last whole word stay as they are.
    for (std::size_t i = 8 * n; i < out.size(); ++i) {
        u64 x = real.empty() ? 0 : real[i];
        if (!literal(x, 1))
            return false;
        out[i] = static_cast<std::uint8_t>(x);
    }
    if (role == kNumbers)
        return numbers_and_pointers();
    for (std::size_t i = 0; i < n && good_;) {
        if (known_[i] != 0) {
            ++i;
            continue;
        }
        // A class that no table led to?
        if (type_table_ != 0 && i + 7 <= n && known_[i + 1] == 0) {
            const auto is = [&](std::size_t k, u64 v) { return !real_.empty() && i + k < n && load64(&real_[8 * (i + k)]) == v; };
            const u64 after = i == end_ ? 1 : 0;
            const bool bare = is(0, type_table_);
            if (ask(bare || (is(0, 0) && is(1, here(i + 2)) && is(2, type_table_)), 4 + after, hash(kinds_ & 0xfff, i & 1), found_ & 0xff)) {
                if (!ask(bare, 7, after, 0))
                    pair(i);
                else {
                    info(i);
                    end_ = std::max(end_, rest(i + 5));
                }
                while (i < n && known_[i] != 0)
                    ++i;
                continue;
            }
        }
        plain_guesses(i);
        u64 x = word(i, role, 0);
        ++i;
        while (x == kMark && i < n && known_[i] == 0 && good_) {
            const u64 end = infos_.empty() ? 0 : here(end_);
            if (next_expected_ < expected_.size())
                guess(kNextName, expected_[next_expected_]);
            if (next_expected_ + 1 < expected_.size())
                guess(kTwoFollow, expected_[next_expected_ + 1]);
            if (end_ > i)
                guess(kUp, end);
            const u64 to = word(i, kPair, (next_expected_ < expected_.size() ? 1u : 0u) | (end_ > i ? 2u : 0u));
            ++i;
            if (owners_.count(to) == 0) {
                const std::size_t t = static_cast<std::size_t>((to - at.address) / 8);
                if (t > end_)
                    unit_ = infos_.size();
                if (!inside(at, to) || ((to - at.address) & 7) != 0 || t < i || !pair(t))
                    break;
            }
            const auto e = std::lower_bound(expected_.begin(), expected_.end(), to);
            next_expected_ = static_cast<std::size_t>(e - expected_.begin()) + 1;
            functions(i, owners_.at(to));
            while (i < n && known_[i] != 0)
                ++i;
            x = i > 0 && i <= n ? load64(&out_[8 * (i - 1)]) : 0;
        }
    }
    return good_;
}

}  // namespace alpha_word_detail
}  // namespace flz::detail
