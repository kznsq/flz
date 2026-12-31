// The data of an Alpha program that its code names by distance from the
// global pointer: strings, constants, tables. Where they lie is another place
// in every program, but what lies there is known, as the data are unpacked
// before the code, and it is often the same: the same message, the same
// number. So an address is told by what is found at it, as the entries of the
// table of addresses are told by their names (alpha_entries.hpp).
//
//   DataTable       what lies at an address, and where in this program lies
//                   what the code named before, here or in another one.
//   AddressRanking  which address an instruction names next.
#pragma once

#include <algorithm>
#include <array>
#include <bit>
#include <cstddef>
#include <cstdint>
#include <span>

#include "candidate_ranking.hpp"
#include "decision_coding.hpp"
#include "memory_ranking.hpp"
#include "page_memory.hpp"

namespace flz::detail {
namespace instruction_detail {

// A section of data beside the code, by the address of its first byte.
struct AlphaData {
    std::uint64_t address = 0;
    std::span<const std::uint8_t> bytes;
};

class DataTable {
public:
    static constexpr std::uint64_t kNowhere = 0;
    static constexpr std::uint64_t bytes() { return (sizeof(std::uint32_t) + sizeof(Place)) << kBits; }

    // The code of another program follows, with these sections of data.
    void start(std::span<const AlphaData> data)
    {
        data_ = data;
        count_ = 0;
        for (const AlphaData& s : data_)
            for (std::size_t at = 0; at < s.bytes.size() && count_ < places_.size(); at += kStep)
                if (const std::uint32_t c = content_of(s.bytes.subspan(at)); c != 0 && met_[slot_of(c)] == c)
                    places_[count_++] = {c, s.address + at};
        std::sort(places_.begin(), places_.begin() + static_cast<std::ptrdiff_t>(count_), before);
    }
    // The number of the section that `address` lies in; that of all of them where it is none.
    std::size_t section_of(std::uint64_t address) const
    {
        return static_cast<std::size_t>(std::find_if(data_.begin(), data_.end(), [&](const AlphaData& s) { return address - s.address < s.bytes.size(); }) - data_.begin());
    }
    // A number, even, for what lies at `address`; 0 where nothing is known of it.
    std::uint32_t content(std::uint64_t address) const
    {
        const std::size_t k = section_of(address);
        return k < data_.size() ? content_of(rest(k, address)) : 0;
    }
    // What kind of data lies at `address`, below 8: a text, a number that may be an address, or something else; plus 4 where zeros stand before it.
    std::uint32_t kind(std::uint64_t address) const
    {
        const std::size_t k = section_of(address);
        if (k == data_.size())
            return 0;
        const std::span<const std::uint8_t> b = rest(k, address);
        const bool begins = address != data_[k].address && *(b.data() - 1) == 0;
        return (text_length(b) != 0 ? 1u : b.size() >= 8 && b[6] == 0 && b[7] == 0 && b[5] != 0xff ? 2u : 3u) + (begins ? 4u : 0u);
    }
    // Where the data after those at `address` begin: behind the text there and the zeros that end it, or 16 bytes on.
    std::uint64_t next(std::uint64_t address) const
    {
        const std::size_t k = section_of(address);
        const std::size_t n = k < data_.size() ? text_length(rest(k, address)) : 0;
        return n == 0 ? address + 16 : (address + n + kStep) / kStep * kStep;
    }
    // The places nearest to `address`, above and below, where `content` lies in this program, of what was named before it.
    std::array<std::uint64_t, 2> near(std::uint32_t content, std::uint64_t address) const
    {
        const auto end = places_.begin() + static_cast<std::ptrdiff_t>(count_), above = std::upper_bound(places_.begin(), end, Place{content, address}, before);
        return {above != end && above->content == content ? above->address : kNowhere, above != places_.begin() && (above - 1)->content == content ? (above - 1)->address : kNowhere};
    }
    // The code named `content`.
    void learn(std::uint32_t content) { met_[slot_of(content)] = content; }

private:
    static constexpr std::size_t kStep = 8;   // bytes from one place that is looked at to the next
    static constexpr std::size_t kTold = 16;  // so many bytes tell what lies at a place
    static constexpr int kBits = 16;
    struct Place {
        std::uint32_t content = 0;
        std::uint64_t address = 0;
    };
    static bool before(const Place& a, const Place& b) { return a.content != b.content ? a.content < b.content : a.address < b.address; }
    static std::size_t slot_of(std::uint32_t content) { return content * 0x9E3779B1u >> (32 - kBits); }

    std::span<const std::uint8_t> rest(std::size_t k, std::uint64_t address) const { return data_[k].bytes.subspan(static_cast<std::size_t>(address - data_[k].address)); }
    // The length of the text at the start of `b`, which a zero ends; 0 where there is none, or a long one.
    static std::size_t text_length(std::span<const std::uint8_t> b)
    {
        constexpr std::size_t kLongest = 512;
        std::size_t n = 0;
        while (n < std::min(b.size(), kLongest) && b[n] >= 9 && b[n] < 127)
            ++n;
        return n < b.size() && b[n] == 0 ? n : 0;
    }
    static std::uint32_t content_of(std::span<const std::uint8_t> b)
    {
        std::size_t n = std::min(b.size(), kTold), text = 0;
        while (text < n && b[text] >= 9 && b[text] < 127)
            ++text;
        if (text != 0 && text < n && b[text] == 0)
            n = text;
        std::uint64_t h = n;
        bool zeros = true;
        for (std::size_t k = 0; k < n; ++k) {
            h = (h ^ b[k]) * 0x100000001B3u;
            zeros = zeros && b[k] == 0;
        }
        return zeros ? 0 : std::max(static_cast<std::uint32_t>(word_detail::mix(h) >> 32) & ~1u, 2u);
    }

    std::span<const AlphaData> data_;
    PageVector<std::uint32_t> met_ = PageVector<std::uint32_t>(std::size_t{1} << kBits);  // what the code named
    PageVector<Place> places_ = PageVector<Place>(std::size_t{1} << kBits);              // where that lies in this program, sorted
    std::size_t count_ = 0;
};

// The candidates are the addresses named last, those of what came after the
// same contexts before, in any program, and those next to the ones that were
// new last: compilers put constants down in the order in which the code needs them.
class AddressRanking {
public:
    static constexpr std::size_t kFacts = 12, kContexts = 5, kWays = 4, kLast = 16, kNext = 10, kMost = kLast + 3 * kContexts * kWays + 2 * kNext + 8;
    using Addresses = field_detail::Ranking<kFacts, kMost, 16>;
    // `halvings`: how often the usual size of the table of its ranking is halved.
    static constexpr std::uint64_t bytes(int halvings) { return Addresses::bytes(Addresses::halved(halvings)) + After::bytes(kAfterBits) + sizeof(Use) * kUses; }
    explicit AddressRanking(int halvings) : addresses_(Addresses::halved(halvings)) {}

    struct Asked {
        std::size_t set = 0;                       // chooses the weights
        std::uint64_t what = 0;                    // the operation and the kind of the register
        std::uint64_t from = 0;                    // the address in the pointer
        std::uint64_t before = 0;                  // the instruction before
        std::uint64_t owner = 0, method = 0;       // the class of this function, and its method
        std::uint64_t argument = 0;                // the type of the argument that the register is for
        std::uint32_t function = 0;                // counts them
        std::array<std::uint32_t, 5> guessed{};    // what repeats say, as DataTable::content; 0: nothing
    };

    // The code of another program follows.
    void start()
    {
        ++program_;
        count_last_ = 0;
        newest_ = {};
    }

    field_detail::Votes weigh(const Asked& a, const DataTable& data)
    {
        using field_detail::short_hash;
        using word_detail::hash;
        contexts_ = {hash(hash(a.what, before_), 1), hash(hash(before_, two_before_), 2), hash(hash(a.owner, a.method), 3), hash(hash(hash(a.owner, a.method), before_), 4),
                     hash(hash(a.what, a.before), 5)};
        count_ = 0;
        const auto put = [&](std::uint64_t address, std::uint32_t met, std::uint32_t way) {
            const std::uint64_t d = address - a.from + 0x8000;
            if (address == DataTable::kNowhere || d > 0xffff)
                return;
            const auto end = list_.begin() + static_cast<std::ptrdiff_t>(count_);
            auto at = std::find_if(list_.begin(), end, [&](const Candidate& c) { return c.address == address; });
            if (at == end) {
                if (count_ == kMost)
                    return;
                *at = {address};
                ++count_;
            }
            at->met |= met;
            if (at->way == 0)
                at->way = way;
        };
        // What came before lies at the place named last, or next to what was new last.
        const auto place = [&](std::uint32_t content, std::uint32_t met) {
            if (content == 0)
                return;
            if (const Use& u = uses_[slot_of(content)]; u.program == program_ && u.content == content)
                put(u.address, met, 1);
            const std::array<std::uint64_t, 2> near = data.near(content, newest_[0]);
            put(near[0], met, 2);
            put(near[1], met, 3);
        };
        for (std::size_t k = 0; k < count_last_; ++k)
            put(last_[k], 0, 10 + static_cast<std::uint32_t>(std::min<std::size_t>(k, 5)));
        for (const std::uint32_t g : a.guessed)
            place(g, 0);
        for (std::size_t c = 0; c < kContexts; ++c) {
            const std::span<const std::uint32_t> came = after_.find(contexts_[c]);
            for (std::size_t k = 0; k < came.size(); ++k)
                place(came[k], field_detail::met_at(c, k));
        }
        for (std::uint32_t t = 0; t < newest_.size(); ++t)
            if (const std::uint64_t n = newest_[t]; n != DataTable::kNowhere) {
                const std::array<std::uint64_t, kNext> near{data.next(n), n + 8, n + 16, n - 16, n - 8, n + 24, n + 32, n - 32, n + 48, n - 48};
                for (std::uint32_t k = 0; k < near.size(); ++k)
                    put(near[k], 0, 20 + k + 16 * t);
            }
        if (count_last_ != 0)
            for (const int by : {4, 8, 16, -8})
                put(last_[0] + static_cast<std::uint64_t>(std::int64_t{by}), 0, 60);

        const std::uint32_t plain = short_hash(a.what, 1);
        addresses_.start(a.set, {plain, plain, plain, short_hash(hash(a.what, before_), 2), short_hash(hash(a.what, a.before), 3), short_hash(hash(a.owner, a.method), 4), plain, plain,
                                 short_hash(hash(a.what, a.argument), 5), plain, short_hash(hash(before_, a.what), 6), plain});
        for (std::size_t i = 0; i < count_; ++i) {
            const Candidate& c = list_[i];
            const std::uint32_t content = data.content(c.address), itself = content != 0 ? content : static_cast<std::uint32_t>(c.address);
            const Use& u = used_[slot_of(static_cast<std::uint32_t>(c.address))];
            const bool is_old = u.program == program_ && u.address == c.address;
            const std::uint32_t old = !is_old ? 0 : u.function == a.function ? 2 : 1, often = is_old ? field_detail::age_class(u.times) : 0;
            const std::uint64_t apart = c.address - newest_[0] + 256, moved = count_last_ != 0 ? c.address - last_[0] + 64 : 999;
            const std::uint32_t distance = apart <= 512 ? static_cast<std::uint32_t>(apart) : apart >> 63 != 0 ? 600 : 601;
            std::uint32_t guessed = 0;
            for (const std::uint32_t g : a.guessed)
                guessed = guessed * 3 + (g == 0 ? 0 : g == content ? 1 : 2);
            addresses_.add(static_cast<std::uint32_t>(c.address - a.from) & 0xffff,
                           {short_hash(c.met, old), short_hash(c.way, old * 16 + often), short_hash(itself, 1), short_hash(itself, 2), short_hash(itself, 3), short_hash(itself, 4),
                            short_hash(distance, old + 100), short_hash(guessed, old + 200), short_hash(data.kind(c.address), old * 8 + (c.address & 7)),
                            short_hash(moved < 129 ? static_cast<std::uint32_t>(moved) : 200, old + 300), short_hash(data.kind(c.address), old + 400), short_hash(c.way, c.met != 0 ? 1 : 0)});
        }
        return addresses_.weigh(16);
    }
    const Addresses& ranking() const { return addresses_; }

    // Where in this program lies what an instruction before named: the place named last, or the one next to what was new last.
    std::uint64_t place_of(std::uint32_t content, const DataTable& data) const
    {
        if (content == 0)
            return DataTable::kNowhere;
        if (const Use& u = uses_[slot_of(content)]; u.program == program_ && u.content == content)
            return u.address;
        const std::array<std::uint64_t, 2> near = data.near(content, newest_[0]);
        return near[0] != DataTable::kNowhere ? near[0] : near[1];
    }

    // The instruction of the last weigh() named `address`, `displacement` from the pointer.
    void learn(const Asked& a, DataTable& data, std::uint32_t displacement, std::uint64_t address)
    {
        addresses_.learn(displacement);
        const std::uint32_t content = data.content(address);
        if (content != 0) {
            for (const std::uint64_t c : contexts_)
                after_.learn(c, content);
            data.learn(content);
            uses_[slot_of(content)] = {address, content, program_, 0, a.function};
        }
        Use& u = used_[slot_of(static_cast<std::uint32_t>(address))];
        if (u.program != program_ || u.address != address) {
            u = {address, content, program_};
            if (newest_[0] != DataTable::kNowhere && data.section_of(newest_[0]) != data.section_of(address))
                newest_[1] = newest_[0];
            newest_[0] = address;
        }
        ++u.times;
        u.function = a.function;
        const auto end = last_.begin() + static_cast<std::ptrdiff_t>(count_last_), at = std::find(last_.begin(), end, address);
        if (at == end && count_last_ < kLast)
            ++count_last_;
        const auto behind = std::min(at, last_.begin() + static_cast<std::ptrdiff_t>(count_last_ - 1));
        std::copy_backward(last_.begin(), behind, behind + 1);
        last_[0] = address;
        two_before_ = before_;
        before_ = content;
    }

private:
    using After = field_detail::LastValues<std::uint32_t, kWays>;
    static constexpr int kAfterBits = 14, kUseBits = 12;
    static constexpr std::size_t kUses = std::size_t{2} << kUseBits;
    static std::size_t slot_of(std::uint32_t v) { return v * 0x9E3779B1u >> (32 - kUseBits); }
    // An address that the code of this program named.
    struct Use {
        std::uint64_t address = 0;
        std::uint32_t content = 0, program = 0, times = 0, function = 0;
    };
    struct Candidate {
        std::uint64_t address = 0;
        std::uint32_t met = 0, way = 0;  // at which contexts it came (met_at), and why it is one
    };

    Addresses addresses_;
    After after_ = After(kAfterBits);                                        // what lay at the address after each context
    std::array<std::uint64_t, kContexts> contexts_{};
    PageVector<Use> uses_ = PageVector<Use>(std::size_t{1} << kUseBits);     // the last one of what lies there,
    PageVector<Use> used_ = PageVector<Use>(std::size_t{1} << kUseBits);     // and of the address itself
    std::uint32_t program_ = 0;                                              // counts them
    std::array<std::uint64_t, kLast> last_{};                                // the addresses named last, the latest first
    std::size_t count_last_ = 0;
    std::array<std::uint64_t, 2> newest_{};                                  // the last new one, and the last one in another section
    std::uint32_t before_ = 0, two_before_ = 0;                              // what lay at the last two
    std::array<Candidate, kMost> list_{};
    std::size_t count_ = 0;
};

}  // namespace instruction_detail
}  // namespace flz::detail
