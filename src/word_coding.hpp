// Lossless coding of text as words whose classes the encoder chooses.
//
// A coder that takes text byte by byte learns each word slowly: what it knows
// of "walked" tells it nothing of "talked". Here the unit is the word, and
// the encoder, which reads the whole text before it codes anything, sorts
// the words into classes by how they are used; a prediction then goes
// through the class of a word, which has been seen many times, where the
// word itself has been seen twice.
//
// Tokens. The text is cut into separators and words in turn, starting with a
// separator; either may be empty. A word is a run of at most kMaxToken
// letters, digits and bytes of 0x80 and more; a separator is a run of at
// most kMaxToken other bytes. Three choices are the encoder's alone, as the
// decoder only joins the tokens it is given: whether an underscore, and the
// place before a capital that follows a lower-case letter, end a word (they
// do in most program text; decided by coding a sample both ways); that a
// separator ends after its last line break when more follows (an indent is
// a separator of its own); and how lines broken at a fixed width are coded
// (below). A word in lower case, Capitalised or in CAPITALS is one type, in
// lower case, with a case form coded after it.
//
// Classes. Every type of word that comes twice or more gets a class: the
// types are moved between the classes, as many as the text's well-known
// words fill (classes_wanted), most frequent first, each to
// the class that leaves the pairs of neighbouring classes most predictable
// (exchange clustering), then the classes are merged pair by pair into a
// binary tree, the pair whose merging loses least first, so that classes
// used alike stand side by side. Each class gets a code along that tree, as
// short as its share of the words asks for. Types that come once form the
// class of rare words. Separators need no such care: the commonest are
// classes of their own, the rest are classed by frequency.
//
// A token is coded as the path to its class, a place in the class, and its
// spelling the first time only:
//   * the path: one decision per bit of the class code;
//   * the place: the types of a class are numbered as they first come. Place
//     p is coded as the bit width of p + 1, one decision per width that is
//     passed, then the bits under the leading one. The width one above that
//     of the number of types so far means a new type, which is spelled next
//     and takes that number. A class of one type, and the rare class, have
//     no place: the one type is spelled when it first comes, a rare type
//     every time;
//   * the spelling: the bytes, each as two halves of four decisions, ended
//     by a byte no token of the kind holds (0 for words, 'A' for separators)
//     unless the token has its full length. A byte is predicted from the
//     bytes of the token before it, the class, and the bytes that followed
//     the same letters in the tokens spelled earlier;
//   * for a word with lower-case letters and no capital, the case form.
// So the decoder learns the class of every word from the code of the word
// itself: the class trees, a few hundred bytes, are all it is told.
//
// Lines broken at a fixed width. Where most lines end within a few columns
// of the widest, a separator that is "P, line break" or "P, space, line
// break" before a word is coded as "P, space", and after the next word a
// flag says whether the space was a line break (and which of the two): by
// then the column and the length of the word that did not fit are known.
//
// Every decision takes a probability mixed from adaptive predictions:
//   * slots of contexts made of the tokens before (words: the one, two and
//     three words before, the separator before with and without the word,
//     the classes of the three words before, the token above in the line
//     before, the case form before, and what followed the same word, pair
//     or separator the last time; separators: the like), kept in buckets of
//     one cache line that hold the 15 decisions of four levels of a tree;
//   * the token that followed the last place where the four tokens before
//     were the same (a match), trusted by how long the match has held;
//   * which branch of the decision's node was taken last, and how long ago
//     each was (a small table), and how often this node repeats its branch.
// Three sets of weights, chosen by the kind and depth of the decision, by
// the state of the match (without a match, by the coarse class of the word
// before) and by how many of the longest contexts are known,
// are mixed again; two tables refine the result. All of it is integer
// arithmetic, so every machine decodes the same.
//
// A small network (from the third version of the code) votes as one more
// input on the path to the class and on the place in the class. Sixteen
// things before the token (classes, tokens, pairs and triples of tokens,
// what followed the same word or pair the last time) each pick a row of 32
// numbers from a table of their own; the rows are added and squashed into
// 32 hidden values. Each decision has an output row, by its node or by a
// hash of the class and the place so far, and the vote is the hidden values
// times that row. The network learns as it codes: the output row after each
// decision, the rows that were added after each token. On eleven texts of
// 5 to 41 MB it makes the code 1.3% to 4.5% smaller, in about a third more
// time and 90 MB more memory for a text of 10 MB.
//
// The structure of the text (from the fourth version, Structure): the open
// tags of markup and whether a tag is being written; the open brackets and
// whether a quoted string or a comment is being written; the byte column
// where the token starts and the token that started at that column of the
// line before. Each gives two more contexts to words and to separators (the
// state alone, and with the token before), and the first two three more
// inputs to the network. On the same texts the code is 0.2% (prose) to 3%
// (source code) smaller: 2.4% for XML, 1.8% for a dictionary in markup, 1.4%
// for tables of numbers, in about a tenth more memory.
//
// The recall of the tokens before (from the sixth version of the code,
// Recall): the last 256 words are kept with their classes, their places and
// a key each, the hidden values of the network before the word. Before a
// word, every key is weighed against the hidden values now, by how alike
// they are and, less, by how recent the word is; on every decision of the
// class and the place, the remembered words whose class and place agree
// with the decisions so far vote as two more inputs: counted alike (what
// came lately) and by weight (what came after contexts like this one). It
// is attention over the words before, with the network's hidden values as
// keys and the words themselves as values. On eleven texts of 0.1 to 41 MB
// it makes the code 0.2% (prose) to 0.9% (source code) smaller, 0.56% in
// all, in about 28% more time to pack and to unpack. A flag lets the
// separators recall theirs too: 0.08% smaller again in about a third more
// time, for the smallest output however long unpacking takes.
//
// The primer (kPrimedVersion): what the code learns of a language, a short
// text has to pay for word by word. So a short text can be coded after the
// primer (word_primer.hpp), a text of 100 KB that both ends hold: prose of
// many kinds, technical writing, markup, data and program text, a little of
// seven other languages. Both ends first code the primer, to nowhere; what
// that leaves (the words with their classes and places, every table, weight
// and row of the network, the recall) is where the text itself starts. The
// text has the primer's class trees and classes, which are part of the
// format, instead of its own. Words that are new to the primer join the
// class that their neighbours speak for; words of the primer that the text
// uses in another way, or that come only once in the primer, are moved to
// another class before the primer is coded, where that saves more than the
// few bytes that say so. Program source, scripts, manuals and web pages of
// 2 to 200 KB get 19% smaller on average, a Polish novel no smaller, for
// about a seventh of a second more to unpack; from some million bytes on, a
// text's own classes are worth more than the primer.
//
// The list of words (word_list.hpp): after the primer, the spelling of a
// word is also mixed from what a list of English words says that have not
// come yet, and so is each byte of a word in the second coder, below.
// English prose of 50 KB gets 7% smaller, of 1 MB 3%, other short texts of
// English 1% to 4%, for less than a tenth of a second more to unpack.
//
// The mixture (kMixedVersion): a second coder takes the same tokens byte by
// byte, from contexts of bytes, words and classes, and both learn all of
// them (text_mixing.hpp). For every token one of the two codes it, chosen by
// how good each was lately with bits that the code itself lends and gets
// back, so that a token costs what the sum of both chances says, less than
// with either. A type that comes fewer than kMixedLeast times is of the rare
// class then, as the second coder spells it well. Text is 2% (novels) to 10%
// (source code) smaller, and takes four to six times as long to unpack: for
// the smallest output, and where a limit on the time allows it. Where the
// word coder alone is as good, its code is written instead.
//
// The table (kTableVersion): a text that has said little yet can still be
// foretold from what English is like. A frozen table of how often words
// follow one word and two words, counted once from books in the public
// domain (word_table.hpp), is a third coder beside the two of the mixture,
// chosen word by word by bits back as they are, and the list of words is
// asked with or without the primer. FLZ's own two coders learn every token
// as without the table, so the encoder makes the code without the table in
// the same pass and keeps the smaller: novels of 2 MB get 6% to 7% smaller,
// a dictionary 5%, an encyclopedia 2% to 3%, manuals, web pages and source code
// below 1%, and text the table does not know keeps its code. Unpacking reads
// the table first, in about 0.4 s, and then takes up to a tenth more time
// and about 100 MB more memory.
//
// Sizes. The tables grow with the number of tokens up to limits (buckets of
// 2^18 groups for most contexts of words, a history of 2^25 tokens) that
// suit texts of up to 128 MiB. A larger text has the limits raised by a
// scale, a number of doublings: 2 up to 256 MiB, 3 up to 512 MiB, 4 beyond.
// A scale below zero stops them that many doublings earlier: at -6, the
// tables of a long text take about a fiftieth of the memory. The scale is
// written in the code: on 250 MB of an encyclopedia, scales 2, 3 and 4 make
// the code 3.2%, 4.2% and 5.0% smaller, in 1.7, 2.5 and 4 times the memory, at
// about the same speed. The network's
// tables of tokens grow to 2^14 rows per input, and with the scale to 2^17.
//
// The code: a version byte (kWordModelVersion, kPrimedVersion after the
// primer, kMixedVersion, kPrimedMixedVersion for that after the primer, or
// kTableVersion; kFirstVersion, kSecondVersion, kThirdVersion,
// kFourthVersion and kFifthVersion for codes written before the scale and
// the second spelling, before the network, before the structure, before
// scales below zero and before the recall, which are still read, as are
// codes after the first primer with the first list of words,
// kFirstPrimedVersion and kMixedVersion with the flag 16); a flag byte (1: lines
// broken at a fixed width are flagged, 2: their line break is CR LF, 4: the
// separators recall theirs too, from kWordModelVersion on); from
// kSecondVersion on, a byte with the scale (0 to kMaxScale; from
// kFifthVersion on a signed byte, kMinScale to kMaxScale, which below
// zero makes the tables stop growing that many doublings earlier, for an
// unpacker with less memory); a varint of the
// number of separator-and-word pairs; the class tree of the separators, then
// that of the words, each a varint of the number of classes and, per class
// in tree order, a byte with the length of its code and a byte of flags (1:
// one type only, 2: the rare class), or, after a primer, which has the
// trees of the primer, the separators, then the words, of the primer that
// change their class (write_moves); then the range-coded decisions to the end.
// After the primer the flag byte may have 32: the list of words is asked, from
// the first word of the primer on. From kWordModelVersion on it may have 64:
// the renamed repeat votes on every decision of a token.
// kMixedVersion and kPrimedMixedVersion have three more flags (8: words are
// whole, not split at underscores and capitals, which the second coder has to
// know; 16: after the primer, always set in kPrimedMixedVersion, with the
// moved words in place of the class trees; 128: the coder of bytes follows
// the rules between the numbers of the text, number_rules.hpp), and in place
// of the range-coded decisions, for each block of tokens, which ends with the
// token that brings its text to mixing_detail::kBlockBytes or more, a varint
// with the bytes of its stack and the stack, its state of 8 bytes first,
// then its words of 4, the last pushed last.
// kTableVersion is kMixedVersion with the table as a third coder: its flag
// byte may have 32 without 16 too (the list of words is asked from the first
// word of the text), and the 32-bit hash of the table (word_table_data.hpp),
// its lowest byte first, follows the number of pairs; a code whose hash is
// not that of the decoder's table is refused before anything is decoded.
// The voice's arithmetic is part of the version: a change to it needs a new
// version number.
// kReadTableVersion and kReadVersion are kTableVersion and the mixed version,
// after the present primer (flag 16) or without one, with a coder of bytes that
// reads the structure of the text (TokenBytes in text_mixing.hpp): repeats of
// the same words in other markup, source code with its names and the shape of
// its statements, which the word coder sees too, columns of numbers that each
// stand once. In about a sixth more time, source code gets 2 to 3% smaller,
// manuals beside their own web pages up to a sixth.
// kMemoryTableVersion and kMemoryVersion are kReadTableVersion and
// kReadVersion with a memory of the text (TokenMemory in token_memory.hpp):
// a gated recurrent layer that steps once a token and votes on the decisions
// on class and place of which the word coder is unsure, mixed into its chance.
// Where, after the first kMemoryTrial tokens of the text, the memory saved
// less than kMemoryKeep of a bit per token, as the coder's own chances and the
// mixed ones of those decisions count it, it is asked no more in that text:
// both sides count alike, so nothing is written for it. The coder of bytes has
// a memory of its own (BytesMemory), which votes on all its decisions and is
// not switched off. Books and dictionaries get about 1 to 2% smaller, in about
// half more time to unpack.
#pragma once

#include <algorithm>
#include <array>
#include <bit>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <future>
#include <limits>
#include <memory>
#include <new>
#include <span>
#include <string>
#include <string_view>
#include <unordered_map>
#include <utility>
#include <vector>

#include "code_filter.hpp"
#include "decision_coding.hpp"
#include "model.hpp"
#include "progress.hpp"
#include "text_mixing.hpp"
#include "unpack_memory.hpp"
#include "word_primer.hpp"
#include "token_memory.hpp"
#include "word_primer_first.hpp"
#include "word_table.hpp"

#if defined(__ARM_FEATURE_DOTPROD)
#include <arm_neon.h>
#endif

namespace flz::detail {
namespace word_detail {

inline constexpr std::uint8_t kFirstVersion = 1;      // tables at their first sizes, the first spelling
inline constexpr std::uint8_t kSecondVersion = 2;     // a scale for the tables, the second spelling
inline constexpr std::uint8_t kThirdVersion = 3;      // and the network
inline constexpr std::uint8_t kFourthVersion = 4;     // and the structure of the text: markup, nesting, columns
inline constexpr std::uint8_t kFifthVersion = 5;      // and scales below zero, for less memory
inline constexpr std::uint8_t kWordModelVersion = 6;  // and the recall of the tokens before
inline constexpr std::uint8_t kFirstPrimedVersion = 7;   // the sixth version after the first primer, with the first list of words
inline constexpr std::uint8_t kMixedVersion = 8;         // the sixth version beside the coder of the tokens' bytes
inline constexpr std::uint8_t kTableVersion = 10;        // the mixed version with the table (word_table.hpp) as a third coder
inline constexpr std::uint8_t kPrimedVersion = 12;       // the sixth version after the primer
inline constexpr std::uint8_t kPrimedMixedVersion = 13;  // the mixed version after the primer
inline constexpr std::uint8_t kReadTableVersion = 14;    // the version with the table, whose coder of bytes reads the structure of the text
inline constexpr std::uint8_t kReadVersion = 15;         // and that without the table, after the primer or not
inline constexpr std::uint8_t kMemoryTableVersion = 16;  // kReadTableVersion with a memory of the text
inline constexpr std::uint8_t kMemoryVersion = 17;       // kReadVersion with it
inline constexpr std::size_t kMemoryTrial = 262144;      // tokens after which a memory that saved too little is asked no more
inline constexpr std::int64_t kMemoryKeep = 131;         // bits with 16 fractional bits per token it must have saved: 0.002
inline constexpr int kMaxScale = 6;  // the largest scale a decoder takes; the encoder writes up to 4
inline constexpr int kMinScale = -6;  // the smallest, from kFifthVersion on
inline constexpr std::size_t kMaxToken = 32;  // bytes of a word or of a separator
inline constexpr std::size_t kClasses = 128;       // the fewest classes of words the encoder makes
inline constexpr std::size_t kLargeClasses = 512;  // the fewest for texts larger than kUnscaledInput
inline constexpr std::size_t kMostClasses = 512;   // the most; the coder of bytes tells a class in kClassBits
static_assert(kMostClasses <= std::size_t{1} << mixing_detail::kClassBits);
inline constexpr std::uint32_t kWellKnown = 64;    // a type of word that comes this often is well known
inline constexpr std::size_t kKnownPerClass = 8;   // the well-known types that every class must get
inline constexpr std::size_t kSeparatorSingles = 60;  // separators that are classes of their own
inline constexpr int kExchangePasses = 4;
inline constexpr std::size_t kMoved = 60000;  // types that are moved in every pass; the rest once, in the last
inline constexpr std::size_t kMatchTokens = 4;  // tokens that must be the same before a match is believed
inline constexpr std::size_t kSelectors = 96;  // sets of weights by kind of decision and state of the match
inline constexpr std::size_t kHistoryBits = 25;  // the decoder keeps at most this many tokens to look back at
inline constexpr std::uint8_t kSoftBreaks = 1, kCarriageReturns = 2, kRecallSeparators = 4;  // flag byte
inline constexpr std::uint8_t kWholeNames = 8, kAfterPrimer = 16;                              // and of kMixedVersion
inline constexpr std::uint8_t kWordList = 32;  // the list of words is asked: after the primer, and in kTableVersion also without it
inline constexpr std::uint8_t kRenamed = 64;   // from kWordModelVersion on: the renamed repeat votes too
inline constexpr std::uint8_t kNumberRules = 128;  // of kMixedVersion and kTableVersion: the coder of bytes follows the rules between numbers
inline constexpr std::uint32_t kMixedLeast = 4;  // in kMixedVersion, a type that comes fewer times is of the rare class
inline constexpr std::uint8_t kSingleType = 1, kRareClass = 2;        // class flags
inline constexpr std::size_t kNoVote = ~std::size_t{0};            // a decision the network does not vote on
inline constexpr std::uint32_t kNoType = 0xFFFFFFFFu;
inline constexpr std::uint32_t kRareBase = 0xC0000000u;  // identities of rare tokens start here: each is its own

// Thrown inside the decoder for a code that no encoder writes.
struct Damaged {};

// Buckets of 16 words, one cache line each: a check, then 15 slots. A group
// of decisions is looked up in two neighbouring buckets by a hash; when
// neither is its own, the one whose first slot was seen less is cleared for
// it.
class Buckets {
public:
    void allocate(int bits)
    {
        bits_ = bits;
        words_.allocate(std::size_t{16} << bits);
    }
    std::uint32_t* place(std::uint64_t h) const { return words_.data() + ((static_cast<std::size_t>(h >> (64 - bits_)) & ~std::size_t{1}) << 4); }
    std::uint32_t* claim(std::uint64_t h)
    {
        const std::uint32_t check = static_cast<std::uint32_t>(h & 0xffff) | 0x10000u;
        std::uint32_t* a = place(h);
        std::uint32_t* b = a + 16;
        if (a[0] == check)
            return a;
        if (b[0] == check)
            return b;
        std::uint32_t* victim = a[0] == 0 ? a : b[0] == 0 ? b : (a[1] & 255) <= (b[1] & 255) ? a : b;
        victim[0] = check;
        std::fill(victim + 1, victim + 16, std::uint32_t{0});
        return victim;
    }

private:
    ZeroedWords words_;
    int bits_ = 0;
};

// Sets of weights, with 16 fractional bits, for the same inputs.
class WeightSets {
public:
    // Every weight starts at `first`, but those of the last `quiet` inputs at
    // zero: they are heard once they have earned it.
    void set_up(std::size_t inputs, std::size_t sets, std::int32_t first, std::size_t quiet = 0)
    {
        inputs_ = inputs;
        weights_.assign(inputs * sets, first);
        for (std::size_t set = 0; set < sets; ++set)
            std::fill_n(weights_.begin() + static_cast<std::ptrdiff_t>((set + 1) * inputs - quiet), quiet, 0);
    }
    // The weighted sum of `x` under the weights of `set`, within +-2047.
    int mix(const std::int32_t* x, std::size_t set)
    {
        current_ = weights_.data() + set * inputs_;
        std::int64_t sum = 0;
        for (std::size_t i = 0; i < inputs_; ++i)
            sum += std::int64_t{current_[i]} * x[i];
        return static_cast<int>(std::clamp<std::int64_t>(sum >> 16, -2047, 2047));
    }
    // Moves the weights last mixed by `error` (12 bits) times each input.
    void learn(const std::int32_t* x, int error, int shift)
    {
        const std::int32_t half = std::int32_t{1} << (shift - 1);
        for (std::size_t i = 0; i < inputs_; ++i)
            current_[i] += (x[i] * error + half) >> shift;
    }

private:
    std::size_t inputs_ = 0;
    PageVector<std::int32_t> weights_;
    std::int32_t* current_ = nullptr;
};

// The mixing of one kind of decision: buckets per context, an optional small
// table with an index of its own, two votes handed in, three sets of weights
// mixed by a fourth, and two refining tables.
class Predictor {
public:
    static constexpr std::size_t kMaxContexts = 22;

    // The contexts of the token or byte being coded; begin() after setting them.
    std::array<std::uint64_t, kMaxContexts> context{};

    // `bits`: per context, the binary logarithm of its number of buckets.
    // `longest`: the contexts whose being known chooses the third set of weights.
    // `recall`: the two votes of the recall are mixed too.
    // `renamed`: the vote of the renamed repeat is mixed too, last.
    void set_up(std::span<const int> bits, bool with_table, std::size_t selectors, std::span<const std::size_t> longest, bool recall = false, bool renamed = false)
    {
        contexts_ = bits.size();
        for (std::size_t i = 0; i < contexts_; ++i)
            buckets_[i].allocate(bits[i]);
        if (with_table)
            table_.assign(4096, 0);
        longest_.assign(longest.begin(), longest.end());
        renamed_ = renamed;
        inputs_ = contexts_ + (with_table ? 1 : 0) + 4 + (recall ? 2 : 0) + (renamed ? 1 : 0);
        const std::size_t quiet = (recall ? 2 : 0) + (renamed ? 1 : 0);
        first_.set_up(inputs_, selectors, 16384, quiet);
        second_.set_up(inputs_, selectors, 16384, quiet);
        third_.set_up(inputs_, selectors * 4, 16384, quiet);
        last_.set_up(3, selectors, 21845);
        by_selector_.set_up(selectors);
        by_token_.set_up(65536);
    }
    void begin() { group_ = kNoGroup; }
    // Starts fetching the buckets of the group `key`.
    void open(std::uint64_t key)
    {
        if (key == group_)
            return;
        group_ = key;
        opened_ = true;
        for (std::size_t i = 0; i < contexts_; ++i) {
            hashes_[i] = hash(context[i], key);
            prefetch(buckets_[i].place(hashes_[i]));
        }
    }
    // The probability, in 16 bits, that the decision at `slot` (1 to 15) of
    // the group `key` is 1. `index`: the place in the small table. `match`,
    // `repeat`, `network`, `recall` and `renamed`: votes handed in. `token`: a context for refining.
    int predict(std::uint64_t key, std::size_t slot, std::size_t index, std::size_t s1, std::size_t s2, int match, std::uint64_t token, int repeat, int network,
                std::pair<int, int> recall = {}, int renamed = 0)
    {
        open(key);
        if (opened_) {
            opened_ = false;
            for (std::size_t i = 0; i < contexts_; ++i)
                group_buckets_[i] = buckets_[i].claim(hashes_[i]);
        }
        std::size_t n = contexts_;
        for (std::size_t i = 0; i < contexts_; ++i) {
            slots_[i] = group_buckets_[i] + slot;
            x_[i] = slot_vote(*slots_[i]);
        }
        if (!table_.empty()) {
            slots_[n] = &table_[index];
            x_[n] = slot_vote(*slots_[n]);
            ++n;
        }
        used_slots_ = n;
        x_[n] = match;
        x_[n + 1] = 77;
        x_[n + 2] = repeat;
        x_[n + 3] = network;
        x_[n + 4] = recall.first;
        x_[n + 5] = recall.second;
        if (renamed_)
            x_[inputs_ - 1] = renamed;
        std::size_t known = 0;
        for (const std::size_t i : longest_)
            known += (*slots_[i] & 255) != 0;
        const int d1 = first_.mix(x_.data(), s1), d2 = second_.mix(x_.data(), s2), d3 = third_.mix(x_.data(), s1 * 4 + known);
        p1_ = squash16(d1) >> 4;
        p2_ = squash16(d2) >> 4;
        p3_ = squash16(d3) >> 4;
        mixed_ = {d1, d2, d3};
        const int d = last_.mix(mixed_.data(), s1);
        const int p = squash16(d);
        p_mixed_ = p >> 4;
        const int q1 = by_selector_.refine(d, s1);
        const int q2 = by_token_.refine(d, static_cast<std::size_t>(mix(token + key + slot * 0x9E3779B97F4A7C15ULL) >> 48));
        return std::clamp((p * 8 + q1 * 3 + q2 * 5) >> 4, 24, 65535 - 24);
    }
    void update(int bit)
    {
        const int target = bit << 12;
        first_.learn(x_.data(), target - p1_, 12);
        second_.learn(x_.data(), target - p2_, 12);
        third_.learn(x_.data(), target - p3_, 12);
        last_.learn(mixed_.data(), target - p_mixed_, 13);
        by_selector_.learn(bit);
        by_token_.learn(bit);
        for (std::size_t i = 0; i < used_slots_; ++i)
            slot_update(*slots_[i], bit);
    }

private:
    static constexpr std::uint64_t kNoGroup = ~std::uint64_t{0};

    std::size_t contexts_ = 0, inputs_ = 0, used_slots_ = 0;
    std::array<Buckets, kMaxContexts> buckets_;
    PageVector<std::uint32_t> table_;
    std::vector<std::size_t> longest_;
    std::uint64_t group_ = kNoGroup;
    bool opened_ = false;
    std::array<std::uint64_t, kMaxContexts> hashes_{};
    std::array<std::uint32_t*, kMaxContexts> group_buckets_{};
    std::array<std::uint32_t*, kMaxContexts + 1> slots_{};
    std::array<std::int32_t, kMaxContexts + 8> x_{};
    bool renamed_ = false;
    std::array<std::int32_t, 3> mixed_{};
    WeightSets first_, second_, third_, last_;
    Refiner by_selector_, by_token_;
    int p1_ = 0, p2_ = 0, p3_ = 0, p_mixed_ = 0;
};

// The same for kMixedVersion: per context also what usually follows the last
// bits that its slot saw and how sure the slot is, six sets of weights, and
// finer steps throughout (field_model.hpp).
class FinePredictor {
public:
    static constexpr std::size_t kMaxContexts = 38;

    std::array<std::uint64_t, kMaxContexts> context{};

    // As those of Predictor; every vote handed in is always mixed.
    void set_up(std::span<const int> bits, bool with_table, std::size_t selectors, std::span<const std::size_t> longest, bool = false, bool = false)
    {
        contexts_ = bits.size();
        for (std::size_t i = 0; i < contexts_; ++i)
            buckets_[i].allocate(bits[i]);
        if (with_table)
            table_.assign(4096, 0);
        longest_.assign(longest.begin(), longest.end());
        const std::array<std::size_t, kSets> sizes = set_sizes(selectors);
        for (std::size_t k = 0; k < kSets; ++k)
            weights_[k].set_up(kInputs, sizes[k], kFirstWeight);
        last_.assign(selectors * kSets, 65536 / static_cast<std::int32_t>(kSets));
        history_.assign((selectors * kSlots) << 8, 0);
        by_selector_.set_up(selectors);
        by_token_.set_up(65536);
    }
    // The bytes of all but the buckets.
    static std::size_t bytes(std::size_t selectors)
    {
        std::size_t weights = 0;
        for (const std::size_t n : set_sizes(selectors))
            weights += n * (kInputs + 1) * sizeof(std::int16_t);
        return weights + (selectors * kSlots << 8) * sizeof(std::uint32_t) + static_cast<std::size_t>(FineRefiner::bytes(65536 + selectors));
    }
    void begin() { group_ = kNoGroup; }
    void open(std::uint64_t key)
    {
        if (key == group_)
            return;
        group_ = key;
        opened_ = true;
        for (std::size_t i = 0; i < contexts_; ++i) {
            hashes_[i] = hash(context[i], key);
            prefetch(buckets_[i].place(hashes_[i]));
        }
    }
    int predict(std::uint64_t key, std::size_t slot, std::size_t index, std::size_t s1, std::size_t s2, int match, std::uint64_t token, int repeat, int network,
                std::pair<int, int> recall = {}, int renamed = 0)
    {
        open(key);
        if (opened_) {
            opened_ = false;
            for (std::size_t i = 0; i < contexts_; ++i)
                group_buckets_[i] = buckets_[i].claim(hashes_[i]);
        }
        std::size_t n = contexts_;
        for (std::size_t i = 0; i < contexts_; ++i)
            slots_[i] = group_buckets_[i] + slot;
        if (!table_.empty())
            slots_[n++] = &table_[index];
        used_ = n;
        x_.fill(0);
        std::size_t seen = 0;
        std::uint32_t* const histories = &history_[(s1 * kSlots) << 8];
        for (std::size_t i = 0; i < n; ++i) {
            const std::uint32_t v = *slots_[i], count = v & 255;
            outcomes_[i] = histories + (i << 8 | (v >> 8 & 255));
            if (count != 0) {
                ++seen;
                x_[i] = kStretch12[(v ^ 0x80000000u) >> 20];
                x_[2 * kSlots + i] = static_cast<std::int16_t>(((static_cast<std::int32_t>(v) >> 16) * field_detail::kSure[count]) >> 9);
            }
            x_[kSlots + i] = static_cast<std::int16_t>(slot_vote(*outcomes_[i]));
        }
        const std::array<int, 7> votes{match, 200, repeat, network, recall.first, recall.second, renamed};
        for (std::size_t k = 0; k < votes.size(); ++k)
            x_[3 * kSlots + k] = static_cast<std::int16_t>(votes[k]);
        std::size_t known = 0;
        for (const std::size_t i : longest_)
            known += (*slots_[i] & 255) != 0;
        const std::uint64_t node = key + slot * 0x9E3779B97F4A7C15ULL;
        const std::array<std::size_t, kSets> sets{s1,
                                                  s2,
                                                  s1 * 4 + known,
                                                  static_cast<std::size_t>(mix(node) >> (64 - kNodeBits)),
                                                  s1 * (kSlots + 1) + seen,
                                                  static_cast<std::size_t>(mix(token) >> (64 - kTokenBits))};
        std::int32_t sum = 0;
        now_ = &last_[s1 * kSets];
        for (std::size_t k = 0; k < kSets; ++k) {
            said_[k] = weights_[k].template mix<kInputs, true>(x_.data(), sets[k], k == 0 ? nullptr : &weights_[0]);
            sum += (now_[k] >> 4) * said_[k];
        }
        const int d = std::clamp(sum >> 12, -kFineMost, kFineMost), p = squash22(d);
        mixed_ = p >> 6;
        const int q1 = by_selector_.refine(d, s1), q2 = by_token_.refine(d, static_cast<std::size_t>(mix(token + node) >> 48));
        return std::clamp((p * 8 + q1 * 3 + q2 * 5) >> 10, kFineLeast, 65535 - kFineLeast);
    }
    void update(int bit)
    {
        const int target = bit << 12, error = target * 16 - mixed_;
        turn_ = static_cast<std::uint16_t>(turn_ + 0x9E37);
        for (std::size_t k = 0; k < kSets; ++k) {
            weights_[k].template learn<kInputs, true>(x_.data(), target, turn_);
            now_[k] = std::clamp(now_[k] + ((said_[k] * error + 65536) >> 17), -(1 << 19), (1 << 19) - 1);
        }
        by_selector_.learn(bit);
        by_token_.learn(bit);
        for (std::size_t i = 0; i < used_; ++i) {
            // Between the probability and the count, the last bits that the slot saw, from a leading 1.
            const std::uint32_t v = *slots_[i];
            std::uint32_t bits = v >> 8 & 255;
            bits = (bits | (bits == 0 ? 1u : 0u)) << 1 | static_cast<std::uint32_t>(bit);
            bits = bits > 255 ? (bits & 127) | 128 : bits;
            std::uint32_t s = v & ~std::uint32_t{0xff00};
            slot_update(s, bit, 250);
            *slots_[i] = s | bits << 8;
            slot_update(*outcomes_[i], bit, 255);
        }
    }

private:
    static constexpr std::uint64_t kNoGroup = ~std::uint64_t{0};
    // A slot per context and that of the small table; three inputs for each, and the votes.
    static constexpr std::size_t kSlots = kMaxContexts + 2, kInputs = kSlots * 3 + 8, kSets = 6;
    static constexpr int kFirstWeight = 700, kNodeBits = 12, kTokenBits = 11;
    static std::array<std::size_t, kSets> set_sizes(std::size_t selectors)
    {
        return {selectors, selectors, selectors * 4, std::size_t{1} << kNodeBits, selectors * (kSlots + 1), std::size_t{1} << kTokenBits};
    }

    std::size_t contexts_ = 0, used_ = 0;
    std::array<Buckets, kMaxContexts> buckets_;
    PageVector<std::uint32_t> table_, history_;
    std::vector<std::size_t> longest_;
    std::uint64_t group_ = kNoGroup;
    bool opened_ = false;
    std::array<std::uint64_t, kMaxContexts> hashes_{};
    std::array<std::uint32_t*, kMaxContexts> group_buckets_{};
    std::array<std::uint32_t*, kSlots> slots_{}, outcomes_{};
    alignas(64) std::array<std::int16_t, kInputs> x_{};
    std::array<std::int32_t, kSets> said_{};
    std::array<field_detail::PacedWeights<6, 200>, kSets> weights_;
    std::vector<std::int32_t> last_;
    std::int32_t* now_ = nullptr;
    FineRefiner by_selector_, by_token_;
    std::uint16_t turn_ = 0;
    int mixed_ = 0;
};

// The small network: inputs from the tokens before pick rows of tables that
// are added into the hidden values; a decision's vote is the hidden values
// times its output row. Fixed point throughout: table rows and the bias in
// 24 fractional bits, hidden values in 12, output rows in 20.
class Network {
public:
    static constexpr std::size_t kHidden = 32, kInputs = 19;  // 16 before the fourth version
    static constexpr std::size_t kNodes = 1024;     // output rows by node; above them, rows by hash
    static constexpr std::size_t kClassRows = 2048;  // classes of words, then of separators

    // `bits`: the binary logarithm of the number of tokens, and `scale`, for
    // the sizes of the tables (on 100 MB of an encyclopedia, eight
    // times the rows for tokens make the code 0.2% smaller). `seed`: for the
    // first values of the table rows. `inputs`: how many inputs are used.
    // The binary logarithms of the rows for tokens and of the output rows
    // by hash, and the bytes of all rows, for these `bits` and `scale`.
    static int id_bits_for(int bits, int scale) { return std::clamp(bits - 5, 8, 14 + std::min(scale, 3)); }
    static int output_bits_for(int bits, int scale) { return std::clamp(bits - 3, 10, 16 + std::min(scale, 0)); }
    static std::size_t bytes(int bits, int scale, std::size_t inputs)
    {
        const std::size_t per_input = kClassRows + (std::size_t{1} << id_bits_for(bits, scale));
        const std::size_t outputs = kNodes + (std::size_t{1} << output_bits_for(bits, scale));
        return (per_input * inputs * kHidden + outputs * kHidden + outputs) * sizeof(std::int32_t);
    }
    void set_up(int bits, int scale, std::uint64_t seed, std::size_t inputs)
    {
        inputs_ = inputs;
        id_bits_ = id_bits_for(bits, scale);
        output_bits_ = output_bits_for(bits, scale);
        per_input_ = kClassRows + (std::size_t{1} << id_bits_);
        rows_.resize(per_input_ * inputs_ * kHidden);
        std::uint64_t s = seed;
        for (std::int32_t& r : rows_) {  // +-0.02, so that the hidden values differ
            s = mix(s + 0x9E3779B97F4A7C15ULL);
            r = static_cast<std::int32_t>(s >> 33) % (2 * kFirst + 1) - kFirst;
        }
        output_.assign(((kNodes + (std::size_t{1} << output_bits_)) * kHidden), 0);
        output_bias_.assign(kNodes + (std::size_t{1} << output_bits_), 0);
        bias_.fill(0);
    }

    // The inputs of the next token: a class of words, a class of separators,
    // or a token (any number, hashed).
    static std::uint64_t word_class(std::uint64_t c) { return std::min<std::uint64_t>(c, 1023); }
    static std::uint64_t separator_class(std::uint64_t c) { return 1024 + std::min<std::uint64_t>(c, 1023); }
    static std::uint64_t token(std::uint64_t t) { return kClassRows + (mix(t + 77) >> 40); }
    std::array<std::uint64_t, kInputs> input{};

    // Finds the rows of `input` and starts fetching them.
    void prepare()
    {
        for (std::size_t k = 0; k < inputs_; ++k) {
            at_[k] = row_of(k, input[k]);
            prefetch(&rows_[at_[k]]);
            prefetch(&rows_[at_[k] + kHidden - 1]);
        }
    }
    // Starts fetching the output row of decision `d` (see vote()).
    void prefetch_output(std::size_t d) const
    {
        const std::int32_t* o = &output_[fold(d) * kHidden];
        prefetch(o);
        prefetch(o + kHidden - 1);
    }

    // The hidden values of the token whose inputs were prepared.
    void forward()
    {
        std::array<std::int32_t, kHidden> a = bias_;
        for (std::size_t k = 0; k < inputs_; ++k) {
            const std::int32_t* r = &rows_[at_[k]];
            for (std::size_t j = 0; j < kHidden; ++j)
                a[j] += r[j];
        }
        for (std::size_t j = 0; j < kHidden; ++j)
            hidden_[j] = squashed(a[j] >> 16);
        error_.fill(0);
    }
    // The vote, in the stretched domain, on decision `d`: a node of the class
    // tree below kNodes, or kNodes plus a hash.
    int vote(std::size_t d)
    {
        row_ = fold(d);
        const std::int32_t* o = &output_[row_ * kHidden];
        std::int32_t dot = 0;  // 12 and 12 fractional bits; |o| < 4, |hidden| <= 1
        for (std::size_t j = 0; j < kHidden; ++j)
            dot += (o[j] >> 8) * hidden_[j];
        const int v = std::clamp((dot >> 16) + (output_bias_[row_] >> 12), -2047, 2047);
        p_ = squash16(v);
        return v;
    }
    // The hidden values of the token whose inputs were prepared, after forward().
    const std::array<std::int16_t, kHidden>& hidden() const { return hidden_; }
    // Learns `bit`, the outcome of the decision last voted on.
    void learn(int bit)
    {
        const std::int32_t g = (bit != 0 ? 65536 : 0) - p_;  // 16 fractional bits
        const std::int32_t g12 = g >> 4, step = static_cast<std::int32_t>((std::int64_t{g} * kRate) >> 16);
        std::int32_t* o = &output_[row_ * kHidden];
        for (std::size_t j = 0; j < kHidden; ++j) {
            error_[j] = std::clamp(error_[j] + ((g12 * (o[j] >> 8)) >> 8), -(1 << 24), 1 << 24);
            o[j] = std::clamp(o[j] + ((step * hidden_[j]) >> 8), -(4 << 20) + 256, (4 << 20) - 256);
        }
        output_bias_[row_] = std::clamp(output_bias_[row_] + step * 16, -(8 << 20), 8 << 20);
    }
    // After the decisions of the token: the rows that were added learn.
    void finish()
    {
        std::array<std::int32_t, kHidden> change{};
        for (std::size_t j = 0; j < kHidden; ++j) {
            const std::int32_t slope = 4096 - ((std::int32_t{hidden_[j]} * hidden_[j]) >> 12);
            const std::int64_t e = (std::int64_t{error_[j]} * slope) >> 12;  // 16 fractional bits
            change[j] = static_cast<std::int32_t>(std::clamp<std::int64_t>((e * kRowRate) >> 8, -(1 << 24), 1 << 24));
            const auto b = static_cast<std::int32_t>(std::clamp<std::int64_t>((e * kRate) >> 8, -(1 << 24), 1 << 24));
            bias_[j] = std::clamp(bias_[j] + b, -(1 << 28), 1 << 28);
        }
        for (std::size_t k = 0; k < inputs_; ++k) {
            std::int32_t* r = &rows_[at_[k]];
            for (std::size_t j = 0; j < kHidden; ++j)
                r[j] = std::clamp(r[j] + change[j], -(4 << 24), 4 << 24);
        }
    }

private:
    static constexpr std::int32_t kRate = 2621, kRowRate = 1310;  // 0.04 and 0.02, 16 fractional bits
    static constexpr std::int32_t kFirst = 335544;                // 0.02, 24 fractional bits

    // tanh of `a` (8 fractional bits) in 12 fractional bits: 2 / (1 + e^(-2a)) - 1.
    static std::int16_t squashed(std::int32_t a) { return static_cast<std::int16_t>((2 * squash16(std::clamp(2 * a, -2047, 2047)) - 65536) >> 4); }
    std::size_t row_of(std::size_t k, std::uint64_t in) const
    {
        const std::size_t local = in < kClassRows ? static_cast<std::size_t>(in) : kClassRows + static_cast<std::size_t>((in - kClassRows) & ((std::uint64_t{1} << id_bits_) - 1));
        return (k * per_input_ + local) * kHidden;
    }
    std::size_t fold(std::size_t d) const { return d < kNodes ? d : kNodes + ((d - kNodes) & ((std::size_t{1} << output_bits_) - 1)); }

    int id_bits_ = 0, output_bits_ = 0;
    std::size_t per_input_ = 0, inputs_ = 16;
    PageVector<std::int32_t> rows_, output_, output_bias_;
    std::array<std::int32_t, kHidden> bias_{}, error_{};
    std::array<std::int16_t, kHidden> hidden_{};
    std::array<std::size_t, kInputs> at_{};
    std::size_t row_ = 0;
    int p_ = 32768;
};

// The structure of a text that the fourth version of the code follows, token
// by token: the open tags of markup (by the token that names them) and
// whether a tag is being written; the open brackets, and whether a string
// in double quotes or a comment (/* */ or //) is being written; and, per byte
// column of the line before, the token that started there.
struct Structure {
    std::vector<std::uint32_t> tags;
    bool in_tag = false;
    int pending = 0;  // the next word: 1 opens a tag, 2 closes one, 3 follows <! or <?
    std::string brackets;
    char quote = 0;
    int comment = 0;  // 1: /* */, 2: to the end of the line
    std::array<std::uint32_t, 256> line{}, above{};

    // Context of the markup: the two innermost tags, how deep, inside a tag.
    std::uint64_t markup() const
    {
        const std::uint64_t top = tags.empty() ? 0 : tags.back(), second = tags.size() < 2 ? 0 : tags[tags.size() - 2];
        return hash(top, second, (in_tag ? 1u : 0u) | std::min<std::uint64_t>(tags.size(), 15) << 1);
    }
    // Context of the nesting: the innermost bracket, how deep, string or comment.
    std::uint64_t nesting() const
    {
        return hash(brackets.empty() ? 0 : static_cast<unsigned char>(brackets.back()), std::min<std::size_t>(brackets.size(), 7),
                    static_cast<std::uint64_t>(quote != 0) | static_cast<std::uint64_t>(comment) << 1);
    }
    void separator(const std::string& s)
    {
        for (std::size_t k = 0; k < s.size(); ++k) {
            const char ch = s[k], next = k + 1 < s.size() ? s[k + 1] : 0;
            if (ch == '<') {
                in_tag = true;
                pending = next == '/' ? 2 : next == '!' || next == '?' ? 3 : 1;
            } else if (ch == '>' && in_tag) {
                in_tag = false;
                if (k > 0 && s[k - 1] == '/' && !tags.empty())
                    tags.pop_back();
                pending = 0;
            }
            if (comment == 1) {
                if (ch == '*' && next == '/') {
                    comment = 0;
                    ++k;
                }
                continue;
            }
            if (comment == 2) {
                if (ch == '\n')
                    comment = 0;
                continue;
            }
            if (quote != 0) {
                if ((ch == quote && (k == 0 || s[k - 1] != '\\')) || ch == '\n')
                    quote = 0;
                continue;
            }
            if (ch == '/' && next == '*') {
                comment = 1;
                ++k;
            } else if (ch == '/' && next == '/') {
                comment = 2;
                ++k;
            } else if (ch == '"') {
                quote = ch;
            } else if (ch == '(' || ch == '[' || ch == '{') {
                if (brackets.size() < 64)
                    brackets += ch;
            } else if ((ch == ')' || ch == ']' || ch == '}') && !brackets.empty()) {
                brackets.pop_back();
            }
        }
    }
    // A word, `id` naming it: it opens or closes a tag where one was begun.
    void word(std::uint32_t id)
    {
        if (pending == 1) {
            if (tags.size() < 64)
                tags.push_back(id);
        } else if (pending == 2) {
            while (tags.size() > 1 && tags.back() != id && std::find(tags.begin(), tags.end(), id) != tags.end())
                tags.pop_back();
            if (!tags.empty())
                tags.pop_back();
        }
        pending = 0;
    }
    void new_line()
    {
        above = line;
        line.fill(0);
    }
};

// The classes of one kind of token: their codes along a binary tree whose
// leaves, in order, are the classes 0, 1, 2 ...
struct ClassTree {
    struct Node {
        std::array<int, 2> child{-1, -1};
        int leaf = -1;  // the class, at a leaf
    };
    std::size_t count = 0;
    std::vector<std::uint32_t> code, length;
    std::vector<std::uint8_t> single;  // classes of one type
    int rare = -1;                     // the class of the types that come once; -1: none
    std::vector<std::uint32_t> coarse;  // the first three bits of each code: a class of classes
    std::vector<Node> nodes;            // node 0 is the root

    // Makes codes, nodes and coarse classes from the lengths. Throws Damaged
    // when the lengths are not those of a tree.
    void finish()
    {
        code.assign(count, 0);
        nodes.clear();
        std::size_t next = 0;
        if (count != 0) {
            build(next, 0, 0);
            if (next != count)
                throw Damaged{};
        }
        coarse.assign(count, 0);
        for (std::size_t c = 0; c < count; ++c) {
            const std::uint32_t l = length[c];
            coarse[c] = l >= 3 ? (code[c] >> (l - 3)) | 8 : code[c] | (std::uint32_t{1} << l) | 64;
        }
    }

private:
    // Makes the subtree, at `depth`, whose first leaf is the class `next`.
    int build(std::size_t& next, std::uint32_t depth, std::uint32_t bits)
    {
        const int me = static_cast<int>(nodes.size());
        nodes.emplace_back();
        if (next >= count)
            throw Damaged{};
        if (length[next] == depth) {
            nodes[static_cast<std::size_t>(me)].leaf = static_cast<int>(next);
            code[next++] = bits;
            return me;
        }
        if (depth >= 31)
            throw Damaged{};
        const int a = build(next, depth + 1, bits << 1);
        nodes[static_cast<std::size_t>(me)].child[0] = a;
        const int b = build(next, depth + 1, bits << 1 | 1);
        nodes[static_cast<std::size_t>(me)].child[1] = b;
        return me;
    }
};

// The dot products of `count` keys of kRecallKey 8-bit values, one after
// the other at `keys`, with `query`, into `out`. The plain loop, and the one
// for processors with the Arm dot-product instruction, give the same numbers.
inline constexpr std::size_t kRecallKey = 32;
inline void recall_dots_plain(const std::int8_t* keys, std::size_t count, const std::int8_t* query, std::int32_t* out)
{
    for (std::size_t k = 0; k < count; ++k) {
        const std::int8_t* key = keys + k * kRecallKey;
        std::int32_t dot = 0;
        for (std::size_t j = 0; j < kRecallKey; ++j)
            dot += std::int32_t{key[j]} * query[j];
        out[k] = dot;
    }
}
inline void recall_dots(const std::int8_t* keys, std::size_t count, const std::int8_t* query, std::int32_t* out)
{
    std::size_t k = 0;
#if defined(__ARM_FEATURE_DOTPROD)
    static_assert(kRecallKey == 32);
    const int8x16_t q0 = vld1q_s8(query), q1 = vld1q_s8(query + 16);
    for (; k + 4 <= count; k += 4) {
        const std::int8_t* key = keys + k * kRecallKey;
        int32x4_t a0 = vdotq_s32(vdupq_n_s32(0), vld1q_s8(key), q0), a1 = vdotq_s32(vdupq_n_s32(0), vld1q_s8(key + 32), q0);
        int32x4_t a2 = vdotq_s32(vdupq_n_s32(0), vld1q_s8(key + 64), q0), a3 = vdotq_s32(vdupq_n_s32(0), vld1q_s8(key + 96), q0);
        a0 = vdotq_s32(a0, vld1q_s8(key + 16), q1);
        a1 = vdotq_s32(a1, vld1q_s8(key + 48), q1);
        a2 = vdotq_s32(a2, vld1q_s8(key + 80), q1);
        a3 = vdotq_s32(a3, vld1q_s8(key + 112), q1);
        vst1q_s32(out + k, vpaddq_s32(vpaddq_s32(a0, a1), vpaddq_s32(a2, a3)));
    }
#endif
    recall_dots_plain(keys + k * kRecallKey, count - k, query, out + k);
}

// The recall of the last kRecallWindow tokens of one kind. Each is kept
// with its class, its place in the class and a key: the hidden values of the
// network before it, in 8 bits. Before a token, each key is given a weight
// against the hidden values now (the query): 2^(key . query - log2(age) / 2),
// the largest 2^20, none below 2^-12 of it. On each decision of the class
// and of the place, the tokens whose class and place agree with the
// decisions so far give two votes: the share of them that takes branch 1,
// counted alike (what came lately) and by weight (what came after contexts
// like this one). Classes are numbered as the leaves of their tree, so the
// classes under a node are a range: the counts by class are kept in a tree
// of sums as tokens come and go, and the tokens of weight above zero leave
// a list as the path leaves their classes. Whole numbers throughout.
// The renamed repeat (kRenamed). The match follows an earlier copy only
// while every token is the same; text often repeats a piece with some names
// swapped throughout (the same loop over j in place of i, a table row or a
// record with other values). The renamed repeat stays aligned with such a
// copy through a word that differs and keeps the pair (old word, new word);
// from then on it guesses the token that stood there before, renamed. The
// pairs are one to one: a word another pair has taken is not guessed for
// itself. A copy is found by the last kKey tokens as they are or, failing
// that, by their skeleton, in which separators are themselves and each word
// is the place where it first stands among them, the same for two copies
// under one renaming (parameterized matching, B. S. Baker, 1993). The copy
// is dropped at a separator that differs, at more than kPairs pairs, or once
// new pairs come faster than agreeing tokens pay for them.
//
// On eleven texts the word code gets 0.5% smaller for about 5% more time:
// logs and C headers 2%, records, XML, source and HTML 1% to 1.4%, prose
// close to nothing.
class RenamedRepeat {
public:
    static constexpr int kKey = 8;  // tokens in either key
    static constexpr std::size_t kPairs = 16;
    static constexpr int kMisses = 4;  // a new pair costs 2, an agreeing token pays back 1
    static constexpr std::size_t kStates = 32;  // of state(): how long the copy agrees, and whether it has pairs

    void set_up(int bits)
    {
        bits_ = bits;
        exact_.assign(std::size_t{1} << bits, 0);
        skeleton_.assign(std::size_t{1} << bits, 0);
    }
    static std::size_t bytes(int bits) { return 2 * (std::size_t{1} << bits) * sizeof(std::uint32_t); }

    // Before token `i` (tokens alternate separator, word: words stand at odd
    // places): follows the copy with token i - 1, or looks for a new copy
    // within the last `window` tokens. `identity(at)`: the token at `at`.
    template <class Identity> void next(std::size_t i, std::size_t window, const Identity& identity)
    {
        if (at_ != 0 && i > 0)
            follow(identity(at_), identity(i - 1), (i - 1) & 1);
        if (i < static_cast<std::size_t>(kKey))
            return;
        std::uint64_t exact = 0x5bd1e995, skeleton = 0x5bd1e995;
        for (int k = 0; k < kKey; ++k) {
            const std::size_t at = i - 1 - static_cast<std::size_t>(k);
            const std::uint64_t self = std::uint64_t{identity(at)} * 2 + 1;
            exact = hash(exact, self);
            if ((at & 1) == 0) {
                skeleton = hash(skeleton, self);
                continue;
            }
            int first = k;
            for (int m = k + 1; m < kKey; ++m)
                if (identity(i - 1 - static_cast<std::size_t>(m)) == identity(at))
                    first = m;
            skeleton = hash(skeleton, static_cast<std::uint64_t>(first) * 2);
        }
        std::uint32_t& by_exact = exact_[static_cast<std::size_t>(exact >> (64 - bits_))];
        std::uint32_t& by_skeleton = skeleton_[static_cast<std::size_t>(skeleton >> (64 - bits_))];
        const std::uint32_t found = by_exact != 0 && i - by_exact + 40 < window ? by_exact : by_skeleton;
        if (at_ == 0 && found != 0 && i - found + 40 < window)
            align(found, i, identity);
        by_exact = static_cast<std::uint32_t>(i);
        by_skeleton = static_cast<std::uint32_t>(i);
    }
    // The token the copy guesses next, 0 for none.
    template <class Identity> std::uint32_t guess(const Identity& identity) const
    {
        if (at_ == 0)
            return 0;
        const std::uint32_t old = identity(at_);
        if (const int k = find(old_, old); k >= 0)
            return new_[static_cast<std::size_t>(k)];
        return find(new_, old) >= 0 ? 0 : old;
    }
    std::size_t state() const { return std::min<std::size_t>(length_, 15) + (pairs_ > 0 ? 16 : 0); }

private:
    int find(const std::array<std::uint32_t, kPairs>& in, std::uint32_t v) const
    {
        for (std::size_t k = 0; k < pairs_; ++k)
            if (in[k] == v)
                return static_cast<int>(k);
        return -1;
    }
    void drop()
    {
        at_ = 0;
        length_ = 0;
        misses_ = 0;
        pairs_ = 0;
    }
    void follow(std::uint32_t old, std::uint32_t got, std::size_t is_word)
    {
        const int k = find(old_, old);
        const std::uint32_t guessed = k >= 0 ? new_[static_cast<std::size_t>(k)] : find(new_, old) >= 0 ? 0 : old;
        if (got == guessed) {
            misses_ = std::max(0, misses_ - 1);
        } else if (is_word != 0 && k < 0 && find(new_, got) < 0 && pairs_ < kPairs && misses_ + 2 <= kMisses) {
            old_[pairs_] = old;
            new_[pairs_] = got;
            ++pairs_;
            misses_ += 2;
        } else {
            drop();
            return;
        }
        ++at_;
        length_ = std::min<std::size_t>(length_ + 1, 1000);
    }
    // Aligns token `i` with `q`, which followed the same key, if the kKey
    // tokens before both agree under one renaming.
    template <class Identity> void align(std::size_t q, std::size_t i, const Identity& identity)
    {
        pairs_ = 0;
        for (int k = 0; k < kKey; ++k) {
            const std::size_t back = 1 + static_cast<std::size_t>(k);
            const std::uint32_t a = identity(q - back), b = identity(i - back);
            const int ka = find(old_, a), kb = find(new_, b);
            if (a == b && ka < 0 && kb < 0)
                continue;
            if (ka < 0 && kb < 0 && ((i - back) & 1) != 0 && pairs_ < kPairs) {
                old_[pairs_] = a;
                new_[pairs_] = b;
                ++pairs_;
            } else if (ka < 0 || ka != kb) {
                pairs_ = 0;
                return;
            }
        }
        at_ = q;
        length_ = 0;
        misses_ = 0;
    }

    PageVector<std::uint32_t> exact_, skeleton_;  // where the token after the same key stood last
    int bits_ = 0;
    std::size_t at_ = 0, length_ = 0, pairs_ = 0;
    int misses_ = 0;
    std::array<std::uint32_t, kPairs> old_{}, new_{};
};

class Recall {
public:
    static constexpr std::size_t kWindow = 256;
    static constexpr std::size_t kHidden = Network::kHidden;
    static_assert(kHidden == kRecallKey);

    // The bytes it takes for a tree of `classes` classes.
    static constexpr std::size_t bytes(std::size_t classes)
    {
        return sizeof(Recall) + (classes + 1) * sizeof(std::int32_t) + 2 * classes * 2 * sizeof(std::size_t);
    }
    // Starts with nothing recalled, for the classes of `tree`.
    void set_up(const ClassTree& tree)
    {
        lo_.assign(tree.nodes.size(), 0);
        hi_.assign(tree.nodes.size(), 0);
        if (!tree.nodes.empty())
            range(tree, 0);
        sums_.assign(tree.count + 1, 0);
        count_ = next_ = live_ = 0;
    }
    // After a token: remembers it, of class `cls` and at `place` in it, after `key`.
    void add(const std::array<std::int16_t, kHidden>& key, int cls, std::uint32_t place)
    {
        if (count_ == kWindow)
            count(cls_[next_], -1);
        count(cls, 1);
        for (std::size_t j = 0; j < kHidden; ++j)
            keys_[next_ * kHidden + j] = narrow(key[j]);
        cls_[next_] = cls;
        place_[next_] = place;
        next_ = next_ + 1 == kWindow ? 0 : next_ + 1;
        count_ = std::min(count_ + 1, kWindow);
    }
    // Before a token: weighs every token remembered against `query`.
    void begin(const std::array<std::int16_t, kHidden>& query)
    {
        live_ = 0;
        if (count_ == 0)
            return;
        std::array<std::int8_t, kHidden> q{};
        for (std::size_t j = 0; j < kHidden; ++j)
            q[j] = narrow(query[j]);
        recall_dots(keys_.data(), count_, q.data(), weight_.data());
        // The binary logarithm of the weights, in 8 fractional bits; the
        // products have 14.
        std::int32_t top = std::numeric_limits<std::int32_t>::min();
        const auto log_weight = [&](std::size_t k, std::size_t age) {
            weight_[k] = (weight_[k] >> 6) - kFade * static_cast<std::int32_t>(std::bit_width(age));
            top = std::max(top, weight_[k]);
        };
        for (std::size_t k = 0; k < next_; ++k)  // age 1 is the token before
            log_weight(k, next_ - k);
        for (std::size_t k = next_; k < count_; ++k)
            log_weight(k, next_ + kWindow - k);
        std::size_t n = 0;
        for (std::size_t k = 0; k < count_; ++k) {
            const std::int32_t below = top - weight_[k];
            weight_[k] = below >= kCut ? 0 : (kExp2[static_cast<std::size_t>(below & 255)] << 4) >> (below >> 8);
            live_class_[n] = cls_[k];
            live_weight_[n] = weight_[k];
            n += weight_[k] != 0;
        }
        live_ = n;
    }
    // The votes on the branch at `node` of `tree`.
    std::pair<int, int> path_votes(const ClassTree& tree, std::size_t node) const
    {
        const auto c0 = static_cast<std::size_t>(tree.nodes[node].child[0]), c1 = static_cast<std::size_t>(tree.nodes[node].child[1]);
        const std::int32_t mid = static_cast<std::int32_t>(lo_[c1]);
        std::int32_t ones = 0, all = 0;  // at most kWindow weights of at most 2^20
        for (std::size_t i = 0; i < live_; ++i) {
            ones += live_weight_[i] & -static_cast<std::int32_t>(live_class_[i] >= mid);
            all += live_weight_[i];
        }
        return votes(below(hi_[c1]) - below(lo_[c1]), below(hi_[c0]) - below(lo_[c0]), ones, all - ones);
    }
    // After the branch at a node went to `child`.
    void went(std::size_t child)
    {
        const auto lo = static_cast<std::int32_t>(lo_[child]), hi = static_cast<std::int32_t>(hi_[child]);
        std::size_t n = 0;
        for (std::size_t i = 0; i < live_; ++i) {
            live_class_[n] = live_class_[i];
            live_weight_[n] = live_weight_[i];
            n += live_class_[i] >= lo && live_class_[i] < hi;
        }
        live_ = n;
    }
    // Once the class is `own`: its tokens, for the decisions of the place.
    void choose(int own)
    {
        std::size_t n = 0;
        for (std::size_t k = 0; k < count_; ++k) {
            chosen_[n] = static_cast<std::uint32_t>(k);
            n += cls_[k] == own;
        }
        chosen_count_ = n;
    }
    // The votes on a decision of the place whose branch, for a token, is bit(place).
    template <class Bit>
    std::pair<int, int> place_votes(Bit bit) const
    {
        std::int32_t n1 = 0, n0 = 0, m1 = 0, m0 = 0;
        for (std::size_t i = 0; i < chosen_count_; ++i) {
            const std::uint32_t k = chosen_[i];
            if (bit(place_[k]) != 0) {
                ++n1;
                m1 += weight_[k];
            } else {
                ++n0;
                m0 += weight_[k];
            }
        }
        return votes(n1, n0, m1, m0);
    }
    // After a decision of the place went to `outcome`.
    template <class Bit>
    void keep(Bit bit, int outcome)
    {
        std::size_t n = 0;
        for (std::size_t i = 0; i < chosen_count_; ++i) {
            chosen_[n] = chosen_[i];
            n += bit(place_[chosen_[i]]) == outcome;
        }
        chosen_count_ = n;
    }

private:
    static constexpr std::int32_t kFade = 128;     // per doubling of the age, 8 fractional bits: a half
    static constexpr std::int32_t kCut = 12 << 8;  // weights below 2^-12 of the largest are none
    static constexpr std::int32_t kEven = 1 << 18; // weight on each side before any token: a quarter of the largest
    // 2^(-d/256) in 16 fractional bits, d = 0 to 255, by a fixed-point series.
    static constexpr std::array<std::int32_t, 256> kExp2 = [] {
        std::array<std::int32_t, 256> t{};
        for (std::size_t d = 0; d < 256; ++d) {
            const std::int64_t x = static_cast<std::int64_t>(d) * 177;  // d / 256 times the natural logarithm of 2, 16 fractional bits
            std::int64_t term = 65536, sum = 65536;
            for (int n = 1; n < 12; ++n) {
                term = -(term * x) / (65536 * n);
                sum += term;
            }
            t[d] = static_cast<std::int32_t>(sum);
        }
        return t;
    }();

    // A hidden value (12 fractional bits, at most 1 in size) in 7 fractional bits.
    static std::int8_t narrow(std::int16_t v) { return static_cast<std::int8_t>(std::clamp((v + 16) >> 5, -127, 127)); }
    static std::pair<int, int> votes(std::int32_t n1, std::int32_t n0, std::int32_t m1, std::int32_t m0)
    {
        int alike = 0, weighed = 0;
        if (n0 + n1 != 0)
            alike = kStretch12[static_cast<std::size_t>(((n1 * 4 + 1) * 4095) / ((n0 + n1) * 4 + 2))];
        if (m0 + m1 != 0)
            weighed = kStretch12[static_cast<std::size_t>((static_cast<std::int64_t>(m1 + kEven) * 4095) / (m0 + m1 + 2 * kEven))];
        return {alike, weighed};
    }
    // The tree of sums of the counts by class (a Fenwick tree).
    void count(int cls, std::int32_t d)
    {
        for (std::size_t i = static_cast<std::size_t>(cls) + 1; i < sums_.size(); i += i & (0 - i))
            sums_[i] += d;
    }
    std::int32_t below(std::size_t c) const  // the tokens of classes below `c`
    {
        std::int32_t n = 0;
        for (std::size_t i = c; i > 0; i -= i & (0 - i))
            n += sums_[i];
        return n;
    }
    void range(const ClassTree& tree, std::size_t node)
    {
        const ClassTree::Node& x = tree.nodes[node];
        if (x.leaf >= 0) {
            lo_[node] = static_cast<std::size_t>(x.leaf);
            hi_[node] = lo_[node] + 1;
            return;
        }
        const auto a = static_cast<std::size_t>(x.child[0]), b = static_cast<std::size_t>(x.child[1]);
        range(tree, a);
        range(tree, b);
        lo_[node] = lo_[a];
        hi_[node] = hi_[b];
    }

    std::array<std::int8_t, kWindow * kHidden> keys_{};
    std::array<std::int32_t, kWindow> cls_{}, weight_{}, live_class_{}, live_weight_{};
    std::array<std::uint32_t, kWindow> place_{}, chosen_{};
    std::size_t count_ = 0, next_ = 0, live_ = 0, chosen_count_ = 0;
    std::vector<std::size_t> lo_, hi_;  // by node of the tree, its classes
    std::vector<std::int32_t> sums_;
};

inline void write_class_tree(std::vector<std::uint8_t>& out, const ClassTree& tree)
{
    write_varint(out, tree.count);
    for (std::size_t c = 0; c < tree.count; ++c) {
        out.push_back(static_cast<std::uint8_t>(tree.length[c]));
        out.push_back(static_cast<std::uint8_t>((tree.single[c] ? kSingleType : 0) | (static_cast<int>(c) == tree.rare ? kRareClass : 0)));
    }
}

// Throws Damaged for a tree no encoder writes.
inline void read_class_tree(std::span<const std::uint8_t> in, std::size_t& at, ClassTree& tree)
{
    std::uint64_t count = 0;
    if (!read_varint(in, at, count) || count == 0 || count > 4096 || in.size() - at < 2 * count)
        throw Damaged{};
    tree.count = static_cast<std::size_t>(count);
    tree.length.assign(tree.count, 0);
    tree.single.assign(tree.count, 0);
    tree.rare = -1;
    for (std::size_t c = 0; c < tree.count; ++c) {
        tree.length[c] = in[at++];
        const std::uint8_t flags = in[at++];
        if (tree.length[c] > 31 || (flags & ~(kSingleType | kRareClass)) != 0 || ((flags & kRareClass) != 0 && tree.rare >= 0))
            throw Damaged{};
        tree.single[c] = (flags & kSingleType) != 0;
        if (flags & kRareClass)
            tree.rare = static_cast<int>(c);
    }
    tree.finish();
}

// ---- the encoder's preparation ----

// The types of one kind of token, numbered as they first come, and how often each comes.
struct Vocabulary {
    std::unordered_map<std::string, std::uint32_t> ids;
    std::vector<std::string> text;
    std::vector<std::uint32_t> uses;

    std::uint32_t add(const std::string& s)
    {
        const auto found = ids.find(s);
        if (found != ids.end()) {
            ++uses[found->second];
            return found->second;
        }
        const auto id = static_cast<std::uint32_t>(text.size());
        ids.emplace(s, id);
        text.push_back(s);
        uses.push_back(1);
        return id;
    }
};

// x times its binary logarithm with 20 fractional bits, by squaring.
constexpr std::int64_t times_logarithm(std::uint64_t x)
{
    if (x < 2)
        return 0;
    const int k = 63 - std::countl_zero(x);
    std::uint64_t y = x << (63 - k) >> 32;  // 31 fractional bits, in [1, 2)
    std::uint64_t fraction = 0;
    for (int i = 0; i < 20; ++i) {
        y = (y * y) >> 31;
        fraction <<= 1;
        if (y >> 32) {
            fraction |= 1;
            y >>= 1;
        }
    }
    return static_cast<std::int64_t>(x * (static_cast<std::uint64_t>(k) << 20 | fraction));
}

// times_logarithm with the small arguments kept in a table.
class TimesLogarithm {
public:
    explicit TimesLogarithm(std::size_t size) : table_(size)
    {
        for (std::size_t i = 0; i < size; ++i)
            table_[i] = times_logarithm(i);
    }
    std::int64_t operator()(std::int64_t x) const
    {
        if (x <= 0)
            return 0;
        return static_cast<std::size_t>(x) < table_.size() ? table_[static_cast<std::size_t>(x)] : times_logarithm(static_cast<std::uint64_t>(x));
    }

private:
    std::vector<std::int64_t> table_;
};

// Code lengths for the classes order[lo..hi), halving their mass at every
// step; from depth 14 on their number, which keeps every code under 31 bits.
inline void split_lengths(const std::vector<std::size_t>& order, const std::vector<std::uint64_t>& mass, std::size_t lo, std::size_t hi, std::uint32_t depth,
                          std::vector<std::uint32_t>& length)
{
    if (hi - lo == 1) {
        length[order[lo]] = depth;
        return;
    }
    std::uint64_t total = 0;
    for (std::size_t i = lo; i < hi; ++i)
        total += mass[order[i]];
    std::uint64_t before = 0, best = ~std::uint64_t{0};
    std::size_t cut = lo + 1;
    for (std::size_t i = lo; i + 1 < hi; ++i) {
        before += mass[order[i]];
        const std::uint64_t after = total - before;
        const std::uint64_t apart = before > after ? before - after : after - before;
        if (apart < best) {
            best = apart;
            cut = i + 1;
        }
    }
    if (depth >= 14)
        cut = (lo + hi) / 2;
    split_lengths(order, mass, lo, cut, depth + 1, length);
    split_lengths(order, mass, cut, hi, depth + 1, length);
}

// Finishes a tree from classes numbered anyhow: `order` lists the classes
// that have types, in the order of the leaves; `mass` and `members` are per
// class the tokens and the types; `rare` is the class of the types that come
// once. Renumbers the classes of the types (`of_type`) in leaf order, as the
// decoder numbers them.
inline void make_tree(const std::vector<std::size_t>& order, const std::vector<std::uint64_t>& mass, const std::vector<std::size_t>& members, std::size_t rare,
                      std::vector<int>& of_type, ClassTree& tree)
{
    std::vector<std::uint32_t> length(mass.size(), 0);
    if (!order.empty())
        split_lengths(order, mass, 0, order.size(), 0, length);
    std::vector<int> leaf(mass.size(), -1);
    tree.count = order.size();
    tree.length.assign(tree.count, 0);
    tree.single.assign(tree.count, 0);
    tree.rare = -1;
    for (std::size_t k = 0; k < order.size(); ++k) {
        const std::size_t c = order[k];
        leaf[c] = static_cast<int>(k);
        tree.length[k] = length[c];
        tree.single[k] = c != rare && members[c] == 1;
        if (c == rare)
            tree.rare = static_cast<int>(k);
    }
    for (int& c : of_type)
        c = leaf[static_cast<std::size_t>(c)];
    tree.finish();
}

// Classes by frequency alone: the `singles` commonest types that come
// `least` times or more are classes of their own, the next ones share classes
// of doubling size, the types that come fewer times are the rare class; the
// tree has the heaviest classes first.
inline void classes_by_frequency(const Vocabulary& v, std::size_t singles, std::uint32_t least, ClassTree& tree, std::vector<int>& of_type)
{
    const std::size_t n = v.text.size();
    std::vector<std::size_t> frequent;
    for (std::size_t i = 0; i < n; ++i)
        if (v.uses[i] >= least)
            frequent.push_back(i);
    std::stable_sort(frequent.begin(), frequent.end(), [&](std::size_t a, std::size_t b) { return v.uses[a] > v.uses[b]; });
    of_type.assign(n, 0);
    int c = 1;
    std::size_t i = 0;
    for (; i < frequent.size() && i < singles; ++i)
        of_type[frequent[i]] = c++;
    for (std::size_t band = std::max<std::size_t>(singles, 1); i < frequent.size(); band *= 2, ++c)
        for (const std::size_t end = std::min(frequent.size(), i + band); i < end; ++i)
            of_type[frequent[i]] = c;
    const auto classes = static_cast<std::size_t>(c);
    std::vector<std::uint64_t> mass(classes, 0);
    std::vector<std::size_t> members(classes, 0);
    for (std::size_t t = 0; t < n; ++t) {
        mass[static_cast<std::size_t>(of_type[t])] += v.uses[t];
        ++members[static_cast<std::size_t>(of_type[t])];
    }
    std::vector<std::size_t> order;
    for (std::size_t k = 0; k < classes; ++k)
        if (mass[k] > 0)
            order.push_back(k);
    std::stable_sort(order.begin(), order.end(), [&](std::size_t a, std::size_t b) { return mass[a] > mass[b]; });
    make_tree(order, mass, members, 0, of_type, tree);
}

// The classes of words to make for a text: from `fewest` on, twice as many
// while every class still gets kKnownPerClass types that come kWellKnown
// times or more, up to kMostClasses. More classes tell the words apart
// better, and every class is learned from fewer words: a dictionary of 41 MB
// with 6,500 such types packs 0.8% smaller in 512 classes than in 128, and
// 100 MB of an encyclopedia with 16,000 of them 0.6% smaller; a table of
// chemical structures and a novel, with 1,000 each, pack 0.1% larger in 256.
inline std::size_t classes_wanted(const Vocabulary& v, std::size_t fewest)
{
    std::size_t known = 0;
    for (const std::uint32_t uses : v.uses)
        known += uses >= kWellKnown ? 1 : 0;
    std::size_t classes = fewest;
    while (classes < kMostClasses && classes * 2 * kKnownPerClass <= known)
        classes *= 2;
    return classes;
}

// Classes by use, for the words `sequence` (their types, in text order).
// Exchange clustering: class 0 holds the types that come fewer than `least`
// times and stays as it is; the `wanted` - 2 commonest other types start alone, the rest
// together; then, pass after pass and most frequent first, each type moves
// to the class that makes the sum over pairs of neighbouring classes of
// n log n, less that of the classes as first and as second of a pair, the
// largest. The classes are then merged, always the pair that lowers that sum
// least, and the order in which the merges join them is the order of the
// leaves.
inline void classes_by_use(const Vocabulary& v, const std::vector<std::uint32_t>& sequence, std::size_t wanted, std::uint32_t least, ClassTree& tree,
                           std::vector<int>& of_type)
{
    const std::size_t n = v.text.size();
    std::vector<std::size_t> frequent;
    for (std::size_t i = 0; i < n; ++i)
        if (v.uses[i] >= least)
            frequent.push_back(i);
    std::stable_sort(frequent.begin(), frequent.end(), [&](std::size_t a, std::size_t b) { return v.uses[a] > v.uses[b]; });
    const std::size_t types = frequent.size();  // the type `types` stands for all that come once
    std::vector<std::uint32_t> dense(n, static_cast<std::uint32_t>(types));
    for (std::size_t m = 0; m < types; ++m)
        dense[frequent[m]] = static_cast<std::uint32_t>(m);
    const std::size_t classes = std::max<std::size_t>(3, std::min<std::size_t>(wanted, types + 2));

    // Per type, the types that follow it and those that precede it, with counts.
    struct Neighbour {
        std::uint32_t type, times;
    };
    std::vector<std::vector<Neighbour>> after(types + 1), before(types + 1);
    {
        std::vector<std::uint64_t> pairs;
        pairs.reserve(sequence.size());
        for (std::size_t t = 0; t + 1 < sequence.size(); ++t)
            pairs.push_back(std::uint64_t{dense[sequence[t]]} << 32 | dense[sequence[t + 1]]);
        std::sort(pairs.begin(), pairs.end());
        for (std::size_t i = 0; i < pairs.size();) {
            std::size_t j = i;
            while (j < pairs.size() && pairs[j] == pairs[i])
                ++j;
            const auto a = static_cast<std::uint32_t>(pairs[i] >> 32), b = static_cast<std::uint32_t>(pairs[i]);
            after[a].push_back({b, static_cast<std::uint32_t>(j - i)});
            before[b].push_back({a, static_cast<std::uint32_t>(j - i)});
            i = j;
        }
    }
    const TimesLogarithm f(std::min<std::size_t>(sequence.size() + 2, std::size_t{1} << 21));
    std::vector<std::size_t> of(types + 1);
    of[types] = 0;
    for (std::size_t m = 0; m < types; ++m)
        of[m] = m < classes - 2 ? m + 1 : classes - 1;
    std::vector<std::int64_t> pair_count(classes * classes, 0), as_first(classes, 0), as_second(classes, 0);
    const auto at = [&](std::size_t a, std::size_t b) -> std::int64_t& { return pair_count[a * classes + b]; };
    for (std::size_t a = 0; a <= types; ++a)
        for (const Neighbour e : after[a]) {
            at(of[a], of[e.type]) += e.times;
            as_first[of[a]] += e.times;
            as_second[of[e.type]] += e.times;
        }
    std::vector<std::int64_t> to(classes, 0), from(classes, 0);  // the type's pairs with each class, after and before it
    std::vector<std::size_t> to_classes, from_classes;
    const std::size_t moved_always = std::min(types, kMoved);
    for (int pass = 0; pass < kExchangePasses; ++pass) {
        const bool last = pass == kExchangePasses - 1;
        const std::size_t upto = last ? types : moved_always;
        std::size_t moved = 0;
        for (std::size_t m = 0; m < upto; ++m) {
            std::int64_t self = 0, firsts = 0, seconds = 0;
            to_classes.clear();
            from_classes.clear();
            for (const Neighbour e : after[m]) {
                firsts += e.times;
                if (e.type == m) {
                    self = e.times;
                    continue;
                }
                const std::size_t c = of[e.type];
                if (to[c] == 0)
                    to_classes.push_back(c);
                to[c] += e.times;
            }
            for (const Neighbour e : before[m]) {
                seconds += e.times;
                if (e.type == m)
                    continue;
                const std::size_t c = of[e.type];
                if (from[c] == 0)
                    from_classes.push_back(c);
                from[c] += e.times;
            }
            const std::size_t a = of[m];
            for (const std::size_t c : to_classes)
                at(a, c) -= to[c];
            for (const std::size_t c : from_classes)
                at(c, a) -= from[c];
            at(a, a) -= self;
            as_first[a] -= firsts;
            as_second[a] -= seconds;
            std::int64_t best = std::numeric_limits<std::int64_t>::min();
            std::size_t best_class = a;
            for (std::size_t b = 1; b < classes; ++b) {
                std::int64_t gain = 0;
                for (const std::size_t c : to_classes) {
                    if (c == b)
                        continue;
                    const std::int64_t old = at(b, c);
                    gain += f(old + to[c]) - f(old);
                }
                for (const std::size_t c : from_classes) {
                    if (c == b)
                        continue;
                    const std::int64_t old = at(c, b);
                    gain += f(old + from[c]) - f(old);
                }
                {
                    const std::int64_t old = at(b, b);
                    gain += f(old + to[b] + from[b] + self) - f(old);
                }
                gain -= f(as_first[b] + firsts) - f(as_first[b]);
                gain -= f(as_second[b] + seconds) - f(as_second[b]);
                if (gain > best || (b == a && gain == best)) {
                    best = gain;
                    best_class = b;
                }
            }
            for (const std::size_t c : to_classes)
                if (c != best_class)
                    at(best_class, c) += to[c];
            for (const std::size_t c : from_classes)
                if (c != best_class)
                    at(c, best_class) += from[c];
            at(best_class, best_class) += to[best_class] + from[best_class] + self;
            as_first[best_class] += firsts;
            as_second[best_class] += seconds;
            if (best_class != a) {
                ++moved;
                of[m] = best_class;
            }
            for (const std::size_t c : to_classes)
                to[c] = 0;
            for (const std::size_t c : from_classes)
                from[c] = 0;
        }
        if (moved == 0 && !last && moved_always == types)
            break;
        if (moved * 200 < upto && !last)
            pass = kExchangePasses - 2;  // settled: the last pass is next
    }

    // The tree: merging the pair that loses least, until one is left. The
    // gain of merging is kept for every pair of classes alive: merging x and
    // y changes it, for a pair of two other classes, only in the terms of x
    // and y, and the pairs with x are counted again. Whole numbers, so the
    // gains are those counted from scratch, in a time that grows with the
    // cube of the number of classes, not its fourth power.
    std::vector<std::size_t> alive;
    for (std::size_t c = 0; c < classes; ++c)
        if (as_first[c] + as_second[c] > 0 || c == 0)
            alive.push_back(c);
    std::vector<std::vector<std::size_t>> leaves(classes);
    for (const std::size_t c : alive)
        leaves[c] = {c};
    // What class c, neither a nor b, adds to the gain of merging a and b.
    const auto through = [&](std::size_t a, std::size_t b, std::size_t c) {
        return f(at(a, c) + at(b, c)) + f(at(c, a) + at(c, b)) - f(at(a, c)) - f(at(b, c)) - f(at(c, a)) - f(at(c, b));
    };
    // The gain of merging a and b, from all the classes alive.
    const auto whole = [&](std::size_t a, std::size_t b) {
        std::int64_t joined = f(at(a, a) + at(b, b) + at(a, b) + at(b, a)) - f(as_first[a] + as_first[b]) - f(as_second[a] + as_second[b]);
        std::int64_t apart = f(at(a, a)) + f(at(b, b)) + f(at(a, b)) + f(at(b, a)) - f(as_first[a]) - f(as_first[b]) - f(as_second[a]) - f(as_second[b]);
        for (const std::size_t c : alive)
            if (c != a && c != b)
                joined += through(a, b, c);
        return joined - apart;
    };
    std::vector<std::int64_t> gain(classes * classes, 0);  // for a < b at a * classes + b; alive stays in increasing order
    for (std::size_t i = 0; i < alive.size(); ++i)
        for (std::size_t j = i + 1; j < alive.size(); ++j)
            gain[alive[i] * classes + alive[j]] = whole(alive[i], alive[j]);
    while (alive.size() > 1) {
        std::int64_t best = std::numeric_limits<std::int64_t>::min();
        std::size_t best_a = 0, best_b = 0;
        for (std::size_t i = 0; i < alive.size(); ++i)
            for (std::size_t j = i + 1; j < alive.size(); ++j) {
                const std::size_t a = alive[i], b = alive[j];
                if (gain[a * classes + b] > best) {
                    best = gain[a * classes + b];
                    best_a = a;
                    best_b = b;
                }
            }
        const auto others = [&](auto&& visit) {
            for (std::size_t i = 0; i < alive.size(); ++i)
                for (std::size_t j = i + 1; j < alive.size(); ++j)
                    if (const std::size_t a = alive[i], b = alive[j]; a != best_a && a != best_b && b != best_a && b != best_b)
                        visit(a, b);
        };
        others([&](std::size_t a, std::size_t b) { gain[a * classes + b] -= through(a, b, best_a) + through(a, b, best_b); });
        for (const std::size_t c : alive) {
            if (c == best_a || c == best_b)
                continue;
            at(best_a, c) += at(best_b, c);
            at(c, best_a) += at(c, best_b);
        }
        at(best_a, best_a) += at(best_b, best_b) + at(best_a, best_b) + at(best_b, best_a);
        as_first[best_a] += as_first[best_b];
        as_second[best_a] += as_second[best_b];
        leaves[best_a].insert(leaves[best_a].end(), leaves[best_b].begin(), leaves[best_b].end());
        alive.erase(std::find(alive.begin(), alive.end(), best_b));
        others([&](std::size_t a, std::size_t b) { gain[a * classes + b] += through(a, b, best_a); });
        for (const std::size_t c : alive)
            if (c != best_a)
                gain[std::min(c, best_a) * classes + std::max(c, best_a)] = whole(std::min(c, best_a), std::max(c, best_a));
    }
    std::vector<std::uint64_t> mass(classes, 0);
    std::vector<std::size_t> members(classes, 0);
    of_type.assign(n, 0);
    for (std::size_t t = 0; t < n; ++t) {
        const std::size_t c = dense[t] < types ? of[dense[t]] : 0;
        of_type[t] = static_cast<int>(c);
        mass[c] += v.uses[t];
        ++members[c];
    }
    std::vector<std::size_t> order;
    for (const std::size_t c : leaves[alive[0]])
        if (mass[c] > 0)
            order.push_back(c);
    make_tree(order, mass, members, 0, of_type, tree);
}

constexpr bool is_word_byte(std::uint8_t c, bool underscore)
{
    return (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9') || c >= 0x80 || (underscore && c == '_');
}
constexpr bool is_capital(std::uint8_t c) { return c >= 'A' && c <= 'Z'; }
constexpr bool is_small(std::uint8_t c) { return c >= 'a' && c <= 'z'; }

// Whether a type of word takes a case form: lower-case letters and no capital.
inline bool takes_case(const std::string& s)
{
    bool small = false;
    for (const char c : s) {
        if (is_capital(static_cast<std::uint8_t>(c)))
            return false;
        small = small || is_small(static_cast<std::uint8_t>(c));
    }
    return small;
}

// The case form of a word as it stands, which is left as its type: in small
// letters where it starts with its only capital (1) or has two or more
// capitals and no small letter (2).
inline std::uint8_t take_form(std::string& word)
{
    std::size_t capitals = 0, smalls = 0;
    for (const char c : word) {
        capitals += is_capital(static_cast<std::uint8_t>(c));
        smalls += is_small(static_cast<std::uint8_t>(c));
    }
    std::uint8_t form = 0;
    if (capitals == 1 && is_capital(static_cast<std::uint8_t>(word[0])))
        form = 1;
    else if (capitals >= 2 && smalls == 0)
        form = 2;
    if (form != 0)
        for (char& c : word)
            if (is_capital(static_cast<std::uint8_t>(c)))
                c = static_cast<char>(c + 32);
    return form;
}
// A word from its type and its case form.
inline void put_form(std::string& word, int form)
{
    const std::size_t upto = form == 1 ? std::min<std::size_t>(1, word.size()) : form == 2 ? word.size() : 0;
    for (std::size_t k = 0; k < upto; ++k)
        if (is_small(static_cast<std::uint8_t>(word[k])))
            word[k] = static_cast<char>(word[k] - 32);
}

// A text cut into tokens: per token (separator, word, separator, word ...)
// its type, and for words the case form (0 as the type, 1 Capitalised,
// 2 CAPITALS), for separators the line break a space stands for (0 none,
// 1 in its place, 2 after it).
struct Tokens {
    std::array<Vocabulary, 2> types;  // separators, words
    std::vector<std::uint32_t> type;
    std::vector<std::uint8_t> form;
    std::vector<std::uint32_t> words;  // the types of the words alone
    bool soft_breaks = false, carriage_returns = false;
};

// `split`: underscores and capitals after lower-case letters end a word.
inline Tokens tokenize(std::span<const std::uint8_t> d, bool split)
{
    Tokens t;
    const std::size_t n = d.size();
    const bool underscore = !split;
    std::size_t with_return = 0, without = 0;
    for (std::size_t i = 0; i < n; ++i)
        if (d[i] == '\n')
            ++(i > 0 && d[i - 1] == '\r' ? with_return : without);
    t.carriage_returns = with_return > without;
    const std::string line_break = t.carriage_returns ? "\r\n" : "\n";
    // Broken at a fixed width: of the lines that are not empty, 45 in 100 end
    // within 22 columns under and 2 over the width that 95 in 100 stay under.
    bool wrapped = false;
    {
        std::vector<std::uint32_t> lengths;
        std::size_t start = 0;
        for (std::size_t i = 0; i < n; ++i)
            if (d[i] == '\n') {
                if (i > start + 1)
                    lengths.push_back(static_cast<std::uint32_t>(i - start));
                start = i + 1;
            }
        if (lengths.size() > 20) {
            std::vector<std::uint32_t> sorted = lengths;
            std::sort(sorted.begin(), sorted.end());
            const std::uint32_t wide = sorted[sorted.size() * 95 / 100];
            std::size_t near = 0;
            for (const std::uint32_t l : lengths)
                near += l + 22 >= wide && l <= wide + 2;
            wrapped = wide > 0 && wide <= 200 && near * 100 >= lengths.size() * 45;
        }
    }
    for (std::size_t i = 0; i < n;) {
        std::size_t j = i;
        while (j < n && !is_word_byte(d[j], underscore) && j - i < kMaxToken)
            ++j;
        {
            std::size_t q = j;
            while (q > i && d[q - 1] != '\n')
                --q;
            if (q > i && q < j)
                j = q;
        }
        std::string separator(d.begin() + static_cast<std::ptrdiff_t>(i), d.begin() + static_cast<std::ptrdiff_t>(j));
        i = j;
        std::uint8_t soft = 0;
        if (wrapped && separator.size() >= line_break.size() && separator.compare(separator.size() - line_break.size(), line_break.size(), line_break) == 0 &&
            i < n && is_word_byte(d[i], underscore)) {
            std::string head = separator.substr(0, separator.size() - line_break.size());
            std::uint8_t kind = 1;
            if (!head.empty() && head.back() == ' ') {
                head.pop_back();
                kind = 2;
            }
            if (head.find('\n') == std::string::npos && head.find('\r') == std::string::npos && (head.empty() || head.back() != ' ')) {
                separator = head + " ";
                soft = kind;
                t.soft_breaks = true;
            }
        }
        j = i;
        while (j < n && is_word_byte(d[j], underscore) && j - i < kMaxToken) {
            if (split && j > i && is_capital(d[j]) && is_small(d[j - 1]))
                break;
            ++j;
        }
        std::string word(d.begin() + static_cast<std::ptrdiff_t>(i), d.begin() + static_cast<std::ptrdiff_t>(j));
        i = j;
        const std::uint8_t form = take_form(word);
        t.type.push_back(t.types[0].add(separator));
        t.form.push_back(soft);
        const std::uint32_t id = t.types[1].add(word);
        t.type.push_back(id);
        t.form.push_back(form);
        t.words.push_back(id);
    }
    return t;
}

// ---- the coder of the tokens, the same steps packing and unpacking ----

// What both ends know of the types of one kind that they keep: by type, in
// the order they first came, the text, the class, the place in the class
// and flags; by class, its types.
struct Kept {
    ClassTree tree;
    std::vector<std::string> text;
    std::vector<int> of_type;
    std::vector<std::uint32_t> place;
    std::vector<std::uint8_t> flags;
    std::vector<std::vector<std::uint32_t>> members;
};
inline constexpr std::uint8_t kTakesCase = 1, kHasLineBreak = 2, kMayBeBreak = 4;  // flags of a type

// Codes the tokens of a text; `Decider` makes the decisions: FinePredictor in
// kMixedVersion, Predictor before it.
template <class Decider> class Coder {
public:
    static constexpr bool kFine = std::is_same_v<Decider, FinePredictor>;
    static constexpr std::size_t kShapes = 8;  // contexts of the shape of source code

    // `pairs`: separator-and-word pairs. The trees of `kept_` must be made.
    // `scale`: the tables may grow 2^scale times past their first limits.
    // `version`: of the code (kFirstVersion to kWordModelVersion).
    // `recall_separators`: from kWordModelVersion on, separators recall too.
    Coder(std::size_t pairs, bool soft_breaks, bool carriage_returns, int scale, std::uint8_t version, bool recall_separators = false)
        : tokens_(pairs * 2), scale_(scale), second_(version >= kSecondVersion), network_(version >= kThirdVersion),
          structure_(version >= kFourthVersion), recall_{version >= kWordModelVersion && recall_separators, version >= kWordModelVersion},
          soft_breaks_(soft_breaks), line_break_(carriage_returns ? "\r\n" : "\n")
    {
    }

    std::array<Kept, 2> kept_;  // separators, words

    // Has the coder of the tokens' bytes take part (kMixedVersion): for a text
    // of `bytes` bytes with the primer's, its words split (tokenize) or whole.
    // With `numbers`, the coder of bytes follows the rules between the numbers.
    // With `reads`, it reads the structure of the text too.
    // With `memory`, a memory of the text votes on the decisions it is unsure of (kMemoryVersion).
    void add_bytes_coder(std::size_t bytes, bool split, bool numbers = false, bool reads = false, bool memory = false)
    {
        std::array<bool, 256> is_word{};
        for (std::size_t c = 0; c < is_word.size(); ++c)
            is_word[c] = is_word_byte(static_cast<std::uint8_t>(c), !split);
        mixing_ = std::make_unique<Mixing>(bytes, mixing_detail::table_bits(bytes, scale_), is_word, split, numbers, reads);
        if (reads)
            code_ = std::make_unique<mixing_detail::ShapedCode>();
        if (memory) {
            memory_ = std::make_unique<TokenMemory>();
            mixing_->bytes_coder.add_memory();
        }
    }
    // From here on, before the first token: both coders ask the list `words` (word_list.hpp) about words that come for the first time.
    void ask_word_list(const word_list::List& words)
    {
        unseen_.set_up(words);
        if (mixing_ != nullptr)
            mixing_->bytes_coder.ask_word_list(words);
    }
    // From here on, before the first token: the renamed repeat votes too (kRenamed).
    void follow_renamed() { renamed_ = true; }
    // Has the table (word_table::table()) take part as a third coder
    // (kTableVersion), after add_bytes_coder; it is asked for once the other
    // tables are made, so that it can be read meanwhile on a thread of its
    // own. Packing with `plain`, the code without the table is written there
    // too, block by block, as this coder makes it.
    void add_table(std::vector<std::uint8_t>* plain = nullptr)
    {
        table_ = true;
        plain_out_ = plain;
    }
    // Packing tells `progress` how many of the tokens are done.
    void tell(const Progress& progress) { progress_ = progress; }
    // What the last text packed would take by the word coder alone, about.
    std::uint64_t bytes_alone() const { return mixing_ != nullptr ? static_cast<std::uint64_t>(mixing_->alone >> 19) : 0; }

    // Packs `t`, whose types have the classes `of_type`, to `out`. The first
    // `primed` tokens are the primer: learnt from, but not written.
    void encode(const Tokens& t, const std::array<std::vector<int>, 2>& of_type, std::vector<std::uint8_t>& out, std::size_t primed = 0)
    {
        BitEncoder encoder(out);
        encoder_ = &encoder;
        out_ = &out;
        run(&t, &of_type, primed, {});
        if (mixing_ == nullptr)
            encoder.finish();
    }
    // Unpacks `in` to `output`, which it must fill exactly; throws Damaged
    // otherwise. With `primer`, whose types have the classes `of_type`, its
    // tokens, counted in the constructor's `pairs`, come first.
    void decode(std::span<const std::uint8_t> in, std::span<std::uint8_t> output, const Tokens* primer = nullptr,
                const std::array<std::vector<int>, 2>* of_type = nullptr)
    {
        BitDecoder decoder(mixing_ != nullptr ? std::span<const std::uint8_t>{} : in);
        decoder_ = &decoder;
        if (mixing_ != nullptr)
            mixing_->in = in;
        run(primer, of_type, primer != nullptr ? primer->type.size() : 0, output);
    }

    // The contexts from `at` on that the shape of the code gives, before a word or (`after` a word, as a sign) before what stands between words.
    template <class Contexts> void shapes(Contexts& c, std::size_t at, std::uint64_t after, std::uint64_t word) const
    {
        const mixing_detail::CodeShape& s = code_->shape;
        if (!code_->in_code()) {
            for (std::size_t k = 0; k < kShapes; ++k)
                c[at + k] = 80 + k;
            return;
        }
        const std::uint64_t here = hash(after, s.blanks());
        c[at] = hash(70, s.last(0), here);
        c[at + 1] = hash(71, s.last(1), here);
        c[at + 2] = hash(72, s.last(2), here);
        c[at + 3] = hash(73, s.statement(), here);
        c[at + 4] = hash(74, hash(s.statement(), s.statement_before()), here);
        c[at + 5] = hash(75, hash(s.block(), s.indent(), s.last(0)), here);
        c[at + 6] = hash(76, s.last(3), here);
        c[at + 7] = hash(77, hash(s.last(1), word), here);
    }

    // The sizes of the tables: per context of each model the binary logarithm
    // of its buckets, and the binary logarithms of the other tables, from the
    // number of tokens, the scale and the version's parts.
    struct Sizes {
        int bits = 0;  // of the number of tokens
        std::vector<int> words, separators, spelling, cases, breaks;
        int spelled = 0, last = 0, match = 0, followed = 0;
        std::size_t history = 0;  // tokens kept to look back at
    };
    static Sizes sizes(std::size_t tokens, int scale, bool second, bool structure, bool reads = false)
    {
        Sizes z;
        const int bits = width(static_cast<std::uint32_t>(std::min<std::size_t>(tokens, std::size_t{1} << 30)));
        z.bits = bits;
        const int s = scale;
        const int high = std::min(18 + s, std::max(10, bits - 3)), low = std::min(16 + s, std::max(8, bits - 5));
        const int small = std::min(14 + s, std::max(8, bits - 6));
        z.words = {low, high, high, high, low, high, low, high, high, high, high, high, high, high, high, high};
        // Separators are few and repeat more: a quarter of the buckets costs
        // them 0.1 to 0.3% and saves about 190 MB on a text of 10 MB.
        const int sh = high - 2, sl = low - 2;
        z.separators = {sl, sh, sl, sh, sh, sh, sh, sh, sh, sh, sh, sh, sh, sh};
        // The fourth version has six contexts more of the text's structure.
        if (structure) {
            const std::size_t more = kFine ? (reads ? 14 + kShapes : 14) : 6;  // and kMixedVersion eight more of the tokens before, and where it reads the shape of code, those of it
            z.words.insert(z.words.end(), more, high);
            z.separators.insert(z.separators.end(), more, sh);
        }
        // The second spelling has five contexts more and four times the buckets.
        z.spelling.assign(second ? 15 : 10, second ? std::min(18 + s, small + 2) : small);
        z.cases.assign(7, small);
        z.breaks.assign(6, 10);
        z.spelled = std::min(20 + s, std::max(12, bits - 2));
        z.last = std::min(17 + s, std::max(8, bits - 4));
        // Room for every token, and a margin, where the limit allows: then no look back is ever refused.
        z.history = std::size_t{1} << std::min<std::size_t>(static_cast<std::size_t>(static_cast<int>(kHistoryBits) + s),
                                                             static_cast<std::size_t>(std::bit_width(tokens + 64)));
        z.match = std::min(22 + s, std::max(12, bits));
        z.followed = std::min(20 + s, std::max(10, bits - 1));
        return z;
    }

    // About the bytes the tables of a code of `tokens` tokens take, at
    // `scale`, for `version`: what grows with the scale; the vocabulary, a
    // few bytes for each byte of the text, is not counted.
    static std::size_t table_bytes(std::size_t tokens, int scale, std::uint8_t version)
    {
        const bool second = version >= kSecondVersion, network = version >= kThirdVersion, structure = version >= kFourthVersion;
        const bool reads = version == kReadVersion || version == kReadTableVersion || version == kMemoryVersion || version == kMemoryTableVersion;
        const Sizes z = sizes(tokens, scale, second, structure, reads);
        std::size_t bytes = 0;
        // Buckets of 64 bytes; per model a refining table of 65,536 contexts
        // of 33 values, and others far smaller.
        const auto model = [&](const std::vector<int>& bits) {
            for (const int b : bits)
                bytes += std::size_t{64} << b;
            if constexpr (kFine)
                bytes += FinePredictor::bytes(2 * kSelectors);
            else
                bytes += std::size_t{65536} * 33 * sizeof(std::uint16_t) + (std::size_t{1} << 18);
        };
        model(z.words);
        model(z.separators);
        if (reads)
            bytes += mixing_detail::ShapedCode::kBytes;
        model(z.spelling);
        model(z.spelling);
        model(z.cases);
        model(z.breaks);
        if (network)
            bytes += 2 * Network::bytes(z.bits, scale, structure ? Network::kInputs : 16);
        if (version >= kWordModelVersion)
            bytes += 2 * Recall::bytes(4096) + RenamedRepeat::bytes(z.match);
        if (second)
            bytes += 2 * (std::size_t{1} << z.spelled) * sizeof(std::uint32_t);
        bytes += (std::size_t{48} << z.last) * sizeof(std::uint32_t);
        bytes += z.history * sizeof(std::uint32_t);
        bytes += (std::size_t{1} << z.match) * sizeof(std::uint32_t);
        bytes += (4 * (std::size_t{1} << z.followed) + (std::size_t{1} << (z.followed - 2))) * sizeof(std::uint32_t);
        return bytes;
    }

private:
    // The word coder beside the coder of the tokens' bytes (text_mixing.hpp).
    struct Mixing {
        Mixing(std::size_t size, int bits, const std::array<bool, 256>& is_word, bool split, bool numbers, bool reads)
            : bytes_coder(size, bits, is_word, split, bytes, numbers, reads)
        {
        }

        mixing_detail::Port words, bytes;  // of the decisions of the two coders
        mixing_detail::Choice choice;
        mixing_detail::BytesCoder bytes_coder;
        std::size_t class_before = 0;
        // Unpacking: what is left of the code, the stack of the block, the
        // bytes of text in it so far, and by kind and text the types that came,
        // as kept (kNoType: of the rare class).
        std::span<const std::uint8_t> in;
        mixing_detail::Stack stack;
        std::size_t block_bytes = mixing_detail::kBlockBytes;
        std::array<std::unordered_map<std::string, std::uint32_t>, 2> types;
        // Packing: the types that came, the block that is being coded, and the
        // cost of the word coder alone, in bits with 16 fractional bits.
        std::array<std::vector<bool>, 2> came;
        struct Block {
            std::size_t from = 0, to = 0;  // tokens
            std::vector<mixing_detail::Decision> words, bytes;
            // Per token: where the decisions of each coder end, and those of a
            // word on the line break before it; the costs; Choice's `matched`.
            std::vector<std::size_t> words_end, break_end, bytes_end;
            std::vector<std::int64_t> words_cost, bytes_cost;
            std::vector<std::uint8_t> matched;
            // With the table: per token what the voice says of it (a
            // separator has nothing to say), and the decisions of the voice:
            // for a word, those of each way that can write it, then those of
            // its case form and class.
            struct Spoken {
                std::array<std::uint32_t, 4> way_from{};
                std::uint32_t tail = 0, to = 0, p0 = 0, p1 = 0;
                std::int64_t cost = 0;
                std::uint16_t context = 0;
                bool can = false;
            };
            std::vector<Spoken> spoken;
            std::vector<mixing_detail::Decision> voice;
        } block;
        std::int64_t alone = 0;
        std::unique_ptr<word_table::Voice> voice;  // with the table, and its choice against the two coders
        word_table::Choice table_choice;
        std::future<void> bytes_coded;  // last, so that its thread ends first
    };

    // Packing: starts the block of tokens from `from` on, up to `upto`: the
    // coder of the bytes takes it on a thread of its own.
    void start_block(const Tokens& t, const std::array<std::vector<int>, 2>& classes, std::size_t from, std::size_t upto)
    {
        Mixing& m = *mixing_;
        typename Mixing::Block& b = m.block;
        b.from = b.to = from;
        for (std::size_t size = 0; b.to < upto && size < mixing_detail::kBlockBytes; ++b.to)
            size += t.types[b.to & 1].text[t.type[b.to]].size();
        b.words.clear();
        b.bytes.clear();
        b.words_end.clear();
        b.break_end.clear();
        b.bytes_end.clear();
        b.words_cost.clear();
        b.bytes_cost.clear();
        b.matched.clear();
        b.spoken.clear();
        b.voice.clear();
        m.words.given();
        m.words.keep(&b.words);
        m.bytes.given();
        m.bytes.keep(&b.bytes);
        m.bytes_coded = std::async(std::launch::async, [&m, &b, &t, &classes] {
            std::string bytes;
            for (std::size_t i = b.from; i < b.to; ++i) {
                const std::size_t word = i & 1;
                const std::uint32_t type = t.type[i];
                b.matched.push_back(static_cast<std::uint8_t>(m.bytes_coder.matched(word != 0)));
                bytes = t.types[word].text[type];
                if (word != 0)
                    put_form(bytes, t.form[i]);
                m.bytes_coder.code(word != 0, bytes, false);
                const auto cls = static_cast<std::uint32_t>(classes[word][type]);
                if (!m.came[word][type]) {
                    m.came[word][type] = true;
                    m.bytes_coder.code_class(word != 0, cls);
                }
                m.bytes_coder.follow(cls);
                b.bytes_cost.push_back(m.bytes.cost());
                b.bytes_end.push_back(b.bytes.size());
            }
        });
    }
    // Packing: ends the block, and with `write` writes its code: a varint of
    // the bytes of its stack, and the stack. With the table, the code without
    // it goes to plain_out_ too, where it is asked for: FLZ's two coders and
    // their choice are the same with and without the table.
    void end_block(const Tokens& t, const std::array<std::vector<int>, 2>& classes, bool write)
    {
        Mixing& m = *mixing_;
        typename Mixing::Block& b = m.block;
        m.bytes_coded.get();
        const std::size_t count = b.to - b.from;
        const bool table = m.voice != nullptr;
        std::vector<std::uint32_t> before(count), after(count), table_prior, table_after;
        if (table) {
            table_prior.assign(count, 0);
            table_after.assign(count, 0);
        }
        for (std::size_t q = 0; q < count; ++q) {
            const std::size_t i = b.from + q;
            before[q] = m.choice.before(m.class_before, i & 1, b.matched[q]);
            after[q] = m.choice.after(b.words_cost[q], b.bytes_cost[q]);
            m.class_before = static_cast<std::size_t>(classes[i & 1][t.type[i]]);
            // The choice of the voice for a word: its prior, and its weight
            // learns from the chance it has once the word is known.
            if (table && (i & 1) != 0) {
                const typename Mixing::Block::Spoken& sp = b.spoken[q];
                table_prior[q] = m.table_choice.prior(sp.context, before[q] > 32768);
                table_after[q] = m.table_choice.posterior(sp.can ? sp.cost : word_table::kNever, before[q], b.words_cost[q], b.bytes_cost[q]);
            }
        }
        if (!write)
            return;
        mixing_detail::Stack stack, plain;
        std::vector<std::uint8_t>* const plain_out = table ? plain_out_ : nullptr;
        const auto push = [](mixing_detail::Stack& s, const std::vector<mixing_detail::Decision>& d, std::size_t from, std::size_t to) {
            for (std::size_t k = to; k-- > from;)
                s.push(static_cast<int>(d[k] & 1), d[k] >> 1);
        };
        for (std::size_t q = count; q-- > 0;) {
            const std::size_t words_from = q == 0 ? 0 : b.break_end[q - 1], bytes_from = q == 0 ? 0 : b.bytes_end[q - 1];
            if (plain_out != nullptr) {
                push(plain, b.words, b.words_end[q], b.break_end[q]);
                const int by_words = plain.pop(after[q]);
                if (by_words != 0)
                    push(plain, b.words, words_from, b.words_end[q]);
                else
                    push(plain, b.bytes, bytes_from, b.bytes_end[q]);
                plain.push(by_words, before[q]);
            }
            push(stack, b.words, b.words_end[q], b.break_end[q]);
            // With the table, a word is the voice's or FLZ's: the choice is
            // taken off the stack with its chance once the word is known
            // (none where the voice cannot write it), and put back with its prior.
            const bool spoken = table && ((b.from + q) & 1) != 0;
            int by_voice = 0;
            if (spoken && b.spoken[q].can)
                by_voice = stack.pop(table_after[q]);
            if (by_voice != 0) {
                const typename Mixing::Block::Spoken& sp = b.spoken[q];
                std::size_t way = 2;
                if (sp.p0 == 65536 || (sp.p0 != 0 && stack.pop(sp.p0) != 0))
                    way = 0;
                else if (sp.p1 == 65536 || (sp.p1 != 0 && stack.pop(sp.p1) != 0))
                    way = 1;
                push(stack, b.voice, sp.tail, sp.to);
                push(stack, b.voice, sp.way_from[way], sp.way_from[way + 1]);
            } else {
                const int by_words = stack.pop(after[q]);
                if (by_words != 0)
                    push(stack, b.words, words_from, b.words_end[q]);
                else
                    push(stack, b.bytes, bytes_from, b.bytes_end[q]);
                stack.push(by_words, before[q]);
            }
            if (spoken)
                stack.push(by_voice, table_prior[q]);
        }
        write_varint(*out_, stack.bytes());
        stack.write(*out_);
        if (plain_out != nullptr) {
            write_varint(*plain_out, plain.bytes());
            plain.write(*plain_out);
        }
    }
    // Unpacking: the stack of the next block.
    void read_block()
    {
        Mixing& m = *mixing_;
        std::size_t at = 0;
        std::uint64_t size = 0;
        if (!read_varint(m.in, at, size) || size < 8 || size % 4 != 0 || size > m.in.size() - at)
            throw Damaged{};
        m.stack = mixing_detail::Stack(m.in.subspan(at, static_cast<std::size_t>(size)));
        m.in = m.in.subspan(at + static_cast<std::size_t>(size));
        m.block_bytes = 0;
    }

    void set_up()
    {
        const Sizes z = sizes(tokens_, scale_, second_, structure_, code_ != nullptr);
        const int bits = z.bits;
        const int s = scale_;
        const std::vector<int>& wb = z.words;
        const std::vector<int>& sb = z.separators;
        const std::span<const int> spelling(z.spelling);
        const std::vector<int>& case_bits = z.cases;
        const std::vector<int>& break_bits = z.breaks;
        const std::array<std::size_t, 3> first_three{1, 2, 3};
        const std::array<std::size_t, 1> pair_only{1};
        tokens_model_[1].set_up(wb, true, 2 * kSelectors, first_three, recall_[1], renamed_);
        tokens_model_[0].set_up(sb, true, 2 * kSelectors, pair_only, recall_[0], renamed_);
        spelling_model_[1].set_up(spelling, false, second_ ? 2 * kSelectors : kSelectors, first_three);
        spelling_model_[0].set_up(spelling, false, second_ ? 2 * kSelectors : kSelectors, first_three);
        if (network_)
            for (std::size_t k = 0; k < 2; ++k)
                networks_[k].set_up(bits, s, 1234 + k, structure_ ? Network::kInputs : 16);
        for (std::size_t k = 0; k < 2; ++k)
            if (recall_[k])
                recalls_[k].set_up(kept_[k].tree);
        if (second_) {
            spelled_bits_ = z.spelled;
            for (std::size_t k = 0; k < 2; ++k) {
                spelled_[k].assign(1, 0);
                spelled_at_[k].assign(std::size_t{1} << spelled_bits_, 0);
                spelled_trust_[k].fill(40000);
            }
        }
        case_model_.set_up(case_bits, false, 8, first_three);
        break_model_.set_up(break_bits, false, 8, first_three);
        last_bits_ = z.last;
        last_.allocate(std::size_t{48} << last_bits_);
        history_mask_ = z.history - 1;
        identity_.assign(history_mask_ + 1, 0);
        match_bits_ = z.match;
        match_table_.assign(std::size_t{1} << match_bits_, 0);
        if (renamed_) {
            renamed_repeat_.set_up(match_bits_);
            for (auto& kind : renamed_trust_)
                for (auto& part : kind)
                    part.fill(32768);
        }
        followed_bits_ = z.followed;
        for (std::size_t k = 0; k < followed_.size(); ++k)
            followed_[k].assign(std::size_t{1} << (k == 2 ? followed_bits_ - 2 : followed_bits_), 0);
        for (auto& kind : match_trust_)
            for (auto& part : kind)
                part.fill(40000);
        for (Kept& k : kept_)
            k.members.assign(k.tree.count, {});
    }

    // One decision of `model`: coded when packing, read when unpacking.
    int decide(Decider& model, std::uint64_t key, std::size_t slot, std::size_t index, std::size_t s1, std::size_t s2, int match, std::uint64_t token, int repeat, int bit,
               int network = 0, std::pair<int, int> recall = {}, int renamed = 0)
    {
        int p = model.predict(key, slot, index, s1, s2, match, token, repeat, network, recall, renamed);
        const int own = p;
        if (memory_ask_ != kNoMemory)
            p = memory_->ask(p, memory_ask_, memory_set_);
        chance_ = p;
        if (mixing_ != nullptr)
            bit = mixing_->words.code(bit, p);
        else if (encoder_ != nullptr)
            encoder_->encode(bit, p);
        else
            bit = decoder_->decode(p);
        model.update(bit);
        if (memory_ask_ != kNoMemory) {
            memory_->learn(bit);
            // What the memory saved, as both sides count it: the coder's own chance against the one coded.
            const mixing_detail::Costs& costs = mixing_detail::Costs::get();
            memory_saved_ += costs.of(static_cast<std::uint32_t>(bit != 0 ? own : 65536 - own)) - costs.of(static_cast<std::uint32_t>(bit != 0 ? p : 65536 - p));
        }
        return bit;
    }

    // Spells `s` (packing) or reads its spelling into `s` (unpacking): bytes
    // until `end`, which no token of the kind holds, or until kMaxToken.
    //
    // The second spelling adds contexts (the letters so far with the class,
    // the last five and six letters, the token before with the last letter,
    // the place with the last two letters) and a match: the byte that
    // followed the same last three letters in an earlier spelling of the
    // kind, followed on while it holds and trusted by how long it has.
    //
    // Where the code asks the list of words, its two votes are mixed too, and
    // how much it has to say chooses among the first weights.
    void spell(Decider& model, std::string& s, std::uint64_t own_class, std::uint64_t class_before, std::uint64_t token_before, std::uint8_t end)
    {
        const std::size_t kind = end == 0 ? 1 : 0;
        std::uint64_t c1 = 0, c2 = 0, c3 = 0, c4 = 0, c5 = 0, c6 = 0, all = 0;
        std::size_t match_at = 0, match_length = 0;
        const bool asks = kind == 1 && unseen_.is_set_up();
        if (asks)
            unseen_.begin(new_word_, 0);
        if (!packing_)
            s.clear();
        for (std::size_t at = 0; at < kMaxToken; ++at) {
            auto& c = model.context;
            c[0] = hash(7, std::min<std::size_t>(at, 3));
            c[1] = hash(1, c1);
            c[2] = hash(2, c1, c2);
            c[3] = hash(3, c1 | c2 << 8, c3);
            c[4] = hash(4, c1 | c2 << 8, c3 | c4 << 8);
            c[5] = hash(5, all);
            c[6] = hash(6, own_class, c1);
            c[7] = hash(8, own_class, c1 | c2 << 8);
            c[8] = hash(9, own_class, std::min<std::size_t>(at, 15));
            c[9] = hash(10, class_before, c1);
            int predicted = -1;
            std::uint32_t* latest = nullptr;
            if (second_) {
                c[10] = hash(30, all, own_class);
                c[11] = hash(31, c1 | c2 << 8 | c3 << 16, c4 | c5 << 8);
                c[12] = hash(32, c1 | c2 << 8 | c3 << 16, c4 | c5 << 8 | c6 << 16);
                c[13] = hash(33, token_before, c1);
                c[14] = hash(34, std::min<std::size_t>(at, 15), c1, c2);
                latest = &spelled_at_[kind][static_cast<std::size_t>(mix(hash(35, c1 | c2 << 8 | c3 << 16, std::min<std::size_t>(at, 3))) >> (64 - spelled_bits_))];
                if (match_at == 0 && *latest != 0) {
                    match_at = *latest;
                    match_length = 0;
                }
                if (match_at != 0 && match_at < spelled_[kind].size())
                    predicted = spelled_[kind][match_at];
            }
            model.begin();
            if (asks)
                unseen_.next(end);
            bool agree = predicted >= 0;
            const std::uint8_t byte = packing_ ? (at < s.size() ? static_cast<std::uint8_t>(s[at]) : end) : std::uint8_t{0};
            std::uint32_t value = 1, low = 1;
            std::uint64_t low_key = 0;
            const std::size_t by_place = std::min<std::size_t>(at, 7) * 8;
            const std::size_t held = std::min<std::size_t>(match_length, 15);
            for (int k = 7; k >= 0; --k) {  // the high half of the byte, then the low half under the high one
                if (k == 3) {
                    low_key = hash(22, value);
                    low = 1;
                }
                const auto step = static_cast<std::size_t>(7 - k);
                const int expected = agree ? (predicted >> k) & 1 : -1;
                int vote = 0;
                std::size_t s2 = by_place + step;
                std::uint16_t* trust = nullptr;
                if (expected >= 0) {
                    trust = &spelled_trust_[kind][held * 2 + (k >= 4 ? 1 : 0)];
                    vote = kStretch12[static_cast<std::size_t>(*trust >> 4)];
                    if (expected == 0)
                        vote = -vote;
                    s2 += held > 2 ? 128 : 64;
                }
                const word_list::Unseen::Votes listed = unseen_.asked() ? unseen_.votes(value, k) : word_list::Unseen::Votes{};
                const int bit = decide(model, k >= 4 ? hash(21, 0) : low_key, k >= 4 ? value : low, 0, step + (listed.level + 1) / 2 * 8, s2, vote, 0, listed.learned,
                                       (byte >> k) & 1, listed.counted);
                if (unseen_.asked())
                    unseen_.learn(bit, chance_);
                if (trust != nullptr) {
                    *trust = static_cast<std::uint16_t>(*trust + (((expected == bit ? 65535 : 0) - *trust) >> 6));
                    if (expected != bit)
                        agree = false;
                }
                value = value * 2 + static_cast<std::uint32_t>(bit);
                low = low * 2 + static_cast<std::uint32_t>(bit);
            }
            const auto got = static_cast<std::uint8_t>(value);
            if (second_) {
                if (predicted >= 0 && predicted == got) {
                    ++match_at;
                    ++match_length;
                } else {
                    match_at = 0;
                    match_length = 0;
                }
                *latest = static_cast<std::uint32_t>(spelled_[kind].size());
                spelled_[kind].push_back(got);
            }
            if (got == end) {
                if (asks) {
                    const int came = unseen_.strike() ? 65535 : 0, chance = static_cast<int>(new_word_);
                    new_word_ = static_cast<std::uint32_t>(std::clamp(chance + ((came - chance) >> 7), 1024, 62000));
                }
                return;
            }
            if (asks)
                unseen_.follow(got);
            if (!packing_)
                s.push_back(static_cast<char>(got));
            c6 = c5;
            c5 = c4;
            c4 = c3;
            c3 = c2;
            c2 = c1;
            c1 = std::uint64_t{got} + 1;
            all = hash(all, std::uint64_t{got} + 1);
        }
    }

    // The identity of the token `back` tokens before token `i`, as contexts
    // take it: its type, or one value for all rare tokens of its kind; 0
    // before the start.
    std::uint64_t before(std::size_t i, std::size_t back) const
    {
        if (back > i)
            return 0;
        const std::uint32_t t = identity_[(i - back) & history_mask_];
        return t >= kRareBase ? (((i - back) & 1) != 0 ? 0x7ffffff1u : 0x7ffffff2u) : t;
    }

    void run(const Tokens* t, const std::array<std::vector<int>, 2>* classes, std::size_t primed, std::span<std::uint8_t> output)
    {
        set_up();
        if (table_)
            mixing_->voice = std::make_unique<word_table::Voice>(word_table::table());
        // The primer is packed by both ends, to nowhere.
        BitEncoder* const encoder = encoder_;
        std::vector<std::uint8_t> nowhere;
        BitEncoder silent(nowhere);
        if (primed > 0)
            encoder_ = &silent;
        const bool unpacking = encoder == nullptr;
        packing_ = !unpacking || primed > 0;
        std::array<std::vector<std::uint32_t>, 2> known;  // packing: by type of `t`, the type as kept, once it came
        if (packing_)
            for (std::size_t k = 0; k < 2; ++k)
                known[k].assign(t->types[k].text.size(), kNoType);
        if (mixing_ != nullptr && !unpacking)
            for (std::size_t k = 0; k < 2; ++k)
                mixing_->came[k].assign(t->types[k].text.size(), false);
        std::string token_bytes;  // of a token for the coder of the bytes
        const std::size_t window = history_mask_ + 1;
        std::size_t match_at = 0, match_length = 0;
        std::size_t line_before = 0, line = 0;  // where the line before and this line start, in tokens
        std::uint64_t first_word = 0;  // of the line, plus one
        std::int64_t column = 0, last_width = 72;
        std::array<std::int64_t, 16> widths;
        widths.fill(72);
        std::size_t width_at = 0;
        std::array<std::uint16_t, 8> class_ring{};  // the classes, case forms and lengths of the last tokens
        std::array<std::uint8_t, 8> form_ring{}, size_ring{};
        std::string spelled, pending;
        bool pending_soft = false;
        std::size_t written = 0;
        std::uint64_t rare_tokens = 0;
        const ClassTree& word_tree = kept_[1].tree;

        // The inputs of the network for token `j`, once the tokens before it are known.
        const auto prepare_network = [&](std::size_t j) {
            const auto c = [&](std::size_t back) { return back <= j ? std::uint64_t{class_ring[(j - back) & 7]} : std::uint64_t{0x3fff}; };
            const auto b = [&](std::size_t back) { return before(j, back); };
            const int unused = 64 - followed_bits_;
            Network& n = networks_[j & 1];
            if ((j & 1) != 0)  // b(1), b(3): the separators before; b(2), b(4), b(6): the words before
                n.input = {Network::word_class(c(2)), Network::word_class(c(4)), Network::word_class(c(6)), Network::separator_class(c(1)),
                           Network::separator_class(c(3)), Network::token(b(2)), Network::token(b(4) + 5), Network::word_class(c(8)),
                           Network::token(b(1) + 9), Network::token(b(6) + 11), Network::token(hash(b(2), b(4)) + 13), Network::token(hash(b(1), b(2)) + 15),
                           Network::token(hash(b(2), b(4), b(6)) + 17), Network::token(std::uint64_t{followed_[0][static_cast<std::size_t>(mix(b(2)) >> unused)]} + 19),
                           Network::token(std::uint64_t{followed_[1][static_cast<std::size_t>(hash(b(1), b(2)) >> unused)]} + 21),
                           Network::token(hash(b(1), b(2), b(3)) + 23)};
            else  // b(1), b(3), b(5): the words before; b(2), b(4): the separators before
                n.input = {Network::word_class(c(1)), Network::word_class(c(3)), Network::word_class(c(5)), Network::separator_class(c(2)),
                           Network::separator_class(c(4)), Network::token(b(1)), Network::token(b(3) + 5), Network::word_class(c(7)),
                           Network::token(b(2) + 9), Network::token(b(5) + 11), Network::token(hash(b(1), b(3)) + 13), Network::token(hash(b(1), b(2)) + 15),
                           Network::token(hash(b(1), b(3), b(5)) + 17), Network::token(std::uint64_t{followed_[3][static_cast<std::size_t>(mix(b(1)) >> unused)]} + 19),
                           Network::token(std::uint64_t{followed_[4][static_cast<std::size_t>(hash(b(1), b(2)) >> unused)]} + 21),
                           Network::token(hash(b(1), b(2), b(3)) + 23)};
            if (structure_) {
                n.input[16] = Network::token(layout_.markup() + 31);
                n.input[17] = Network::token(layout_.nesting() + 33);
                n.input[18] = Network::token(hash(layout_.markup(), layout_.nesting(), j & 1) + 35);
            }
            n.prepare();
        };
        if (network_ && tokens_ > 0)
            prepare_network(0);

        for (std::size_t i = 0; i < tokens_; ++i) {
            progress_.at(i, tokens_);
            const bool from_text = i < primed || !unpacking;  // the token is known from `t`
            if (i == primed && primed > 0)                    // the text itself starts
                encoder_ = encoder;
            packing_ = from_text;
            const std::size_t word = i & 1;
            Kept& kind = kept_[word];
            const ClassTree& tree = kind.tree;
            Decider& model = tokens_model_[word];
            const auto identity = [&](std::size_t at) { return identity_[at & history_mask_]; };

            // The match: the token that followed the last place where the
            // kMatchTokens tokens before were these.
            if (match_at != 0 && i > 0 && identity(match_at) == identity(i - 1)) {
                ++match_at;
                match_length = std::min<std::size_t>(match_length + 1, 1000);
            } else {
                match_at = 0;
                match_length = 0;
            }
            if (i >= kMatchTokens) {
                const std::uint64_t h = hash(hash(identity(i - 1), identity(i - 2)), hash(identity(i - 3), identity(i - 4)));
                std::uint32_t& entry = match_table_[static_cast<std::size_t>(h >> (64 - match_bits_))];
                if (match_at == 0 && entry != 0 && i - entry + 40 < window) {
                    const std::size_t q = entry;
                    std::size_t same = 0;
                    while (same < 32 && q > same && identity(q - 1 - same) == identity(i - 1 - same))
                        ++same;
                    if (same >= kMatchTokens) {
                        match_at = q;
                        match_length = same;
                    }
                }
                entry = static_cast<std::uint32_t>(i);
            }
            // The renamed repeat: what it guesses, as the match below.
            bool r_agree = false;
            int r_class = -1;
            std::uint32_t r_place = 0, r_code = 0, r_length = 0;
            int r_width = 0;
            if (renamed_) {
                renamed_repeat_.next(i, window, identity);
                if (const std::uint32_t id = renamed_repeat_.guess(identity); id != 0) {
                    if (id >= kRareBase) {
                        r_class = tree.rare;
                    } else {
                        const std::size_t type = (id - 2) >> 1;
                        r_class = kind.of_type[type];
                        r_place = kind.place[type];
                        r_width = width(r_place + 1);
                    }
                    if (r_class >= 0) {
                        r_agree = true;
                        r_code = tree.code[static_cast<std::size_t>(r_class)];
                        r_length = tree.length[static_cast<std::size_t>(r_class)];
                    }
                }
            }
            bool agree = false;  // the token is, so far, the one the match expects
            int expected_class = -1;
            std::uint32_t expected_place = 0, expected_code = 0, expected_length = 0;
            int expected_width = 0;
            if (match_at != 0) {
                const std::uint32_t id = identity(match_at);
                if (id >= kRareBase) {
                    expected_class = tree.rare;
                } else {
                    const std::size_t type = (id - 2) >> 1;
                    expected_class = kind.of_type[type];
                    expected_place = kind.place[type];
                    expected_width = width(expected_place + 1);
                }
                if (expected_class >= 0) {
                    agree = true;
                    expected_code = tree.code[static_cast<std::size_t>(expected_class)];
                    expected_length = tree.length[static_cast<std::size_t>(expected_class)];
                }
            }

            // Contexts.
            const std::uint64_t a1 = before(i, 1), a2 = before(i, 2), a3 = before(i, 3), a4 = before(i, 4), a5 = before(i, 5), a6 = before(i, 6);
            const std::size_t place_in_line = i - line;
            if (first_word == 0 && word == 0 && i > line)
                first_word = a1 + 1;
            const std::uint64_t above = place_in_line < line - line_before && i - line_before < window ? std::uint64_t{identity(line_before + place_in_line)} + 1 : 0;
            const auto class_before = [&](std::size_t back) { return back <= i ? std::uint64_t{class_ring[(i - back) & 7]} : std::uint64_t{0x3fff}; };
            const auto form_before = [&](std::size_t back) { return back <= i ? std::uint64_t{form_ring[(i - back) & 7]} : std::uint64_t{0}; };
            auto& c = model.context;
            std::uint64_t token = 0;
            std::size_t no_match = 0;  // where the sets of weights for decisions without a match start
            const int unused = 64 - followed_bits_;
            if (word != 0) {  // a1: the separator before; a2, a4, a6: the words before
                const std::uint64_t k1 = class_before(2), k2 = class_before(4), k3 = class_before(6), f1 = form_before(2);
                c[0] = 0;
                c[1] = hash(1, a2);
                c[2] = hash(2, a2, a4);
                c[3] = hash(3, a2, a4, a6);
                c[4] = hash(4, a1);
                c[5] = hash(5, a1, a2);
                c[6] = hash(6, k1);
                c[7] = hash(10, a4);
                c[8] = hash(11, k1, k2, k3);
                c[9] = hash(12, hash(a1, a2), a3, a4);
                c[10] = hash(14, above);
                c[11] = hash(15, above, a1, a2);
                c[12] = hash(16, f1, a1, k1);
                c[13] = hash(25, a2, followed_[0][static_cast<std::size_t>(mix(a2) >> unused)]);
                c[14] = hash(26, hash(a1, a2), followed_[1][static_cast<std::size_t>(hash(a1, a2) >> unused)]);
                c[15] = hash(27, a1, followed_[2][static_cast<std::size_t>(mix(a1) >> (unused + 2))]);
                token = a2;
                no_match = kSelectors + (i >= 2 ? word_tree.coarse[static_cast<std::size_t>(k1)] & 31 : 0);
                if (structure_) {
                    const auto col = static_cast<std::size_t>(std::clamp<std::int64_t>(column, 0, 255));
                    c[16] = hash(50, layout_.markup());
                    c[17] = hash(51, layout_.markup(), a2);
                    c[18] = hash(52, layout_.nesting());
                    c[19] = hash(53, layout_.nesting(), a2);
                    c[20] = hash(54, col, layout_.above[col]);
                    c[21] = hash(55, col, a1);
                }
                if constexpr (kFine) {
                    c[22] = hash(60, a1, a3);
                    c[23] = hash(61, a1, a3, a5);
                    c[24] = hash(62, a1, first_word);
                    c[25] = hash(63, a2, a6);
                    c[26] = hash(64, a1, k1, k2);
                    c[27] = hash(65, a1, a4);
                    c[28] = hash(66, a6, k1);
                    c[29] = hash(67, hash(a1, a2, a4), hash(a3, a5), a6);
                    if (code_ != nullptr)
                        shapes(c, 30, 0, a2);
                }
            } else {  // a1, a3, a5: the words before; a2, a4: the separators before
                const std::uint64_t k1 = class_before(1), k2 = class_before(3), f1 = form_before(1);
                const std::uint64_t q1 = i >= 1 ? word_tree.coarse[static_cast<std::size_t>(k1)] : 0, q2 = i >= 3 ? word_tree.coarse[static_cast<std::size_t>(k2)] : 0;
                c[0] = 0;
                c[1] = hash(2, a1, a3);
                c[2] = hash(4, a2);
                c[3] = hash(6, k1, a2);
                c[4] = hash(7, a2, a4);
                c[5] = hash(8, k1, k2);
                c[6] = hash(9, f1, k1);
                c[7] = hash(11, above);
                c[8] = hash(12, above, a1);
                c[9] = hash(13, std::min<std::size_t>(place_in_line, 31), a2);
                c[10] = hash(14, q1, q2, a2);
                c[11] = hash(18, a1, a3, a5);
                c[12] = hash(19, a1, followed_[3][static_cast<std::size_t>(mix(a1) >> unused)]);
                c[13] = hash(20, hash(a1, a2), followed_[4][static_cast<std::size_t>(hash(a1, a2) >> unused)]);
                token = a1;
                no_match = kSelectors + (q1 & 31);
                if (structure_) {
                    const auto col = static_cast<std::size_t>(std::clamp<std::int64_t>(column, 0, 255));
                    c[14] = hash(50, layout_.markup());
                    c[15] = hash(51, layout_.markup(), a1);
                    c[16] = hash(52, layout_.nesting());
                    c[17] = hash(53, layout_.nesting(), a1);
                    c[18] = hash(54, col, layout_.above[col]);
                    c[19] = hash(55, col, a2);
                }
                if constexpr (kFine) {
                    c[20] = hash(60, a1);
                    c[21] = hash(61, a2, a4, a6);
                    c[22] = hash(62, a2, first_word);
                    c[23] = hash(63, a1, a2, a4);
                    c[24] = hash(64, k1, a2, a4);
                    c[25] = hash(65, a2, a3);
                    c[26] = hash(66, k1, k2, a2);
                    c[27] = hash(67, hash(a1, a2, a3), a4);
                    if (code_ != nullptr)
                        shapes(c, 28, code_->shape.word_as_sign() + 1, a1);
                }
            }
            model.begin();
            std::uint64_t last_key = ~std::uint64_t{0};
            std::uint32_t* record = nullptr;

            // What is known of this token before it is coded: all where it is
            // packed, and where the coder of the bytes read it.
            const std::string* given_text = nullptr;
            std::uint32_t given = 0, given_kept = kNoType, given_place = 0;
            int given_class = -1, given_form = 0;
            if (from_text) {
                given = t->type[i];
                given_text = &t->types[word].text[given];
                given_class = (*classes)[word][given];
                given_kept = known[word][given];
                given_form = t->form[i];
            }
            std::uint32_t chance = 0;  // that the word coder codes the token
            int by_words = 1;
            bool by_voice = false;  // with the table: the voice read the word
            int voice_way = 2;      // and the way it took
            if (mixing_ != nullptr) {
                Mixing& m = *mixing_;
                if (!unpacking) {
                    if (i == m.block.to || i == 0) {
                        if (i != 0)
                            end_block(*t, *classes, i > primed);
                        start_block(*t, *classes, i, i < primed ? primed : tokens_);
                    }
                } else {
                    if (i >= primed && m.block_bytes >= mixing_detail::kBlockBytes)
                        read_block();
                    chance = m.choice.before(m.class_before, word, m.bytes_coder.matched(word != 0));
                    if (m.voice != nullptr && word != 0) {
                        m.voice->begin_word();
                        const std::uint32_t prior = m.table_choice.prior(m.voice->context(), chance > 32768);
                        if (!from_text)
                            by_voice = m.stack.pop(prior) != 0;
                    }
                    if (!from_text && !by_voice)
                        by_words = m.stack.pop(chance);
                    if (from_text) {
                        m.words.given();
                    } else if (by_voice) {
                        // The voice reads the word, its case form and, for a
                        // type that comes for the first time, its class; then
                        // both coders learn the token as given.
                        const word_table::Voice::Word w = m.voice->read_word(m.stack);
                        voice_way = w.way;
                        token_bytes = m.voice->spelling(w.id);
                        const auto found = m.types[word].find(token_bytes);
                        const bool first = found == m.types[word].end();
                        given_form = m.voice->read_form(first ? word_table::kNoKey : found->second, first, w.id, m.stack);
                        if (first) {
                            given_class = static_cast<int>(m.voice->read_class(w.id, m.stack, tree.count));
                        } else {
                            given_kept = found->second;
                            given_class = given_kept == kNoType ? tree.rare : kind.of_type[given_kept];
                        }
                        given_text = &token_bytes;
                        m.words.given();
                        packing_ = true;
                    } else if (by_words != 0) {
                        m.words.read(m.stack);
                    } else {
                        m.bytes.read(m.stack);
                        m.bytes_coder.code(word != 0, token_bytes, true);
                        if (word != 0)
                            given_form = take_form(token_bytes);
                        if (const auto found = m.types[word].find(token_bytes); found == m.types[word].end()) {
                            given_class = static_cast<int>(m.bytes_coder.code_class(word != 0, 0));
                            if (static_cast<std::size_t>(given_class) >= tree.count)
                                throw Damaged{};
                        } else {
                            given_kept = found->second;
                            given_class = given_kept == kNoType ? tree.rare : kind.of_type[given_kept];
                        }
                        given_text = &token_bytes;
                        m.words.given();
                        packing_ = true;
                    }
                }
            }
            if (given_kept != kNoType)
                given_place = kind.place[given_kept];

            // One decision of the token: with the vote of the match, with the
            // record of its group, which holds per node when each branch was
            // last taken and how often the node repeats its branch, and with
            // the vote of the network on its decision `vote` (kNoVote: none).
            Network& network = networks_[word];
            Recall* const recall = recall_[word] ? &recalls_[word] : nullptr;
            std::pair<int, int> recalled{};  // the votes of the recall on the next decision
            const auto step = [&](std::uint64_t key, std::size_t slot, std::size_t s1, std::size_t part, int expected, int bit, std::size_t vote, int r_expected) {
                if (key != last_key) {  // the buckets start to come while the record is read
                    last_key = key;
                    model.open(key);
                    const std::uint64_t h = mix(key + word);
                    record = last_.data() + static_cast<std::size_t>(h >> (64 - last_bits_)) * 48;
                    const std::uint32_t check = static_cast<std::uint32_t>(h) | 1;
                    if (record[0] != check) {
                        std::fill(record, record + 48, std::uint32_t{0});
                        record[0] = check;
                    }
                }
                std::uint32_t* times = record + 2 * slot;
                const std::uint32_t t0 = times[0], t1 = times[1];
                const auto now = static_cast<std::uint32_t>(i);
                const std::size_t ago0 = t0 != 0 ? static_cast<std::size_t>(std::min(width(now - t0), 23)) : 24;
                const std::size_t ago1 = t1 != 0 ? static_cast<std::size_t>(std::min(width(now - t1), 23)) : 24;
                int match = 0;
                std::size_t s2 = no_match + part * 32, held = 0;
                if (expected >= 0) {
                    held = std::min<std::size_t>(match_length, 32);
                    match = kStretch12[static_cast<std::size_t>(match_trust_[word][part][held] >> 4)];
                    if (expected == 0)
                        match = -match;
                    s2 = std::min(part * 32 + 1 + std::min<std::size_t>(held, 15) + (expected != 0 ? 16 : 0), kSelectors - 1);
                }
                int repeat = 0, taken_last = -1;
                std::uint32_t& repeats = record[32 + slot];
                if (t0 != t1) {
                    taken_last = t1 > t0;
                    repeat = slot_vote(repeats);
                    if (taken_last == 0)
                        repeat = -repeat;
                }
                const bool voted = network_ && vote != kNoVote;
                int renamed = 0;
                std::size_t r_state = 0;
                if (r_expected >= 0) {
                    r_state = renamed_repeat_.state() + (expected < 0 ? 0 : expected == r_expected ? 1 : 2) * RenamedRepeat::kStates;
                    renamed = kStretch12[static_cast<std::size_t>(renamed_trust_[word][part][r_state] >> 4)];
                    if (r_expected == 0)
                        renamed = -renamed;
                }
                if (memory_ != nullptr && !memory_off_) {
                    memory_ask_ = hash(91, word, part, vote);
                    memory_set_ = word * 3 + part;
                }
                bit = decide(model, key, slot, (ago0 * 32 + ago1) * 4 + part, s1, s2, match, token, repeat, bit, voted ? network.vote(vote) : 0, recalled, renamed);
                memory_ask_ = kNoMemory;
                if (r_expected >= 0) {
                    std::uint16_t& trust = renamed_trust_[word][part][r_state];
                    trust = static_cast<std::uint16_t>(trust + (((r_expected == bit ? 65535 : 0) - trust) >> 6));
                    if (r_expected != bit)
                        r_agree = false;
                }
                if (voted)
                    network.learn(bit);
                if (taken_last >= 0)
                    slot_update(repeats, bit == taken_last);
                times[bit] = now;
                if (expected >= 0) {
                    const bool right = expected == bit;
                    std::uint16_t& trust = match_trust_[word][part][held];
                    trust = static_cast<std::uint16_t>(trust + (((right ? 65535 : 0) - trust) >> 6));
                    if (!right)
                        agree = false;
                }
                return bit;
            };

            // The memory steps, where it is asked: not after a trial in which it saved too little.
            if (memory_ != nullptr && !memory_off_ && i >= primed && i - primed == kMemoryTrial)
                memory_off_ = memory_saved_ < static_cast<std::int64_t>(kMemoryTrial) * kMemoryKeep;
            const bool asks_memory = memory_ != nullptr && !memory_off_;
            if (asks_memory) {
                const auto id = [&](std::size_t back) -> std::uint64_t {  // a rare token counts only by its kind
                    if (back > i)
                        return 2 + back;
                    const std::uint32_t v = identity(i - back);
                    return v >= kRareBase ? (i - back) & 1 : v;
                };
                const auto kind_of = [&](std::size_t back) -> std::uint64_t { return back <= i ? ((i - back) & 1) * 1024 : 0; };
                memory_->begin_token({id(1), id(2), class_before(1) % 1024 + kind_of(1), class_before(2) % 1024 + kind_of(2), word, hash(id(1), id(2))});
            }
            // The class: a path down the tree, four levels to a group.
            if (network_)
                network.forward();
            if (recall != nullptr)
                recall->begin(network.hidden());
            std::size_t node = 0, group_node = 0;
            std::uint32_t depth = 0, in_group = 1;
            while (tree.nodes[node].leaf < 0) {
                if ((depth & 3) == 0) {
                    group_node = node;
                    in_group = 1;
                }
                const int expected = agree && depth < expected_length ? static_cast<int>((expected_code >> (expected_length - 1 - depth)) & 1) : -1;
                if (expected < 0)
                    agree = false;
                const int r_expected = r_agree && depth < r_length ? static_cast<int>((r_code >> (r_length - 1 - depth)) & 1) : -1;
                if (r_expected < 0)
                    r_agree = false;
                int bit = 0;
                if (packing_) {
                    const auto own = static_cast<std::size_t>(given_class);
                    bit = static_cast<int>((tree.code[own] >> (tree.length[own] - 1 - depth)) & 1);
                }
                if (recall != nullptr)
                    recalled = recall->path_votes(tree, node);
                bit = step(hash(11, group_node), in_group, std::min<std::size_t>(depth, 23), 0, expected, bit, node, r_expected);
                if (recall != nullptr)
                    recall->went(static_cast<std::size_t>(tree.nodes[node].child[static_cast<std::size_t>(bit)]));
                in_group = in_group * 2 + static_cast<std::uint32_t>(bit);
                node = static_cast<std::size_t>(tree.nodes[node].child[static_cast<std::size_t>(bit)]);
                ++depth;
            }
            const int own_class = tree.nodes[node].leaf;
            const auto own = static_cast<std::size_t>(own_class);
            if (agree && own_class != expected_class)
                agree = false;
            if (r_agree && own_class != r_class)
                r_agree = false;
            if (recall != nullptr)
                recall->choose(own_class);

            // The place in the class.
            const bool rare = own_class == tree.rare;
            if (network_ && !rare)
                for (std::uint32_t passed = 1; passed <= 4; ++passed)
                    network.prefetch_output(Network::kNodes + static_cast<std::size_t>(hash(41, own, passed) >> 48));
            bool is_new = false;
            std::uint32_t place = 0;
            if (!rare) {
                const auto size = static_cast<std::uint32_t>(kind.members[own].size());
                if (packing_)
                    is_new = given_kept == kNoType;
                if (tree.single[own] || size == 0) {
                    if (!packing_)
                        is_new = size == 0;
                } else {
                    const auto widest = static_cast<std::uint32_t>(width(size));
                    std::uint32_t wide = packing_ ? (is_new ? widest + 1 : static_cast<std::uint32_t>(width(given_place + 1))) : 0;
                    const std::uint64_t first_group = hash(12, own);  // holds the places 0 to 14 whole
                    std::uint32_t passed = 1;
                    for (; passed <= widest; ++passed) {
                        const int expected = agree && expected_class != tree.rare ? static_cast<int>(static_cast<std::uint32_t>(expected_width) > passed) : -1;
                        const int r_expected = r_agree && r_class != tree.rare ? static_cast<int>(static_cast<std::uint32_t>(r_width) > passed) : -1;
                        int bit = packing_ ? static_cast<int>(wide > passed) : 0;
                        const std::size_t vote = Network::kNodes + static_cast<std::size_t>(hash(41, own, passed) >> 48);
                        const auto wider = [&](std::uint32_t p) { return static_cast<int>(static_cast<std::uint32_t>(width(p + 1)) > passed); };
                        if (recall != nullptr)
                            recalled = recall->place_votes(wider);
                        if (passed <= 4)
                            bit = step(first_group, passed, 24 + passed, 1, expected, bit, vote, r_expected);
                        else
                            bit = step(hash(14, own, (passed - 5) / 15), (passed - 5) % 15 + 1, 24 + std::min<std::size_t>(passed, 23), 1, expected, bit, vote, r_expected);
                        if (recall != nullptr)
                            recall->keep(wider, bit);
                        if (bit == 0)
                            break;
                    }
                    wide = passed;
                    if (wide > widest) {
                        is_new = true;
                    } else {
                        if (agree && static_cast<std::uint32_t>(expected_width) != wide)
                            agree = false;
                        if (r_agree && static_cast<std::uint32_t>(r_width) != wide)
                            r_agree = false;
                        std::uint32_t value = 1, group_value = 1;
                        in_group = 1;
                        for (int j = static_cast<int>(wide) - 2; j >= 0; --j) {
                            if (((wide - 2 - static_cast<std::uint32_t>(j)) & 3) == 0) {
                                group_value = value;
                                in_group = 1;
                            }
                            const int expected = agree ? static_cast<int>(((expected_place + 1) >> j) & 1) : -1;
                            const int r_expected = r_agree ? static_cast<int>(((r_place + 1) >> j) & 1) : -1;
                            int bit = packing_ ? static_cast<int>(((given_place + 1) >> j) & 1) : 0;
                            const auto under = static_cast<std::size_t>(j);
                            const std::size_t vote = Network::kNodes + static_cast<std::size_t>(hash(42, own, wide, value) >> 48);
                            const auto place_bit = [&](std::uint32_t p) { return static_cast<int>(((p + 1) >> j) & 1); };
                            if (recall != nullptr)
                                recalled = recall->place_votes(place_bit);
                            if (wide <= 4)  // slots 5 | 6 to 8 | 9 to 15 of the first group
                                bit = step(first_group, wide == 2 ? 5 : wide == 3 ? 5 + value : 8 + value, 48 + under, 2, expected, bit, vote, r_expected);
                            else
                                bit = step(hash(13, own, std::uint64_t{wide} << 32 | group_value), in_group, 48 + std::min<std::size_t>(under, 23), 2, expected, bit, vote, r_expected);
                            if (recall != nullptr)
                                recall->keep(place_bit, bit);
                            in_group = in_group * 2 + static_cast<std::uint32_t>(bit);
                            value = value * 2 + static_cast<std::uint32_t>(bit);
                        }
                        place = value - 1;
                        if (place >= size)
                            throw Damaged{};
                    }
                }
            }

            if (network_)
                network.finish();

            // The type and its text.
            const std::string* text = nullptr;
            std::uint32_t id = 0;
            std::uint8_t flags = 0;
            if (rare || is_new) {
                if (packing_)
                    spelled = *given_text;
                spell(spelling_model_[word], spelled, own, word != 0 ? class_before(2) : class_before(1), word != 0 ? a2 : a1, word != 0 ? std::uint8_t{0} : std::uint8_t{'A'});
                text = &spelled;
                if (word != 0)
                    flags = takes_case(spelled) ? kTakesCase : 0;
                else if (spelled.find('\n') != std::string::npos)
                    flags = kHasLineBreak;
                else if (soft_breaks_ && !spelled.empty() && spelled.back() == ' ' && (spelled.size() == 1 || spelled[spelled.size() - 2] != ' ') &&
                         spelled.find('\r') == std::string::npos)
                    flags = kMayBeBreak;
            }
            if (!rare) {
                if (is_new) {
                    id = static_cast<std::uint32_t>(kind.text.size());
                    if (id >= (kRareBase - 4) / 2)
                        throw Damaged{};
                    kind.text.push_back(spelled);
                    kind.of_type.push_back(own_class);
                    kind.place.push_back(static_cast<std::uint32_t>(kind.members[own].size()));
                    kind.members[own].push_back(id);
                    kind.flags.push_back(flags);
                    if (from_text)
                        known[word][given] = id;
                } else {
                    id = packing_ ? given_kept : kind.members[own][place];
                    text = &kind.text[id];
                    flags = kind.flags[id];
                }
            }

            // The case form of a word.
            int form = 0;
            if (word != 0 && (flags & kTakesCase) != 0) {
                auto& cc = case_model_.context;
                const std::uint64_t f1 = form_before(2), me = rare ? 0x7ffffff1u : std::uint64_t{id} * 2 + 3;
                cc[0] = 0;
                cc[1] = hash(1, me);
                cc[2] = hash(2, me, a1);
                cc[3] = hash(3, a1);
                cc[4] = hash(4, a1, f1);
                cc[5] = hash(5, own, a1);
                cc[6] = hash(6, a1, a2);
                case_model_.begin();
                form = given_form;
                if (decide(case_model_, hash(30, 0), 1, 0, 0, 0, 0, 0, 0, form != 0) != 0)
                    form = 1 + decide(case_model_, hash(30, 0), 2, 0, 1, 1, 0, 0, 0, form == 2);
            }

            // Beside the coder of the bytes: it learns the token where the word
            // coder read it, and what both paid gives back the choice. The
            // voice knows the token's type by its number, if it has one.
            if (mixing_ != nullptr) {
                Mixing& m = *mixing_;
                const std::uint32_t key = rare ? word_table::kNoKey : id;
                if (!unpacking) {
                    m.block.words_cost.push_back(m.words.cost());
                    m.block.words_end.push_back(m.block.words.size());
                    m.alone += m.block.words_cost.back();
                    // With the table: what the voice says of the token, and its decisions for end_block.
                    if (m.voice != nullptr) {
                        typename Mixing::Block::Spoken sp;
                        if (word != 0) {
                            m.voice->begin_word();
                            sp.context = static_cast<std::uint16_t>(m.voice->context());
                            const word_table::Said said = m.voice->write(key, *text, form, own, tree.count, m.block.voice, sp.way_from, sp.tail);
                            sp.to = static_cast<std::uint32_t>(m.block.voice.size());
                            sp.can = said.can;
                            sp.cost = said.cost;
                            sp.p0 = said.p0;
                            sp.p1 = said.p1;
                            m.voice->end_word(key, *text, form, own);
                        } else {
                            m.voice->separator(key, *text);
                        }
                        m.block.spoken.push_back(sp);
                    }
                } else {
                    const bool first_time = rare ? m.types[word].emplace(*text, kNoType).second : is_new && (m.types[word].emplace(*text, id), true);
                    if (by_words != 0) {
                        token_bytes = *text;
                        if (word != 0)
                            put_form(token_bytes, form);
                        m.bytes.given();
                        m.bytes_coder.code(word != 0, token_bytes, false);
                        if (first_time)
                            m.bytes_coder.code_class(word != 0, static_cast<std::uint32_t>(own_class));
                    }
                    m.bytes_coder.follow(static_cast<std::uint32_t>(own_class));
                    m.class_before = own;
                    const std::int64_t words_cost = m.words.cost(), bytes_cost = m.bytes.cost();
                    const std::uint32_t back = m.choice.after(words_cost, bytes_cost);
                    // With the table: the chance of the voice once the word is known, and its weight learns.
                    word_table::Said said;
                    std::uint32_t table_after = 0;
                    if (m.voice != nullptr && word != 0) {
                        said = m.voice->said(key, *text, form, own, tree.count);
                        table_after = m.table_choice.posterior(said.can ? said.cost : word_table::kNever, chance, words_cost, bytes_cost);
                    }
                    if (!from_text) {
                        if (by_voice) {
                            // the way goes back with the chances it has once the word is known
                            if (voice_way != 0 && said.p1 != 65536 && said.p1 != 0)
                                m.stack.push(voice_way == 1, said.p1);
                            if (said.p0 != 65536 && said.p0 != 0)
                                m.stack.push(voice_way == 0, said.p0);
                        } else {
                            m.stack.push(by_words, back);
                        }
                        if (said.can)
                            m.stack.push(by_voice ? 1 : 0, table_after);
                        m.words.read(m.stack);
                        packing_ = false;
                        m.block_bytes += text->size();
                    }
                    if (m.voice != nullptr) {
                        if (word != 0)
                            m.voice->end_word(key, *text, form, own);
                        else
                            m.voice->separator(key, *text);
                    }
                }
            }

            // History.
            identity_[i & history_mask_] = rare ? kRareBase + static_cast<std::uint32_t>(rare_tokens++ & 0x3fffffffu) : id * 2 + static_cast<std::uint32_t>(word) + 2;
            class_ring[i & 7] = static_cast<std::uint16_t>(own_class);
            if (recall != nullptr)
                recall->add(network.hidden(), own_class, rare ? 0 : kind.place[id]);
            form_ring[i & 7] = static_cast<std::uint8_t>(form);
            size_ring[i & 7] = static_cast<std::uint8_t>(text->size());
            {
                const auto me = static_cast<std::uint32_t>(before(i + 1, 1));
                if (word != 0) {
                    followed_[0][static_cast<std::size_t>(mix(a2) >> unused)] = me;
                    followed_[1][static_cast<std::size_t>(hash(a1, a2) >> unused)] = me;
                    followed_[2][static_cast<std::size_t>(mix(a1) >> (unused + 2))] = me;
                } else {
                    followed_[3][static_cast<std::size_t>(mix(a1) >> unused)] = me;
                    followed_[4][static_cast<std::size_t>(hash(a1, a2) >> unused)] = me;
                }
            }

            if (code_ != nullptr)
                for (const char b : *text)
                    code_->follow(static_cast<std::uint8_t>(b));
            if (structure_) {
                layout_.line[static_cast<std::size_t>(std::clamp<std::int64_t>(column, 0, 255))] = static_cast<std::uint32_t>(before(i + 1, 1));
                if (word == 0) {
                    layout_.separator(*text);
                    if ((flags & kHasLineBreak) != 0)
                        layout_.new_line();
                } else {
                    layout_.word(static_cast<std::uint32_t>(before(i + 1, 1)));
                }
            }
            if (network_ && i + 1 < tokens_)
                prepare_network(i + 1);

            const auto size = static_cast<std::int64_t>(text->size());
            if (word == 0) {
                if ((flags & kHasLineBreak) != 0) {
                    line_before = line;
                    line = i + 1;
                    first_word = 0;
                    last_width = column + static_cast<std::int64_t>(text->find('\n'));
                    widths[width_at++ & 15] = last_width;
                    column = static_cast<std::int64_t>(text->size() - 1 - text->rfind('\n'));
                } else if ((flags & kMayBeBreak) == 0) {
                    column += size;
                }
                if (!from_text)
                    pending = *text;
                pending_soft = (flags & kMayBeBreak) != 0;
                if (mixing_ != nullptr && !unpacking)
                    mixing_->block.break_end.push_back(mixing_->block.words.size());
                continue;
            }
            int soft = 0;
            if (pending_soft) {  // was the space before this word a line break?
                const std::int64_t before_word = size_ring[(i - 1) & 7];
                const std::int64_t end = column + before_word + size;
                const std::int64_t widest = std::max<std::int64_t>(*std::max_element(widths.begin(), widths.end()), 0);
                const auto near = [](std::int64_t v) { return static_cast<std::uint64_t>(std::clamp<std::int64_t>(v, -24, 24) + 24); };
                auto& bc = break_model_.context;
                bc[0] = 0;
                bc[1] = hash(1, static_cast<std::uint64_t>(std::min<std::int64_t>(end, 160)));
                bc[2] = hash(2, near(end - widest));
                bc[3] = hash(3, near(end - last_width));
                bc[4] = hash(4, near(end - widest), a1);
                bc[5] = hash(5, near(end - widest), near(end - last_width));
                break_model_.begin();
                soft = from_text ? t->form[i - 1] : 0;
                if (decide(break_model_, hash(40, 0), 1, 0, 0, 0, 0, 0, 0, soft != 0) != 0)
                    soft = 1 + decide(break_model_, hash(40, 0), 2, 0, 1, 1, 0, 0, 0, soft == 2);
                if (soft != 0) {
                    last_width = column + before_word - (soft == 1 ? 1 : 0);
                    widths[width_at++ & 15] = last_width;
                    column = size;
                } else {
                    column = end;
                }
            } else {
                column += size;
            }
            if (mixing_ != nullptr) {
                const std::int64_t break_cost = mixing_->words.cost();
                mixing_->alone += break_cost;
                if (!unpacking)
                    mixing_->block.break_end.push_back(mixing_->block.words.size());
            }
            if (!from_text) {
                if (soft == 1)
                    pending.pop_back();
                if (soft != 0)
                    pending += line_break_;
                if (pending.size() + text->size() > output.size() - written)
                    throw Damaged{};
                std::copy(pending.begin(), pending.end(), output.begin() + static_cast<std::ptrdiff_t>(written));
                written += pending.size();
                const std::size_t start = written;
                std::copy(text->begin(), text->end(), output.begin() + static_cast<std::ptrdiff_t>(written));
                written += text->size();
                for (std::size_t k = start; k < (form == 1 ? std::min(start + 1, written) : form == 2 ? written : start); ++k)
                    if (is_small(output[k]))
                        output[k] = static_cast<std::uint8_t>(output[k] - 32);
            }
        }
        if (mixing_ != nullptr && !unpacking && tokens_ > 0)
            end_block(*t, *classes, true);
        if (unpacking && written != output.size())
            throw Damaged{};
    }

    std::size_t tokens_;
    int scale_;
    bool second_;
    bool network_;
    bool structure_;
    std::array<bool, 2> recall_;  // separators, words
    bool renamed_ = false;
    RenamedRepeat renamed_repeat_;
    // How often the renamed repeat was right, by kind, part of the code, its
    // state and whether the match is absent, agrees or disagrees.
    std::array<std::array<std::array<std::uint16_t, RenamedRepeat::kStates * 3>, 3>, 2> renamed_trust_{};
    bool soft_breaks_;
    std::string line_break_;
    BitEncoder* encoder_ = nullptr;
    Progress progress_;  // packing: told how many tokens are done
    BitDecoder* decoder_ = nullptr;
    std::vector<std::uint8_t>* out_ = nullptr;
    bool table_ = false;                              // the table takes part
    std::vector<std::uint8_t>* plain_out_ = nullptr;  // packing with the table: the code without it
    bool packing_ = false;  // the decisions of the token at hand are given, not read
    std::unique_ptr<Mixing> mixing_;
    std::array<Decider, 2> tokens_model_, spelling_model_;  // separators, words
    std::array<Network, 2> networks_;                          // separators, words
    std::array<Recall, 2> recalls_;                            // separators, words
    Structure layout_;
    static constexpr std::uint64_t kNoMemory = ~std::uint64_t{0};
    std::unique_ptr<TokenMemory> memory_;  // kMemoryVersion: the memory of the text
    std::uint64_t memory_ask_ = kNoMemory;  // the decision it is asked about
    std::size_t memory_set_ = 0;            // and the kind of token and of decision
    std::int64_t memory_saved_ = 0;         // bits with 16 fractional bits
    bool memory_off_ = false;
    std::unique_ptr<mixing_detail::ShapedCode> code_;  // where it reads the shape of source code
    Decider case_model_, break_model_;
    // The second spelling's match, per kind: every byte spelled so far, where
    // the same three letters were last followed, and how far the match is to
    // be trusted by its length and the half of the byte.
    std::array<std::vector<std::uint8_t>, 2> spelled_;
    std::array<PageVector<std::uint32_t>, 2> spelled_at_;
    std::array<std::array<std::uint16_t, 32>, 2> spelled_trust_{};
    int spelled_bits_ = 0;
    // Per group of decisions, 48 words: a check; per node of the group the
    // times its two branches were last taken (words 2 to 31) and a slot for
    // "the branch taken last is taken again" (words 33 to 47).
    ZeroedWords last_;
    int last_bits_ = 0;
    int chance_ = 0;                  // of a 1 in the last decision, of 65536
    word_list::Unseen unseen_;        // where the code asks the list of words
    std::uint32_t new_word_ = 32768;  // the chance, of 65536, that a word that is spelled is one of the list that has not come
    PageVector<std::uint32_t> identity_;  // of the last tokens: type * 2 + kind + 2, or from kRareBase up
    std::size_t history_mask_ = 0;
    PageVector<std::uint32_t> match_table_;  // where the same four tokens stood last
    int match_bits_ = 0;
    // What followed, the last time: a word, a separator and word, a separator
    // (words); a word, a separator and word (separators).
    std::array<PageVector<std::uint32_t>, 5> followed_;
    int followed_bits_ = 0;
    std::array<std::array<std::array<std::uint16_t, 34>, 3>, 2> match_trust_{};  // by kind, part of the code and length of the match
};

// ---- the primer ----

// The primer's tokens, class trees and classes by type (word_primer.hpp, or
// word_primer_first.hpp for the first one).
struct Primer {
    std::size_t bytes = 0;
    Tokens tokens;
    std::array<ClassTree, 2> tree;             // separators, words
    std::array<std::vector<int>, 2> of_type;
};

using PrimerTables = std::array<std::span<const std::uint8_t>, 2>;  // separators, words
inline Primer read_primer(std::span<const std::string_view> parts, const PrimerTables& trees, const PrimerTables& classes)
{
    Primer p;
    std::vector<std::uint8_t> text;
    for (const std::string_view part : parts)
        text.insert(text.end(), part.begin(), part.end());
    p.bytes = text.size();
    p.tokens = tokenize(text, true);
    for (std::size_t k = 0; k < 2; ++k) {
        std::size_t at = 0;
        read_class_tree(trees[k], at, p.tree[k]);
        p.of_type[k].assign(classes[k].begin(), classes[k].end());
    }
    return p;
}
inline const Primer& primer()
{
    using namespace word_primer;
    static const Primer p = read_primer(kText, {kSeparatorTree, kWordTree}, {kSeparatorClasses, kWordClasses});
    return p;
}
inline const Primer& first_primer()
{
    using namespace word_primer;
    static const Primer p = read_primer(first::kText, {first::kSeparatorTree, first::kWordTree}, {first::kSeparatorClasses, first::kWordClasses});
    return p;
}

// Whether types may move to the class `c`: not to the rare class, nor to one that a single type has.
inline bool takes_types(const ClassTree& tree, std::size_t c) { return static_cast<int>(c) != tree.rare && !tree.single[c]; }

// A word or separator of the primer that changes its class, and the class.
using ClassMove = std::pair<std::uint32_t, int>;

// A word of the primer that has a class is moved to another only if that saves this many bits: a move
// takes about 12, and the words' classes in the primer rest on more text than its uses in a short one.
inline constexpr std::int64_t kMovePrice = 24;
inline constexpr std::int64_t kOneBit = times_logarithm(2) / 2;  // times_logarithm(2) is two bits

// The tokens of the primer `p` with those of `t` after them, and the classes of all
// their types: the primer's have theirs, except for the `moves`; of the new
// ones, those that come once are rare. The others, and those that come twice
// or more in `t` and once in the primer, get a class: separators the largest
// one of several, words the one that leaves the pairs of neighbouring
// classes most predictable, as in classes_by_use.
inline Tokens join_primer(const Primer& p, const Tokens& t, std::array<std::vector<int>, 2>& of_type, std::array<std::vector<ClassMove>, 2>& moves)
{
    Tokens all = p.tokens;
    std::array<std::vector<std::uint32_t>, 2> joined;  // by type of `t`, the type in `all`
    enum : std::uint8_t { kFixed, kNeedsClass, kMayMove };
    std::array<std::vector<std::uint8_t>, 2> state;
    for (std::size_t k = 0; k < 2; ++k) {
        const Vocabulary& own = t.types[k];
        const ClassTree& tree = p.tree[k];
        const std::size_t known = p.of_type[k].size();
        of_type[k] = p.of_type[k];
        state[k].assign(known, kFixed);
        joined[k].reserve(own.text.size());
        for (std::size_t c = 0; c < own.text.size(); ++c) {
            const std::uint32_t id = all.types[k].add(own.text[c]);
            joined[k].push_back(id);
            if (id >= of_type[k].size()) {
                of_type[k].push_back(tree.rare);
                state[k].push_back(kFixed);
            }
            if (own.uses[c] < 2)
                continue;
            if (id >= known || of_type[k][id] == tree.rare)
                state[k][id] = kNeedsClass;
            else if (k == 1 && takes_types(tree, static_cast<std::size_t>(of_type[k][id])))
                state[k][id] = kMayMove;
        }
    }
    {
        const ClassTree& tree = p.tree[0];
        std::vector<std::size_t> members(tree.count, 0);
        for (const int c : p.of_type[0])
            ++members[static_cast<std::size_t>(c)];
        int largest = tree.rare;
        for (std::size_t c = 0; c < tree.count; ++c)
            if (takes_types(tree, c) && (largest == tree.rare || members[c] > members[static_cast<std::size_t>(largest)]))
                largest = static_cast<int>(c);
        for (std::size_t id = 0; id < state[0].size(); ++id)
            if (state[0][id] == kNeedsClass)
                of_type[0][id] = largest;
    }
    for (std::size_t i = 0; i < t.type.size(); ++i) {
        all.type.push_back(joined[i & 1][t.type[i]]);
        all.form.push_back(t.form[i]);
    }
    for (const std::uint32_t w : t.words)
        all.words.push_back(joined[1][w]);

    // Per word, the words that follow it and those that precede it, with counts.
    const ClassTree& tree = p.tree[1];
    const std::size_t types = of_type[1].size(), classes = tree.count;
    struct Neighbour {
        std::uint32_t type, times;
    };
    std::vector<std::vector<Neighbour>> after(types), before(types);
    {
        std::vector<std::uint64_t> pairs;
        pairs.reserve(all.words.size());
        for (std::size_t i = 0; i + 1 < all.words.size(); ++i)
            pairs.push_back(std::uint64_t{all.words[i]} << 32 | all.words[i + 1]);
        std::sort(pairs.begin(), pairs.end());
        for (std::size_t i = 0; i < pairs.size();) {
            std::size_t j = i;
            while (j < pairs.size() && pairs[j] == pairs[i])
                ++j;
            const auto a = static_cast<std::uint32_t>(pairs[i] >> 32), b = static_cast<std::uint32_t>(pairs[i]);
            after[a].push_back({b, static_cast<std::uint32_t>(j - i)});
            before[b].push_back({a, static_cast<std::uint32_t>(j - i)});
            i = j;
        }
    }
    std::vector<std::int64_t> pair_count(classes * classes, 0), as_first(classes, 0), as_second(classes, 0);
    const auto at = [&](std::size_t a, std::size_t b) -> std::int64_t& { return pair_count[a * classes + b]; };
    const auto of = [&](std::size_t id) { return static_cast<std::size_t>(of_type[1][id]); };
    for (std::size_t a = 0; a < types; ++a)
        for (const Neighbour e : after[a]) {
            at(of(a), of(e.type)) += e.times;
            as_first[of(a)] += e.times;
            as_second[of(e.type)] += e.times;
        }
    std::vector<std::uint32_t> moved;
    for (std::uint32_t id = 0; id < types; ++id)
        if (state[1][id] != kFixed)
            moved.push_back(id);
    std::stable_sort(moved.begin(), moved.end(), [&](std::uint32_t a, std::uint32_t b) { return all.types[1].uses[a] > all.types[1].uses[b]; });
    const TimesLogarithm f(std::min<std::size_t>(all.words.size() + 2, std::size_t{1} << 21));
    std::vector<std::int64_t> to(classes, 0), from(classes, 0);  // the word's pairs with each class, after and before it
    std::vector<std::size_t> to_classes, from_classes;
    constexpr int kPasses = 2;
    for (int pass = 0; pass < kPasses; ++pass)
        for (const std::uint32_t id : moved) {
            std::int64_t self = 0, firsts = 0, seconds = 0;
            to_classes.clear();
            from_classes.clear();
            for (const Neighbour e : after[id]) {
                firsts += e.times;
                if (e.type == id) {
                    self = e.times;
                    continue;
                }
                const std::size_t c = of(e.type);
                if (to[c] == 0)
                    to_classes.push_back(c);
                to[c] += e.times;
            }
            for (const Neighbour e : before[id]) {
                seconds += e.times;
                if (e.type == id)
                    continue;
                const std::size_t c = of(e.type);
                if (from[c] == 0)
                    from_classes.push_back(c);
                from[c] += e.times;
            }
            const auto count = [&](std::size_t c, std::int64_t sign) {
                for (const std::size_t d : to_classes)
                    at(c, d) += sign * to[d];
                for (const std::size_t d : from_classes)
                    at(d, c) += sign * from[d];
                at(c, c) += sign * self;
                as_first[c] += sign * firsts;
                as_second[c] += sign * seconds;
            };
            count(of(id), -1);
            std::int64_t best = std::numeric_limits<std::int64_t>::min(), stay = best;
            std::size_t best_class = of(id);
            const std::size_t own = id < p.of_type[1].size() ? static_cast<std::size_t>(p.of_type[1][id]) : classes;
            for (std::size_t b = 0; b < classes; ++b) {
                if (!takes_types(tree, b))
                    continue;
                std::int64_t gain = 0;
                for (const std::size_t c : to_classes)
                    if (c != b)
                        gain += f(at(b, c) + to[c]) - f(at(b, c));
                for (const std::size_t c : from_classes)
                    if (c != b)
                        gain += f(at(c, b) + from[c]) - f(at(c, b));
                gain += f(at(b, b) + to[b] + from[b] + self) - f(at(b, b));
                gain -= f(as_first[b] + firsts) - f(as_first[b]) + f(as_second[b] + seconds) - f(as_second[b]);
                if (b == own)
                    stay = gain;
                if (gain > best) {
                    best = gain;
                    best_class = b;
                }
            }
            if (state[1][id] == kMayMove && best - stay < kMovePrice * kOneBit)
                best_class = own;
            count(best_class, 1);
            of_type[1][id] = static_cast<int>(best_class);
            for (const std::size_t c : to_classes)
                to[c] = 0;
            for (const std::size_t c : from_classes)
                from[c] = 0;
        }
    for (std::size_t k = 0; k < 2; ++k) {
        moves[k].clear();
        for (std::uint32_t id = 0; id < p.of_type[k].size(); ++id)
            if (of_type[k][id] != p.of_type[k][id])
                moves[k].emplace_back(id, of_type[k][id]);
    }
    return all;
}

// The moves of one kind: a varint with their number, then, as bits, most significant
// first and filled up to a whole byte: per move the number of types passed
// since the one before, plus one, in Elias's gamma code (one zero less than
// it has bits, then its bits), and the class in as many bits as the largest
// class needs.
inline void write_moves(std::vector<std::uint8_t>& out, const std::vector<ClassMove>& moves, std::size_t classes)
{
    write_varint(out, moves.size());
    std::uint32_t held = 0;
    int bits = 0;
    const auto put = [&](std::uint32_t value, int count) {
        for (int i = count - 1; i >= 0; --i) {
            held = held << 1 | ((value >> i) & 1);
            if (++bits == 8) {
                out.push_back(static_cast<std::uint8_t>(held));
                held = 0;
                bits = 0;
            }
        }
    };
    std::uint32_t next = 0;
    for (const auto& [id, c] : moves) {
        const std::uint32_t passed = id - next + 1;
        put(0, width(passed) - 1);
        put(passed, width(passed));
        put(static_cast<std::uint32_t>(c), width(static_cast<std::uint32_t>(classes - 1)));
        next = id + 1;
    }
    while (bits != 0)
        put(0, 1);
}

// Reads the moves and makes them in `of_type`; throws Damaged for one no encoder writes.
inline void read_moves(std::span<const std::uint8_t> in, std::size_t& at, const ClassTree& tree, std::vector<int>& of_type)
{
    std::uint64_t count = 0;
    if (!read_varint(in, at, count) || count > of_type.size())
        throw Damaged{};
    std::uint32_t held = 0;
    int left = 0;
    const auto get = [&](int bits) {
        std::uint32_t value = 0;
        for (; bits > 0; --bits) {
            if (left == 0) {
                if (at >= in.size())
                    throw Damaged{};
                held = in[at++];
                left = 8;
            }
            --left;
            value = value << 1 | ((held >> left) & 1);
        }
        return value;
    };
    std::size_t next = 0;
    for (; count > 0; --count) {
        int zeros = 0;
        while (get(1) == 0)
            if (++zeros > 30)
                throw Damaged{};
        const std::uint32_t passed = std::uint32_t{1} << zeros | get(zeros);
        const std::size_t id = next + passed - 1, c = get(width(static_cast<std::uint32_t>(tree.count - 1)));
        if (id >= of_type.size() || c >= tree.count || !takes_types(tree, c))
            throw Damaged{};
        of_type[id] = static_cast<int>(c);
        next = id + 1;
    }
}

// The bytes an unpacker takes for the word code of a text of `bytes` bytes
// and `tokens` tokens: the tables at `scale` for `version`, and for the
// vocabulary and what is spelled a byte for each byte of the text (measured:
// 0.1 to 0.8) and 4 MiB. After the primer, that text and its tokens count
// too, and what is kept of it. Beside the coder of the tokens' bytes, its
// tables and the types by their text (about twice the text) count too, and
// with `numbers` the rules between them. With the table (kTableVersion), the
// table and the voice count too, and the list of words also without the primer.
inline std::size_t unpack_memory(std::size_t bytes, std::size_t tokens, int scale, std::uint8_t version, bool primed = false, bool word_list = true, bool numbers = false, bool reads = false,
                                 bool memory = false)
{
    if (memory)
        return unpack_memory(bytes, tokens, scale, version, primed, word_list, numbers, reads) + static_cast<std::size_t>(TokenMemory::kBytes + BytesMemory::kBytes);
    constexpr std::size_t kPrimerKept = std::size_t{4} << 20;
    if (version == kTableVersion)
        return unpack_memory(bytes, tokens, scale, kMixedVersion, primed, word_list, numbers, reads) + (!primed && word_list ? word_list::kMemory : 0) +
               static_cast<std::size_t>(::flz::detail::unpack_memory::kWordTable + ::flz::detail::unpack_memory::table_voice(bytes));
    if (version == kFirstPrimedVersion)
        version = kPrimedVersion;
    if (version == kPrimedVersion || primed)
        return unpack_memory(bytes + word_primer::kBytes, tokens + word_primer::kTokens, scale, version == kPrimedVersion ? kWordModelVersion : version, false, true, numbers, reads) +
               kPrimerKept + (word_list ? word_list::kMemory : 0);
    const bool mixed = version == kMixedVersion;
    std::size_t all = (mixed ? Coder<FinePredictor>::table_bytes(tokens, scale, version) : Coder<Predictor>::table_bytes(tokens, scale, version)) + bytes +
                      (std::size_t{4} << 20);
    if (mixed)
        all += static_cast<std::size_t>(mixing_detail::BytesCoder::bytes(bytes, mixing_detail::table_bits(bytes, scale), numbers, reads)) + 2 * bytes +
               mixing_detail::kBlockBytes;
    return all;
}

// Calls `run` with a coder for `version`, made with the arguments that Coder takes.
template <class Run>
void with_coder(std::size_t pairs, bool soft_breaks, bool carriage_returns, int scale, std::uint8_t version, bool recall_separators, const Run& run)
{
    const auto make = [&]<class Decider>() {
        Coder<Decider> coder(pairs, soft_breaks, carriage_returns, scale, version, recall_separators);
        run(coder);
    };
    version == kMixedVersion ? make.template operator()<FinePredictor>() : make.template operator()<Predictor>();
}

// How a text is coded as words.
struct WordOptions {
    int scale = 0;
    std::uint8_t version = kWordModelVersion;
    std::size_t memory = 0;          // most an unpacker may take; 0: no limit
    bool recall_separators = false;  // from kWordModelVersion on
    bool primed = false;             // in kMixedVersion and kTableVersion, after the primer; the first is written as kPrimedMixedVersion
    bool first_primer = false;       // in kMixedVersion, after the first primer, with the first list: only to test that such codes are read
    bool word_list = true;           // after the primer, and in kTableVersion, the list of words is asked
    bool renamed = true;             // from kWordModelVersion on, the renamed repeat votes
    bool numbers = true;             // in both, the rules between numbers are followed where the text has numbers enough (has_numbers)
    bool reads = false;              // in both, the coder of bytes reads the structure of the text; written as kReadVersion and kReadTableVersion
    bool text_memory = false;        // with reads, memories of the text vote too; written as kMemoryVersion and kMemoryTableVersion
    // In kTableVersion, where not null: the code that the same coder writes
    // without the table, in the same pass. After the primer it is the code
    // of kMixedVersion exactly; without the primer it asks the list of words,
    // which no version without the table does, and only its size counts: what
    // the table saved. Left empty where the code is not of kTableVersion, and
    // where a limit on the memory gave the table's code a lower scale than
    // the code of kMixedVersion takes by itself.
    std::vector<std::uint8_t>* without_table = nullptr;
    Progress progress = {};  // told how far the coder is
};

// Whether `input` has numbers enough to follow the rules between them:
// kLeastNumbers of a digit, a point or a comma and a digit, or more, and one
// for every kNumberEvery bytes at least.
inline constexpr std::size_t kLeastNumbers = 64, kNumberEvery = 2048;
inline bool has_numbers(std::span<const std::uint8_t> input)
{
    const auto digit = [](std::uint8_t c) { return c >= '0' && c <= '9'; };
    std::size_t count = 0;
    for (std::size_t i = 1; i + 1 < input.size(); ++i)
        count += (input[i] == '.' || input[i] == ',') && digit(input[i - 1]) && digit(input[i + 1]) ? 1 : 0;
    return count >= kLeastNumbers && count * kNumberEvery >= input.size();
}

// The word code of `input` with the words split at underscores and capitals
// or not, at kPrimedVersion after the primer. With a limit on the memory,
// the scale is lowered, down to kMinScale, until unpacking fits into it;
// empty if it never does.
inline std::vector<std::uint8_t> encode_split(std::span<const std::uint8_t> input, bool split, WordOptions options)
{
    int& scale = options.scale;
    std::uint8_t& version = options.version;
    if (options.without_table != nullptr)
        options.without_table->clear();
    const Tokens t = tokenize(input, split);
    // kTableVersion is the coder of kMixedVersion with the table beside it,
    // which is read meanwhile, where it is not read yet.
    const bool table = version == kTableVersion;
    std::future<void> table_read;
    if (table) {
        version = kMixedVersion;
        table_read = word_table::read_ahead();
    }
    const bool mixed = version == kMixedVersion, first = version == kFirstPrimedVersion || (mixed && !table && options.first_primer),
               primed = version == kPrimedVersion || first || (mixed && options.primed);
    const bool reads = mixed && options.reads && !first, numbers = mixed && options.numbers && has_numbers(input);
    const bool remembers = reads && options.text_memory;
    const std::uint8_t without_the_table = remembers ? kMemoryVersion : reads ? kReadVersion : mixed && primed && !first ? kPrimedMixedVersion : version;
    // Whether the code without the table that this pass writes beside it has
    // the scale the code of kMixedVersion takes by itself: under a limit on
    // the memory the table's own memory may lower the scale further, and the
    // code without it is then not that code, nor near it.
    bool twin_scale = true;
    if (options.memory != 0) {
        const std::uint8_t measured = table ? kTableVersion : std::max(version, kWordModelVersion);
        const auto memory = [&](int at, std::uint8_t of) { return unpack_memory(input.size(), t.type.size(), at, of, primed, options.word_list, numbers, reads, remembers); };
        const int wanted = scale;
        while (scale > kMinScale && memory(scale, measured) > options.memory)
            --scale;
        if (memory(scale, measured) > options.memory)
            return {};
        if (table) {
            int own = wanted;
            while (own > kMinScale && memory(own, kMixedVersion) > options.memory)
                --own;
            twin_scale = own == scale;
        }
        if (scale < 0 && version < kFifthVersion)
            version = kFifthVersion;
    }
    const bool recall_separators = options.recall_separators && version >= kWordModelVersion;
    const bool renamed = options.renamed && version >= kWordModelVersion;
    const bool listed = (primed || table) && options.word_list;
    std::vector<std::uint8_t> out{!table ? without_the_table : remembers ? kMemoryTableVersion : reads ? kReadTableVersion : kTableVersion,
                                  static_cast<std::uint8_t>((t.soft_breaks ? kSoftBreaks : 0) | (t.carriage_returns ? kCarriageReturns : 0) |
                                                            (recall_separators ? kRecallSeparators : 0) | (mixed && !split ? kWholeNames : 0) |
                                                            (mixed && primed ? kAfterPrimer : 0) | (listed ? kWordList : 0) | (renamed ? kRenamed : 0) |
                                                            (numbers ? kNumberRules : 0))};
    if (version >= kSecondVersion)
        out.push_back(static_cast<std::uint8_t>(scale));
    write_varint(out, t.type.size() / 2);
    const std::size_t hash_at = out.size();
    if (table)
        for (int k = 0; k < 4; ++k)
            out.push_back(static_cast<std::uint8_t>(word_table::kHash >> (8 * k)));
    std::array<std::vector<int>, 2> of_type;
    std::uint64_t alone = 0;
    const std::size_t head = out.size();
    // With the table, the code without it starts as this one, less the hash.
    std::vector<std::uint8_t> plain;
    std::vector<std::uint8_t>* const twin = table && twin_scale && options.without_table != nullptr ? &plain : nullptr;
    const auto start_twin = [&] {
        if (twin != nullptr) {
            plain = out;
            plain[0] = without_the_table;
            plain.erase(plain.begin() + static_cast<std::ptrdiff_t>(hash_at), plain.begin() + static_cast<std::ptrdiff_t>(hash_at + 4));
        }
    };
    if (primed) {
        const Primer& p = first ? first_primer() : primer();
        std::array<std::vector<ClassMove>, 2> moves;
        const Tokens all = join_primer(p, t, of_type, moves);
        with_coder(all.type.size() / 2, t.soft_breaks, t.carriage_returns, scale, version, recall_separators, [&](auto& coder) {
            for (std::size_t k = 0; k < 2; ++k) {
                coder.kept_[k].tree = p.tree[k];
                write_moves(out, moves[k], coder.kept_[k].tree.count);
            }
            start_twin();
            if (mixed)
                coder.add_bytes_coder(input.size() + p.bytes, split, numbers, reads, remembers);
            if (table)
                coder.add_table(twin);
            if (options.word_list)
                coder.ask_word_list(first ? word_list::first_list() : word_list::list());
            if (renamed)
                coder.follow_renamed();
            coder.tell(options.progress);
            coder.encode(all, of_type, out, p.tokens.type.size());
        });
        if (twin != nullptr)
            *options.without_table = std::move(plain);
        return out;
    }
    with_coder(t.type.size() / 2, t.soft_breaks, t.carriage_returns, scale, version, recall_separators, [&](auto& coder) {
        const std::uint32_t least = mixed ? kMixedLeast : 2;
        classes_by_frequency(t.types[0], kSeparatorSingles, least, coder.kept_[0].tree, of_type[0]);
        classes_by_use(t.types[1], t.words, classes_wanted(t.types[1], scale <= 0 ? kClasses : kLargeClasses), least, coder.kept_[1].tree, of_type[1]);
        write_class_tree(out, coder.kept_[0].tree);
        write_class_tree(out, coder.kept_[1].tree);
        start_twin();
        if (mixed)
            coder.add_bytes_coder(input.size(), split, numbers, reads, remembers);
        if (table)
            coder.add_table(twin);
        if (listed)
            coder.ask_word_list(word_list::list());
        alone = out.size() - head;
        if (renamed)
            coder.follow_renamed();
        coder.tell(options.progress);
        coder.encode(t, of_type, out);
        alone += coder.bytes_alone();
    });
    // Where the word coder alone is as good, it unpacks faster.
    if (mixed && out.size() - head >= alone) {
        version = kWordModelVersion;
        return encode_split(input, split, options);
    }
    if (twin != nullptr)
        *options.without_table = std::move(plain);
    return out;
}

}  // namespace word_detail

// The largest input encode_words takes: its token counts fit 31 bits.
inline constexpr std::size_t kMaxWordInput = std::size_t{1} << 30;

// Texts of up to this many bytes are coded with the tables at their first
// sizes (scale 0).
inline constexpr std::size_t kUnscaledInput = std::size_t{1} << 27;

// The scale by the size of the input, as the format above says.
inline constexpr int kScaleBySize = std::numeric_limits<int>::min();

// How much of the start of `input` comes again: of the positions of its first
// kRepeatSample bytes, the share, in thousandths, whose 4 bytes stand
// somewhere before them. Text whose words and numbers come again scores
// high; numbers that are new each time, and records with binary fields,
// score lower.
inline constexpr std::size_t kRepeatSample = std::size_t{8} << 20;
inline std::uint32_t repeated_quads(std::span<const std::uint8_t> input)
{
    const std::size_t n = std::min(input.size(), kRepeatSample);
    if (n < 5)
        return 0;
    const std::size_t count = n - 3;
    std::vector<std::uint32_t> keys(count), sorted(count);
    for (std::size_t i = 0; i < count; ++i)
        keys[i] = std::uint32_t{input[i]} | std::uint32_t{input[i + 1]} << 8 | std::uint32_t{input[i + 2]} << 16 | std::uint32_t{input[i + 3]} << 24;
    // Sorted in two passes of 16 bits each, the low half first; equal keys
    // end up side by side, and every key after the first of its kind is a
    // position that repeats.
    for (int shift = 0; shift < 32; shift += 16) {
        std::vector<std::size_t> starts(65537, 0);
        for (const std::uint32_t k : keys)
            ++starts[((k >> shift) & 0xFFFF) + 1];
        for (std::size_t d = 1; d < starts.size(); ++d)
            starts[d] += starts[d - 1];
        for (const std::uint32_t k : keys)
            sorted[starts[(k >> shift) & 0xFFFF]++] = k;
        keys.swap(sorted);
    }
    std::size_t repeats = 0;
    for (std::size_t i = 1; i < count; ++i)
        repeats += keys[i] == keys[i - 1] ? 1 : 0;
    return static_cast<std::uint32_t>(repeats * 1000 / count);
}

// The word code of `input`, which is not empty and of at most kMaxWordInput
// bytes, with its tables scaled by `scale` (kMinScale to kMaxScale, or by
// the size of the input), and with a `memory` limit for unpacking (0: none;
// then the scale is lowered as far as it must be, and the code is empty
// where even kMinScale takes too much). Words are split at underscores and
// at capitals after lower-case letters unless a sample of a text with many
// such places packs smaller with its words whole. `version`: of the code to
// write, 0 for kWordModelVersion; the earlier ones (kFirstVersion has no
// scale, kFifthVersion is taken for a scale below zero) for tests of their
// decoders, as is kFirstPrimedVersion; kPrimedVersion for the code after the
// primer, which has its words split; kMixedVersion for the word coder beside the coder of the
// tokens' bytes, with `primed` after the primer; kTableVersion for that with
// the table as a third coder, with `without_table` the code without it from
// the same pass (WordOptions). `recall_separators`: separators recall theirs
// too, for the smallest code however long it takes. `renamed`: from
// kWordModelVersion on, the renamed repeat votes (kRenamed); off only to
// make codes written before it again. `progress` is told how far the coder is.
// `reads`: the coder of the tokens' bytes reads the structure of the text too
// (kReadVersion, kReadTableVersion). `text_memory`: with `reads`, memories of
// the text vote too (kMemoryVersion, kMemoryTableVersion).
inline std::vector<std::uint8_t> encode_words(std::span<const std::uint8_t> input, int scale = kScaleBySize, std::uint8_t version = 0, std::size_t memory = 0,
                                              bool recall_separators = false, bool primed = false, bool word_list = true, bool renamed = true,
                                              std::vector<std::uint8_t>* without_table = nullptr, const Progress& progress = {}, bool reads = false,
                                              bool text_memory = false)
{
    using namespace word_detail;
    if (version == kFirstVersion)
        scale = 0;
    if (scale == kScaleBySize)
        scale = input.size() <= kUnscaledInput ? 0 : std::min(4, width(static_cast<std::uint32_t>((input.size() - 1) / kUnscaledInput)) + 1);
    if (version == 0)
        version = kWordModelVersion;
    else if (scale < 0 && version < kFifthVersion)
        version = kFifthVersion;
    // The primer's words are split, and the short texts it is for take after it.
    const WordOptions options{.scale = scale, .version = version, .memory = memory, .recall_separators = recall_separators, .primed = primed, .word_list = word_list,
                              .renamed = renamed, .reads = reads, .text_memory = text_memory, .without_table = without_table, .progress = progress};
    if (version == kPrimedVersion || version == kFirstPrimedVersion || primed)
        return encode_split(input, true, options);
    const std::size_t n = input.size();
    std::size_t places = 0;
    for (std::size_t i = 1; i + 1 < n; ++i)
        places += (input[i] == '_' && is_word_byte(input[i - 1], false) && is_word_byte(input[i + 1], false)) || (is_capital(input[i]) && is_small(input[i - 1]));
    bool split = true;
    if (places * 400 > n) {
        const std::size_t length = std::min<std::size_t>(n, std::size_t{768} << 10);
        std::size_t from = (n - length) / 3;
        while (from > 0 && from < n - length && input[from - 1] != '\n')
            ++from;
        const std::span<const std::uint8_t> sample = input.subspan(from, length);
        const WordOptions trial{.scale = 0, .version = std::min(version, kWordModelVersion), .memory = 0, .recall_separators = recall_separators};
        const std::size_t whole = encode_split(sample, false, trial).size();
        split = encode_split(sample, true, trial).size() <= whole;
    }
    return encode_split(input, split, options);
}

// Unpacks a word code into `output`, which it must fill exactly; false for
// a code no encoder writes, and for a code of kTableVersion made with a
// table other than this program's.
inline bool decode_words(std::span<const std::uint8_t> code, std::span<std::uint8_t> output)
{
    using namespace word_detail;
    if (code.size() < 2 || output.empty() || output.size() > kMaxWordInput)
        return false;
    const std::uint8_t version = code[0];
    const bool remembers = version == kMemoryVersion || version == kMemoryTableVersion;
    const bool reads = version == kReadVersion || version == kReadTableVersion || remembers;
    const bool table = version == kTableVersion || version == kReadTableVersion || version == kMemoryTableVersion, mixed = version == kMixedVersion || version == kPrimedMixedVersion || reads || table;
    const bool alone_primed = version == kPrimedVersion || version == kFirstPrimedVersion, primed = alone_primed || (mixed && (code[1] & kAfterPrimer) != 0);
    const std::uint8_t flags = kSoftBreaks | kCarriageReturns | (version >= kWordModelVersion ? kRecallSeparators | kRenamed : 0) |
                               (mixed ? kWholeNames | kAfterPrimer | kNumberRules : 0) | (primed || table ? kWordList : 0);
    if (version < kFirstVersion || (version > kWordModelVersion && !mixed && !alone_primed) || (code[1] & ~flags) != 0 ||
        (version == kPrimedMixedVersion && !primed))
        return false;
    std::size_t at = 2;
    int scale = 0;
    if (version >= kSecondVersion) {
        if (code.size() < 3)
            return false;
        scale = version >= kFifthVersion ? static_cast<int>(static_cast<std::int8_t>(code[2])) : code[2];
        if (scale < (version >= kFifthVersion ? kMinScale : 0) || scale > kMaxScale)
            return false;
        at = 3;
    }
    std::uint64_t pairs = 0;
    // A pair holds at least one byte, and at most two tokens and a line break.
    if (!read_varint(code, at, pairs) || pairs == 0 || pairs > output.size() || output.size() > pairs * (2 * kMaxToken + 2))
        return false;
    std::future<void> table_read;  // the table, read meanwhile where it is not read yet
    if (table) {
        if (code.size() - at < 4)
            return false;
        std::uint32_t hash = 0;
        for (std::size_t k = 0; k < 4; ++k)
            hash |= std::uint32_t{code[at + k]} << (8 * k);
        if (hash != word_table::kHash)
            return false;
        at += 4;
        table_read = word_table::read_ahead();
    }
    try {
        const bool split = (code[1] & kWholeNames) == 0, numbers = mixed && (code[1] & kNumberRules) != 0;
        // Codes made before the present primer and list were have the first ones.
        const bool first = version == kFirstPrimedVersion || version == kMixedVersion;
        const Primer* const before = !primed ? nullptr : first ? &first_primer() : &primer();
        with_coder(static_cast<std::size_t>(pairs) + (primed ? before->tokens.type.size() / 2 : 0), (code[1] & kSoftBreaks) != 0,
                   (code[1] & kCarriageReturns) != 0, scale, mixed ? kMixedVersion : version, (code[1] & kRecallSeparators) != 0, [&](auto& coder) {
            if (primed) {
                const Primer& p = *before;
                std::array<std::vector<int>, 2> of_type = p.of_type;
                for (std::size_t k = 0; k < 2; ++k) {
                    coder.kept_[k].tree = p.tree[k];
                    read_moves(code, at, p.tree[k], of_type[k]);
                }
                if (mixed)
                    coder.add_bytes_coder(output.size() + p.bytes, split, numbers, reads, remembers);
                if (table)
                    coder.add_table();
                if ((code[1] & kWordList) != 0)
                    coder.ask_word_list(first ? word_list::first_list() : word_list::list());
                if ((code[1] & kRenamed) != 0)
                    coder.follow_renamed();
                coder.decode(code.subspan(at), output, &p.tokens, &of_type);
                return;
            }
            read_class_tree(code, at, coder.kept_[0].tree);
            read_class_tree(code, at, coder.kept_[1].tree);
            if (mixed) {
                for (const Kept& k : coder.kept_)
                    if (k.tree.count > std::size_t{1} << mixing_detail::kClassBits)
                        throw Damaged{};
                coder.add_bytes_coder(output.size(), split, numbers, reads, remembers);
            }
            if (table)
                coder.add_table();
            if ((code[1] & kWordList) != 0)
                coder.ask_word_list(word_list::list());
            if ((code[1] & kRenamed) != 0)
                coder.follow_renamed();
            coder.decode(code.subspan(at), output);
        });
    } catch (const Damaged&) {
        return false;
    }
    return true;
}

}  // namespace flz::detail
