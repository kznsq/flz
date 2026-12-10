# FLZ

A lossless compressor from the LZ77 family, by Andrii Frolov aka kznsq.

FLZ trades speed for density: it parses the input three times with different
field widths ("contexts"), picks the cheapest context for each stretch of input,
and codes literal bytes through a frequency-sorted alphabet in ranges of
similar values. With `-x` it parses once instead and codes every symbol (flags,
literal bytes, match offsets and lengths) through adaptive context models and a
range coder: the output is 10–25% smaller, and decompression runs at a few
megabytes per second instead of hundreds. With `-y` it codes whole bytes
through Huffman tables chosen by their context, and each match together with
the number of literals before it as one Huffman-coded command, found by a
price-based optimal parse; in tables of records it codes literals as their
differences from the bytes the most recent match distance points at. The
output is 10–50% smaller than classic FLZ and, over a mix of text, source
code and executables, slightly smaller than `xz -9e`, while decompression
stays at well over a hundred megabytes per second; compression takes about a
quarter longer than classic FLZ.

With `-x` and `-y`, the machine code of an executable (Mach-O, also universal,
ELF or PE, for 64-bit Arm or x86) is transformed before compression and
restored after decompression: a call stores the distance to the function it
calls, so calls to the same function from different places are different
bytes; the transform stores the target itself, which makes them alike, and
does the same for the addresses of global data. In 32-bit x86 code the
targets of calls and jumps move to streams of their own, as in the BCJ2 filter
of 7-Zip. A 64-bit Arm application compresses about a third smaller this way,
x86 libraries 15–20% smaller, and both decompress faster.

## Build

```bash
cmake -S . -B build -G Ninja
```

```bash
cmake --build build
```

```bash
ctest --test-dir build --output-on-failure
```

Needs CMake 3.20 and a C++20 compiler; there are no other dependencies. On
Apple silicon an Intel CMake running under Rosetta is detected and the build
still targets `arm64`.

## Command line

```
flz [options] <input> [output]
  -m0 .. -m4  compression level: 0 fastest .. 4 best (default 3)
  -x          code every symbol through context models: smaller, slower,
              much slower to decompress, unreadable by FLZ 1.0; with -m4,
              text is smaller still and decompresses over twice as slowly
  -y          code whole bytes through Huffman tables: fast to decompress,
              slower to compress, unreadable by FLZ 1.0
              (with -x or -y, the machine code of an executable is
              transformed first, so that calls to one function look alike)
  -d          decompress (the default when <input> ends with .flz)
  -c          compress (the default otherwise)
  -t          test: decompress <input> and report, without writing a file
  -f          overwrite an existing output file
  -v          print sizes and timings (-debug is accepted too)
```

`file` compresses to `file.flz`; `file.flz` decompresses to `file`.

## Library

```cpp
#include <flz/flz.hpp>

std::vector<std::uint8_t> packed = flz::compress(data, {.level = 3});
std::vector<std::uint8_t> smaller = flz::compress(data, {.level = 3, .context_model = true});
std::vector<std::uint8_t> quick = flz::compress(data, {.level = 3, .byte_codes = true});
std::vector<std::uint8_t> back = flz::decompress(packed);  // throws flz::Error on damaged input
```

`encode_stream` / `decode_stream` work on the bare packed stream when the
unpacked size is stored elsewhere. All functions are reentrant and can be called
from several threads at once.

## File format

A `.flz` file is

| bytes | content |
|---|---|
| 0–3 | unpacked size, unsigned 32-bit little-endian |
| 4–7 | packed size, unsigned 32-bit little-endian (may be omitted when the unpacked size is 0) |
| 8– | packed stream |

The packed stream:

| bytes | content |
|---|---|
| 0 | header flags: 1 = literals go through an alphabet (with 8 or 16: a code region table follows), 2 = context 2 offsets are 24 bits wide (else 15), 4 = context 1 lengths are 7 bits wide (else 3), 8 = context model, 16 = byte codes, 32 = word contexts, 64 = text contexts, 128 = rich text contexts (16 never together with another flag; 8 only with at most one of 32, 64 and 128; 32, 64 and 128 only with 8) |
| 1–4 | only with flag 1 without 8 and 16: offset of the alphabet, counted from byte 1, little-endian |
| … | only with flag 1 and 8 or 16: the code region table, and the branch streams when a region has kind 4 (below) |
| … | bit stream, most significant bit of each byte first; with flag 8, the modelled stream instead; with flag 16, the byte-coded stream instead |
| … | only with flag 1: alphabet size minus 1 (one byte), then the alphabet |

**Numbers.** A field that holds values of up to *w* bits is written as an
exponent of `bit_width(w)` bits, equal to the bit width of the value (0 for the
value 0), followed by the value's bits below its leading one.

**Contexts.** Three sets of field widths; decoding starts in context 1.

| context | offset width | length width |
|---|---|---|
| 1 | 15 | 3 or 7 (header flag 4) |
| 2 | 24 or 15 (header flag 2) | 7 |
| 3 | 24 | 15 |

**Symbols.** Each symbol starts with a flag bit, except inside a block (below).

* Flag 1, literal: `literal_bits` bits (initially 8), plus `literal_base`
  (initially 0). With an alphabet, the sum indexes it; otherwise it is the byte.
* Flag 0: a code in the current offset width, then:

| code | meaning | followed by |
|---|---|---|
| 0 | literal switch | a 15-bit-wide number *v*: `literal_base = v / 9`, `literal_bits = v % 9` |
| 1 | match relative to the previous match | length, then a 6-bit-wide index *i*: offset = *i* + 64 × (previous offset / 64) |
| 2, 3, 4 | switch to context 1, 2, 3 | nothing |
| 5 | block | length *n*: the next *n* + 11 symbols other than literals carry no flag bit |
| 6 | run | length *n*: repeat the previous byte *n* + 1 times |
| ≥ 7 | match | length *n*: copy *n* + 3 bytes from distance offset − 7 + *n* + 3 |

Every match offset (direct or relative) becomes the "previous offset". Lengths
use the current context's length width. A match never overlaps the bytes it
produces (distance ≥ length).

**Context model (header flag 8).** Everything after byte 0 is one binary range
code (LZMA style, without its leading zero byte). It holds the same kinds of
symbol, with these differences:

* there is a single context, with 24-bit offsets and 15-bit lengths;
* there are no blocks, literal switches or context switches;
* codes 0, 2 and 3 are matches at the most recent, second and third most recent
  distinct match distances (runs do not count), followed by a length *n*: copy
  *n* + 3 bytes from that distance; the distance used moves to the front, and
  every other match puts its distance at the front (codes 4 and 5 are invalid);
* a literal is a whole byte;
* the two lowest bits of an offset of 64 or more come after the length, coded
  as the two lowest bits of the distance.

Every decision is coded with an adaptive probability, in symbol order:

* a flag, with a probability chosen by the six flags before it; in streams of
  256 KiB or more, by the four flags before it and the byte before it instead;
* a literal byte, most significant bit first, each bit's probability mixed from
  adaptive predictions keyed by the bits of the byte so far and by one to four
  previous bytes, plus the byte at the distance of the most recent match (1
  after a run) while the bits agree with it, then refined by the previous byte.
  With word contexts (flag 32, for machine code and other data in 4-byte words)
  the position of the byte modulo 4 joins the one-byte context and the choice
  of mixing weights, and the prediction keyed by the bits of the byte so far is
  keyed by that position and the byte four back as well. One more prediction
  reads the words as 64-bit Arm instructions stored most significant byte
  first, as the code transform leaves them: it is keyed by the position in the
  word, by the opcode bits (31–21) and the top two bits of the first source
  register (9–8) of the current word as far as they are known, and by the
  opcode bits and destination register (4–0) of the word before, so that
  instructions that differ only in their immediate fields share statistics
  (about 3% smaller on a 64-bit Arm application, decompression about 15%
  slower). With text contexts
  (flag 64) the prediction keyed by the bits of the byte so far is keyed
  instead by the letters of the word the byte continues (ASCII letters, case
  folded, and the bytes of multi-byte UTF-8 characters), and the mixing weights
  are chosen by all the bits of the byte so far. With rich text contexts (flag
  128) the bits-only prediction stays, and three more join it: the one keyed by
  the word, one keyed by the five previous bytes, and a context match: the byte
  that followed the latest earlier occurrence of the six previous bytes,
  trusted by how many bytes in a row that prediction has held and by whether
  the previous byte is a letter. The mixing weights are then chosen by that
  trust and by all the bits of the byte so far;
* a code, length or index: its exponent bit by bit along a binary tree, then
  the first four bits below its leading one along a tree chosen by the
  exponent, then any further bits at probability one half. Codes keep separate
  statistics by the kind of the symbol before (literal, match or run); lengths
  by their code (run, repeated distance, relative offset, or the width of the
  offset) and by the position of the symbol modulo 4;
* the two low bits of a distance split off its offset: two bits along a tree
  chosen by the two low bits of the most recent distance.

The compressor codes its first candidate parse with plain contexts and, at the
same time, with word contexts when the parse's distances lean towards multiples
of 4 and with text contexts when the input is mostly text: rich text contexts
at level 4, text contexts below. It keeps word or text contexts only when they
make the output at least 1% smaller, since they cost decompression speed.

At level 3 the parse of text gets one candidate whose literal prices are 1.2
times what the text model spends on each byte: priced that high, the literals
stay few, so decompression keeps its speed while the output shrinks (0.6% on
the 10 MB test text).

Level 4 trades decompression speed for size on text. Besides the rich text
contexts, its parse prices the literals of text by what the rich text model
actually spends on each byte, instead of an order 1 estimate, and so codes many
short repeats as literals rather than matches. On the 10 MB test text this
makes the output 6% smaller than level 3 (and 3% smaller than PPMd), and
decompression about 2.4 times slower, because a literal costs far more to
decode than a copy.

The models are defined by [src/model.hpp](src/model.hpp); any change to them
changes the format.

**Byte codes (header flag 16).** Everything after byte 0 is one bit stream,
read least significant bit first, made of blocks until the output is complete.
Each block holds:

* its output size and its number of sequences, 32 bits each;
* the context mode (3 bits), the number of literal tables less one (8 bits)
  and, when there are several, the context map: the table of each previous byte
  (256 entries) for mode 0, of each context (1,024 entries) otherwise, each
  entry of just enough bits;
* one bit that is 1 when there are four command tables, chosen by the position
  modulo 4 of the first byte of each sequence (else one); one bit that is 1
  when there are four distance tables, chosen by the length of the match: 3 or
  less, 4, 5–7, 8 or more (else one); and one bit that is 1 when the block's
  literals are coded as differences (below);
* the lengths of a "length code" (15 × 3 bits), then, coded with it, the code
  lengths of every literal table (256 symbols), of the command tables (640
  symbols each), of the count and length escape tables (72 symbols each) and
  of the distance tables (288 symbols each). Lengths are 0–11; length-code
  symbols 12, 13 and 14 repeat the previous length 3–6 times or write 3–10 or
  11–138 zeros (2, 3 or 7 extra bits);
* the sequences: a command; when its count is an escape, the count; that many
  literals; when its length is an escape, the length; when its distance is
  explicit, the distance;
* the literals that complete the block.

Codes are canonical Huffman codes of at most 11 bits, sent least significant
bit first; a table with one symbol takes no bits, and a command table by
position, an escape table or a distance table that no sequence uses may be
empty. Each literal is coded with the
table of its context: the byte before it in the output (0 at the start) times 4,
plus a sub-context that the block's mode picks: 0 for mode 0; the literal's
position modulo 4 for mode 1 (instruction words of machine code); for mode 2 the
class of the byte two before (letters and bytes from 0x80 up, digits and white
space, other printable characters, control characters); for mode 3 that byte's
top two bits. Mode 4 suits instruction words: a literal at a position that is a
multiple of 4 takes the byte four before it times 4, any other literal the
byte before it times 4 plus its position modulo 4. In a block whose literals
are differences, the symbol of a literal is the literal minus the byte that
distance kind 0 would copy from at that point, modulo 256 (minus 0 while
there is no recent distance); records and tables of numbers code much smaller
so.

A command *c* stands for a literal count *c* / 80, a distance kind
(*c* / 16) mod 5 and a length (*c* mod 16) + 1. A count of 7 and a length of
16 are escapes: the count is then 7 plus a value from the count escape table,
and the length 16 plus a value from the length escape table. Distance
kinds 0, 1 and 2 reuse the most recent, second and third most recent distinct
match distances (the one used moves to the front); kind 3 copies from distance
1 and leaves them alone; kind 4 is an explicit distance, which moves to the
front. A value *v* is coded as a symbol: symbols 0–15 are *v* itself; symbol
16 + 2(*t* − 4) + *b* stands for the values whose leading one is bit *t* and
whose next bit is *b*, followed by the *t* − 1 bits below that. An explicit
distance less one, *v*, is coded alike, except that a symbol from 16 up also
holds the two lowest bits of *v*: symbol 16 + 4(2(*t* − 4) + *b*) + (*v* mod 4),
followed by the *t* − 3 bits above those two. Distance symbols 240–287 are near
repeats: symbol 240 + 16*k* + *j* stands for recent distance *k* (0, 1 or 2)
minus *j* + 1 for *j* < 8, plus *j* − 7 for *j* ≥ 8. Copies may overlap the bytes
they produce. The code is defined by [src/table_coding.hpp](src/table_coding.hpp).

The compressor makes every choice a block offers (context mode, tables,
bytes or differences) by estimating the coded size, and chooses the block
lengths too: it cuts the input into spans of 2 MiB, estimates each span and
its halves, quarters and eighths from their symbol counts, keeps the cheapest
partition, and keeps a partition into several blocks only if it really codes
smaller than one block. Blocks then end where the data changes, between the
code and the tables of an executable or between the two images of a
universal binary. At level 4 the parse takes a third pass and also tries, at
every position, the distances within 8 of the recent ones (near repeats):
the output is slightly smaller, and compression much slower.

With byte codes, a branch stream (below) of up to 64 KiB is coded with
context models instead when that is smaller: Huffman tables weigh on so few
bytes, while decoding them with context models takes little time.

**Code regions (header flag 1 with 8 or 16).** The table that follows byte 0
lists regions of the unpacked data that hold machine code, which the encoder
transformed before coding and the decoder restores after decoding. Numbers in
the table are LEB128 varints (7 bits per byte, least significant first, the top
bit set on every byte but the last). It holds the number of regions, then for
each region, in order and without overlaps: its kind (one byte: 1 = 64-bit
Arm, 2 = 32-bit x86 by byte scan, 3 = 64-bit x86, 4 = 32-bit x86 with branch streams), its distance from the end of the region before (from the start
of the data for the first) and its size. 64-bit Arm regions start and end on
multiples of 4. Positions below are offsets in the whole unpacked data.

* 64-bit Arm: each aligned 4-byte word of the region is stored with its bytes in
  reverse order (most significant first). Before that, a BL instruction (top six
  bits 100101) has its 26-bit field replaced by the field plus the word's
  position divided by 4, modulo 2^26; an ADRP instruction (bit 31 set, bits 28–24
  equal to 10000) has its 21-bit page field (bits 23–5 above bits 30–29) replaced
  by the field plus the word's position divided by 4096, modulo 2^21. The
  decoder reverses the bytes, then subtracts.
* 32-bit x86, byte scan (kind 2; the encoder no longer writes it): the region is scanned from its start. At a byte E8 or E9 (CALL or JMP
  with a 32-bit displacement) followed by four bytes in the region, the four
  bytes are read little-endian as *v*; when the top byte of *v* is 00 or FF,
  they are replaced by (*v* + *p* + 5) modulo 2^25, with bit 24 copied into bits
  25–31, where *p* is the position of the E8 or E9 byte (the decoder subtracts
  instead). Either way the scan continues after the four bytes; at any other
  byte it continues at the next one.
* 64-bit x86: the region is decoded instruction by instruction from its start:
  legacy prefixes, a REX prefix, the opcode (one byte, 0F and one byte, 0F 38
  or 0F 3A and one byte, or a VEX or EVEX instruction), the ModRM and SIB
  bytes, then the sizes of the displacement and the immediate as the opcode and
  prefixes give them. The walk ends at the first instruction that would not end
  by the end of the region; the rest of the region is left alone. Two 32-bit fields are replaced by the field plus the position of
  the end of the instruction, modulo 2^32: the displacement of a CALL (E8), and
  the displacement of a memory operand relative to the instruction pointer
  (ModRM mod 00 and r/m 101, without SIB), which addresses global data; the
  decoder subtracts. The lengths depend only on bytes the transform leaves
  alone, so the decoder finds the same instructions. The exact tables are in
  the source.
* 32-bit x86 with branch streams (kind 4, after the BCJ2 filter of 7-Zip): the
  region is decoded instruction by instruction as for 64-bit x86, in 32-bit mode:
  no REX prefix (40–4F are one-byte instructions); C4, C5 and 62 start a VEX or
  EVEX prefix only when the next byte is C0 or above, else they take a ModRM
  byte; 9A and EA take a 6-byte far address, D4 and D5 one byte; the address
  size prefix selects 16-bit ModRM addressing; ModRM mod 00 r/m 101 is an
  absolute address. The 32-bit displacement of every CALL (E8), JMP (E9) and
  conditional jump (0F 80–8F) leaves the data (an operand size prefix makes it
  16 bits, which stay): it goes to the end of one of three branch streams,
  calls, jumps and conditional jumps, as four bytes, most significant first,
  holding either the displacement or the position of the target (displacement
  + position of the end of the instruction, modulo 2^32), as the stream's entry
  in the branch stream table says. The walk ends as for 64-bit x86. The main
  stream codes the bytes left, in order.

**Branch streams.** When a region has kind 4, the region table is followed by
three entries, for calls, jumps and conditional jumps in this order: a varint
holding twice the number of displacements in the stream, plus 1 when the
stream holds displacements rather than target positions; then, when that
number is not zero, a varint with the size of the packed stream and the packed
stream itself: a header byte with flag 8 or 16 (never 1) and its stream. The
main stream follows; it unpacks to the unpacked size less four bytes per
displacement. The encoder stores the targets of calls and the displacements
of conditional jumps, and codes jumps both ways and keeps the smaller.

The encoder takes the regions from the input's own headers: the sections that
hold instructions in 64-bit Mach-O images (also inside universal binaries), the
executable sections of ELF files and the code sections of PE files, for 64-bit
Arm and for x86 (32 and 64 bits). Classic streams never carry the table, so
FLZ 1.0 reads them as before. The transforms are defined by
[src/code_filter.hpp](src/code_filter.hpp).

## Notes

* The three context parses of classic FLZ run in parallel, so peak memory
  holds three match finders at once. The optimal parses of `-x` and `-y` take
  their matches from a binary tree of up to 16 MiB of positions (about 8 bytes
  per input byte), searched on a thread of its own ahead of the parse; the
  candidate parses of `-x` share one such tree and run side by side. With
  `-y`, the blocks are coded and the literal prices worked out on up to four
  threads.
* Inputs larger than 4 GiB − 1 bytes are refused: the container stores 32-bit sizes.
* Damaged input raises `flz::Error`; the decoder checks every read and copy.
* The context model needs up to about 53 MB of model tables in both directions
  (69 MB with word or text contexts, 101 MB with rich text contexts; less for inputs
  under 1 MiB), and the encoder one
  more byte per input byte. While choosing the literal contexts the encoder
  codes up to three candidates at once, with tables for each.

## License

MIT, see [LICENSE](LICENSE). Copyright (c) 2003-2026 Andrii Frolov aka kznsq.
