# FLZ

A lossless compressor and C++20 library by Andrii Frolov aka kznsq.

FLZ looks at what it is packing and codes each kind of data with a model made
for it: text as words, executables as instructions, XML as markup, raw
photographs as sensor samples and JPEG images as their coefficients. Every
file comes back byte for byte.

On 32 real files (483 MB of text, XML, executables, neural network models and
raw photographs), `flz -y` packs to 48.9% of the original size, where
`xz -9e` packs to 53.7% and `zstd -22` to 57.3%. FLZ's output is 9% smaller
than xz's, and FLZ unpacks it twice as fast as xz unpacks its own.

## What it can do

**Four modes**, chosen with one option. They trade packing and unpacking
speed against the size of the output. The next section explains each of them
from the start.

| option | in short | size and speed |
|---|---|---|
| `-y` | finds repeats and codes the rest with Huffman codes, which give frequent bytes short codes | the everyday choice: 9% smaller than xz over the 32 files, and unpacks twice as fast as xz (122 MB/s) |
| `-z` | for text: codes whole words, each predicted from the words before it | text within 2% of the size `-x` reaches; packs 2.3 times and unpacks 1.5 times as fast as `-x` |
| `-x` | finds repeats, then predicts every bit from what came before it and spends bits by how sure the prediction was | the smallest output, but slow to unpack (3 to 16 MB/s on text, executables and network models) |
| none | the format of FLZ 1.0, the first version: repeats and bytes written in plain bit fields, with no statistics | the fastest of the four to unpack (234 MB/s), but the largest output; kept so that FLZ 1.0 can read it |

`-z` codes input that is not text as `-y` does. Levels run from `-m0`
(fastest) to `-m4` (smallest); the default is 3.

**Models for each kind of data**: executables, XML, program source, raw
photographs and JPEG images, described [below](#models-for-each-kind-of-data).

**Archives of directories**: `flz dir` packs a whole directory into one file.

## How the modes work

### The common start: repeats

Most data repeats itself: a text uses the same words again and again, and a
program calls the same functions from many places. Like zip, xz and most
other compressors, FLZ (in every mode but `-z`) replaces a stretch of bytes
that occurred before by a short reference to the earlier copy, such as "go
back 1,250 bytes and copy 17". Such a reference is called a match, and the
bytes that are not part of any match are called literals. The method was
published by Jacob Ziv and Abraham Lempel in 1977 and is known as LZ77.

For example, `the cat and the hat` becomes the literals `the cat and `, the
match "go back 12 bytes, copy 4" (for the second `the `), and the literals
`hat`.

The modes differ in two ways: how the encoder chooses among the many possible
matches, and how it turns literals and matches into bits. The second makes
most of the difference in size and speed.

### No option: the FLZ 1.0 format

FLZ 1.0 writes every literal and every match in plain bit fields. It does not
count how often anything occurs, and it predicts nothing:

- **A flag bit** before each item says whether a literal or a match follows.
- **A match** is its distance and its length. Each number is written as its
  bit count, then its bits, so that small numbers take few bits. The bit count
  itself takes a field of fixed width: a field for numbers of up to 7 bits
  needs 3 bits to say how many bits follow, one for numbers of up to 24 bits
  needs 5.
- **Three "contexts"** set those limits: context 1 for short matches nearby
  (distances up to 15 bits, lengths up to 3 or 7 bits), context 2 for matches
  further back, and context 3 for long matches far back (distances up to 24
  bits, lengths up to 15 bits). Smaller limits mean shorter fields. The encoder
  works through the whole input once in each context and, stretch by stretch,
  keeps whichever costs the fewest bits, with a short code to switch between
  them.
- **Literals**: where it helps, the 256 byte values are sorted by how often
  they occur in the input, the most frequent first, and the sorted list is
  stored with the output. A literal is written as its place in that list, in as few bits as a
  stretch of the input needs: where a stretch uses only the 16 most frequent
  values, each literal takes 4 bits instead of 8.
- **Short cuts**: a byte repeated many times is written as one count, a match
  whose distance is close to that of the previous match gets a shorter code,
  and in a run of matches the flag bits are left out.

Unpacking only reads fields and copies bytes, so it is fast: 234 MB/s over
the 32 files. But fields of fixed shape cost more than codes fitted to the
data: the 32 files pack to 81% of their size, where `-y` reaches 49%, and data
with few repeats can grow (the network models came to 110% of their size).
Packing needs much memory, because the three contexts are worked through at
once (1,750 MiB for one network model file of 83 MB).

The three modes below write the same kinds of matches and literals, in formats
that FLZ 1.0 cannot read.

### `-y`: Huffman codes ("byte codes")

A Huffman code, named after David Huffman, who found it in 1952, gives each
symbol a string of bits whose length fits how often the symbol occurs: in
English text the letter `e` may get 3 bits and the letter `q` 11. FLZ counts
how often each symbol occurs in a block of the input, builds the codes from
those counts and stores them at the start of the block. Unpacking reads a few
bits at a time and looks each symbol up in a table, which is fast. zip and
Brotli use Huffman codes too. What FLZ does with them:

- **Several code tables for literals**, chosen by what comes before. After
  `q`, the letter `u` is almost certain, so the table used after `q` gives `u`
  a very short code. A block may have up to 256 tables.
- **A match and the literals before it as one code.** The number of literals
  before a match and the length of the match go together often enough to be
  coded as one symbol. Distances have tables of their own, chosen by the length
  of the match.
- **The cheapest choice of matches.** The encoder does not simply take the
  longest match at each point. It prices every way of covering the input with
  literals and matches, using the codes it will actually write, and takes the
  sequence that costs the fewest bits in all (an "optimal parse").
- **Tables of numbers.** In tables of records, where each record differs a
  little from the one before, literals are coded as their differences from the
  bytes at the distance of the latest match, which in such tables is usually
  one record back.

Blocks are coded on up to four threads.

### `-x`: context models and a range coder

`-x` replaces fixed codes by predictions. Before each bit it writes, a model
estimates the probability that the bit is 1, from what came before it: the
previous bytes, the byte that the latest match points at, the place within a
4-byte machine instruction, or the letters of the word being written. For the
bits of literals, several such estimates, each from a different context, are
mixed into one. A range
coder, a form of arithmetic coding, then spends about −log₂ *p* bits on a bit
that had probability *p*: a bit predicted with 99% certainty costs 0.015 bits,
so a byte whose 8 bits are all well predicted costs a small part of one bit.
Every flag, literal, distance and length is coded bit by bit in this way.

The models learn as they go: after each bit, the probabilities move towards
what actually came. The decoder makes the same predictions and learns the same
way from the bytes it has already unpacked, so no statistics are stored. xz
works in the same way, but with one estimate for each bit of a literal where
FLZ mixes several.

The cost is speed: the decoder must run the models for every bit, so `-x`
unpacks at 3 to 16 MB/s, where `-y` unpacks at well over 100 MB/s. In
return, text packs 11% smaller than with `-y` (18% smaller at level 4, which
mixes more estimates for text).

### `-z`: text as words ("token cells")

`-z` does not look for repeated bytes. It cuts text into tokens (words, and
the runs of spaces and punctuation between them) and codes each token by how
well the tokens before it predict it:

- **Followers.** For each context (the one, two, three or four tokens before,
  and the words before with the punctuation between them skipped), FLZ
  remembers the last 14 tokens that came after it.
- **Cells.** The coder divides 1,024 cells among those remembered followers,
  giving more cells to the contexts that guessed right in similar places
  before, and keeps some for "none of these". The coder's state names one cell, and the token that owns it is the
  next token. The more cells a token owns, the fewer bits it costs; a common
  word after a common phrase costs a fraction of a byte. The coder is an
  asymmetric numeral system, a fast relative of the range coder.
- **Tokens no context predicted** are looked up among the tokens used lately,
  then by their rank among all tokens seen, and only failing both are spelled
  out byte by byte.
- **Repeats**: a run of tokens that stood in the same order earlier is copied
  as one repeat.

On text the output is within 2% of `-x` in size, and `-z` packs 2.3 times and
unpacks 1.5 times as fast as `-x`. Input that is not text, or is shorter than
256 KiB, is coded as with `-y`.

### Levels

`-m0` to `-m4` set how many earlier positions the encoder examines for each
match, and so how long packing takes. At level 4, `-x` and `-z` also use more
contexts for text: smaller output, slower unpacking.

## Models for each kind of data

Before coding, FLZ looks at what the data is. For the kinds below it changes
the data into a form the coders above pack better, or codes it with a model of
its own, and undoes the change exactly when unpacking. This happens in `-x`,
`-y` and `-z` with no further option; the FLZ 1.0 format has none of it.

- **Executables**, that is programs and libraries for 64-bit Arm and x86 in
  the formats of macOS and iOS (Mach-O, also universal files holding several),
  Linux and Android (ELF) and Windows (PE). An instruction that calls a
  function stores the distance from itself to the function, so ten calls to
  one function from ten places are ten different strings of bytes. FLZ
  replaces each distance by the address of the function, so the ten calls
  become alike and form repeats; addresses of global data are treated the same
  way. x86 code is also taken apart instruction by instruction into separate
  streams of operation codes, memory offsets, constants and branch targets, so
  that numbers of one kind sit together, as the "disfilter" of Fabian Giesen's
  kkrunchy packer does. The unwind and exception tables of Linux and Android
  libraries, which describe every function so that a program can recover from
  an error, are predicted from the functions themselves. A 64-bit Arm
  application packs about a third smaller this way, x86 libraries 15–30%
  smaller.
- **XML documents**, that is text that marks its parts with tags such as
  `<name>` and `</name>`. A closing tag repeats the name of the tag it closes,
  so FLZ writes it as one byte. Attribute values (as in `width="40"`) move to
  streams of their own, one per attribute name, so that all widths sit
  together and all colours together. Up to a quarter smaller.
- **Program source** (C, C++, Swift and languages written like them). The
  spaces at the start of each line are predicted from the brackets open at
  that point and from how the line starts; a line indented as predicted keeps
  no spaces at all. 0.3–5.5% smaller.
- **Raw photographs.** A camera sensor records one colour at each pixel (red,
  green or blue, in a fixed pattern), and a raw file keeps these readings, the
  samples, before any processing. FLZ predicts each sample from the samples of
  the same colour around it and the greens beside it, and codes only how far
  the prediction missed. It reads TIFF-based raw files (Sony ARW, Nikon NEF,
  Canon CR2, DNG and others) and Fujifilm RAF files. Many cameras compress the
  samples themselves; FLZ undoes that compression, codes the samples with its
  model, and when unpacking compresses them again exactly as the camera did,
  so the file comes back byte for byte. This covers Fujifilm's lossless
  compression, lossless JPEG (Canon CR2, most compressed DNG files, Sony's
  lossless ARW), the compressions of Nikon, Sony, Olympus, Panasonic and Phase
  One, and samples packed in fewer than 16 bits. Data that no model takes
  (Canon CR3, for example) is stored as it is, so such a file still packs in
  seconds.
- **JPEG images**, the previews inside raw files among them. JPEG describes
  each block of 8×8 pixels by 64 numbers, its DCT (discrete cosine transform)
  coefficients, and then packs those numbers with Huffman codes. FLZ undoes
  that last step and codes the coefficients with a model of its own, which
  predicts each one from the same coefficient in the neighbouring blocks and
  expects the edge of a block to continue the blocks above it and to its left.
  When unpacking, it packs them with JPEG's Huffman codes again, byte for byte.

## Archives of directories

`flz dir` packs a whole directory into `dir.flza`. Files are sorted by kind
(machine code, text, compressed media, raw photographs, large and small binary
data), and each kind is packed as one stream, so a repeat between two files is
found as easily as a repeat within one file, while every executable, raw
photograph and JPEG image still gets its own model. Neural network weights
shipped twice, once as 32-bit numbers and once rounded to 16 bits, are found by
their content, and for the 32-bit copy only the bits that the rounding dropped
are coded. Unpacking decodes several pieces at once and writes each file as
soon as its piece is decoded; `-l` unpacks in half the memory.

## Safe and predictable

The decoder checks every read and copy, and damaged input raises an error
instead of reading or writing out of bounds. Archives refuse paths that would
leave the target directory and carry a 64-bit checksum for every piece. Only
integer arithmetic decides the packed bytes, and work is divided the same way
whatever the number of threads, so the same input with the same options
always packs to the same bytes.

There are no dependencies: a C++20 compiler and CMake build the library, the
command-line tool and the tests.

## How it compares

### Size, by kind of data

The packed size as a share of the original; lower is better. The smallest
result in each column is in bold.

| compressor | text<br>54.1 MB | XML<br>9.3 MB | executables<br>75.5 MB | network models<br>215.7 MB | raw photographs<br>128.8 MB | all 32 files<br>483.3 MB |
|---|--:|--:|--:|--:|--:|--:|
| FLZ `-x -m4` | **12.1%** | **5.1%** | **16.9%** | **63.7%** | **58.5%** | **48.1%** |
| FLZ `-x` | 13.1% | 5.3% | 17.0% | **63.7%** | **58.5%** | 48.2% |
| FLZ `-z` | 13.3% | 6.0% | 18.2% | 64.2% | 58.6% | 48.7% |
| FLZ `-y` | 14.8% | 5.6% | 18.2% | 64.2% | 58.6% | 48.9% |
| FLZ (1.0 format) | 19.1% | 7.9% | 34.5% | 109.5% | 90.8% | 80.7% |
| xz `-9e` | 14.6% | 5.8% | 20.6% | 67.1% | 70.7% | 53.7% |
| 7-Zip `-mx9` (LZMA2) | 14.8% | 6.3% | 21.0% | 67.1% | 70.5% | 53.8% |
| lzma `-9e` | 14.6% | 5.8% | 24.1% | 67.1% | 70.9% | 54.3% |
| Zstandard `-22` | 15.0% | 6.1% | 27.1% | 68.0% | 78.6% | 57.3% |
| 7-Zip PPMd | 13.1% | 5.4% | 23.9% | 90.5% | 71.5% | 64.7% |
| Brotli `-q11` | 14.6% | 5.7% | 24.8% | 89.3% | 73.4% | 65.0% |

### Speed and memory, all 32 files

Speeds are millions of bytes of original per second, over the summed
wall-clock times. Memory is the largest peak on any one file, in MiB.

| compressor | size | packs | unpacks | memory to pack | memory to unpack |
|---|--:|--:|--:|--:|--:|
| FLZ `-x -m4` | 48.1% | 2.2 MB/s | 6.1 MB/s | 897 | 338 |
| FLZ `-x` | 48.2% | 2.8 MB/s | 5.8 MB/s | 721 | 339 |
| FLZ `-z` | 48.7% | 7.0 MB/s | 78 MB/s | 612 | 269 |
| FLZ `-y` | 48.9% | 6.2 MB/s | 122 MB/s | 612 | 269 |
| FLZ (1.0 format) | 80.7% | 2.9 MB/s | 234 MB/s | 1,750 | 167 |
| xz `-9e` | 53.7% | 5.0 MB/s | 60 MB/s | 656 | 66 |
| 7-Zip `-mx9` (LZMA2) | 53.8% | 4.9 MB/s | 87 MB/s | 840 | 108 |
| lzma `-9e` | 54.3% | 5.0 MB/s | 55 MB/s | 654 | 66 |
| Zstandard `-22` | 57.3% | 4.6 MB/s | 262 MB/s | 739 | 84 |
| 7-Zip PPMd | 64.7% | 4.1 MB/s | 4.0 MB/s | 283 | 264 |
| Brotli `-q11` | 65.0% | 0.57 MB/s | 113 MB/s | 441 | 33 |

### What the tables show

- **Text**: `-x -m4` is 8% smaller than 7-Zip PPMd, the best of the others.
  `-z` is 9% smaller than xz and unpacks at 24 MB/s, almost twice as fast as
  PPMd. `-y` is 1.4% larger than xz on text but unpacks 1.6 times as fast
  (248 MB/s against 151).
- **XML**: `-x -m4` is 6% smaller than PPMd; `-y` is 3% smaller than xz and
  unpacks 1.5 times as fast.
- **Executables**: `-y` is 11% smaller than xz and unpacks 1.7 times as fast
  (186 MB/s against 111), although xz was given its x86 or Arm filter for
  each file. `-x` is 17% smaller than xz.
- **Network models**: `-y` is 4% smaller than xz and unpacks 3.4 times as
  fast (153 MB/s against 45).
- **Raw photographs**: `-y` is 17% smaller than 7-Zip, the best of the
  others, and packs the four files in 2.9 seconds against 7-Zip's 34. On the
  Canon CR2, whose data the camera compressed, every other compressor keeps
  96% or more; FLZ packs it to 79.4%.
- **What it costs**: FLZ needs more memory to unpack than the LZ77-family
  tools: up to 269 MiB with `-y` (for the Canon CR2; 22 MiB on text), where
  xz needs 66. The 1.0 format needs 1,750 MiB to pack the model files, as it
  runs three parses at once. `-y` packs text more slowly than xz (2.8 MB/s
  against 3.6) even with several threads, and `-x` unpacks at only a few
  megabytes per second.

### Against tools made for photographs

Measured on other files (details in [DESIGN.md](DESIGN.md)):

- Uncompressed 24-megapixel Sony ARW files pack 3–5% smaller than with their
  sensor data coded by JPEG XL's lossless mode, and Fujifilm X-T1 files 7–14%
  smaller.
- 41 JPEG previews from the raw files of eight makers pack to 75.8% of their
  size, where JPEG XL's lossless JPEG recompression reaches 79.9%. FLZ packs
  them more than twice as fast (16.6 MB/s against 7.2) and unpacks them half
  again as fast (19.0 MB/s against 12.9).
- On 4,152 photographs (35 GB of JPEG files and raw files in 21 formats from
  about 40 makers), every file unpacked byte for byte.

### How it was measured

- **Files**: real data only. Text: 10 MB of English Wikipedia, source code,
  manual pages, C headers, HTML help, a system log and a word list. XML: a
  property list, an SVG drawing, a COLLADA 3D scene and two application
  files. Executables: eight for 64-bit Arm and for 32-bit and 64-bit x86, on
  macOS, Linux and Windows. Network models: Core ML, ONNX and PyTorch files
  with 32-bit, 16-bit and 8-bit weights. Raw photographs: a Sony A7C, a
  Fujifilm X-T1, a Fujifilm X-T2 (compressed in camera) and a Canon 7D
  (lossless JPEG), from the RawNIND dataset of UCLouvain.
- **Machine**: Apple M3 Pro (6 performance and 6 efficiency cores), macOS
  26.2, December 2026, with other programs running, so single times vary by
  about 10%.
- **Times** are wall-clock times of the whole program; the fastest of three
  unpackings counts. Every unpacked file was compared byte for byte with the
  original.
- **Threads**: xz, 7-Zip and Zstandard were limited to one thread; Brotli and
  LZMA use one. FLZ packs on several threads (`-y` codes its blocks on up to
  four). It unpacks on one thread, except for the sensor data of raw
  photographs and JPEG images, which it decodes in bands on all cores.
- **Settings**: FLZ at level 3 (`-m3`, the default) unless `-m4` is shown.
  7-Zip 26.06 `-mx9 -mmt1`, which picks its own filters for executables, and
  `-mx9 -m0=PPMd`; xz 5.8.5 `-9e`, with `--x86` or `--arm64` before
  `--lzma2=preset=9e` on executables; lzma is xz 5.8.5 `--format=lzma -9e`;
  Brotli 1.0.9 `-q 11 -w 24`; Zstandard 1.5.2 `--ultra -22`.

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

```bash
flz -y file
```

```bash
flz file.flz
```

```bash
flz photos
```

```bash
flz photos.flza
```

`file` packs to `file.flz`, and `file.flz` unpacks to `file`. The directory
`photos` packs to the archive `photos.flza`, which unpacks to a new directory
`photos`; archives code with byte codes, or with context models under `-x`.

```
flz [options] <input> [output]
  A directory <input> is packed into the archive <input>.flza, and
  <input>.flza unpacks to the directory <input>, which must not exist.
  -m0 .. -m4  compression level: 0 fastest .. 4 best (default 3)
  -x          code every symbol through context models: smaller, slower,
              much slower to decompress, unreadable by FLZ 1.0; with -m4,
              text is smaller still and decompresses over twice as slowly
  -y          code whole bytes through Huffman tables: fast to decompress,
              slower to compress, unreadable by FLZ 1.0
  -z          code text as whole words through tables of what followed the
              same words before: close to -x in size, faster than -x to
              decompress, quickest to compress; other input is coded as
              with -y, and with -m4 so is text that -y makes smaller;
              unreadable by FLZ 1.0
              (with -x or -y, the machine code and the unwind tables of an
              executable are transformed first: calls to one function look
              alike, and table pointers become short distances; in XML
              documents, closing tags shrink and attribute values move to
              streams of their own; in source text, indents are predicted
              from the brackets around each line, also with -z; the sensor
              data of raw photographs, also when Fujifilm compressed it
              losslessly, is coded by a model of its own, and JPEG images,
              the previews of raw files among them, through their
              coefficients, both also with -z)
  -d          decompress (the default when <input> ends with .flz)
  -c          compress (the default otherwise)
  -t          test: decompress <input> and report, without writing a file
  -l          unpack or test an archive in less memory, one piece at a time:
              about half the memory and twice the time
  -f          overwrite an existing output file
  -v          print sizes and timings (-debug is accepted too)
```

Archives keep folders, symbolic links, permissions and modification times (to
the nanosecond); owners, hard links and extended attributes are not kept.
Unpacking never writes into an existing directory, writes no file through a
link and refuses paths that would leave the target directory.

## Library

```cpp
#include <flz/flz.hpp>

std::vector<std::uint8_t> packed = flz::compress(data, {.level = 3});
std::vector<std::uint8_t> smaller = flz::compress(data, {.level = 3, .context_model = true});
std::vector<std::uint8_t> quick = flz::compress(data, {.level = 3, .byte_codes = true});
std::vector<std::uint8_t> text = flz::compress(data, {.level = 3, .token_cells = true});
std::vector<std::uint8_t> back = flz::decompress(packed);  // throws flz::Error on damaged input
```

`encode_stream` / `decode_stream` work on the bare packed stream when the
unpacked size is stored elsewhere. For several files joined into one input,
`CompressOptions::member_starts` lists where each starts, so that the machine
code of every executable among them is transformed (64-bit Arm executables
need a start at a multiple of 4) and the sensor data of every raw photograph
coded by its model. `flz::is_executable`, `flz::is_text` and
`flz::is_raw_photograph` say how the coder would see an input. All functions
are reentrant and can be called from several threads at once. A `.flz` file
holds at most 4 GiB − 1 bytes.

## How it works

[DESIGN.md](DESIGN.md) describes every mode, model and transform, the layout
of archives and the exact layout of a `.flz` file, with the memory each mode
needs.

## License

MIT, see [LICENSE](LICENSE). Copyright (c) 2003-2026 Andrii Frolov aka kznsq.
