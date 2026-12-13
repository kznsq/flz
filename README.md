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

**Four ways to code**, chosen with one option:

| option | how it codes | best for |
|---|---|---|
| `-y` | whole bytes through Huffman tables chosen by context, with matches found by an optimal parse | everyday use: 9% smaller than xz over the 32 files, and unpacks twice as fast |
| `-z` | text cut into words, each word picked from a table of the words that followed the same words before | text: within 2% of `-x` in size, packs 2.3 times and unpacks 1.5 times as fast as `-x` |
| `-x` | every bit through adaptive context models and a range coder | the smallest output, when unpacking speed matters little (3 to 16 MB/s on text, executables and network models) |
| none | the FLZ 1.0 format: three parses with different field widths, the cheapest kept for each stretch | files that FLZ 1.0 must read |

`-z` codes input that is not text as `-y` does. Levels run from `-m0`
(fastest) to `-m4` (smallest); the default is 3.

**Models for each kind of data.** These run in `-x`, `-y` and `-z`, with no
option, wherever FLZ recognizes the data:

- **Executables** (Mach-O, also universal, ELF and PE, for 64-bit Arm and
  x86): calls and data addresses store their targets instead of distances, so
  calls to one function become the same bytes. x86 code is taken apart
  instruction by instruction into streams of opcodes, displacements,
  constants and branch targets, as in the "disfilter" of Fabian Giesen's
  kkrunchy packer. The unwind and exception tables of Linux and Android
  libraries are predicted from the functions they describe. A 64-bit Arm
  application packs about a third smaller this way, x86 libraries 15–30%
  smaller.
- **XML documents**: a closing tag shrinks to one byte, and attribute values
  move to streams of their own, one per attribute name. Up to a quarter
  smaller.
- **Program source** (C, C++, Swift and languages written like them): each
  line's indent is predicted from the brackets around it, and an indent that
  matches the prediction costs nothing. 0.3–5.5% smaller.
- **Raw photographs**: the sensor data of TIFF-based raw files (Sony ARW,
  Nikon NEF, Canon CR2, DNG and others) and of Fujifilm RAF files is coded by
  a model that predicts each sample from its neighbours of the same colour and
  the greens beside it. Where the camera compressed the data, FLZ decodes it
  and, when unpacking, compresses it again exactly as the camera did:
  Fujifilm's lossless compression, lossless JPEG (Canon CR2, most compressed
  DNG files, Sony's lossless ARW), the compressions of Nikon, Sony, Olympus,
  Panasonic and Phase One, and samples packed in fewer than 16 bits. Data no
  model takes (Canon CR3, for example) is stored as it is, so such a file
  still packs in seconds.
- **JPEG images**, the previews inside raw files among them: decoded into
  their DCT (discrete cosine transform) coefficients, coded by a model of
  their own and written again byte for byte.

**Archives of directories.** `flz dir` packs a whole directory into
`dir.flza`. Files are sorted by kind (machine code, text, compressed media,
raw photographs, large and small binary data), and each kind is packed as one
stream, so repeats between files are found as within one file, while every
executable, raw photograph and JPEG image keeps its own model. Neural network
weights shipped twice, with 32-bit floats and rounded to 16 bits, are found by
content, and only the bits the rounding dropped are coded for the 32-bit copy.
Unpacking decodes several pieces at once and writes each file as soon as its
piece is decoded; `-l` unpacks in half the memory.

**Safe and predictable.** The decoder checks every read and copy, and damaged
input raises an error instead of reading or writing out of bounds. Archives
refuse paths that would leave the target directory and carry a 64-bit
checksum for every piece. Only integer arithmetic decides the packed bytes,
and work is divided the same way whatever the number of threads.

**No dependencies**: a C++20 compiler and CMake build the library, the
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
