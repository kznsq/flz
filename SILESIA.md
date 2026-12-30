# FLZ on the Silesia corpus

**`flz -smax` packs the twelve files of the Silesia corpus to 25,533,040 bytes,
12.0% of their size**, 47% less than `xz -9e`. On
[the public list](https://mattmahoney.net/dc/silesia.html) of open source
compressors, as of 28 December 2026, FLZ is second. The first,
[silpack](https://github.com/Eppie/silpack), is written for these twelve files, with
code of its own for each, and packs them to 19,508,675 bytes; how far FLZ is made for
them is told [below](#is-it-made-for-these-files). The next program, silesia-hybrid
v3, has 25,578,391.

The price is time and memory: about 11 minutes to pack all twelve, 10 minutes to
unpack them, and up to 14.1 GB of memory.

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="docs/silesia-dark.svg">
  <img alt="Size of the packed corpus by program: silpack v0.2.0 19.51 MB, FLZ -smax 25.53, silesia-hybrid v3 25.58, FLZ -x -m4 26.67, paq8px_v218 27.54, precomp + cmix v21 28.26, FLZ -s16 37.54, FLZ -s 43.52, 7-Zip PPMd 47.68, xz -9e 48.11, Brotli and Zstandard more" src="docs/silesia-light.svg">
</picture>

The numbers of FLZ are the author's own measurements. The public list, as of 28
December 2026, has FLZ 2.0: `-smax` is second with 25,539,293 bytes, `-x -m4` fourth
with 26,672,672. Everything needed to repeat the measurements is [below](#repeat-it).

The [Silesia corpus](https://sun.aei.polsl.pl/~sdeor/index.php?page=silesia) is
a set of twelve files, 211.9 MB in all, on which compressors have been compared
since 2003: literature, a dictionary, source code, databases, programs and two
medical pictures.

## Every file with `-smax`

Each file is packed by itself, all with the same option. Every one came back
byte for byte. Times are seconds, memory is the peak in GB (billions of bytes).

| file | what it is | size | packed | share | pack | unpack | memory to pack | memory to unpack |
|---|---|--:|--:|--:|--:|--:|--:|--:|
| dickens | novels of Charles Dickens | 10,192,446 | **1,852,233** | 18.2% | 29.9 | 46.9 | 3.3 | 2.2 |
| mozilla | programs of Mozilla 1.0 for Alpha processors, tar | 51,220,480 | **6,084,094** | 11.9% | 97.7 | 110 | 14.1 | 5.7 |
| mr | magnetic resonance scan, 16 bits | 9,970,564 | **1,357,074** | 13.6% | 38.7 | 2.6 | 2.0 | 0.07 |
| nci | database of chemical structures | 33,553,445 | **337,300** | 1.0% | 30.1 | 7.8 | 6.2 | 1.4 |
| ooffice | library of OpenOffice for Windows | 6,152,192 | **1,287,212** | 20.9% | 19.4 | 16.3 | 2.8 | 1.1 |
| osdb | database of a benchmark, MySQL | 10,085,684 | **1,815,763** | 18.0% | 58.7 | 23.9 | 9.0 | 0.7 |
| reymont | Polish novel, PDF | 6,627,202 | **719,139** | 10.9% | 54.7 | 11.9 | 8.1 | 2.3 |
| samba | source code and GIF pictures, tar | 21,606,400 | **1,762,531** | 8.2% | 97.0 | 110 | 8.3 | 2.3 |
| sao | star catalogue, binary records | 7,251,944 | **1,866,129** | 25.7% | 27.9 | 11.9 | 3.7 | 0.7 |
| webster | English dictionary, HTML | 41,458,703 | **4,745,181** | 11.4% | 125 | 208 | 4.7 | 3.3 |
| x-ray | X-ray picture, 12 bits | 8,474,240 | **3,449,983** | 40.7% | 40.5 | 4.1 | 2.0 | 0.06 |
| xml | XML files, tar | 5,345,280 | **256,401** | 4.8% | 32.0 | 27.1 | 3.3 | 1.6 |
| **All twelve** | | **211,938,580** | **25,533,040** | **12.0%** | **651** | **580** | 14.1 | 5.7 |

The memory of the last row is the largest of any one file.

## Beside the public list

The four best other programs of the list, as of 28 December 2026. It gives the
single files in thousands of bytes (K), cut, and the sums in bytes. The smallest
result of each row is in bold. The 0 K of osdb are 76 bytes: a generator wrote that
file, and silpack runs it again.

| file | FLZ `-smax` | silpack v0.2.0 | silesia-hybrid v3 | paq8px_v218 -12L | precomp + cmix v21 |
|---|--:|--:|--:|--:|--:|
| dickens | 1,852,233 | **1,777 K** | 1,884 K | 1,852 K | 1,892 K |
| mozilla | 6,084,094 | **3,919 K** | 6,236 K | 6,001 K | 6,634 K |
| mr | 1,357,074 | **1,175 K** | 1,466 K | 1,748 K | 1,828 K |
| nci | 337,300 | **143 K** | 519 K | 701 K | 781 K |
| ooffice | 1,287,212 | **1,009 K** | 1,253 K | 1,205 K | 1,221 K |
| osdb | 1,815,763 | **0 K** | 1,745 K | 1,955 K | 1,963 K |
| reymont | 719,139 | **515 K** | 715 K | 675 K | 704 K |
| samba | 1,762,531 | **1,445 K** | 1,585 K | 1,563 K | 1,588 K |
| sao | 1,866,129 | **1,806 K** | 1,871 K | 3,719 K | 3,726 K |
| webster | 4,745,181 | **4,110 K** | 4,545 K | 4,370 K | 4,271 K |
| x-ray | 3,449,983 | **3,394 K** | 3,448 K | 3,502 K | 3,503 K |
| xml | 256,401 | **210 K** | 216 K | 244 K | 233 K |
| **All twelve** | 25,533,040 | **19,508,675** | 25,578,391 | 27,541,219 | 28,261,094 |

silpack is smallest on every file. Against the 327 rows of all the other programs
FLZ is smallest on three: the molecules (nci), the star catalogue (sao) and the
scan (mr). On the other nine the best of them is smaller, most of all on
webster (4,271 K), samba (1,563 K), ooffice (1,169 K) and dickens (1,796 K); some
of these are from programs further down the list.

## All settings

The same corpus with the quicker settings of FLZ, and with other compressors.
Sums of the twelve files; memory is the largest peak of any one file, in GB.

| setting | size | share | pack, s | unpack, s | memory to pack | memory to unpack |
|---|--:|--:|--:|--:|--:|--:|
| FLZ `-smax` | 25,533,040 | 12.0% | 651 | 580 | 14.1 | 5.7 |
| FLZ `-s1000` | 25,592,469 | 12.1% | 520 | 510 | 7.8 | 5.7 |
| FLZ `-x -m4` | 26,671,727 | 12.6% | 259 | 170 | 4.7 | 2.3 |
| FLZ `-s128` | 28,569,337 | 13.5% | 174 | 114 | 3.2 | 2.1 |
| FLZ `-s32` | 35,256,619 | 16.6% | 164 | 26.5 | 1.9 | 1.9 |
| FLZ `-s16` | 37,540,154 | 17.7% | 167 | 11.9 | 1.9 | 1.3 |
| FLZ `-x` | 39,024,115 | 18.4% | 108 | 18.1 | 1.2 | 0.7 |
| FLZ `-s4` | 41,534,861 | 19.6% | 146 | 1.53 | 1.4 | 0.6 |
| FLZ `-z` | 41,869,465 | 19.8% | 75.0 | 6.0 | 1.2 | 0.3 |
| FLZ `-s16 -M64` | 42,022,866 | 19.8% | 147 | 1.70 | 1.0 | 0.1 |
| FLZ `-y` | 43,001,382 | 20.3% | 102 | 1.14 | 1.0 | 0.3 |
| FLZ `-s` | 43,520,692 | 20.5% | 122 | 0.78 | 1.0 | 0.2 |
| 7-Zip PPMd | 47,684,664 | 22.5% | 20.4 | 21.8 | 0.3 | 0.3 |
| xz `-9e` | 48,113,308 | 22.7% | 64.7 | 1.90 | 0.5 | 0.05 |
| lzma `-9e` | 48,452,710 | 22.9% | 64.6 | 1.72 | 0.5 | 0.05 |
| 7-Zip `-mx9` (LZMA2) | 48,757,480 | 23.0% | 56.7 | 1.35 | 0.5 | 0.07 |
| Brotli `-q11` | 49,564,563 | 23.4% | 304 | 0.90 | 0.5 | 0.03 |
| Zstandard `-22` | 52,529,097 | 24.8% | 72.6 | 0.68 | 0.7 | 0.06 |

`-sN` lets unpacking take N times as long as xz would need, `-MN` limits its
working memory to N MiB. The [README](README.md) explains all settings. xz ran
with its x86 filter on ooffice; 7-Zip picks its filters itself.

## What codes each file

FLZ finds out by itself what is in a file; no option tells it.

| file | what `-smax` uses |
|---|---|
| dickens | two text coders |
| mozilla | ZIP archives opened, Alpha code as instructions |
| mr | filters trained on the picture |
| nci | molecules by their bonds, two text coders |
| ooffice | x86 code as instructions |
| osdb | rows lined up, numbers by their rule |
| reymont | text taken out of the PDF, two text coders |
| samba | GIF pictures by colour, PDF opened, two text coders |
| sao | numbers by their rule, rows lined up |
| webster | two text coders |
| x-ray | filters trained on the picture |
| xml | two text coders |

- **Two text coders**: one writes the text word by word, the other byte by byte.
  Each word is written by one of them, and the bits that the choice costs are
  won back.
- **Code as instructions**: machine code is taken apart as the processor does
  it, and each part is predicted from the instructions around it.
- **Filters trained on the picture**: pixels are sorted into groups by what is
  around them, and each group gets its own way to foretell a pixel, stored with
  the picture.
- **Numbers by their rule**: positions that were once hours, minutes and seconds
  are stored as such, and a shuffled list as the list and its order.
- **Molecules by their bonds**: each atom is drawn where its bonds let it expect
  it.

[DESIGN.md](DESIGN.md) describes the formats in full.

## Is it made for these files?

Partly, and it is fair to say which part.

- **Nothing was put into the program from the corpus.** Its built-in text, 105
  KB that help shorter texts to start, was written for FLZ, but for some
  passages from the public domain header of SQLite. In pieces of 40 bytes or
  more it shares about 2 KB with samba and mozilla: licence notices and markup
  that thousands of programs carry. Its list of 71,950 English words was counted
  from the English Wikipedia. Both serve texts of up to 8 MiB: here xml, 2.4%
  smaller by them, and mozilla and reymont by a few bytes. Nothing recognises a
  file of the corpus by its name or size.
- **The methods were tried out on these files**, among others, while FLZ was
  made, and their contexts and settings were chosen with these files in view.
- **Most of it helps other files as well.** On 45 files outside the corpus,
  `-smax` packs executables 26% smaller than the version of 20 December 2026 did,
  uncompressed pictures and sound 10%, texts and XML 9%. The
  [README](README.md#how-it-compares) compares those files with other
  compressors.
- **Some of it serves few other files**: the models of programs for Alpha
  processors (mozilla) and of molecules (nci), and most of the rules for numbers
  (sao, osdb).

## Repeat it

The corpus: [silesia.zip](https://sun.aei.polsl.pl/~sdeor/corpus/silesia.zip)
(68 MB), unpacked into a folder `silesia`. FLZ needs CMake 3.20 and GCC or Clang. mozilla needs about 14 GB of free
memory; the others up to 9 GB.

```bash
git clone https://github.com/kznsq/flz && cmake -S flz -B flz/build && cmake --build flz/build
```

```bash
for f in dickens mozilla mr nci ooffice osdb reymont samba sao webster x-ray xml; do flz/build/flz -smax silesia/$f; done
```

```bash
flz/build/flz silesia/dickens.flz dickens.out && cmp dickens.out silesia/dickens
```

All of the coding is done in whole numbers, so every machine should write the
very same archives. Their SHA-256 sums:

```
98d0f85263a45272424d4682c2f95e9a434f331c2e3a795fad82ae21dcc08a33  dickens.flz
93310ff7052fdf95c182ed0391784b14c82868e3c52b3f85f01fcca50ea79efc  mozilla.flz
83cb836fd54ce82c3f16142740a6770a4c4ba7dd45b01615daee44da3147dcfd  mr.flz
b62921b1e32e8ea52b2a1925bf31f8007407dd539eee0ace6669cc6eea88c75c  nci.flz
4e687c00e7277cc63cbf2f083adfe1e72ca6f19e8e17cd482eb5877c2ca3340d  ooffice.flz
9261b1874c6ac3199e2f7c806fa007437790b4f7a09fc3a8983d92674c28b3c7  osdb.flz
0e02c854a59fbbdbb5267308f40dcee43f287742c1c6544fc9e7afdf0dc20234  reymont.flz
fbbfbe9814606bc9155a9289acc814575efcd86f04ce796e7d40fb634b905278  samba.flz
542b89f04bb2a64f3284d0e2928c21835ec492b852e8cf5b3ba7284d8d5db50b  sao.flz
75824e0a5029177a1b1ef3b5cbcae0d81dd30b977964ada5bfff11bb1cc4b567  webster.flz
0076597c0e4d5c7c2758e15de641a8fc51a4d36b5134737586929dcde3c43518  x-ray.flz
68bd6ad851e0d8db2257f7c082521d33b844fd183a37fc54cc05058b4126b855  xml.flz
```

On Linux (x86-64, GCC 13) xml, mr, ooffice and sao were packed, and came out the
same; the other eight have not been tried there.

The MD5 sums of the files themselves, as on the public list:

```
88334708559f6db57d79096bc0aca07e  dickens
c7789a2097f1ff944b0c737430a339b3  mozilla
38e623e3093b7bf2003ca4b1bbc19927  mr
31f85bc8706f3c921104e7c169e2e2e1  nci
573c4ae915e36631d8f2dcffb9b9b66d  ooffice
e734b0c48e6a982adfb5802da3032ecd  osdb
d8f54d78105079775f32d76dc55fc671  reymont
154eaea7ea70e89f6339ff0abf4112ca  samba
79e95a22e18cd82b7e42bf91b380d30b  sao
474931ad907ac27bf962c75ded46c069  webster
9baec32ad14ec3eff487d254382cb91c  x-ray
9b09c0c80104adb8aae910b7d7db003e  xml
```

## How it was measured

- **Version**: FLZ 2.1, on 23 December 2026. Every file was packed with every
  setting, and with `-smax` unpacked and compared too. Against FLZ 2.0, `-smax`
  codes xml, mozilla and reymont in another way, and those were timed with 2.1.
  Where both versions write the same archive in the same way, the times are the
  faster of a run with each, or those of 2.0, all of the same day.
- **Machine**: Apple M3 Pro (6 performance and 6 efficiency cores, 36 GB),
  macOS 26.2, Apple Clang 21.
- **Times** are wall-clock times of the whole program, one file at a time: one
  packing (the fastest of three where it takes less than a second) and the
  fastest of three unpackings (one where it takes a minute or more). Other
  programs were running, so single times vary by about 10%.
- **Threads**: FLZ packs on several threads and unpacks most files on one or
  two; xz, 7-Zip and Zstandard were limited to one, Brotli and LZMA use one.
- **Other compressors**: 7-Zip 26.06 `-mx9 -mmt1`, and with `-m0=PPMd`; xz 5.8.5
  `-9e`; lzma is xz `--format=lzma -9e`; Brotli 1.0.9 `-q 11 -w 24`; Zstandard
  1.5.2 `--ultra -22`.
